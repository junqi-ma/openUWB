/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * S1 preamble-only SIC apply stage (implementation): the frozen-model
 * absolute-block reconstruction, apply_model(), and the sic_one() hot path
 * (estimation over the visible prefix, then backfill + forward clean).
 *
 * Bodies are moved verbatim from uwb_preamble_sic_core.cc.
 */

#include <openuwb/sic/preamble_sic_core.h>

#include <volk/volk.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include "internal/polyphase_delay.h"
#include "preamble_shared.h"

namespace openuwb {
namespace sic {

using detail::estimate_impl;
using detail::floor_div;

// ---------------------------------------------------------------------------
// apply_model: apply the frozen model to one chunk.  See the header for the
// chunk-invariance and fail-closed contract.
// ---------------------------------------------------------------------------
bool apply_model(const SicModel& model,
                 const cplx* y,
                 size_t n,
                 int64_t offset,
                 const SicTemplates& templates,
                 const SicConfig& cfg,
                 SicScratch& scratch,
                 cplx* out,
                 cplx* i_hat,
                 SicTimings* timings,
                 bool out_preinitialized)
{
    if (!out)
        return false;
    if (n == 0)
        return true;
    if (!y)
        return false;

    const auto t_all0 = std::chrono::steady_clock::now();
    // Public default copies.  sic_one / the adapter pass true only after they
    // have already copied this chunk's y into out and zeroed i_hat.
    if (!out_preinitialized) {
        std::copy(y, y + n, out);
        if (i_hat)
            std::fill(i_hat, i_hat + n, cplx(0.f, 0.f));
    }

    // Fail-closed: any inconsistency (invalid model, unprepared/mismatched
    // scratch, negative chunk origin, non-positive sample rate, or a
    // DEGENERATE / NON-FINITE model) leaves out == y byte-for-byte.  The
    // finiteness of every gain/delay is checked here as well as at freeze time:
    // a NaN/Inf parameter must never be written into the committed window, and
    // `out` has already been copied from `y`, so rejecting the model keeps the
    // whole chunk bit-identical to the input (the same guarantee every bypass /
    // failure path gives).
    bool finite_params = std::isfinite(model.cfo_hz);
    for (size_t k = 0; k < model.n_paths && finite_params; ++k)
        finite_params = std::isfinite(model.tau_abs[k]) &&
                        finite_cplx(model.gain[k]);
    const bool usable = model.valid && finite_params &&
        model.n_paths > 0 && model.n_paths <= kSicMaxPaths &&
        std::isfinite(model.cfo_hz) && model.sample_rate > 0.0 &&
        model.samples_per_symbol == scratch.sps &&
        model.nominal_sync_reps == cfg.sync_reps &&
        offset >= 0 && scratch.prepared &&
        templates.sync == scratch.orig_sync &&
        templates.preamble == scratch.orig_preamble &&
        templates.sync_len == scratch.sync_len &&
        templates.preamble_len == scratch.preamble_len &&
        cfg.samples_per_symbol == scratch.sps &&
        cfg.post_tail == scratch.post_tail &&
        cfg.sync_reps == model.nominal_sync_reps;
    if (!usable) {
        if (timings)
            timings->apply_us += us_since(t_all0);
        return true;
    }

    const cplx* const up = scratch.pre_up.data();
    const size_t plen = scratch.preamble_len;
    const int64_t chunk_lo = offset;
    const int64_t chunk_hi = offset + static_cast<int64_t>(n);

    // Union of the delayed finite-template supports (all paths), used only to
    // make the published i_hat diagnostic cover the whole reconstruction.
    int64_t union_lo = static_cast<int64_t>(std::floor(model.tau_abs[0]));
    int64_t union_hi = static_cast<int64_t>(std::ceil(model.tau_abs[0])) +
                       static_cast<int64_t>(plen);
    for (size_t k = 1; k < model.n_paths; ++k) {
        union_lo = std::min<int64_t>(union_lo,
                                     static_cast<int64_t>(std::floor(model.tau_abs[k])));
        union_hi = std::max<int64_t>(union_hi,
                                     static_cast<int64_t>(std::ceil(model.tau_abs[k])) +
                                         static_cast<int64_t>(plen));
    }

    // Model-global reconstruction region and a FIXED absolute block grid.  The
    // region bounds and every block's length come from the MODEL only (never
    // from the chunk), and each block is reconstructed into scratch.ihat[0..len)
    // -- so the VOLK calls always see the same buffers, the same length and the
    // same absolute phase, and the value of an absolute sample is bit-identical
    // for every chunking.  Only the blocks that intersect this chunk are built.
    const int64_t g_lo = std::min<int64_t>(union_lo, model.predicted_support_lo);
    const int64_t g_hi = std::max<int64_t>(union_hi, model.predicted_support_hi);
    const size_t blk =
        std::max<size_t>(1, std::min<size_t>(kReconBlock, scratch.cap_region));

    const int64_t b_start = std::max<int64_t>(g_lo, chunk_lo);
    const int64_t b_end = std::min<int64_t>(g_hi, chunk_hi);
    if (b_end > b_start) {
        const auto tr0 = std::chrono::steady_clock::now();
        for (int64_t b0 = floor_div(b_start, static_cast<int64_t>(blk)) *
                          static_cast<int64_t>(blk);
             b0 < b_end; b0 += static_cast<int64_t>(blk)) {
            const int64_t full_hi =
                std::min<int64_t>(b0 + static_cast<int64_t>(blk), g_hi);
            const size_t full_len = static_cast<size_t>(full_hi - b0);
            // The cached block is the exact ihat[0, full_len) reconstruct_region
            // last wrote.  The key is the template bytes plus every parameter
            // the kernel reads, not model_id alone.  A miss rebuilds; a hit
            // reuses those bytes, so every chunking stays bit-identical.
            bool recon_hit = false;
            if (scratch.opt_recon_cache && scratch.recon_valid &&
                scratch.recon_b0 == b0 && scratch.recon_len == full_len &&
                scratch.recon_template_hash == scratch.template_hash &&
                scratch.recon_template_hash == model.template_hash &&
                scratch.recon_cfo == model.cfo_hz &&
                scratch.recon_fs == model.sample_rate &&
                scratch.recon_phase_ref == model.phase_reference_sample &&
                scratch.recon_n_paths == model.n_paths) {
                recon_hit = true;
                for (size_t k = 0; k < model.n_paths; ++k) {
                    if (scratch.recon_tau[k] != model.tau_abs[k] ||
                        scratch.recon_gain[k] != model.gain[k]) {
                        recon_hit = false;
                        break;
                    }
                }
            }
            if (recon_hit) {
                if (timings)
                    ++timings->apply_block_hits;
            } else if (!reconstruct_region(b0, full_len, model, up, plen,
                                           scratch, scratch.ihat.data(),
                                           timings)) {
                // Fail-closed; out stays == y (already copied, or the caller
                // preinitialized it to y).
                if (timings)
                    timings->apply_us += us_since(t_all0);
                return true;
            } else {
                if (timings)
                    ++timings->apply_block_builds;
                if (scratch.opt_recon_cache &&
                    scratch.template_hash == model.template_hash &&
                    model.n_paths <= kSicMaxPaths) {
                    scratch.recon_valid = true;
                    scratch.recon_b0 = b0;
                    scratch.recon_len = full_len;
                    scratch.recon_template_hash = scratch.template_hash;
                    scratch.recon_cfo = model.cfo_hz;
                    scratch.recon_fs = model.sample_rate;
                    scratch.recon_phase_ref = model.phase_reference_sample;
                    scratch.recon_n_paths = model.n_paths;
                    for (size_t k = 0; k < model.n_paths; ++k) {
                        scratch.recon_tau[k] = model.tau_abs[k];
                        scratch.recon_gain[k] = model.gain[k];
                    }
                }
            }
            const int64_t lo = std::max<int64_t>(chunk_lo, b0);
            const int64_t hi = std::min<int64_t>(chunk_hi, full_hi);
            if (hi <= lo)
                continue;
            if (i_hat) {
                std::copy(scratch.ihat.begin() + static_cast<std::ptrdiff_t>(lo - b0),
                          scratch.ihat.begin() + static_cast<std::ptrdiff_t>(hi - b0),
                          i_hat + (lo - chunk_lo));
            }
            // Masked subtraction: ONLY inside [sub_lo, sub_hi) ∩ this chunk.
            const int64_t slo = std::max<int64_t>(lo, model.sub_lo);
            const int64_t shi = std::min<int64_t>(hi, model.sub_hi);
            for (int64_t idx = slo; idx < shi; ++idx) {
                out[idx - chunk_lo] = out[idx - chunk_lo] -
                    scratch.ihat[static_cast<size_t>(idx - b0)];
            }
        }
        if (timings)
            timings->reconstruct_us += us_since(tr0);
    }
    if (timings)
        timings->apply_us += us_since(t_all0);
    return true;
}

bool sic_one(const cplx* y,
             size_t n,
             const SicTemplates& templates,
             const SicConfig& cfg,
             SicScratch& scratch,
             SicResult& out,
             const SicTruth* truth)
{
    const auto t_total0 = std::chrono::steady_clock::now();
    cplx* const outbuf = out.out;
    cplx* const ihatbuf = out.i_hat;
    reset_result(out, outbuf, ihatbuf);
    auto finish = [&]() { out.timings.core_total_us = us_since(t_total0); };

    if (!y || n == 0) {
        out.state = SicState::Failed;
        out.reject_reason = "invalid_input";
        finish();
        return false;
    }
    if (!outbuf) {
        out.state = SicState::Failed;
        out.reject_reason = "no_output_buffer";
        finish();
        return false;
    }

    std::copy(y, y + n, outbuf);
    if (ihatbuf)
        std::fill(ihatbuf, ihatbuf + n, cplx(0.f, 0.f));

    if (!scratch.prepared) {
        out.state = SicState::Failed;
        out.reject_reason = "not_prepared";
        finish();
        return false;
    }
    if (templates.sync != scratch.orig_sync ||
        templates.preamble != scratch.orig_preamble ||
        templates.sync_len != scratch.sync_len ||
        templates.preamble_len != scratch.preamble_len ||
        cfg.samples_per_symbol != scratch.sps || cfg.k_paths != scratch.k_paths ||
        cfg.fit_reps != scratch.fit_reps ||
        cfg.validation_reps != scratch.validation_reps ||
        cfg.post_tail != scratch.post_tail) {
        out.state = SicState::Failed;
        out.reject_reason = "template_or_geometry_mismatch";
        finish();
        return false;
    }
    const uint8_t mv = static_cast<uint8_t>(cfg.mode);
    if (mv > 2) {
        out.state = SicState::Failed;
        out.reject_reason = "invalid_mode";
        finish();
        return false;
    }
    if (cfg.mode == SicMode::Off) {
        out.state = SicState::Bypassed;
        out.bypass_reason = "mode_off";
        finish();
        return true;
    }
    if (cfg.mode == SicMode::Estimate) {
        if (!(cfg.detect_threshold > 0.0)) {
            out.state = SicState::Failed;
            out.reject_reason = "uncalibrated_detect_threshold";
            finish();
            return false;
        }
        if (!(cfg.validate_threshold > 0.0)) {
            out.state = SicState::Failed;
            out.reject_reason = "uncalibrated_validate_threshold";
            finish();
            return false;
        }
    }

    const size_t sps = scratch.sps;
    const size_t plen = scratch.preamble_len;
    const cplx* const up = scratch.pre_up.data();
    const double fs = cfg.sample_rate;
    const int64_t n_i64 = static_cast<int64_t>(n);

    // ---- Oracle: diagnostic upper bound from explicit truth -----------------
    if (cfg.mode == SicMode::Oracle) {
        if (!truth || !truth->valid) {
            out.state = SicState::Failed;
            out.reject_reason = "oracle_truth_missing";
            finish();
            return true;
        }
        out.uses_truth = true;
        const int64_t start = static_cast<int64_t>(std::llround(truth->start_sample));
        const size_t ns = std::min(truth->n_paths, kSicMaxPaths);
        if (ns == 0) {
            out.state = SicState::Failed;
            out.reject_reason = "oracle_no_paths";
            finish();
            return true;
        }
        out.detected = true;
        out.detected_start = start;
        out.cfo_hz = truth->cfo_hz;
        out.n_paths = ns;
        out.n_taus = ns;
        out.support_source = "oracle_truth";
        for (size_t k = 0; k < ns; ++k)
            out.taus[k] = truth->start_sample + truth->tau[k];
        const double w = 2.0 * kPi * truth->cfo_hz / fs;
        const int64_t ih_lo = std::max<int64_t>(0, start - kInterpHalf);
        const int64_t ih_hi = std::min<int64_t>(
            n_i64, start + static_cast<int64_t>(plen) + 8);
        const size_t ih_len = (ih_hi > ih_lo) ? size_t(ih_hi - ih_lo) : 0;
        if (ih_len > scratch.cap_region) {
            out.state = SicState::Failed;
            out.reject_reason = "capacity_overflow";
            finish();
            return true;
        }
        {
            const auto t0 = std::chrono::steady_clock::now();
            // Oracle writes ihat directly.  Drop any apply-block key so a later
            // estimate apply cannot reuse this buffer.
            scratch.recon_valid = false;
            std::fill(scratch.acc.begin(), scratch.acc.begin() + ih_len,
                      dcp(0.0, 0.0));
            for (size_t k = 0; k < ns; ++k)
                accum_shifted(scratch.acc.data(), ih_len, up, plen, ih_lo,
                              truth->start_sample + truth->tau[k],
                              dcp(truth->gain[k]));
            fill_rot(scratch.rot.data(), ih_len, ih_lo, w);
            for (size_t i = 0; i < ih_len; ++i) {
                const dcp v = scratch.acc[i] * scratch.rot[i];
                scratch.ihat[i] =
                    cplx(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
            out.timings.reconstruct_us = us_since(t0);
        }
        const int64_t sup_lo = std::max<int64_t>(0, start);
        const int64_t sup_hi =
            std::min<int64_t>(n_i64, start + static_cast<int64_t>(cfg.sync_reps * sps));
        out.support_lo = sup_lo;
        out.support_hi = sup_hi;
        for (size_t i = 0; i < ih_len; ++i) {
            const size_t abs_idx = static_cast<size_t>(ih_lo + static_cast<int64_t>(i));
            const cplx ih = scratch.ihat[i];
            outbuf[abs_idx] = outbuf[abs_idx] - ih;
            if (ihatbuf)
                ihatbuf[abs_idx] = ih;
        }
        out.state = SicState::Committed;
        out.committed = true;
        finish();
        return true;
    }

    // ======================= Estimate + frozen apply ========================
    const int64_t visible_end = resolve_visible_end(n, cfg.observed_end_sample);
    if (visible_end < 0) {
        out.state = SicState::Failed;
        out.reject_reason = "invalid_observed_end";
        finish();
        return true;
    }

    SicModel model;
    {
        const auto t0 = std::chrono::steady_clock::now();
        estimate_impl(y, n, visible_end, cfg, scratch, model, out);
        out.timings.estimate_total_us = us_since(t0);
    }
    if (!model.valid) {
        // estimate_impl already set state / bypass_reason / reject_reason.
        finish();
        return true;
    }

    // Backfill the already-observed prefix, then clean forward.  Both passes use
    // the same frozen model and the same absolute phase/template indexing, so
    // the boundary needs no special case.
    const int64_t backfill_end = std::min<int64_t>(visible_end, n_i64);
    {
        const auto t0 = std::chrono::steady_clock::now();
        if (backfill_end > 0) {
            apply_model(model, y, static_cast<size_t>(backfill_end), 0, templates,
                        cfg, scratch, outbuf, ihatbuf, &out.timings, true);
        }
        out.timings.backfill_us = us_since(t0);
    }
    {
        const auto t0 = std::chrono::steady_clock::now();
        const size_t fwd0 = static_cast<size_t>(backfill_end);
        const size_t fwd = n - fwd0;
        if (fwd > 0) {
            apply_model(model, y + fwd0, fwd, static_cast<int64_t>(fwd0),
                        templates, cfg, scratch, outbuf + fwd0,
                        ihatbuf ? ihatbuf + fwd0 : nullptr, &out.timings, true);
        }
        out.timings.apply_forward_us = us_since(t0);
    }
    out.state = SicState::Committed;
    out.committed = true;
    finish();
    return true;
}


} // namespace sic
} // namespace openuwb

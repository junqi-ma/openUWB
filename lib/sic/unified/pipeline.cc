/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Unified SIC pipeline: prepare_sic_unified, estimate_channel_unified,
 * reconstruct_and_subtract_unified, compute_roi_energies and the
 * sic_process_unified hot path.  Bodies moved verbatim from
 * uwb_sic_unified.cc; the empirical L1 engine and the SIMD kernels are now
 * separate translation units.
 */

#include <openuwb/sic/sic_unified.h>
#include <openuwb/support/timing.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include "internal/common_math.h"
#include "internal/empirical_l1.h"
#include "internal/simd_kernels.h"

namespace openuwb {
namespace sic {

using detail::elapsed_us_f;
using detail::scan_prefix_finite;
using Clock = openuwb::timing::Clock;

bool prepare_sic_unified(
    const SicUnifiedConfig& cfg,
    const SicUnifiedTemplates& templates,
    SicUnifiedScratch& scratch,
    std::string* err)
{
    scratch.invalidate_cache();

    if (!templates.sync || templates.sync_len != cfg.samples_per_symbol) {
        if (err) *err = "invalid_sync_template";
        return false;
    }
    if (!templates.preamble || templates.preamble_len == 0) {
        if (err) *err = "invalid_preamble_template";
        return false;
    }

    scratch.reserve(cfg.max_window_samples, cfg.max_packet_samples);
    // The unified layer validates the caller's public profile; downstream
    // full-packet transactions may therefore use the configured code/SYNC/SFD
    // instead of the historical code10/64/4z2 gate.
    scratch.fullpacket.allow_configured_profile = true;

    if (cfg.backend == SicEstimatorBackend::PathFractional) {
        SicConfig sc = cfg.to_sic_config();
        if (!prepare_sic_core(sc, templates.sync, templates.sync_len,
                              templates.preamble, templates.preamble_len,
                              scratch.fractional, err)) {
            return false;
        }
    } else {
        DiscreteCirConfig dc = cfg.to_discrete_cir_config();
        DiscreteCirTemplates dt = templates.to_discrete_cir_templates();
        if (!prepare_discrete_cir(dc, dt, scratch.discrete, err)) {
            return false;
        }
    }

    // 1. Cached sync_vec for receiver demod
    scratch.cached_sync_vec.assign(templates.sync, templates.sync + templates.sync_len);

    // 2. Materialized prefix complex waveform (SYNC + SFD)
    openuwb::hrp::tx::ModConfig modcfg = cfg.to_hrp_mod_config();
    if (scratch.cached_preamble_waveform.capacity() < scratch.capacity_packet_samples) {
        scratch.cached_preamble_waveform.reserve(scratch.capacity_packet_samples);
    }
    scratch.cached_preamble_waveform.resize(scratch.capacity_packet_samples);
    size_t n_prefix = 0;
    if (openuwb::hrp::tx::modulate_prefix_waveform(modcfg, scratch.modulator,
                                      scratch.cached_preamble_waveform.data(),
                                      scratch.cached_preamble_waveform.size(),
                                      n_prefix) && n_prefix > 0) {
        scratch.cached_preamble_waveform.resize(n_prefix);
    } else {
        scratch.cached_preamble_waveform.clear();
    }

    // 3. Dedicated cached preamble pulse events for sparse pulse reconstruction
    openuwb::hrp::tx::ModConfig imp_cfg = modcfg;
    imp_cfg.peak_amplitude = 1.f;
    imp_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::External;
    imp_cfg.external_taps = {1.f, 0.f};
    imp_cfg.pulse.external_n_taps = 2;

    const openuwb::hrp::tx::ModConfig& prof = (cfg.backend == SicEstimatorBackend::Ipatov &&
                                     scratch.discrete.impulse_profile.code_index != 0)
        ? scratch.discrete.impulse_profile
        : imp_cfg;
    auto& mod_scratch = (cfg.backend == SicEstimatorBackend::Ipatov)
        ? scratch.discrete.modulator
        : scratch.modulator;

    openuwb::hrp::tx::PulseEventList pulses;
    if (openuwb::hrp::tx::encode_prefix_events(prof, mod_scratch,
                                        scratch.capacity_packet_samples, pulses) && pulses.count > 0) {
        scratch.cached_preamble_events.assign(pulses.events, pulses.events + pulses.count);
        scratch.cached_preamble_samples = pulses.packet_samples;
    } else {
        scratch.cached_preamble_events.clear();
        scratch.cached_preamble_samples = 0;
    }

    // 4. Ipatov unit-impulse prefix waveform (SYNC + SFD)
    // The Ipatov model is fitted against the unit impulse reference and its
    // taps already contain the pulse shaping, so the L1 reconstruction input
    // is the unit impulse prefix, not the shaped one.  Materializing it here
    // keeps the hot path allocation-free and lets the non-sparse apply path
    // run the same transaction as the shaped discrete backend.
    scratch.cached_preamble_unit_waveform.clear();
    if (cfg.backend == SicEstimatorBackend::Ipatov &&
        scratch.cached_preamble_samples > 0 &&
        !scratch.cached_preamble_events.empty()) {
        scratch.cached_preamble_unit_waveform.assign(
            scratch.cached_preamble_samples, std::complex<float>(0.f, 0.f));
        bool ok = true;
        for (const openuwb::hrp::tx::PulseEvent& e : scratch.cached_preamble_events) {
            if (e.sample_offset >= scratch.cached_preamble_samples) {
                ok = false;
                break;
            }
            scratch.cached_preamble_unit_waveform[e.sample_offset] =
                std::complex<float>(static_cast<float>(e.sign), 0.f);
        }
        if (!ok)
            scratch.cached_preamble_unit_waveform.clear();
    }

    const auto sfd_seq = openuwb::hrp::GetSfdSequence(cfg.sfd_mode ? cfg.sfd_mode : "4z2");
    scratch.cached_sfd_len = std::min(sfd_seq.size(), scratch.cached_sfd_signs.size());
    for (size_t i = 0; i < scratch.cached_sfd_len; ++i) {
        scratch.cached_sfd_signs[i] = sfd_seq[i];
    }

    scratch.config_hash = compute_unified_config_hash(cfg);
    scratch.template_hash = compute_unified_template_hash(templates);
    scratch.preamble_cache_config_hash = scratch.config_hash;
    scratch.preamble_cache_template_hash = scratch.template_hash;
    scratch.preamble_cache_valid = true;
    scratch.prepared = true;
    return true;
}

bool estimate_channel_unified(
    const std::complex<float>* y,
    size_t n,
    int64_t observed_end,
    const SicUnifiedTemplates& templates,
    const SicUnifiedConfig& cfg,
    SicUnifiedScratch& scratch,
    SicUnifiedChannel& channel,
    SicUnifiedTimings* timings)
{
    channel.valid = false;
    channel.backend = cfg.backend;
    if (!y || n == 0 || !scratch.prepared) {
        channel.status = "invalid_input";
        return false;
    }
    const int64_t obs = (observed_end <= 0) ? int64_t(n) : std::min(int64_t(n), observed_end);

    const auto t_start = Clock::now();

    if (cfg.backend == SicEstimatorBackend::PathFractional) {
        SicModel model;
        SicTimings st;
        SicConfig sc = cfg.to_sic_config();
        sc.observed_end_sample = obs;
        SicTemplates stemp = templates.to_sic_templates();
        bool ok = estimate_model(y, n, obs, stemp, sc, scratch.fractional, model, &st);
        channel.from_parametric(model);
        if (timings) {
            timings->estimate_us = elapsed_us_f(t_start);
            timings->est_detect_us = static_cast<double>(st.detect_coarse_us + st.detect_fine_us);
            timings->est_cfo_us = static_cast<double>(st.cfo_us);
            timings->est_cir_us = static_cast<double>(st.cir_us + st.path_select_us);
            timings->est_solve_us = static_cast<double>(st.matrix_build_us + st.gain_fit_us);
            timings->est_fit_check_us = static_cast<double>(st.model_prepare_us);
        }
        return ok;
    } else {
        DiscreteCirModel dm;
        DiscreteCirTimings dt;
        DiscreteCirConfig dc = cfg.to_discrete_cir_config();
        DiscreteCirTemplates dtemp = templates.to_discrete_cir_templates();
        bool ok = estimate_discrete_cir(y, n, obs, dtemp, dc, scratch.discrete, dm, &dt);
        channel.from_discrete_cir(dm);
        if (timings) {
            timings->estimate_us = elapsed_us_f(t_start);
            timings->est_detect_us = dt.detect_us;
            timings->est_cfo_us = dt.cfo_us;
            timings->est_cir_us = dt.support_us;
            timings->est_solve_us = dt.projection_us + dt.solve_us;
            timings->est_fit_check_us = dt.fit_check_us;
        }
        return ok;
    }
}

bool reconstruct_and_subtract_unified(
    const std::complex<float>* y,
    size_t n,
    const SicUnifiedChannel& channel,
    SicCancellationLevel level,
    SicKnownFields known_fields,
    const std::complex<float>* s_known,
    size_t s_known_len,
    const SicUnifiedTemplates& templates,
    const SicUnifiedConfig& cfg,
    SicUnifiedScratch& scratch,
    std::complex<float>* out,
    std::complex<float>* i_hat,
    SicUnifiedResult& result)
{
    // True once some backend has already seeded `out` from `y` for this
    // transaction (apply_model's own fail-closed copy).  Keeps the unified
    // fail_closed lambda to AT MOST one bypass copy.
    bool bypass_copy_done = false;
    auto fail_closed = [&](const char* reason) {
        if (out && y && n > 0 && out != y && result.copy_out_on_bypass &&
            !bypass_copy_done) {
            std::copy(y, y + n, out);
        }
        if (i_hat && i_hat != y && i_hat != out) {
            std::fill(i_hat, i_hat + n, std::complex<float>(0.f, 0.f));
        }
        result.committed = false;
        result.reason = reason;
        result.level = SicCancellationLevel::L0_Bypass;
        result.cancelled_fields = SicKnownFields::None;
        return false;
    };

    if (!y || !out || n == 0 || !channel.valid) {
        return fail_closed("invalid_input_or_channel");
    }

    if (channel.backend == SicEstimatorBackend::PathFractional) {
        SicModel model;
        channel.to_parametric(model);
        SicConfig sc = cfg.to_sic_config();
        SicTemplates stemp = templates.to_sic_templates();
        SicTimings st;

        if (level == SicCancellationLevel::L1_Preamble) {
            // apply_model() owns a fail-closed y -> out copy (and i_hat zero
            // fill) unless the caller preinitializes both.  Seed them exactly
            // once here so fail_closed never repeats the copy; skipping the
            // seed when out == y keeps the in-place mode memcpy-free.
            if (out != y) {
                std::copy(y, y + n, out);
            }
            if (i_hat && i_hat != y && i_hat != out) {
                std::fill(i_hat, i_hat + n, std::complex<float>(0.f, 0.f));
            }
            bypass_copy_done = true;
            bool ok = apply_model(model, y, n, 0, stemp, sc, scratch.fractional,
                                  out, i_hat, &st, /*out_preinitialized=*/true);
            // apply_model() reports `reconstruct_us` over the whole per-chunk
            // synthesis INCLUDING the masked subtraction, and `apply_us` as
            // the parent total.  Attribute the remainder to subtraction
            // instead of timing the caller's wall clock, which used to fold
            // the pre-seed copy into subtract_us.
            result.timings.reconstruct_us = static_cast<double>(st.reconstruct_us);
            result.timings.subtract_us =
                (st.apply_us > st.reconstruct_us)
                    ? static_cast<double>(st.apply_us - st.reconstruct_us)
                    : 0.0;
            if (!ok) {
                return fail_closed("apply_model_failed");
            }
            result.committed = true;
            result.reason = "committed_preamble_fractional";
            result.level = SicCancellationLevel::L1_Preamble;
            result.cancelled_fields = SicKnownFields::Preamble;
            result.support_lo = model.predicted_support_lo;
            result.support_hi = model.predicted_support_hi;
            result.sub_lo = model.sub_lo;
            result.sub_hi = model.sub_hi;
            result.sub_overlap = (result.sub_hi > result.sub_lo) ? (result.sub_hi - result.sub_lo) : 0;
            return true;
        } else {
            // FullPacket with PathFractional
            openuwb::hrp::tx::ModConfig modcfg = cfg.to_hrp_mod_config();
            FullPacketResult f = fullpacket_cancel(
                y, n, scratch.work_phr_bits, scratch.work_wire_psdu,
                true, modcfg, model, templates.sync, templates.sync_len,
                cfg.sub_roi_lo, cfg.sub_roi_hi, scratch.fullpacket, out, i_hat);
            result.timings.reconstruct_us = f.channel_us;
            result.timings.subtract_us = f.subtract_us;
            result.waveform_scale = f.waveform_scale;
            if (!f.committed) {
                return fail_closed(f.reason);
            }
            result.committed = true;
            result.reason = "committed_full_packet_fractional";
            result.level = SicCancellationLevel::L2_FullPacket;
            result.cancelled_fields = SicKnownFields::FullPacket;
            result.sub_lo = f.sub_lo;
            result.sub_hi = f.sub_hi;
            result.sub_overlap = (result.sub_hi > result.sub_lo) ? (result.sub_hi - result.sub_lo) : 0;
            return true;
        }
    } else {
        // Discrete CIR / Ipatov backend
        DiscreteCirModel dm;
        channel.to_discrete_cir(dm);
        DiscreteCirResult dres;

        // A committed *_ex transaction with compute_roi_energy = true has
        // already accumulated ||y||^2 and ||out||^2 over the subtraction ROI
        // BEFORE writing `out`, so the suppression metric never re-reads y and
        // stays correct for in-place (out == y) cancellation.
        auto accept_fused_energy = [&](const DiscreteCirResult& dr) {
            if (!dr.roi_energy_valid) {
                return;
            }
            result.suppression_energy_valid = true;
            if (std::isfinite(dr.roi_e_y) && std::isfinite(dr.roi_e_out) &&
                dr.roi_e_y > 0.0 && dr.roi_e_out > 0.0) {
                result.suppression_db = 10.0 * std::log10(dr.roi_e_y / dr.roi_e_out);
            }
        };

        DiscreteCirApplyOptions opts;
        // The unified fail_closed lambda owns the single bypass copy, so the
        // low-level transaction must never copy y -> out on failure itself.
        opts.copy_out_on_fail = false;
        opts.allow_partial_clip = cfg.allow_partial_window_clip;
        opts.compute_roi_energy = true;

        if (level == SicCancellationLevel::L1_Preamble) {
            // Check if sparse pulse reconstruction is enabled for Ipatov backend
            if (dm.impulse_template && scratch.discrete.sparse_pulse_reconstruct) {
                openuwb::hrp::tx::PulseEventList pulses;
                const bool cache_hit =
                    scratch.preamble_cache_valid && !scratch.cached_preamble_events.empty();
                if (cache_hit) {
                    pulses.events = scratch.cached_preamble_events.data();
                    pulses.count = scratch.cached_preamble_events.size();
                    pulses.packet_samples = scratch.cached_preamble_samples;
                } else {
                    const bool tx_ok = openuwb::hrp::tx::encode_prefix_events(
                        scratch.discrete.impulse_profile, scratch.discrete.modulator,
                        scratch.discrete.waveform.size(), pulses);
                    if (!tx_ok || pulses.count == 0) {
                        pulses = openuwb::hrp::tx::PulseEventList{};
                    }
                }
                if (pulses.count > 0) {
                    // Only the cached event list is known prepared (order,
                    // signs and the estimator's own y-finite scan); a freshly
                    // modulated pulse list keeps the public rescan.
                    opts.transaction_prepared = cache_hit;
                    bool ok = apply_discrete_cir_pulses_ex(
                        y, n, pulses, templates.sync, templates.sync_len, dm,
                        cfg.sub_roi_lo, cfg.sub_roi_hi, opts, scratch.discrete, out, i_hat,
                        &dres);
                    result.timings.reconstruct_us = dres.channel_us;
                    result.timings.subtract_us = dres.subtract_us;
                    result.timings.recon_zero_us = dres.zero_us;
                    result.timings.recon_scale_us = dres.scale_us;
                    result.timings.recon_conv_us = dres.convolution_us;
                    result.timings.recon_cfo_rot_us = dres.phase_us + dres.cfo_us;
                    result.waveform_scale = dres.waveform_scale;
                    if (!ok || !dres.committed) {
                        return fail_closed(dres.reason ? dres.reason : "apply_discrete_pulses_failed");
                    }
                    result.committed = true;
                    result.reason = "committed_preamble_sparse_pulse";
                    result.level = SicCancellationLevel::L1_Preamble;
                    result.cancelled_fields = known_fields;
                    result.support_lo = dres.support_lo;
                    result.support_hi = dres.support_hi;
                    result.sub_lo = dres.sub_lo;
                    result.sub_hi = dres.sub_hi;
                    result.sub_overlap = (result.sub_hi > result.sub_lo) ? (result.sub_hi - result.sub_lo) : 0;
                    accept_fused_energy(dres);
                    return true;
                }
            }

            // Ipatov: the reconstruction input must be the UNIT impulse prefix
            // (the taps already contain the shaping).  Using the shaped prefix
            // here would fail the waveform-scale consistency check against the
            // unit reference SYNC, so it is never a valid fallback.
            const std::complex<float>* wf = s_known ? s_known : templates.preamble;
            size_t wf_n = s_known ? s_known_len : templates.preamble_len;
            const char* commit_reason = "committed_preamble_discrete";
            if (dm.impulse_template) {
                if (scratch.cached_preamble_unit_waveform.empty()) {
                    return fail_closed("impulse_prefix_unavailable");
                }
                wf = scratch.cached_preamble_unit_waveform.data();
                wf_n = scratch.cached_preamble_unit_waveform.size();
                commit_reason = "committed_preamble_ipatov";
            }

            bool ok = apply_discrete_cir(
                y, n, wf, wf_n, templates.sync, templates.sync_len, dm,
                cfg.sub_roi_lo, cfg.sub_roi_hi, scratch.discrete, out, i_hat, &dres);
            result.timings.reconstruct_us = dres.channel_us;
            result.timings.subtract_us = dres.subtract_us;
            result.timings.recon_zero_us = dres.zero_us;
            result.timings.recon_scale_us = dres.scale_us;
            result.timings.recon_conv_us = dres.convolution_us;
            result.timings.recon_cfo_rot_us = dres.phase_us + dres.cfo_us;
            result.waveform_scale = dres.waveform_scale;
            if (!ok || !dres.committed) {
                return fail_closed(dres.reason ? dres.reason : "apply_discrete_failed");
            }
            result.committed = true;
            result.reason = commit_reason;
            result.level = SicCancellationLevel::L1_Preamble;
            result.cancelled_fields = known_fields;
            result.support_lo = dres.support_lo;
            result.support_hi = dres.support_hi;
            result.sub_lo = dres.sub_lo;
            result.sub_hi = dres.sub_hi;
            result.sub_overlap = (result.sub_hi > result.sub_lo) ? (result.sub_hi - result.sub_lo) : 0;
            accept_fused_energy(dres);
            return true;
        } else {
            // FullPacket with DiscreteCir / Ipatov.  Sparse experiments still
            // validate the remodulated pulse list themselves; the cached
            // prefix events stay untouched.
            openuwb::hrp::tx::ModConfig modcfg = cfg.to_hrp_mod_config();
            dres = fullpacket_cancel_discrete_ex(
                y, n, scratch.work_phr_bits, scratch.work_wire_psdu,
                true, modcfg, dm, templates.sync, templates.sync_len,
                cfg.sub_roi_lo, cfg.sub_roi_hi, opts, scratch.discrete, out, i_hat);
            result.timings.tx_remod_us = dres.tx_us;
            result.timings.reconstruct_us = dres.channel_us;
            result.timings.subtract_us = dres.subtract_us;
            result.timings.recon_zero_us = dres.zero_us;
            result.timings.recon_scale_us = dres.scale_us;
            result.timings.recon_conv_us = dres.convolution_us;
            result.timings.recon_cfo_rot_us = dres.phase_us + dres.cfo_us;
            result.waveform_scale = dres.waveform_scale;
            if (!dres.committed) {
                return fail_closed(dres.reason);
            }
            result.committed = true;
            result.reason = "committed_full_packet_discrete";
            result.level = SicCancellationLevel::L2_FullPacket;
            result.cancelled_fields = SicKnownFields::FullPacket;
            result.support_lo = dres.support_lo;
            result.support_hi = dres.support_hi;
            result.sub_lo = dres.sub_lo;
            result.sub_hi = dres.sub_hi;
            result.sub_overlap = (result.sub_hi > result.sub_lo) ? (result.sub_hi - result.sub_lo) : 0;
            accept_fused_energy(dres);
            return true;
        }
    }
}

// ---------------------------------------------------------------------------
// compute_roi_energies (SIMD float load + double accumulation)
// ---------------------------------------------------------------------------

void compute_roi_energies(
    const std::complex<float>* y,
    const std::complex<float>* out,
    int64_t start,
    int64_t end,
    double& e_y,
    double& e_out)
{
    detail::compute_roi_energies_impl(y, out, start, end, e_y, e_out);
}

bool sic_process_unified(
    const std::complex<float>* y,
    size_t n,
    const SicUnifiedTemplates& templates,
    const SicUnifiedConfig& cfg,
    SicUnifiedScratch& scratch,
    SicUnifiedResult& result)
{
    const auto t_core_start = Clock::now();
    result.policy = cfg.policy;
    result.committed = false;
    result.level = SicCancellationLevel::L0_Bypass;
    result.cancelled_fields = SicKnownFields::None;
    result.suppression_db = 0.0;
    result.suppression_energy_valid = false;
    result.fallback_reason = nullptr;

    if (!y || !result.out || n == 0 || !scratch.prepared ||
        !scratch.cache_matches(cfg, templates)) {
        result.reason = (!y || !result.out || n == 0 || !scratch.prepared)
                            ? "invalid_buffers_or_scratch"
                            : "config_or_template_mismatch";
        if (result.copy_out_on_bypass && result.out && y && n > 0 &&
            result.out != y) {
            std::copy(y, y + n, result.out);
        }
        if (result.i_hat) {
            std::fill(result.i_hat, result.i_hat + n, std::complex<float>(0.f, 0.f));
        }
        return false;
    }

    auto fail_closed_before_recon = [&](const char* reason) {
        if (result.copy_out_on_bypass && result.out != y) {
            std::copy(y, y + n, result.out);
        }
        if (result.i_hat) {
            std::fill(result.i_hat, result.i_hat + n, std::complex<float>(0.f, 0.f));
        }
        result.reason = reason;
        result.level = SicCancellationLevel::L0_Bypass;
        result.cancelled_fields = SicKnownFields::None;
        result.timings.core_total_us = elapsed_us_f(t_core_start);
        return true;
    };

    const int64_t obs = (cfg.observed_end_sample <= 0)
                            ? static_cast<int64_t>(n)
                            : std::min<int64_t>(static_cast<int64_t>(n), cfg.observed_end_sample);

    SicCancellationLevel target_level = SicCancellationLevel::L0_Bypass;
    SicKnownFields target_fields = SicKnownFields::None;
    const std::complex<float>* s_known_ptr = templates.preamble;
    size_t s_known_len = templates.preamble_len;
    const std::vector<std::complex<float>>& sync_vec = scratch.cached_sync_vec;

    auto demod_prof = openuwb::hrp::rx::DemodConfig::Default();
    demod_prof.frame.code_index = cfg.comm_code;
    demod_prof.frame.sync_repetitions = cfg.sync_reps;
    if (cfg.sync_reps > demod_prof.cir.skip_initial_repetitions)
        demod_prof.cir.repetitions = cfg.sync_reps - demod_prof.cir.skip_initial_repetitions;
    demod_prof.frame.sfd_mode = cfg.sfd_mode ? cfg.sfd_mode : "4z2";
    demod_prof.decode.fast_sfd = cfg.rx_fast_sfd;
    demod_prof.cfo.fast_cfo_rotation = cfg.rx_fast_cfo;
    demod_prof.timing.seed_refine_tail = cfg.rx_seed_refine_tail;
    demod_prof.decode.cmf_path = cfg.rx_fused_phr_cmf
        ? openuwb::hrp::rx::CmfPathMode::FusedPhrAndPayload
        : cfg.rx_fused_payload_cmf
            ? openuwb::hrp::rx::CmfPathMode::FusedPayload
            : cfg.rx_softchip_on_demand
                ? openuwb::hrp::rx::CmfPathMode::OnDemandPrefix
                : openuwb::hrp::rx::CmfPathMode::LegacyDense;
    demod_prof.timing.sparse = cfg.rx_timing_sparse;
    demod_prof.timing.shaped_sparse = cfg.rx_timing_shaped_sparse;
    demod_prof.cfo.refit_mode =
        static_cast<openuwb::hrp::rx::CfoRefitMode>(cfg.cfo_refit_mode);
    demod_prof.timing.wide_interval_probe = cfg.rx_wide_interval_probe;
    demod_prof.timing.wide_probe_step_symbols = cfg.rx_wide_probe_step_symbols;
    demod_prof.timing.wide_probe_fold_symbols = cfg.rx_wide_probe_fold_symbols;
    demod_prof.timing.wide_probe_fallback = cfg.rx_wide_probe_fallback;

    SicUnifiedChannel channel;

    bool empirical_done = false;
    if (cfg.backend == SicEstimatorBackend::Ipatov) {
        // Unified Ipatov path: run standard demodulate_burst FIRST for blind
        // timing (AVX-512 16-lag), CFO, SFD and optional PHR/payload, then
        // run only the strict-prefix Ipatov CIR + physical residual gate.
        int64_t predicted_start = -1;
        if (cfg.roi_hi > cfg.roi_lo) {
            predicted_start = cfg.roi_lo + (cfg.roi_hi - cfg.roi_lo) / 2;
            const size_t half_roi = static_cast<size_t>((cfg.roi_hi - cfg.roi_lo + 1) / 2);
            demod_prof.timing.search_margin = std::max<size_t>(256, half_roi + 64);
        }

        const bool preamble_only = (cfg.policy == SicPolicy::PreambleOnly);
        demod_prof.decode.stop_after_sfd = preamble_only;
        // A blind / whole-window SIC search can acquire a later SYNC of a long
        // interferer preamble (the stride-14 coarse scan is intentionally
        // cheap).  The default 40-symbol backtrack cannot reach the true first
        // SYNC of a 128/256-SYNC DW1000-style preamble, which would then place
        // the SFD 128 symbols too late and fail detection.  The SIC knows the
        // configured repetition count, so allow the walk-back to cover it.
        demod_prof.timing.max_backtrack_symbols = std::max(
            demod_prof.timing.max_backtrack_symbols,
            static_cast<size_t>(cfg.sync_reps));
        const size_t demod_len = preamble_only ? static_cast<size_t>(obs) : n;

        const auto t_rx = Clock::now();
        openuwb::hrp::rx::DemodResult decoded = openuwb::hrp::rx::demodulate_burst(
            y, demod_len, demod_prof, 0, predicted_start, 0, sync_vec, scratch.demod);
        result.timings.comm_rx_us = elapsed_us_f(t_rx);
        result.timings.rx_timing_us = static_cast<double>(decoded.stage_timing_us);
        result.timings.rx_cfo_us = static_cast<double>(decoded.stage_cfo_us);
        result.timings.rx_sfd_us = static_cast<double>(decoded.stage_sfd_us);
        if (!preamble_only) {
            result.timings.rx_cir_us = static_cast<double>(decoded.stage_cir_us);
            result.timings.rx_phr_us = static_cast<double>(decoded.stage_phr_us);
            result.timings.rx_payload_us = static_cast<double>(decoded.stage_payload_us);
        }

        result.comm_detected = (decoded.status != openuwb::hrp::rx::DemodStatus::TimingFailed &&
                                decoded.status != openuwb::hrp::rx::DemodStatus::InvalidInput);
        const bool sfd_ok = decoded.sfd.ok && result.comm_detected;
        const int64_t q_det = decoded.timing.preamble_start_sample;
        const size_t sfd_syms = (scratch.cached_sfd_len > 0) ? scratch.cached_sfd_len : 8;
        const size_t grid_reps = std::max(decoded.timing.detected_peaks,
                                          decoded.timing.cir_grid_repetitions);
        const bool clipped_sfd_l1_ok =
            cfg.allow_partial_window_clip && result.comm_detected &&
            decoded.timing.ok && !sfd_ok && q_det >= 0 && decoded.cfo.ok &&
            decoded.timing.metric >= cfg.detect_threshold &&
            grid_reps >= std::min<size_t>(16, cfg.sync_reps / 4) &&
            (q_det + static_cast<int64_t>((cfg.sync_reps + sfd_syms) * cfg.samples_per_symbol) >
             static_cast<int64_t>(demod_len));

        if (preamble_only) {
            if (!((decoded.status == openuwb::hrp::rx::DemodStatus::Success && decoded.sfd.ok) ||
                  clipped_sfd_l1_ok)) {
                return fail_closed_before_recon("sfd_detect_failed");
            }
            target_level = SicCancellationLevel::L1_Preamble;
            target_fields = SicKnownFields::PreambleSfd;
        } else {
            result.comm_phr_pass = (decoded.phr.psdu_length > 0 && !decoded.phr.secded_uncorrectable);
            result.comm_fcs_pass = decoded.payload.fcs_pass;
            result.phr_secded_corrected = decoded.phr.secded_corrected;
            result.phr_secded_uncorrectable = decoded.phr.secded_uncorrectable;
            result.comm_phr_length = decoded.phr.psdu_length;
            result.comm_phr_rate_mbps = decoded.phr.data_rate_mbps;

            if (decoded.payload.bytes.size() <= 127) {
                result.wire_psdu_len = decoded.payload.bytes.size();
                std::copy(decoded.payload.bytes.begin(), decoded.payload.bytes.end(), result.wire_psdu);
                scratch.work_wire_psdu = decoded.payload.bytes;
            }
            scratch.work_phr_bits = decoded.phr.phr_bits;

            const bool demod_success = (decoded.status == openuwb::hrp::rx::DemodStatus::Success &&
                                        decoded.payload.fcs_pass &&
                                        decoded.phr.phr_bits.size() == 19);
            if (demod_success) {
                target_level = SicCancellationLevel::L2_FullPacket;
                target_fields = SicKnownFields::FullPacket;
            } else {
                const char* fb = !result.comm_detected ? "comm_detect_failed"
                               : (!result.comm_phr_pass ? "comm_phr_failed"
                               : (!result.comm_fcs_pass ? "comm_fcs_failed"
                               : "comm_demod_failed"));
                if (cfg.policy == SicPolicy::FullPacket || (!sfd_ok && !clipped_sfd_l1_ok)) {
                    return fail_closed_before_recon(fb);
                }
                result.fallback_reason = fb;
                target_level = SicCancellationLevel::L1_Preamble;
                target_fields = SicKnownFields::PreambleSfd;
            }
        }

        const bool try_empirical_l1 =
            cfg.enable_empirical_phase_tracking &&
            target_level == SicCancellationLevel::L1_Preamble &&
            cfg.samples_per_symbol == 1016;

        // Empirical L1 cancels directly from the steady-state per-symbol SYNC
        // stack without building a sparse discrete CIR or theoretical fit_check.
        // Fall through to full discrete CIR estimation if preconditions or
        // empirical subtraction fail.
        if (try_empirical_l1 && q_det >= 0 && obs > q_det && std::isfinite(decoded.cfo.cfo_hz)) {
            const auto t_est = Clock::now();
            if (!scan_prefix_finite(y, static_cast<size_t>(obs))) {
                result.timings.estimate_us = elapsed_us_f(t_est);
                return fail_closed_before_recon("nonfinite_input");
            }
            const size_t avail_sync = std::min<size_t>(
                cfg.sync_reps, static_cast<size_t>((obs - q_det) / 1016));
            const size_t k_skip = std::max<size_t>(1, cfg.fit_skip_reps);
            const size_t k_train_end = std::min(avail_sync, cfg.fit_reps);
            channel.valid = true;
            channel.backend = cfg.backend;
            channel.status = "estimated";
            channel.q = q_det;
            channel.cfo_hz = decoded.cfo.cfo_hz;
            channel.phase_reference_sample = q_det;
            channel.observed_end_sample = obs;
            channel.impulse_template = true;
            channel.repeats_confirmed = avail_sync;
            if (k_train_end > k_skip) {
                channel.training_lo = q_det + static_cast<int64_t>(k_skip * 1016);
                channel.training_hi = q_det + static_cast<int64_t>(k_train_end * 1016);
                channel.cir_repetitions = k_train_end - k_skip;
            }
            result.channel = channel;
            result.timings.estimate_us = elapsed_us_f(t_est);

            empirical_done = detail::reconstruct_and_subtract_empirical_l1(
                y, n, obs, channel, cfg, scratch, result.out, result.i_hat, result);
        }

        if (!empirical_done) {
            if (target_level == SicCancellationLevel::L1_Preamble) {
                if (scratch.preamble_cache_valid && !scratch.cached_preamble_waveform.empty()) {
                    s_known_ptr = scratch.cached_preamble_waveform.data();
                    s_known_len = scratch.cached_preamble_waveform.size();
                } else {
                    openuwb::hrp::tx::ModConfig modcfg = cfg.to_hrp_mod_config();
                    size_t n_prefix = 0;
                    if (openuwb::hrp::tx::modulate_prefix_waveform(modcfg, scratch.modulator,
                                                      scratch.work_waveform.data(),
                                                      scratch.work_waveform.size(),
                                                      n_prefix) && n_prefix > 0) {
                        s_known_ptr = scratch.work_waveform.data();
                        s_known_len = n_prefix;
                    }
                }
            }

            const auto t_est = Clock::now();
            DiscreteCirModel dm;
            DiscreteCirTimings dt;
            DiscreteCirConfig dc = cfg.to_discrete_cir_config();
            dc.known_q = decoded.timing.preamble_start_sample;
            dc.known_cfo_hz = decoded.cfo.cfo_hz;
            dc.has_known_cfo = true;
            DiscreteCirTemplates dtemp = templates.to_discrete_cir_templates();
            const bool est_ok = estimate_discrete_cir(
                y, n, obs, dtemp, dc, scratch.discrete, dm, &dt);
            channel.from_discrete_cir(dm);
            result.channel = channel;
            result.timings.estimate_us = elapsed_us_f(t_est);
            result.timings.est_detect_us = dt.detect_us;
            result.timings.est_cfo_us = dt.cfo_us;
            result.timings.est_cir_us = dt.support_us;
            result.timings.est_solve_us = dt.projection_us + dt.solve_us;
            result.timings.est_fit_check_us = dt.fit_check_us;

            if (!est_ok || !channel.valid) {
                return fail_closed_before_recon(channel.reason ? channel.reason : channel.status);
            }
        }
    } else {
        // 1. Strict-prefix Channel Estimation (DiscreteCir / PathFractional)
        const bool est_ok = estimate_channel_unified(
            y, n, cfg.observed_end_sample, templates, cfg, scratch,
            channel, &result.timings);
        result.channel = channel;

        if (!est_ok || !channel.valid) {
            return fail_closed_before_recon(channel.reason ? channel.reason : channel.status);
        }

        // 2. Cancellation Policy & Comm RX Demodulation
        demod_prof.timing.search_margin = 256;
        demod_prof.timing.coarse_stride = 1;
        demod_prof.timing.seed_refine_radius = 16;

        if (cfg.policy == SicPolicy::PreambleOnly) {
            demod_prof.decode.stop_after_sfd = true;
            const auto t_rx = Clock::now();
            openuwb::hrp::rx::DemodResult decoded = openuwb::hrp::rx::demodulate_burst(
                y, n, demod_prof, 0, channel.q, 0, sync_vec, scratch.demod);
            result.timings.comm_rx_us = elapsed_us_f(t_rx);
            result.timings.rx_timing_us = static_cast<double>(decoded.stage_timing_us);
            result.timings.rx_cfo_us = static_cast<double>(decoded.stage_cfo_us);
            result.timings.rx_sfd_us = static_cast<double>(decoded.stage_sfd_us);

            result.comm_detected = (decoded.status != openuwb::hrp::rx::DemodStatus::TimingFailed &&
                                    decoded.status != openuwb::hrp::rx::DemodStatus::InvalidInput);

            const bool sfd_ok = (decoded.status == openuwb::hrp::rx::DemodStatus::Success && decoded.sfd.ok);
            if (sfd_ok) {
                target_level = SicCancellationLevel::L1_Preamble;
                target_fields = SicKnownFields::PreambleSfd;

                if (scratch.preamble_cache_valid && !scratch.cached_preamble_waveform.empty()) {
                    s_known_ptr = scratch.cached_preamble_waveform.data();
                    s_known_len = scratch.cached_preamble_waveform.size();
                } else {
                    openuwb::hrp::tx::ModConfig modcfg = cfg.to_hrp_mod_config();
                    size_t n_prefix = 0;
                    if (openuwb::hrp::tx::modulate_prefix_waveform(modcfg, scratch.modulator,
                                                      scratch.work_waveform.data(),
                                                      scratch.work_waveform.size(),
                                                      n_prefix) && n_prefix > 0) {
                        s_known_ptr = scratch.work_waveform.data();
                        s_known_len = n_prefix;
                    }
                }
            } else {
                return fail_closed_before_recon("sfd_detect_failed");
            }
        } else {
            demod_prof.decode.stop_after_sfd = false;
            const auto t_rx = Clock::now();
            openuwb::hrp::rx::DemodResult decoded = openuwb::hrp::rx::demodulate_burst(
                y, n, demod_prof, 0, channel.q, 0, sync_vec, scratch.demod);
            result.timings.comm_rx_us = elapsed_us_f(t_rx);
            result.timings.rx_timing_us = static_cast<double>(decoded.stage_timing_us);
            result.timings.rx_cfo_us = static_cast<double>(decoded.stage_cfo_us);
            result.timings.rx_sfd_us = static_cast<double>(decoded.stage_sfd_us);
            result.timings.rx_cir_us = static_cast<double>(decoded.stage_cir_us);
            result.timings.rx_phr_us = static_cast<double>(decoded.stage_phr_us);
            result.timings.rx_payload_us = static_cast<double>(decoded.stage_payload_us);

            result.comm_detected = (decoded.status != openuwb::hrp::rx::DemodStatus::TimingFailed &&
                                    decoded.status != openuwb::hrp::rx::DemodStatus::InvalidInput);
            result.comm_phr_pass = (decoded.phr.psdu_length > 0 && !decoded.phr.secded_uncorrectable);
            result.comm_fcs_pass = decoded.payload.fcs_pass;
            result.phr_secded_corrected = decoded.phr.secded_corrected;
            result.phr_secded_uncorrectable = decoded.phr.secded_uncorrectable;
            result.comm_phr_length = decoded.phr.psdu_length;
            result.comm_phr_rate_mbps = decoded.phr.data_rate_mbps;

            if (decoded.payload.bytes.size() <= 127) {
                result.wire_psdu_len = decoded.payload.bytes.size();
                std::copy(decoded.payload.bytes.begin(), decoded.payload.bytes.end(), result.wire_psdu);
                scratch.work_wire_psdu = decoded.payload.bytes;
            }
            scratch.work_phr_bits = decoded.phr.phr_bits;

            const bool demod_success = (decoded.status == openuwb::hrp::rx::DemodStatus::Success &&
                                        decoded.payload.fcs_pass &&
                                        decoded.phr.phr_bits.size() == 19);

            if (demod_success) {
                target_level = SicCancellationLevel::L2_FullPacket;
                target_fields = SicKnownFields::FullPacket;
            } else {
                const char* fb = !result.comm_detected ? "comm_detect_failed"
                               : (!result.comm_phr_pass ? "comm_phr_failed"
                               : (!result.comm_fcs_pass ? "comm_fcs_failed"
                               : "comm_demod_failed"));

                if (cfg.policy == SicPolicy::FullPacket) {
                    return fail_closed_before_recon(fb);
                } else {
                    result.fallback_reason = fb;
                    target_level = SicCancellationLevel::L1_Preamble;
                    target_fields = SicKnownFields::PreambleSfd;

                    if (scratch.preamble_cache_valid && !scratch.cached_preamble_waveform.empty()) {
                        s_known_ptr = scratch.cached_preamble_waveform.data();
                        s_known_len = scratch.cached_preamble_waveform.size();
                    } else {
                        openuwb::hrp::tx::ModConfig modcfg = cfg.to_hrp_mod_config();
                        size_t n_prefix = 0;
                        if (openuwb::hrp::tx::modulate_prefix_waveform(modcfg, scratch.modulator,
                                                          scratch.work_waveform.data(),
                                                          scratch.work_waveform.size(),
                                                          n_prefix) && n_prefix > 0) {
                            s_known_ptr = scratch.work_waveform.data();
                            s_known_len = n_prefix;
                        }
                    }
                }
            }
        }
    }

    // 3. Reconstruction and Subtraction
    bool ok = empirical_done;
    if (!ok && cfg.enable_empirical_phase_tracking &&
        cfg.backend == SicEstimatorBackend::Ipatov &&
        target_level == SicCancellationLevel::L1_Preamble &&
        cfg.samples_per_symbol == 1016) {
        ok = detail::reconstruct_and_subtract_empirical_l1(
            y, n, obs, channel, cfg, scratch, result.out, result.i_hat, result);
    }
    if (!ok) {
        ok = reconstruct_and_subtract_unified(
            y, n, channel, target_level, target_fields,
            s_known_ptr, s_known_len,
            templates, cfg, scratch, result.out, result.i_hat, result);
    }

    // 3b. AutoFallback: a full-packet transaction whose support leaves the
    // window (edge interferer / pulse tail past the last sample) fails closed
    // with "context_truncated" before anything is written.  The preamble is
    // shorter, so retry at L1 with the same known prefix instead of losing the
    // whole window.  Other failures keep the strict L0 contract.
    if (!ok && cfg.policy == SicPolicy::AutoFallback &&
        target_level == SicCancellationLevel::L2_FullPacket && result.reason &&
        std::strcmp(result.reason, "context_truncated") == 0) {
        result.fallback_reason = "l2_context_truncated";
        s_known_ptr = templates.preamble;
        s_known_len = templates.preamble_len;
        if (scratch.preamble_cache_valid && !scratch.cached_preamble_waveform.empty()) {
            s_known_ptr = scratch.cached_preamble_waveform.data();
            s_known_len = scratch.cached_preamble_waveform.size();
        } else {
            openuwb::hrp::tx::ModConfig modcfg = cfg.to_hrp_mod_config();
            size_t n_prefix = 0;
            if (openuwb::hrp::tx::modulate_prefix_waveform(modcfg, scratch.modulator,
                                              scratch.work_waveform.data(),
                                              scratch.work_waveform.size(),
                                              n_prefix) && n_prefix > 0) {
                s_known_ptr = scratch.work_waveform.data();
                s_known_len = n_prefix;
            }
        }
        ok = reconstruct_and_subtract_unified(
            y, n, channel, SicCancellationLevel::L1_Preamble,
            SicKnownFields::PreambleSfd, s_known_ptr, s_known_len, templates,
            cfg, scratch, result.out, result.i_hat, result);
    }

    if (!ok) {
        result.timings.core_total_us = elapsed_us_f(t_core_start);
        return true;
    }

    // 4. Calculate actual suppression dB in subtraction ROI: 10 * log10(||y||^2 / ||out||^2)
    // When the fused subtraction pass already measured both ROI energies the
    // metric is final: re-reading y here would be wrong for in-place output
    // (out == y) and would add a second full-ROI pass on the hot path.  The
    // post-hoc fallback is therefore restricted to backends that did not fuse
    // the energies (PathFractional / non-sparse L1) AND kept y separate.
    if (result.committed && !result.suppression_energy_valid &&
        result.out != y && result.sub_hi > result.sub_lo &&
        result.sub_lo >= 0 && result.sub_hi <= static_cast<int64_t>(n)) {
        double e_y = 0.0;
        double e_out = 0.0;
        compute_roi_energies(y, result.out, result.sub_lo, result.sub_hi, e_y, e_out);
        if (std::isfinite(e_y) && std::isfinite(e_out) && e_y > 0.0 && e_out > 0.0) {
            result.suppression_db = 10.0 * std::log10(e_y / e_out);
        }
    }

    result.timings.core_total_us = elapsed_us_f(t_core_start);
    return true;
}

} // namespace sic
} // namespace openuwb

/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Discrete equivalent CIR estimator: preparation, the public dispatcher with
 * the shared strict-prefix detection/CFO stage, and the Ipatov sparse
 * correlation backend.  The Ridge-LS backend lives in estimator_ridge.cc.
 *
 * Bodies are moved verbatim from uwb_discrete_cir_estimator.cc.
 */

#include <openuwb/support/sample_rate.h>
#include <openuwb/sic/discrete_cir_sic.h>
#include <openuwb/support/timing.h>

#include <volk/volk.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "internal/common_math.h"
#include "internal/simd_kernels.h"
#include "estimator_shared.h"

namespace openuwb {
namespace sic {

using namespace detail;
using Clock = openuwb::timing::Clock;
using detail::elapsed_us_f;

// ---------------------------------------------------------------------------
// reserve: cold capacity setup.  Never called from estimate_discrete_cir().
// ---------------------------------------------------------------------------
void DiscreteCirScratch::reserve(size_t max_window_samples_)
{
    prepared = false;
    allow_configured_profile = false;
    max_window_samples = max_window_samples_;
    max_packet_samples = 0;

    template_hash = 0;
    config_hash = 0;
    orig_sync = nullptr;
    orig_train = nullptr;
    sync_len = 0;
    train_len = 0;
    fit_reps = 0;
    sps = 0;
    max_taps = 0;
    max_active = 0;
    lag_lo = 0;
    lag_hi = 0;
    training_rows = 0;
    lambda_rel = 0.0;
    peak_floor = 0.15;
    peak_min_spacing = 5;
    active_radius = 1;

    ipatov_correlation = false;
    sparse_pulse_reconstruct = false;
    impulse_sync.clear();
    sync_norm.clear();
    sync_real.reset();
    train.clear();
    gram.clear();
    factor_cache.clear();
    factor_cache_next = 0;
    energy_prefix.clear();
    cfo_rot.clear();
    z.clear();
    b.clear();
    work.clear();
    waveform.clear();
    scaled_waveform.clear();
    expected_phr.clear();

    if (max_window_samples == 0)
        return;

    factor_cache.resize(kFactorCacheSlots);
    energy_prefix.resize(max_window_samples + 1);
    cfo_rot.resize(max_window_samples);
    z.resize(max_window_samples);
    b.resize(kMaxTaps);
    work.resize(kMaxTaps);
    waveform.resize(max_window_samples);
    scaled_waveform.resize(max_window_samples);
    accumulator.resize(max_window_samples);
    fir_tmp.resize(max_window_samples);
    expected_phr.resize(19);

    modulator.reserve(127, max_window_samples);
}

// ---------------------------------------------------------------------------
// prepare_discrete_cir: may allocate.  Validates the public template/profile,
// copies the finite train, builds the full max-support Gram and pre-sizes the
// fixed factor cache.  Active-set factors are filled lazily by estimate().
// ---------------------------------------------------------------------------
bool prepare_discrete_cir(const DiscreteCirConfig& cfg,
                          const DiscreteCirTemplates& templates,
                          DiscreteCirScratch& scratch,
                          std::string* err)
{
    if (err)
        err->clear();
    scratch.prepared = false;
    scratch.factor_cache_next = 0;
    for (auto& slot : scratch.factor_cache) {
        slot.key = 0;
        slot.count = 0;
        slot.lags.fill(0);
        slot.condition = 0.0;
        slot.effective_rank = 0;
        slot.lambda_abs = 0.0;
    }

    auto fail = [&](const char* msg) {
        if (err)
            *err = msg;
        scratch.prepared = false;
        scratch.factor_cache_next = 0;
        return false;
    };

    // ---- profile / template domain ----------------------------------------
    if (!templates.sync || templates.sync_len == 0 || !templates.train ||
        templates.train_len == 0)
        return fail("null/empty template");
    if (cfg.samples_per_symbol < kMinSps || cfg.samples_per_symbol > kMaxSps)
        return fail("samples_per_symbol outside [64,4096]");
    if (templates.sync_len != cfg.samples_per_symbol)
        return fail("sync_len != samples_per_symbol");
    if (cfg.fit_reps == 0 || cfg.fit_reps > kMaxFitReps)
        return fail("fit_reps outside [1,128]");
    if (cfg.fit_skip_reps >= cfg.fit_reps)
        return fail("fit_skip_reps >= fit_reps");
    if (cfg.sync_reps == 0)
        return fail("sync_reps == 0");
    if (!(cfg.sample_rate > 0.0) || !std::isfinite(cfg.sample_rate))
        return fail("sample_rate must be finite and > 0");
    if (cfg.tap_count == 0 || cfg.tap_count > kMaxTaps)
        return fail("tap_count outside [1,kDiscreteCirMaxTaps]");
    if (cfg.tap_count >= cfg.samples_per_symbol)
        return fail("tap_count must be < samples_per_symbol");
    if (cfg.lag_lo > 0 ||
        cfg.lag_lo + static_cast<int64_t>(cfg.tap_count) >
            static_cast<int64_t>(cfg.samples_per_symbol))
        return fail("lag geometry outside [-sps,sps)");
    if (cfg.lag_lo < static_cast<int64_t>(std::numeric_limits<int16_t>::min()) ||
        cfg.lag_lo + static_cast<int64_t>(cfg.tap_count) - 1 >
            static_cast<int64_t>(std::numeric_limits<int16_t>::max()))
        return fail("lag geometry does not fit the int16 model");
    if (!std::isfinite(cfg.peak_floor) || cfg.peak_floor < 0.0 ||
        cfg.peak_floor > 1.0)
        return fail("peak_floor outside [0,1]");
    if (cfg.peak_min_spacing == 0 || cfg.peak_min_spacing > cfg.tap_count)
        return fail("peak_min_spacing outside [1,tap_count]");
    if (cfg.active_radius > cfg.tap_count)
        return fail("active_radius exceeds tap_count");
    if (cfg.fit_reps > std::numeric_limits<size_t>::max() / cfg.samples_per_symbol)
        return fail("fit_reps*samples_per_symbol overflow");
    const int64_t fit_span =
        static_cast<int64_t>(cfg.fit_reps * cfg.samples_per_symbol);
    if (cfg.lag_lo <= -fit_span)
        return fail("lag_lo consumes the whole training span");
    if (templates.train_len < static_cast<size_t>(fit_span))
        return fail("train_len < fit_reps*samples_per_symbol");
    if (!std::isfinite(cfg.lambda) || !(cfg.lambda > 0.0))
        return fail("lambda must be finite and > 0");
    if (cfg.coarse_stride == 0)
        return fail("coarse_stride == 0");
    if (!std::isfinite(cfg.detect_threshold) || cfg.detect_threshold < 0.0 ||
        cfg.detect_threshold > 1.0)
        return fail("detect_threshold outside [0,1]");
    if (!std::isfinite(cfg.fit_residual_max) || !(cfg.fit_residual_max > 0.0) ||
        cfg.fit_residual_max > 1.0)
        return fail("fit_residual_max outside (0,1]");
    if (!std::isfinite(cfg.gain_condition_max) ||
        !(cfg.gain_condition_max > 0.0))
        return fail("gain_condition_max must be finite and > 0");
    if (cfg.max_window_samples == 0)
        return fail("max_window_samples == 0");

    // ---- capacity ---------------------------------------------------------
    if (scratch.max_window_samples < cfg.max_window_samples ||
        scratch.energy_prefix.size() < cfg.max_window_samples + 1 ||
        scratch.cfo_rot.size() < cfg.max_window_samples ||
        scratch.z.size() < cfg.max_window_samples ||
        scratch.waveform.size() < cfg.max_window_samples ||
        scratch.scaled_waveform.size() < cfg.max_window_samples ||
        scratch.accumulator.size() < cfg.max_window_samples ||
        scratch.fir_tmp.size() < cfg.max_window_samples ||
        scratch.b.size() < kMaxActive || scratch.work.size() < kMaxActive ||
        scratch.factor_cache.size() < kFactorCacheSlots)
        scratch.reserve(cfg.max_window_samples);

    const size_t sps = cfg.samples_per_symbol;
    const size_t max_taps = cfg.tap_count;
    const size_t max_active = std::min(max_taps, kMaxActive);
    const size_t train_len = templates.train_len;
    const int64_t lag_lo = cfg.lag_lo;
    const int64_t lag_hi = lag_lo + static_cast<int64_t>(max_taps);
    const size_t training_rows =
        static_cast<size_t>(fit_span + lag_lo); // lag_lo <= 0
    if (training_rows == 0)
        return fail("training_rows == 0");

    // ---- copy / normalise the public templates ----------------------------
    scratch.sync_norm.assign(templates.sync, templates.sync + sps);
    double sync_energy = 0.0;
    for (size_t i = 0; i < sps; ++i) {
        if (!finite_cf(scratch.sync_norm[i]))
            return fail("sync contains non-finite samples");
        sync_energy += std::norm(scratch.sync_norm[i]);
    }
    if (!(sync_energy > 0.0) || !std::isfinite(sync_energy))
        return fail("sync energy == 0");
    const float sync_inv = static_cast<float>(1.0 / std::sqrt(sync_energy));
    for (size_t i = 0; i < sps; ++i)
        scratch.sync_norm[i] *= sync_inv;

    // ---- prepare real-valued sync template if imaginary part is zero ------
    scratch.sync_real.reset();
    bool is_real = true;
    for (size_t i = 0; i < sps; ++i) {
        if (std::abs(scratch.sync_norm[i].imag()) > 1e-6f) {
            is_real = false;
            break;
        }
    }
    scratch.sync_real.is_real = is_real;
    scratch.sync_real.length = sps;
    if (is_real) {
        scratch.sync_real.taps_dup.resize(2 * sps);
        float e = 0.0f;
        for (size_t i = 0; i < sps; ++i) {
            const float r = scratch.sync_norm[i].real();
            scratch.sync_real.taps_dup[2 * i] = r;
            scratch.sync_real.taps_dup[2 * i + 1] = r;
            e += r * r;
        }
        scratch.sync_real.energy = e;
    }

    scratch.train.assign(templates.train, templates.train + train_len);
    for (size_t i = 0; i < train_len; ++i) {
        if (!finite_cf(scratch.train[i]))
            return fail("train contains non-finite samples");
    }

    // ---- metadata ---------------------------------------------------------
    scratch.template_hash =
        template_identity(templates.sync, sps, templates.train, train_len);
    scratch.config_hash = config_identity(cfg);
    scratch.orig_sync = static_cast<const void*>(templates.sync);
    scratch.orig_train = static_cast<const void*>(templates.train);
    scratch.sync_len = sps;
    scratch.train_len = train_len;
    scratch.fit_reps = cfg.fit_reps;
    scratch.sps = sps;
    scratch.max_taps = max_taps;
    scratch.max_active = max_active;
    scratch.lag_lo = lag_lo;
    scratch.lag_hi = lag_hi;
    scratch.training_rows = training_rows;
    scratch.lambda_rel = cfg.lambda;
    scratch.peak_floor = cfg.peak_floor;
    scratch.peak_min_spacing = cfg.peak_min_spacing;
    scratch.active_radius = cfg.active_radius;

    // Capacity for the training target.  z is sized independently of the
    // window because fit_reps*sps can be smaller than the benchmark window.
    if (scratch.z.size() < training_rows)
        scratch.z.resize(training_rows);
    if (scratch.b.size() < max_active)
        scratch.b.resize(max_active);
    if (scratch.work.size() < max_active * max_active)
        scratch.work.resize(max_active * max_active);
    if (scratch.work.size() < max_taps)
        scratch.work.resize(max_taps);

    // Fixed-size factor cache.  Every slot owns a max_active^2 buffer so the
    // hot path can fill a round-robin slot without allocating.
    if (scratch.factor_cache.size() < kFactorCacheSlots)
        scratch.factor_cache.resize(kFactorCacheSlots);
    for (auto& slot : scratch.factor_cache) {
        slot.key = 0;
        slot.count = 0;
        slot.lags.fill(0);
        slot.condition = 0.0;
        slot.effective_rank = 0;
        slot.lambda_abs = 0.0;
        if (slot.chol.size() < max_active * max_active)
            slot.chol.resize(max_active * max_active);
        std::fill(slot.chol.begin(), slot.chol.end(), cd(0.0, 0.0));
    }
    scratch.factor_cache_next = 0;

    // Safe upper bound for the remodulated packet.  The frozen experiment
    // profile uses configured SYNC / 8 SFD / 127 B / legacy pulse; +64 covers shaping
    // and the modulator's convention.  A public capacity never exceeds the
    // prepared window.
    const openuwb::hrp::tx::PulseSpec default_pulse{};
    size_t max_packet = cfg.max_packet_samples;
    if (max_packet == 0) {
        max_packet = openuwb::hrp::tx::packet_samples_998p4(cfg.sync_reps, 8, 127, false,
                                               &default_pulse) +
                     64;
    }
    max_packet = std::min(max_packet, cfg.max_window_samples);
    if (max_packet > scratch.waveform.size())
        scratch.waveform.resize(max_packet);
    if (max_packet > scratch.scaled_waveform.size())
        scratch.scaled_waveform.resize(max_packet);
    scratch.max_packet_samples = max_packet;

    scratch.ipatov_correlation = cfg.ipatov_correlation;
    scratch.allow_configured_profile = cfg.allow_configured_profile;
    scratch.sparse_pulse_reconstruct = false;
    if (cfg.sparse_pulse_reconstruct && !cfg.ipatov_correlation)
        return fail("sparse_pulse_requires_ipatov");
    if (cfg.ipatov_correlation) {
        // The Ipatov backend reconstructs the known preamble as unit pulses
        // from the public code, so it is independent of the configured SYNC
        // repetition count.  64/128/256 are the geometries validated by the
        // SIC QA (128 is the DW1000 default used by the live receiver).
        if (sps != openuwb::hrp::kHrpSamplesPerSymbol || cfg.fit_reps < 3 ||
            cfg.sample_rate != support::kWorkRate998p4MHz ||
            (cfg.sync_reps != 64 && cfg.sync_reps != 128 &&
             cfg.sync_reps != 256))
            return fail("unsupported Ipatov geometry");
        if (!hrp::is_valid_hrp_code_index(cfg.comm_code))
            return fail("unsupported Ipatov code");
        const int8_t* code = openuwb::hrp::GetPreambleCode(cfg.comm_code);
        if (!code) return fail("unsupported Ipatov code");
        scratch.impulse_sync.assign(sps, cf{});
        for (size_t c = 0; c < openuwb::hrp::kHrpIpatovLength; ++c)
            scratch.impulse_sync[8*c] = cf(float(code[c]), 0.f);
        openuwb::hrp::rx::build_sparse_cir_template(
            code, openuwb::hrp::kHrpIpatovLength, scratch.cir_sparse_tmpl);
        scratch.cir_avg_cf.assign(sps + max_taps, cf{});
        scratch.cir_corr_vals.assign(max_taps, cf{});
        scratch.impulse_profile = openuwb::hrp::tx::ModConfig{};
        auto& raw = scratch.impulse_profile;
        raw.code_index = cfg.comm_code;
        raw.sync_repetitions = cfg.sync_reps;
        raw.sfd_mode = cfg.sfd_mode;
        raw.peak_amplitude = 1.f;
        raw.pulse.shape = openuwb::hrp::tx::PulseShape::External;
        raw.external_taps = {1.f, 0.f}; // unit impulses, 2 samples/chip
        raw.pulse.external_n_taps = 2;
        // Ensure pulse storage/cache allocation happens only in preparation.
        if (!openuwb::hrp::tx::ensure_pulse(raw, scratch.modulator))
            return fail("impulse pulse preparation failed");
        scratch.sparse_pulse_reconstruct = cfg.sparse_pulse_reconstruct;
        if (cfg.sparse_pulse_reconstruct) {
            const size_t max_events =
                max_packet / openuwb::hrp::kHrpSamplesPerChip + 2;
            if (scratch.modulator.pulse_events.capacity() < max_events ||
                scratch.modulator.prefix.events.capacity() < max_events)
                return fail("sparse_pulse_event_capacity");
        }
        scratch.prepared = true;
        return true;
    }

    // ---- full max-support Gram over the legal training rows --------------
    scratch.gram.assign(max_taps * max_taps, cd(0.0, 0.0));
    const int64_t train_len_i = static_cast<int64_t>(train_len);
    const int64_t rows_i = static_cast<int64_t>(training_rows);
    for (size_t i = 0; i < max_taps; ++i) {
        const int64_t li = lag_lo + static_cast<int64_t>(i);
        for (size_t j = i; j < max_taps; ++j) {
            const int64_t lj = lag_lo + static_cast<int64_t>(j);
            cd acc(0.0, 0.0);
            for (int64_t m = 0; m < rows_i; ++m) {
                const int64_t xi = m - li;
                const int64_t xj = m - lj;
                if (xi < 0 || xi >= train_len_i || xj < 0 ||
                    xj >= train_len_i)
                    continue;
                acc += std::conj(cd(scratch.train[static_cast<size_t>(xi)])) *
                       cd(scratch.train[static_cast<size_t>(xj)]);
            }
            if (i == j)
                acc = cd(acc.real(), 0.0);
            scratch.gram[i * max_taps + j] = acc;
            scratch.gram[j * max_taps + i] = std::conj(acc);
        }
    }

    double trace = 0.0;
    for (size_t i = 0; i < max_taps; ++i)
        trace += scratch.gram[i * max_taps + i].real();
    if (!(trace > 0.0) || !std::isfinite(trace))
        return fail("template training Gram has no energy");
    const double lambda_abs =
        cfg.lambda * (trace / static_cast<double>(max_taps));
    if (!(lambda_abs > 0.0) || !std::isfinite(lambda_abs))
        return fail("lambda_abs is not finite/positive");

    scratch.prepared = true;
    return true;
}

bool estimate_discrete_cir(const std::complex<float>* y,
                           size_t n,
                           int64_t observed_end,
                           const DiscreteCirTemplates& templates,
                           const DiscreteCirConfig& cfg,
                           DiscreteCirScratch& scratch,
                           DiscreteCirModel& model,
                           DiscreteCirTimings* timings)
{
    const auto t_outer = Clock::now();
    if (timings)
        *timings = DiscreteCirTimings{};
    model = DiscreteCirModel{};

    auto finish = [&](const char* status, const char* reason) {
        model.valid = false;
        model.status = status;
        model.reason = reason;
        if (timings)
            timings->estimate_total_us = elapsed_us_f(t_outer);
        return false;
    };
    auto succeed = [&]() {
        model.valid = true;
        model.status = "model_ready";
        model.reason = nullptr;
        if (timings)
            timings->estimate_total_us = elapsed_us_f(t_outer);
        return true;
    };

    // ---- 0. prepared identity and input domain ----------------------------
    if (!scratch.prepared)
        return finish("failed", "unprepared_scratch");
    if (!y || n == 0)
        return finish("failed", "invalid_input");
    if (!templates.sync || !templates.train)
        return finish("failed", "null_template");
    if (templates.sync_len != scratch.sync_len ||
        templates.sync != scratch.orig_sync)
        return finish("failed", "prepared_sync_mismatch");
    if (templates.train_len != scratch.train_len ||
        templates.train != scratch.orig_train)
        return finish("failed", "prepared_train_mismatch");
    if (cfg.samples_per_symbol != scratch.sps ||
        cfg.fit_reps != scratch.fit_reps || cfg.lag_lo != scratch.lag_lo ||
        cfg.tap_count != scratch.max_taps ||
        cfg.peak_floor != scratch.peak_floor ||
        cfg.peak_min_spacing != scratch.peak_min_spacing ||
        cfg.active_radius != scratch.active_radius)
        return finish("failed", "prepared_geometry_mismatch");
    if (!(cfg.lambda > 0.0) || !std::isfinite(cfg.lambda) ||
        cfg.lambda != scratch.lambda_rel)
        return finish("failed", "prepared_lambda_mismatch");
    if (!std::isfinite(cfg.detect_threshold) || cfg.detect_threshold < 0.0 ||
        cfg.detect_threshold > 1.0)
        return finish("failed", "invalid_detect_threshold");
    if (!std::isfinite(cfg.fit_residual_max) || !(cfg.fit_residual_max > 0.0) ||
        cfg.fit_residual_max > 1.0)
        return finish("failed", "invalid_fit_residual_max");
    if (!std::isfinite(cfg.gain_condition_max) ||
        !(cfg.gain_condition_max > 0.0))
        return finish("failed", "invalid_gain_condition_max");
    if (cfg.coarse_stride == 0)
        return finish("failed", "invalid_coarse_stride");
    if (!std::isfinite(cfg.sample_rate) || !(cfg.sample_rate > 0.0))
        return finish("failed", "invalid_sample_rate");
    if (!std::isfinite(cfg.peak_floor) || cfg.peak_floor < 0.0 ||
        cfg.peak_floor > 1.0)
        return finish("failed", "invalid_peak_floor");
    if (cfg.peak_min_spacing == 0)
        return finish("failed", "invalid_peak_min_spacing");
    if (config_identity(cfg) != scratch.config_hash)
        return finish("failed", "prepared_config_mismatch");
    if (n > scratch.max_window_samples)
        return finish("failed", "scratch_capacity");
    if (scratch.sync_norm.size() < scratch.sps ||
        scratch.train.size() < scratch.train_len ||
        scratch.energy_prefix.size() < static_cast<size_t>(n) + 1 ||
        scratch.z.size() < scratch.training_rows ||
        scratch.b.size() < scratch.max_active ||
        scratch.work.size() < scratch.max_active * scratch.max_active ||
        scratch.factor_cache.empty() ||
        scratch.factor_cache.size() < kFactorCacheSlots)
        return finish("failed", "scratch_capacity");

    if (observed_end < 0)
        return finish("failed", "invalid_observed_end");
    const int64_t n_i64 = static_cast<int64_t>(n);
    const int64_t visible_end =
        (observed_end == 0) ? n_i64 : std::min(n_i64, observed_end);
    model.observed_end_sample = visible_end;
    model.template_hash = scratch.template_hash;
    model.config_hash = scratch.config_hash;
    if (visible_end <= 0)
        return finish("failed", "invalid_observed_end");

    const size_t Ls = scratch.sync_len;
    const size_t sps = scratch.sps;
    const size_t fit_reps = scratch.fit_reps;
    const size_t confirm_reps = fit_reps;
    const double fs = cfg.sample_rate;
    const double detect_thr = cfg.detect_threshold;
    const cf* const syncn = scratch.sync_norm.data();
    double* const energy = scratch.energy_prefix.data();

    // ---- finite prefix check with AVX2 scan ------------------------------
    if (!scan_finite_cf(y, static_cast<size_t>(visible_end)))
        return finish("failed", "nonfinite_input");

    int64_t q = -1;
    double cfo = 0.0;
    const bool use_known_origin =
        (cfg.ipatov_correlation && cfg.known_q >= 0 && cfg.has_known_cfo);

    if (use_known_origin) {
        if (cfg.known_q + static_cast<int64_t>(Ls) > visible_end ||
            !std::isfinite(cfg.known_cfo_hz)) {
            return finish("failed", "invalid_known_origin_or_cfo");
        }
        q = cfg.known_q;
        cfo = cfg.known_cfo_hz;
        model.q = q;
        model.phase_reference_sample = q;
        model.cfo_hz = cfo;
        model.coarse_peak = 1.0;
        model.detection_metric = 1.0;
        const int64_t avail_reps =
            (visible_end > q) ? ((visible_end - q) / static_cast<int64_t>(sps)) : 0;
        model.repeats_confirmed =
            static_cast<size_t>(std::min<int64_t>(confirm_reps, avail_reps));
    } else {
        // ---- 1. public ROI clipped to the visible prefix ------------------
        int64_t roi_lo = cfg.roi_lo;
        int64_t roi_hi = cfg.roi_hi;
        if (roi_hi <= roi_lo) {
            roi_lo = 0;
            roi_hi = visible_end;
        }
        roi_hi = std::min<int64_t>(
            roi_hi, visible_end - static_cast<int64_t>(Ls) + 1);
        roi_lo = std::max<int64_t>(roi_lo, 0);
        if (roi_hi <= roi_lo)
            return finish("failed", "invalid_roi");
        const int64_t stride =
            std::max<int64_t>(1, static_cast<int64_t>(cfg.coarse_stride));

        // ---- localized self-energy prefix sum covering ROI and confirmation
        const int64_t energy_base = roi_lo;
        const int64_t max_confirm_end =
            roi_hi + static_cast<int64_t>((confirm_reps - 1) * sps + Ls);
        const int64_t energy_end =
            std::max(energy_base, std::min<int64_t>(visible_end, max_confirm_end));
        const size_t local_energy_len =
            static_cast<size_t>(energy_end - energy_base);

        double acc = 0.0;
        energy[0] = 0.0;
        for (size_t i = 0; i < local_energy_len; ++i) {
            const cf v = y[static_cast<size_t>(energy_base) + i];
            acc += static_cast<double>(v.real()) * static_cast<double>(v.real()) +
                   static_cast<double>(v.imag()) * static_cast<double>(v.imag());
            energy[i + 1] = acc;
        }
        if (!std::isfinite(acc))
            return finish("failed", "nonfinite_energy");

        auto get_energy = [&](int64_t d, size_t L) -> double {
            if (d >= energy_base &&
                d + static_cast<int64_t>(L) <= energy_end) {
                const size_t lo = static_cast<size_t>(d - energy_base);
                const size_t hi =
                    static_cast<size_t>(d + static_cast<int64_t>(L) - energy_base);
                return std::sqrt(std::max(0.0, energy[hi] - energy[lo]));
            }
            if (d < 0 || d + static_cast<int64_t>(L) > visible_end)
                return 0.0;
            double sum = 0.0;
            for (size_t k = 0; k < L; ++k) {
                const cf v = y[static_cast<size_t>(d) + k];
                sum += static_cast<double>(v.real()) * static_cast<double>(v.real()) +
                       static_cast<double>(v.imag()) * static_cast<double>(v.imag());
            }
            return std::sqrt(std::max(0.0, sum));
        };

        int64_t last_norm_d = -1;
        double last_norm_val = 0.0;
        cf last_norm_corr(0.f, 0.f);
        bool last_norm_valid = false;

        auto norm_at = [&](int64_t d, cf* corr_out) -> double {
            if (last_norm_valid && d == last_norm_d) {
                if (corr_out)
                    *corr_out = last_norm_corr;
                return last_norm_val;
            }
            // STRICT PREFIX: the whole correlation row must be visible.
            if (d < 0 || d + static_cast<int64_t>(Ls) > visible_end) {
                if (corr_out)
                    *corr_out = cf(0.f, 0.f);
                return 0.0;
            }
            const cf* const seg = y + d;
            cf dot(0.f, 0.f);
            if (scratch.sync_real.is_real) {
                dot = openuwb::hrp::rx::real_template_dot_single(
                    seg, scratch.sync_real.taps_dup.data(), Ls);
            } else {
                volk_32fc_x2_conjugate_dot_prod_32fc_u(
                    &dot, seg, syncn, static_cast<unsigned>(Ls));
            }
            const double e = get_energy(d, Ls);
            const double nrm = (e > 0.0) ? static_cast<double>(std::abs(dot)) / e : 0.0;
            if (corr_out)
                *corr_out = dot;
            last_norm_d = d;
            last_norm_val = nrm;
            last_norm_corr = dot;
            last_norm_valid = true;
            return nrm;
        };

        // ---- 2. detection (independent copy of the frozen profile semantics)
        int64_t coarse_pos = -1;
        double coarse_nrm = 0.0;
        int64_t detected_start = -1;
        double peak_norm = 0.0;
        {
            const auto t0 = Clock::now();
            if (stride == 1 && scratch.sync_real.is_real) {
                int64_t d = roi_lo;
                const float* const taps_dup = scratch.sync_real.taps_dup.data();
                for (; d + 4 <= roi_hi; d += 4) {
                    if (d < 0 || d + 3 + static_cast<int64_t>(Ls) > visible_end) {
                        break;
                    }
                    cf dots[4];
                    openuwb::hrp::rx::real_template_dot_4lag(y + d, taps_dup, Ls, dots);
                    for (int j = 0; j < 4; ++j) {
                        const int64_t cur_d = d + j;
                        const double e = get_energy(cur_d, Ls);
                        const double nrm =
                            (e > 0.0) ? static_cast<double>(std::abs(dots[j])) / e : 0.0;
                        if (nrm > coarse_nrm) {
                            coarse_nrm = nrm;
                            coarse_pos = cur_d;
                        }
                    }
                }
                for (; d < roi_hi; ++d) {
                    const double nrm = norm_at(d, nullptr);
                    if (nrm > coarse_nrm) {
                        coarse_nrm = nrm;
                        coarse_pos = d;
                    }
                }
            } else {
                for (int64_t d = roi_lo; d < roi_hi; d += stride) {
                    const double nrm = norm_at(d, nullptr);
                    if (nrm > coarse_nrm) {
                        coarse_nrm = nrm;
                        coarse_pos = d;
                    }
                }
            }

            detected_start = coarse_pos;
            peak_norm = coarse_nrm;
            if (coarse_pos >= 0) {
                const int64_t lo = std::max(roi_lo, coarse_pos - stride);
                const int64_t hi = std::min(roi_hi, coarse_pos + stride + 1);
                for (int64_t d = lo; d < hi; ++d) {
                    const double nrm = norm_at(d, nullptr);
                    if (nrm > peak_norm) {
                        peak_norm = nrm;
                        detected_start = d;
                    }
                }
            }

            if (detected_start >= 0) {
                int64_t origin = detected_start;
                const int64_t floor_lo = std::max<int64_t>(roi_lo, 0);
                while (origin - static_cast<int64_t>(sps) >= floor_lo) {
                    const int64_t d = origin - static_cast<int64_t>(sps);
                    const double nrm = norm_at(d, nullptr);
                    if (nrm >= detect_thr)
                        origin = d;
                    else
                        break;
                }
                const int64_t lo = std::max(roi_lo, origin - stride);
                const int64_t hi = std::min(roi_hi, origin + stride + 1);
                for (int64_t d = lo; d < hi; ++d) {
                    const double nrm = norm_at(d, nullptr);
                    if (nrm > peak_norm) {
                        origin = d;
                        peak_norm = nrm;
                    }
                }
                detected_start = origin;
            }

            model.coarse_peak = coarse_nrm;
            model.detection_metric = peak_norm;
            if (timings)
                timings->detect_us = elapsed_us_f(t0);
        }

        if (detected_start < 0 || peak_norm < detect_thr)
            return finish("bypassed", "below_detect_threshold");

        q = detected_start;
        model.q = q;
        model.phase_reference_sample = q;

        // ---- 3. repetition confirmation ----------------------------------
        cf rep_corr[kMaxFitReps];
        double rep_norms[kMaxFitReps];
        size_t confirmed = 0;
        for (size_t k = 0; k < confirm_reps; ++k) {
            const int64_t d = q + static_cast<int64_t>(k * sps);
            cf c(0.f, 0.f);
            const double nrm =
                (d + static_cast<int64_t>(Ls) <= visible_end)
                    ? norm_at(d, &c)
                    : 0.0;
            rep_corr[k] = c;
            rep_norms[k] = nrm;
            if (nrm >= detect_thr)
                ++confirmed;
        }
        model.repeats_confirmed = confirmed;
        if (confirmed < 2)
            return finish("bypassed", "repetition_not_confirmed");

        // ---- 4. CFO from adjacent training-peak phases -------------------
        {
            const auto t0 = Clock::now();
            cd sum(0.0, 0.0);
            size_t cnt = 0;
            const size_t k_lo = (fit_reps >= 3) ? 1 : 0;
            for (size_t k = k_lo; k + 1 < fit_reps; ++k) {
                if (rep_norms[k] >= detect_thr &&
                    rep_norms[k + 1] >= detect_thr) {
                    cd t = cd(rep_corr[k + 1]) * std::conj(cd(rep_corr[k]));
                    const double a = std::abs(t);
                    if (a > 0.0) {
                        sum += t / a;
                        ++cnt;
                    }
                }
            }
            if (cnt > 0) {
                const double dphi = std::arg(sum);
                cfo = dphi / (2.0 * kPi * static_cast<double>(sps) / fs);
            }
            if (timings)
                timings->cfo_us = elapsed_us_f(t0);
        }
        if (!std::isfinite(cfo))
            return finish("failed", "nonfinite_cfo");
        model.cfo_hz = cfo;
    }


    detail::EstimateContext ctx;
    ctx.y = y;
    ctx.n = n;
    ctx.visible_end = visible_end;
    ctx.cfg = &cfg;
    ctx.scratch = &scratch;
    ctx.model = &model;
    ctx.timings = timings;
    ctx.Ls = Ls;
    ctx.sps = sps;
    ctx.fit_reps = fit_reps;
    ctx.confirm_reps = confirm_reps;
    ctx.fs = fs;
    ctx.detect_thr = detect_thr;
    ctx.q = q;
    ctx.cfo = cfo;

    const detail::EstimateStep step = cfg.ipatov_correlation
        ? detail::estimate_ipatov_path(ctx)
        : detail::estimate_ridge_path(ctx);
    if (!step.success) {
        model.valid = false;
        model.status = step.status;
        model.reason = step.reason;
        if (timings)
            timings->estimate_total_us = elapsed_us_f(t_outer);
        return false;
    }
    model.valid = true;
    model.status = "model_ready";
    model.reason = nullptr;
    if (timings)
        timings->estimate_total_us = elapsed_us_f(t_outer);
    return true;
}

namespace detail {

EstimateStep estimate_ipatov_path(EstimateContext& ctx)
{
    const auto& cfg = *ctx.cfg;
    auto& scratch = *ctx.scratch;
    auto& model = *ctx.model;
    auto* timings = ctx.timings;
    const std::complex<float>* y = ctx.y;
    const size_t sps = ctx.sps;
    const double fs = ctx.fs;
    const int64_t visible_end = ctx.visible_end;
    const int64_t q = ctx.q;
    const double cfo = ctx.cfo;

        const auto t_support = Clock::now();
        if (!scratch.ipatov_correlation || scratch.impulse_sync.size() != sps)
            return {false, "failed", "impulse_template_unprepared"};
        const size_t taps = cfg.tap_count;
        const size_t width = sps + taps - 1;
        std::array<cd, kMaxSps + kMaxTaps> avg{};
        size_t valid = 0;
        const double omega = 2.0*kPi*cfo/fs;
        // Skip the first finite-train transient. Every accepted window is
        // wholly inside both the first fit_reps and the visible IQ prefix.
        const int64_t training_end = std::min(visible_end,
                              q + int64_t(cfg.fit_reps*sps));
        // Factor the rotation: per repetition only one scalar exp(-j*w*lo_k)
        // is needed, and the per-sample ramp is applied once to the `width`
        // coherent sum at the end.  The old table covered up to fit_reps*sps
        // samples (~1 MB of doubles).
        if (cfo != 0.0) {
            build_cfo_rotation(cfo, fs, width, scratch.cfo_rot);
        }

        const size_t k_skip = std::max<size_t>(1, cfg.fit_skip_reps);
        for (size_t k = k_skip; k < cfg.fit_reps; ++k) {
            const int64_t lo = q + int64_t(k * sps) + cfg.lag_lo;
            if (lo < 0 || lo + int64_t(width) > training_end) continue;
            const int64_t rel_lo = lo - q;
            if (cfo == 0.0) {
                for (size_t j = 0; j < width; ++j) {
                    avg[j] += cd(y[size_t(lo) + j]);
                }
            } else {
                const cd alpha = std::polar(1.0, -omega * double(rel_lo));
                size_t j = 0;
                const size_t lim = (width >= 4) ? (width - 3) : 0;
                for (; j < lim; j += 4) {
                    avg[j + 0] += cd(y[size_t(lo) + j + 0]) * alpha;
                    avg[j + 1] += cd(y[size_t(lo) + j + 1]) * alpha;
                    avg[j + 2] += cd(y[size_t(lo) + j + 2]) * alpha;
                    avg[j + 3] += cd(y[size_t(lo) + j + 3]) * alpha;
                }
                for (; j < width; ++j) {
                    avg[j] += cd(y[size_t(lo) + j]) * alpha;
                }
            }
            ++valid;
        }
        if (!valid) return {false, "failed", "short_correlation_prefix"};
        if (cfo != 0.0) {
            for (size_t j = 0; j < width; ++j)
                avg[j] *= scratch.cfo_rot[j];
        }
        if (scratch.cir_sparse_tmpl.code_energy <= 0.0f)
            return {false, "failed", "empty_impulse_code"};
        const float inv_valid = 1.0f / static_cast<float>(valid);
        for (size_t j = 0; j < width; ++j)
            scratch.cir_avg_cf[j] = cf(avg[j]);
        openuwb::hrp::rx::correlate_cir_sparse(
            scratch.cir_avg_cf.data(), scratch.cir_sparse_tmpl, taps, scratch.cir_corr_vals);
        for (size_t d = 0; d < taps; ++d) {
            model.taps[d] = scratch.cir_corr_vals[d] * inv_valid;
            if (!finite_cf(model.taps[d]))
                return {false, "failed", "nonfinite_correlation"};
            model.active_lags[d] = int16_t(cfg.lag_lo + int64_t(d));
        }
        model.impulse_template=true;
        model.cir_repetitions=valid;
        model.lag_lo=cfg.lag_lo;
        model.tap_count=model.active_count=taps;
        model.support_source="ipatov_correlation";
        const auto t_fit=Clock::now();
        const size_t rows=size_t(training_end-q);
        const size_t eval_lo =
            (cfg.fit_skip_reps > 1 && cfg.fit_skip_reps * sps < rows)
                ? (cfg.fit_skip_reps * sps)
                : 0;
        model.training_lo = q + static_cast<int64_t>(eval_lo);
        model.training_hi = training_end;
        if (timings) timings->support_us=elapsed_us_f(t_support);

        // Validate the frozen float response against UNIT impulse training.
        // No projection, Gram solve or re-fit. Keep physical amplitude/phase.
        if (scratch.z.size()<rows) return {false, "failed", "scratch_capacity"};

        bool use_periodic = (sps == 1016 && rows == cfg.fit_reps * sps && cfg.fit_reps >= 2);
        int64_t p_min = std::numeric_limits<int64_t>::max();
        int64_t p_max = std::numeric_limits<int64_t>::min();
        if (use_periodic) {
            for (size_t c = 0; c < openuwb::hrp::kHrpIpatovLength; ++c) {
                const float s = scratch.impulse_sync[8 * c].real();
                if (s != 0.f) {
                    const int64_t p = int64_t(8 * c) + cfg.lag_lo;
                    p_min = std::min(p_min, p);
                    p_max = std::max(p_max, p + int64_t(taps) - 1);
                }
            }
            if (p_min > p_max || p_min < -int64_t(sps) || p_max >= 2 * int64_t(sps)) {
                use_periodic = false;
            }
        }

        if (use_periodic) {
            const int64_t spill_head_hi = std::max<int64_t>(0, p_max - int64_t(sps) + 1);
            const int64_t spill_tail_lo = (p_min < 0) ? (int64_t(sps) + p_min) : int64_t(sps);
            alignas(64) std::array<cd, 1016> z_per{};
            alignas(64) std::array<cd, 1016> head_spill{};
            alignas(64) std::array<cd, 1016> tail_spill{};
            for (size_t c = 0; c < openuwb::hrp::kHrpIpatovLength; ++c) {
                const double sign = scratch.impulse_sync[8 * c].real();
                if (sign == 0.0) continue;
                const int64_t pos = int64_t(8 * c) + cfg.lag_lo;
                for (size_t d = 0; d < taps; ++d) {
                    const int64_t p = pos + int64_t(d);
                    const cd term = sign * cd(model.taps[d]);
                    if (p >= 0 && p < int64_t(sps)) {
                        z_per[size_t(p)] += term;
                    } else if (p < 0) {
                        const size_t t = size_t(p + int64_t(sps));
                        z_per[t] += term;
                        tail_spill[t] += term;
                    } else {
                        const size_t t = size_t(p - int64_t(sps));
                        z_per[t] += term;
                        head_spill[t] += term;
                    }
                }
            }
            for (size_t k = 0; k < cfg.fit_reps; ++k) {
                std::memcpy(scratch.z.data() + k * sps, z_per.data(), sps * sizeof(cd));
            }
            for (int64_t t = 0; t < spill_head_hi; ++t) {
                scratch.z[size_t(t)] -= head_spill[size_t(t)];
            }
            const size_t last_sym_base = (cfg.fit_reps - 1) * sps;
            for (int64_t t = spill_tail_lo; t < int64_t(sps); ++t) {
                scratch.z[last_sym_base + size_t(t)] -= tail_spill[size_t(t)];
            }
        } else {
            std::fill(scratch.z.begin(), scratch.z.begin() + rows, cd{});
            for (size_t k = 0; k < cfg.fit_reps; ++k) {
                for (size_t c = 0; c < openuwb::hrp::kHrpIpatovLength; ++c) {
                    const double sign = scratch.impulse_sync[8 * c].real();
                    if (sign == 0) continue;
                    const int64_t pos = int64_t(k * sps + 8 * c) + cfg.lag_lo;
                    for (size_t d = 0; d < taps; ++d) {
                        const int64_t j = pos + int64_t(d);
                        if (j >= 0 && j < int64_t(rows))
                            scratch.z[size_t(j)] += sign * cd(model.taps[d]);
                    }
                }
            }
        }
        if (cfo != 0.0) {
            // The residual validation below indexes rot[m] over the whole
            // training interval.  Re-expand the same table to that length; the
            // averaging loop above only needed the width-length ramp.
            build_cfo_rotation(cfo, fs, rows, scratch.cfo_rot);
        }
        if (cfo == 0.0) {
            double num0 = 0.0, num1 = 0.0, num2 = 0.0, num3 = 0.0;
            double den0 = 0.0, den1 = 0.0, den2 = 0.0, den3 = 0.0;
            size_t m = eval_lo;
            const size_t limit = (rows >= eval_lo + 4) ? (rows - 3) : eval_lo;
            for (; m < limit; m += 4) {
                const cd obs0(y[size_t(q) + m]);
                const cd obs1(y[size_t(q) + m + 1]);
                const cd obs2(y[size_t(q) + m + 2]);
                const cd obs3(y[size_t(q) + m + 3]);
                const cd diff0 = obs0 - scratch.z[m];
                const cd diff1 = obs1 - scratch.z[m + 1];
                const cd diff2 = obs2 - scratch.z[m + 2];
                const cd diff3 = obs3 - scratch.z[m + 3];
                num0 += std::norm(diff0);
                num1 += std::norm(diff1);
                num2 += std::norm(diff2);
                num3 += std::norm(diff3);
                den0 += std::norm(obs0);
                den1 += std::norm(obs1);
                den2 += std::norm(obs2);
                den3 += std::norm(obs3);
            }
            double num = (num0 + num1) + (num2 + num3);
            double den = (den0 + den1) + (den2 + den3);
            for (; m < rows; ++m) {
                const cd obs(y[size_t(q) + m]);
                num += std::norm(obs - scratch.z[m]);
                den += std::norm(obs);
            }
            model.fit_residual = den > 0 ? num / den : std::numeric_limits<double>::infinity();
        } else {
            const cd* const rot = scratch.cfo_rot.data();
            double num0 = 0.0, num1 = 0.0, num2 = 0.0, num3 = 0.0;
            double den0 = 0.0, den1 = 0.0, den2 = 0.0, den3 = 0.0;
            size_t m = eval_lo;
            const size_t limit = (rows >= eval_lo + 4) ? (rows - 3) : eval_lo;
            for (; m < limit; m += 4) {
                const cd obs0(y[size_t(q) + m]);
                const cd obs1(y[size_t(q) + m + 1]);
                const cd obs2(y[size_t(q) + m + 2]);
                const cd obs3(y[size_t(q) + m + 3]);
                const cd diff0 = obs0 - scratch.z[m] * std::conj(rot[m]);
                const cd diff1 = obs1 - scratch.z[m + 1] * std::conj(rot[m + 1]);
                const cd diff2 = obs2 - scratch.z[m + 2] * std::conj(rot[m + 2]);
                const cd diff3 = obs3 - scratch.z[m + 3] * std::conj(rot[m + 3]);
                num0 += std::norm(diff0);
                num1 += std::norm(diff1);
                num2 += std::norm(diff2);
                num3 += std::norm(diff3);
                den0 += std::norm(obs0);
                den1 += std::norm(obs1);
                den2 += std::norm(obs2);
                den3 += std::norm(obs3);
            }
            double num = (num0 + num1) + (num2 + num3);
            double den = (den0 + den1) + (den2 + den3);
            for (; m < rows; ++m) {
                const cd obs(y[size_t(q) + m]);
                num += std::norm(obs - scratch.z[m] * std::conj(rot[m]));
                den += std::norm(obs);
            }
            model.fit_residual = den > 0 ? num / den : std::numeric_limits<double>::infinity();
        }
        if(timings) timings->fit_check_us=elapsed_us_f(t_fit);
        if(!std::isfinite(model.fit_residual))
            return {false, "failed", "nonfinite_fit_residual"};
        if(model.fit_residual>cfg.fit_residual_max)
            return {false, "rejected", "fit_residual_exceeded"};
    uint64_t id = kFnvOffset;
    hash_u64(id, kHashDomain ^ 0x4d4f4431ull); // "MOD1"
    hash_u64(id, model.impulse_template);
    hash_u64(id, model.cir_repetitions);
    hash_i64(id, model.q);
    hash_double(id, model.cfo_hz);
    hash_i64(id, model.observed_end_sample);
    hash_i64(id, model.lag_lo);
    hash_u64(id, static_cast<uint64_t>(model.tap_count));
    hash_double(id, model.lambda);
    for (size_t i = 0; i < model.tap_count; ++i) {
        hash_float(id, model.taps[i].real());
        hash_float(id, model.taps[i].imag());
    }
    hash_double(id, model.fit_residual);
    hash_double(id, model.gain_condition);
    hash_u64(id, static_cast<uint64_t>(model.active_count));
    for (size_t i = 0; i < model.active_count; ++i)
        hash_i64(id, static_cast<int64_t>(model.active_lags[i]));
    hash_u64(id, model.template_hash);
    hash_u64(id, model.config_hash);
    model.model_id = id;

        return {true, "model_ready", nullptr};
}

} // namespace detail

} // namespace sic
} // namespace openuwb

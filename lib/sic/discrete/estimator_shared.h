/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private shared surface for the discrete-CIR estimator split.
 *
 * The public estimate_discrete_cir() dispatcher lives in estimator_ipatov.cc
 * and runs the shared strict-prefix detection/CFO stage; the two calibrated
 * backends then live in estimator_ipatov.cc (Ipatov sparse correlation) and
 * estimator_ridge.cc (active-set Ridge-LS).  This header carries only the
 * private identifiers and identity hashing they share.
 *
 * NOT installed.
 */

#pragma once

#include <openuwb/sic/discrete_cir_sic.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace openuwb {
namespace sic {
namespace detail {

using dcf = std::complex<float>;
using dcd = std::complex<double>;
using cf = std::complex<float>;
using cd = std::complex<double>;

constexpr double kPi = 3.14159265358979323846;
constexpr size_t kMinSps = 64;
constexpr size_t kMaxSps = 4096;
constexpr size_t kMaxFitReps = 128;
constexpr size_t kMaxTaps = kDiscreteCirMaxTaps;
constexpr size_t kMaxActive = 64; // unchanged legacy LS solve bound
constexpr size_t kFactorCacheSlots = 16;
constexpr uint64_t kHashDomain = 0x44435231ull; // "DCR1"

// Per-estimation state handed from the dispatcher to one backend path.
struct EstimateContext {
    const std::complex<float>* y = nullptr;
    size_t n = 0;
    int64_t visible_end = 0;
    const DiscreteCirConfig* cfg = nullptr;
    DiscreteCirScratch* scratch = nullptr;
    DiscreteCirModel* model = nullptr;
    DiscreteCirTimings* timings = nullptr;
    size_t Ls = 0;
    size_t sps = 0;
    size_t fit_reps = 0;
    size_t confirm_reps = 0;
    double fs = 0.0;
    double detect_thr = 0.0;
    int64_t q = -1;
    double cfo = 0.0;
};

// Outcome of one backend path.  success == true reproduces succeed(); a
// failure carries the finish(status, reason) pair the dispatcher applies.
struct EstimateStep {
    bool success = false;
    const char* status = "failed";
    const char* reason = "invalid_input";
};

// exp(-j*w*n) block table (double).  Grows cfo_rot only up to its capacity.
void build_cfo_rotation(double cfo_hz, double fs, size_t count,
                        std::vector<dcd>& cfo_rot);

uint64_t template_identity(const dcf* sync, size_t sync_len, const dcf* train,
                           size_t train_len);

uint64_t config_identity(const DiscreteCirConfig& cfg);

uint64_t active_factor_key(uint64_t template_hash,
                           uint64_t config_hash,
                           const int16_t* lags,
                           size_t count,
                           size_t training_rows,
                           double lambda_rel);

// Deterministic model fingerprint, hashed exactly like the legacy inline block.
void finalize_discrete_model_id(DiscreteCirModel& model);

// Backend paths (implemented in estimator_ipatov.cc / estimator_ridge.cc).
EstimateStep estimate_ipatov_path(EstimateContext& ctx);
EstimateStep estimate_ridge_path(EstimateContext& ctx);

} // namespace detail
} // namespace sic
} // namespace openuwb

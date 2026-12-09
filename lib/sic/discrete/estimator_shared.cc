/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Shared discrete-CIR estimator infrastructure: CFO rotation table and the
 * deterministic template/config/active-factor/model identities.  Bodies are
 * moved verbatim from uwb_discrete_cir_estimator.cc.
 */

#include "estimator_shared.h"

#include "internal/common_math.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace openuwb {
namespace sic {
namespace detail {

void build_cfo_rotation(double cfo_hz, double fs, size_t count,
                        std::vector<dcd>& cfo_rot)
{
    if (cfo_rot.size() < count)
        cfo_rot.resize(count);
    const double w = 2.0 * kPi * cfo_hz / fs;
    const dcd step1 = std::polar(1.0, -w);
    const dcd step2 = step1 * step1;
    const dcd step3 = step2 * step1;
    const dcd step4 = step2 * step2;

    for (size_t block = 0; block < count; block += 1024) {
        const size_t blk_len = std::min<size_t>(1024, count - block);
        dcd cur0 = std::polar(1.0, -w * static_cast<double>(block));
        dcd cur1 = cur0 * step1;
        dcd cur2 = cur0 * step2;
        dcd cur3 = cur0 * step3;
        size_t i = 0;
        const size_t limit = (blk_len >= 4) ? (blk_len - 3) : 0;
        for (; i < limit; i += 4) {
            cfo_rot[block + i + 0] = cur0;
            cfo_rot[block + i + 1] = cur1;
            cfo_rot[block + i + 2] = cur2;
            cfo_rot[block + i + 3] = cur3;
            cur0 *= step4;
            cur1 *= step4;
            cur2 *= step4;
            cur3 *= step4;
        }
        for (; i < blk_len; ++i) {
            cfo_rot[block + i] = cur0;
            cur0 *= step1;
        }
    }
}

uint64_t template_identity(const dcf* sync, size_t sync_len, const dcf* train,
                           size_t train_len)
{
    uint64_t h = kFnvOffset;
    hash_u64(h, kHashDomain);
    hash_u64(h, static_cast<uint64_t>(sync_len));
    hash_bytes(h, sync, sync_len * sizeof(dcf));
    hash_u64(h, static_cast<uint64_t>(train_len));
    hash_bytes(h, train, train_len * sizeof(dcf));
    return h;
}

uint64_t config_identity(const DiscreteCirConfig& cfg)
{
    uint64_t h = kFnvOffset;
    hash_u64(h, kHashDomain ^ 0x43464731ull); // "CFG1"
    hash_u64(h, cfg.ipatov_correlation);
    hash_u64(h, cfg.sparse_pulse_reconstruct);
    hash_u64(h, static_cast<uint64_t>(cfg.comm_code));
    hash_u64(h, static_cast<uint64_t>(cfg.sync_reps));
    hash_u64(h, static_cast<uint64_t>(cfg.samples_per_symbol));
    hash_double(h, cfg.sample_rate);
    hash_u64(h, static_cast<uint64_t>(cfg.fit_reps));
    hash_u64(h, static_cast<uint64_t>(cfg.fit_skip_reps));
    hash_i64(h, cfg.lag_lo);
    hash_u64(h, static_cast<uint64_t>(cfg.tap_count));
    hash_double(h, cfg.peak_floor);
    hash_u64(h, static_cast<uint64_t>(cfg.peak_min_spacing));
    hash_u64(h, static_cast<uint64_t>(cfg.active_radius));
    hash_double(h, cfg.lambda);
    hash_u64(h, static_cast<uint64_t>(cfg.coarse_stride));
    hash_double(h, cfg.detect_threshold);
    hash_double(h, cfg.fit_residual_max);
    hash_double(h, cfg.gain_condition_max);
    return h;
}

uint64_t active_factor_key(uint64_t template_hash,
                           uint64_t config_hash,
                           const int16_t* lags,
                           size_t count,
                           size_t training_rows,
                           double lambda_rel)
{
    uint64_t h = kFnvOffset;
    hash_u64(h, kHashDomain ^ 0x46435431ull); // "FCT1"
    hash_u64(h, template_hash);
    hash_u64(h, config_hash);
    hash_u64(h, static_cast<uint64_t>(training_rows));
    hash_double(h, lambda_rel);
    hash_u64(h, static_cast<uint64_t>(count));
    for (size_t i = 0; i < count; ++i)
        hash_i64(h, static_cast<int64_t>(lags[i]));
    return h;
}

void finalize_discrete_model_id(DiscreteCirModel& model)
{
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
}

} // namespace detail
} // namespace sic
} // namespace openuwb

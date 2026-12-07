/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/support/checked_math.h>
#ifdef UWB_PHY_HRP_HAVE_RX_SIMD
#include <openuwb/phy/hrp/rx/detail/stage_cir_cmf.h>
#include <openuwb/phy/hrp/rx/detail/stage_timing.h>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace openuwb {
namespace cir {

void SyncCirScratch::reserve(size_t code_len, size_t max_taps)
{
    const size_t max_wlen = (max_taps > 0) ? (code_len + max_taps - 1) : code_len;
    if (avg.size() < max_wlen) {
        avg.assign(max_wlen, std::complex<float>(0.0f, 0.0f));
    }
    if (raw_taps.size() < max_taps) {
        raw_taps.assign(max_taps, std::complex<float>(0.0f, 0.0f));
    }
    if (norm_taps.size() < max_taps) {
        norm_taps.assign(max_taps, std::complex<float>(0.0f, 0.0f));
    }
}

CirRecord SyncCirOutput::to_cir_record(const SyncCirScratch& scratch,
                                       CirSourceMode mode,
                                       uint64_t seq_id) const noexcept
{
    CirRecord rec;
    rec.status = status;
    rec.source_mode = mode;
    rec.seq_id = seq_id;
    rec.pre_samples = pre;
    rec.post_samples = post;
    if (status == CirStatus::Ok && tap_count > 0 &&
        tap_count <= scratch.raw_taps.size() &&
        tap_count <= scratch.norm_taps.size()) {
        rec.raw_taps = scratch.raw_taps.data();
        rec.norm_taps = scratch.norm_taps.data();
        rec.tap_count = tap_count;
    }
    rec.peak_tap = peak_tap;
    rec.peak_abs = peak_abs;
    rec.raw_l2_norm = raw_l2_norm;
    rec.valid_repetitions = valid_repetitions;
    rec.first_repetition = first_repetition;
    return rec;
}

bool prepare_sync_cir_code(const int8_t* hrp_code,
                           size_t code_len,
                           PreparedSyncCode& out)
{
    out.sampled_code.clear();
    out.active_code_indices.clear();
    out.active_code_values.clear();
    out.code_energy = 0.0f;

    if (!hrp_code || code_len == 0)
        return false;
    if (openuwb::hrp::kHrpSpreadingFactor > 0 &&
        code_len > std::numeric_limits<size_t>::max() / openuwb::hrp::kHrpSpreadingFactor)
        return false;

    const std::vector<int8_t> spread = openuwb::hrp::BuildSampledCode(hrp_code, code_len);
    if (spread.empty())
        return false;
    if (openuwb::hrp::kHrpSamplesPerChip > 0 &&
        spread.size() > std::numeric_limits<size_t>::max() / openuwb::hrp::kHrpSamplesPerChip)
        return false;

    const size_t sampled_len = spread.size() * openuwb::hrp::kHrpSamplesPerChip;
    out.sampled_code.assign(sampled_len, std::complex<float>(0.0f, 0.0f));
    out.active_code_indices.reserve(sampled_len);
    out.active_code_values.reserve(sampled_len);

    float energy = 0.0f;
    for (size_t j = 0; j < spread.size(); ++j) {
        const float v = static_cast<float>(spread[j]);
        if (!std::isfinite(v)) {
            out = PreparedSyncCode{};
            return false;
        }
        const size_t idx = j * openuwb::hrp::kHrpSamplesPerChip;
        const std::complex<float> cv(v, 0.0f);
        out.sampled_code[idx] = cv;
        if (v != 0.0f) {
            energy += v * v;
            out.active_code_indices.push_back(idx);
            out.active_code_values.push_back(cv);
        }
    }

    if (!(energy > 0.0f) || !std::isfinite(energy) ||
        out.active_code_indices.empty()) {
        out = PreparedSyncCode{};
        return false;
    }
    out.code_energy = energy;
    return true;
}

namespace {

inline bool sparse_correlate_and_normalize(const std::complex<float>* avg,
                                           const SyncCirCodeView& code,
                                           size_t tap_count,
                                           SyncCirBuffers& bufs,
                                           SyncCirOutput& out)
{
    const float inv_energy = 1.0f / code.code_energy;
    const size_t active_n = code.active_count;
    bool used_fast_ternary = false;

#ifdef UWB_PHY_HRP_HAVE_RX_SIMD
    if (active_n <= openuwb::hrp::rx::rxopt::kMaxSparseCirOffsets) {
        openuwb::hrp::rx::rxopt::SparseCirTemplate tmpl;
        bool ternary_ok = true;
        for (size_t j = 0; j < active_n; ++j) {
            const size_t m = code.active_code_indices[j];
            const auto c = code.active_code_values[j];
            if (c.imag() != 0.0f || (c.real() != 1.0f && c.real() != -1.0f) ||
                m > std::numeric_limits<uint16_t>::max() / 2) {
                ternary_ok = false;
                break;
            }
            const uint16_t f_off = static_cast<uint16_t>(2 * m);
            if (c.real() > 0.0f) {
                tmpl.pos_off[tmpl.pos_count++] = f_off;
            } else {
                tmpl.neg_off[tmpl.neg_count++] = f_off;
            }
        }
        if (ternary_ok) {
            used_fast_ternary = true;
            bool use_simd = false;
#if UWB_SIMD_HAVE_AVX2
            use_simd = openuwb::hrp::rx::rxopt::has_avx2_fma();
#endif
#if UWB_SIMD_HAVE_AVX512
            use_simd = use_simd ||
                openuwb::hrp::rx::rxopt::use_avx512(openuwb::support::simd::KernelGroup::Sync);
#endif
            size_t lag = 0;
            if (use_simd) {
                for (; lag + 32 <= tap_count; lag += 32) {
                    openuwb::hrp::rx::rxopt::sparse_ternary_dot_32lag(
                        avg + lag, tmpl, bufs.raw_taps + lag);
                }
                for (; lag + 16 <= tap_count; lag += 16) {
                    openuwb::hrp::rx::rxopt::sparse_ternary_dot_16lag(
                        avg + lag, tmpl, bufs.raw_taps + lag);
                }
                for (; lag + 8 <= tap_count; lag += 8) {
                    openuwb::hrp::rx::rxopt::sparse_ternary_dot_8lag(
                        avg + lag, tmpl, bufs.raw_taps + lag);
                }
                for (; lag + 4 <= tap_count; lag += 4) {
                    openuwb::hrp::rx::rxopt::sparse_ternary_dot_4lag(
                        avg + lag, tmpl, bufs.raw_taps + lag);
                }
            }
            const float* avg_f = reinterpret_cast<const float*>(avg);
            for (; lag < tap_count; ++lag) {
                const float* p = avg_f + 2 * lag;
                float pr = 0.0f;
                float pi = 0.0f;
                for (uint16_t i = 0; i < tmpl.pos_count; ++i) {
                    const uint16_t off = tmpl.pos_off[i];
                    pr += p[off];
                    pi += p[off + 1];
                }
                float nr = 0.0f;
                float ni = 0.0f;
                for (uint16_t i = 0; i < tmpl.neg_count; ++i) {
                    const uint16_t off = tmpl.neg_off[i];
                    nr += p[off];
                    ni += p[off + 1];
                }
                bufs.raw_taps[lag] = std::complex<float>(pr - nr, pi - ni);
            }
            for (size_t nn = 0; nn < tap_count; ++nn) {
                bufs.raw_taps[nn] *= inv_energy;
            }
        }
    }
#endif

    if (!used_fast_ternary) {
        const double energy = static_cast<double>(code.code_energy);
        for (size_t nn = 0; nn < tap_count; ++nn) {
            double acc_re = 0.0;
            double acc_im = 0.0;
            for (size_t j = 0; j < active_n; ++j) {
                const size_t m = code.active_code_indices[j];
                const auto c = code.active_code_values[j];
                const auto a = avg[nn + m];
                const double cr = static_cast<double>(c.real());
                const double ci = static_cast<double>(c.imag());
                acc_re += static_cast<double>(a.real()) * cr +
                          static_cast<double>(a.imag()) * ci;
                acc_im += static_cast<double>(a.imag()) * cr -
                          static_cast<double>(a.real()) * ci;
            }
            bufs.raw_taps[nn] = std::complex<float>(
                static_cast<float>(acc_re / energy),
                static_cast<float>(acc_im / energy));
        }
    }

    size_t peak_tap = 0;
    float peak_norm2 = -1.0f;
    double nrm2 = 0.0;
    for (size_t nn = 0; nn < tap_count; ++nn) {
        const float re = bufs.raw_taps[nn].real();
        const float im = bufs.raw_taps[nn].imag();
        const float mag2 = re * re + im * im;
        nrm2 += static_cast<double>(mag2);
        if (mag2 > peak_norm2) {
            peak_norm2 = mag2;
            peak_tap = nn;
        }
    }

    const float peak_abs = (peak_norm2 >= 0.0f) ? std::sqrt(peak_norm2) : -1.0f;
    const float nrm = static_cast<float>(std::sqrt(nrm2));
    if (!std::isfinite(nrm) || !(nrm > 0.0f) || !std::isfinite(peak_abs)) {
        out.status = CirStatus::CirFailed;
        out.tap_count = 0;
        return false;
    }

    const float inv_n = 1.0f / (nrm + 1e-12f);
    for (size_t i = 0; i < tap_count; ++i)
        bufs.norm_taps[i] = bufs.raw_taps[i] * inv_n;

    out.status = CirStatus::Ok;
    out.tap_count = tap_count;
    out.peak_tap = peak_tap;
    out.peak_abs = peak_abs;
    out.raw_l2_norm = nrm;
    return true;
}

} // namespace

bool estimate_sync_cir_buffers(const std::complex<float>* rx,
                               size_t n,
                               const SyncCirRequest& req,
                               const SyncCirCodeView& code,
                               SyncCirBuffers& bufs,
                               SyncCirOutput& out)
{
    out = SyncCirOutput{};
    out.pre = req.pre;
    out.post = req.post;

    if (!rx || n == 0 || req.cir_axis_origin < 0 ||
        !(req.samples_per_symbol > 0.0) || !std::isfinite(req.samples_per_symbol) ||
        code.sampled_code_len == 0 || !code.active_code_indices ||
        !code.active_code_values || code.active_count == 0 ||
        !(code.code_energy > 0.0f) || !std::isfinite(code.code_energy) ||
        !bufs.raw_taps || !bufs.norm_taps) {
        return false;
    }

    if (req.post > std::numeric_limits<size_t>::max() - req.pre)
        return false;
    const size_t tap_count = req.pre + req.post;
    if (tap_count == 0 ||
        tap_count > bufs.raw_cap ||
        tap_count > bufs.norm_cap) {
        return false;
    }

    const size_t code_len = code.sampled_code_len;
    if (code_len > std::numeric_limits<size_t>::max() - (tap_count - 1))
        return false;
    const size_t wlen = code_len + tap_count - 1;

    int64_t n64 = 0;
    int64_t pre64 = 0;
    int64_t wlen64 = 0;
    int64_t last_ok = 0;
    if (!sensing::radar_i64_from_size(n, n64) ||
        !sensing::radar_i64_from_size(req.pre, pre64) ||
        !sensing::radar_i64_from_size(wlen, wlen64) ||
        !sensing::radar_i64_sub(n64, wlen64, last_ok)) {
        return false;
    }

    const bool use_cfo = (req.cfo_hz != 0.0) && std::isfinite(req.cfo_hz) &&
                         (req.sample_rate_hz > 0.0) && std::isfinite(req.sample_rate_hz);
    constexpr double kTwoPi = 6.283185307179586476925286766559;
    const double w = use_cfo ? (kTwoPi * req.cfo_hz / req.sample_rate_hz) : 0.0;

    const bool exact_integer_period =
        (std::floor(req.samples_per_symbol) == req.samples_per_symbol);
    const int64_t int_period = exact_integer_period
        ? static_cast<int64_t>(req.samples_per_symbol)
        : 0;

    auto compute_lo = [&](size_t k, int64_t& lo_out) -> bool {
        int64_t offset = 0;
        if (exact_integer_period) {
            int64_t k64 = 0;
            if (!sensing::radar_i64_from_size(k, k64) ||
                !sensing::radar_i64_mul(k64, int_period, offset))
                return false;
        } else {
            const double d = static_cast<double>(k) * req.samples_per_symbol;
            if (!std::isfinite(d) || d > 9.0e18)
                return false;
            offset = static_cast<int64_t>(std::llround(d));
        }
        int64_t rs = 0;
        if (!sensing::radar_i64_add(req.cir_axis_origin, offset, rs) ||
            !sensing::radar_i64_sub(rs, pre64, lo_out))
            return false;
        return true;
    };

    if (req.single_repetition) {
        if (req.repetition_index >= req.total_repetitions)
            return false;
        int64_t lo = 0;
        if (!compute_lo(req.repetition_index, lo) || lo < 0 || lo > last_ok) {
            out.status = CirStatus::CirFailed;
            return false;
        }
        const std::complex<float>* src = rx + static_cast<size_t>(lo);
        if (use_cfo) {
            if (!bufs.avg || wlen > bufs.avg_cap)
                return false;
#ifdef UWB_PHY_HRP_HAVE_RX_SIMD
            constexpr size_t kRotChunk = 1024;
            std::array<std::complex<float>, kRotChunk> rot_buf{};
            const size_t ramp_n = std::min(wlen, kRotChunk);
            openuwb::hrp::rx::rxopt::build_rotation_ramp(w, ramp_n, rot_buf.data());
            for (size_t b0 = 0; b0 < wlen; b0 += kRotChunk) {
                const size_t cnt = std::min(kRotChunk, wlen - b0);
                std::memcpy(bufs.avg + b0, src + b0, cnt * sizeof(std::complex<float>));
                openuwb::hrp::rx::rxopt::vector_mul_complex(bufs.avg + b0, rot_buf.data(), cnt);
                const double ph0 = -w * static_cast<double>(lo + static_cast<int64_t>(b0));
                const std::complex<float> anchor(
                    static_cast<float>(std::cos(ph0)),
                    static_cast<float>(std::sin(ph0)));
                for (size_t i = 0; i < cnt; ++i) {
                    bufs.avg[b0 + i] *= anchor;
                }
            }
#else
            for (size_t m = 0; m < wlen; ++m) {
                const double ph = -w * static_cast<double>(lo + static_cast<int64_t>(m));
                const std::complex<float> rot(
                    static_cast<float>(std::cos(ph)),
                    static_cast<float>(std::sin(ph)));
                bufs.avg[m] = src[m] * rot;
            }
#endif
            src = bufs.avg;
        }
        if (!sparse_correlate_and_normalize(src, code, tap_count, bufs, out))
            return false;
        out.valid_repetitions = 1;
        out.first_repetition = req.repetition_index;
        return true;
    }

    if (!bufs.avg || wlen > bufs.avg_cap)
        return false;
    if (req.skip_initial >= req.total_repetitions || req.max_repetitions == 0)
        return false;

    const size_t count =
        std::min(req.max_repetitions, req.total_repetitions - req.skip_initial);
    std::fill(bufs.avg, bufs.avg + wlen, std::complex<float>(0.0f, 0.0f));

    size_t valid = 0;
    for (size_t k = req.skip_initial; k < req.skip_initial + count; ++k) {
        int64_t lo = 0;
        if (!compute_lo(k, lo))
            return false;
        if (lo < 0 || lo > last_ok)
            continue;
        const std::complex<float>* src = rx + static_cast<size_t>(lo);
        if (use_cfo) {
            const double ph = -w * static_cast<double>(lo);
            const std::complex<float> alpha(
                static_cast<float>(std::cos(ph)),
                static_cast<float>(std::sin(ph)));
#ifdef UWB_PHY_HRP_HAVE_RX_SIMD
            openuwb::hrp::rx::rxopt::vector_accumulate_scaled_complex(bufs.avg, src, alpha, wlen);
#else
            for (size_t m = 0; m < wlen; ++m)
                bufs.avg[m] += src[m] * alpha;
#endif
        } else {
#ifdef UWB_PHY_HRP_HAVE_RX_SIMD
            openuwb::hrp::rx::rxopt::vector_accumulate_complex(bufs.avg, src, wlen);
#else
            for (size_t m = 0; m < wlen; ++m)
                bufs.avg[m] += src[m];
#endif
        }
        ++valid;
    }

    if (valid == 0) {
        out.status = CirStatus::CirFailed;
        return false;
    }

    const float inv_valid = 1.0f / static_cast<float>(valid);
    if (use_cfo) {
#ifdef UWB_PHY_HRP_HAVE_RX_SIMD
        constexpr size_t kRotChunk = 1024;
        std::array<std::complex<float>, kRotChunk> rot_buf{};
        const size_t ramp_n = std::min(wlen, kRotChunk);
        openuwb::hrp::rx::rxopt::build_rotation_ramp(w, ramp_n, rot_buf.data());
        for (size_t b0 = 0; b0 < wlen; b0 += kRotChunk) {
            const size_t cnt = std::min(kRotChunk, wlen - b0);
            openuwb::hrp::rx::rxopt::vector_mul_complex(bufs.avg + b0, rot_buf.data(), cnt);
            if (b0 == 0) {
                openuwb::hrp::rx::rxopt::vector_scale_complex(bufs.avg, inv_valid, cnt);
            } else {
                const double ph0 = -w * static_cast<double>(b0);
                const std::complex<float> anchor(
                    static_cast<float>(std::cos(ph0)) * inv_valid,
                    static_cast<float>(std::sin(ph0)) * inv_valid);
                for (size_t i = 0; i < cnt; ++i) {
                    bufs.avg[b0 + i] *= anchor;
                }
            }
        }
#else
        for (size_t m = 0; m < wlen; ++m) {
            const double ph = -w * static_cast<double>(m);
            const std::complex<float> rot(
                static_cast<float>(std::cos(ph)) * inv_valid,
                static_cast<float>(std::sin(ph)) * inv_valid);
            bufs.avg[m] *= rot;
        }
#endif
    } else {
#ifdef UWB_PHY_HRP_HAVE_RX_SIMD
        openuwb::hrp::rx::rxopt::vector_scale_complex(bufs.avg, inv_valid, wlen);
#else
        for (size_t m = 0; m < wlen; ++m)
            bufs.avg[m] *= inv_valid;
#endif
    }

    if (!sparse_correlate_and_normalize(bufs.avg, code, tap_count, bufs, out))
        return false;

    out.valid_repetitions = valid;
    out.first_repetition = req.skip_initial;
    return true;
}

bool estimate_sync_cir(const std::complex<float>* rx,
                       size_t n,
                       const SyncCirRequest& req,
                       const PreparedSyncCode& code,
                       SyncCirScratch& scratch,
                       SyncCirOutput& out)
{
    SyncCirCodeView cview;
    cview.sampled_code_len = code.sampled_code.size();
    cview.active_code_indices = code.active_code_indices.data();
    cview.active_code_values = code.active_code_values.data();
    cview.active_count = code.active_code_indices.size();
    cview.code_energy = code.code_energy;

    SyncCirBuffers bufs;
    bufs.avg = scratch.avg.data();
    bufs.avg_cap = scratch.avg.size();
    bufs.raw_taps = scratch.raw_taps.data();
    bufs.raw_cap = scratch.raw_taps.size();
    bufs.norm_taps = scratch.norm_taps.data();
    bufs.norm_cap = scratch.norm_taps.size();

    return estimate_sync_cir_buffers(rx, n, req, cview, bufs, out);
}

} // namespace cir
} // namespace openuwb

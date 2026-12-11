// SPDX-License-Identifier: GPL-3.0-or-later
//
// SIMD SYNC-symbol sampler for the ML CFO estimator.
//
// Samples the complex SYNC correlation on the uniform (optionally fractional)
// grid anchored at `origin_sample`:
//     t_k = origin_sample + k * period_samples,  k in [symbol_begin, symbol_end)
// so the CFO estimator never consumes the Stage-1 per-symbol argmax (whose
// multipath tap hopping injects non-physical phase steps).
//
// Every lane goes through an existing SIMD primitive -- no scalar dot product
// is written here:
//   * SparseCirTemplate    : sparse_ternary_dot_4lag() / SyncMatchedFilter;
//   * RealSyncTemplate     : real_template_dot_4lag() / ..._single();
//   * any other waveform   : openuwb::dsp::conjugate_dot() (vec_ops).
//
// Zero per-packet heap allocation: the templates and the code tables live in
// DemodWorkspace and are only rebuilt when their content key changes.
#include <openuwb/phy/hrp/rx/demodulator.h>
#include "cfo_estimator.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>

namespace openuwb::hrp::rx {

namespace {

// Template dispatch order, identical to SyncMatchedFilter::dot().
enum class SyncPath { Sparse, Real, VecDot };

// 4-tap Catmull-Rom weights for a fractional delay `d` in [0, 1); the same
// cubic as build_fractional_cir_bank():
//   w(-1) = -0.5d + d^2 - 0.5d^3
//   w( 0) =  1   - 2.5d^2 + 1.5d^3
//   w( 1) =  0.5d + 2d^2 - 1.5d^3
//   w( 2) = -0.5d^2 + 0.5d^3
// They sum to 1 and reduce to (0, 1, 0, 0) / (0, 0, 1, 0) at d = 0 / d = 1,
// so the fractional grid matches the integer grid exactly at both ends.
struct CatmullRom4 {
    float wm1 = 0.0f;
    float w0 = 1.0f;
    float w1 = 0.0f;
    float w2 = 0.0f;
};

inline CatmullRom4 catmull_rom_4(float d)
{
    const float d2 = d * d;
    const float d3 = d2 * d;
    CatmullRom4 w;
    w.wm1 = -0.5f * d + d2 - 0.5f * d3;
    w.w0 = 1.0f - 2.5f * d2 + 1.5f * d3;
    w.w1 = 0.5f * d + 2.0f * d2 - 1.5f * d3;
    w.w2 = -0.5f * d2 + 0.5f * d3;
    return w;
}

// double -> int64 conversions that cannot overflow (a wild origin/period would
// otherwise be UB, and UB here is an out-of-bounds read).
inline bool to_int64_floor(double v, int64_t& out)
{
    if (!std::isfinite(v) || v < -9.0e15 || v > 9.0e15)
        return false;
    out = static_cast<int64_t>(std::floor(v));
    return true;
}

inline bool to_int64_round(double v, int64_t& out)
{
    if (!std::isfinite(v) || v < -9.0e15 || v > 9.0e15)
        return false;
    out = static_cast<int64_t>(std::llround(v));
    return true;
}

// `base + extent <= n` without promoting either addend (no size_t overflow).
inline bool fits(size_t base, size_t extent, size_t n)
{
    return base <= n && extent <= n - base;
}

// One SYNC symbol is openuwb::hrp::kHrpSamplesPerSymbol (1016) complex samples.  Callers in
// this tree pass exactly that one-symbol waveform, but a doubled buffer (the
// template bank form) still describes one symbol, so clamp instead of failing.
inline size_t symbol_length(const std::vector<std::complex<float>>& template_wf)
{
    const size_t sym = openuwb::hrp::kHrpSamplesPerSymbol;
    const size_t len = template_wf.size();
    return len > sym ? sym : len;
}

} // namespace

size_t sample_sync_symbols_simd(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    int64_t origin_sample,
    size_t symbol_begin,
    size_t symbol_end,
    double period_samples,
    bool use_fractional_interp,
    DemodWorkspace& workspace,
    std::complex<float>* out_z,
    size_t* out_first_symbol,
    const WorkSampleProvider* provider)
{
    // The output is always the contiguous suffix of the requested range that
    // starts at `symbol_begin`: leading out-of-window symbols are NOT skipped
    // (that would change the phase origin of the estimator), the first
    // unsamplable symbol simply ends the run.
    if (out_first_symbol)
        *out_first_symbol = symbol_begin;

    if (!rx || !out_z || n == 0 || template_wf.empty())
        return 0;
    if (symbol_end <= symbol_begin || !std::isfinite(period_samples) ||
        period_samples <= 0.0)
        return 0;

    const size_t L = symbol_length(template_wf);
    if (L == 0 || L > n)
        return 0;

    // --- Template caches (never allocate once warm) -------------------------
    // The full-symbol sparse template is only meaningful for the
    // 2 * openuwb::hrp::kHrpChipsPerSymbol (1016) HRP waveform.
    const SparseCirTemplate* sparse =
        detail::prepare_sparse_sync_template(profile, L, workspace);

    const RealSyncTemplate& real_tmpl = workspace.real_sync_template;
    SyncPath path = SyncPath::VecDot;
    if (sparse) {
        path = SyncPath::Sparse;
    } else {
        // Only the dense path needs the real-tap duplicate.
        ensure_real_sync_template(template_wf, workspace.real_sync_template);
        if (real_tmpl.is_real && real_tmpl.taps_dup.size() >= 2 * L)
            path = SyncPath::Real;
    }

    const SyncMatchedFilter mf(
        template_wf.data(), L,
        path == SyncPath::Real ? real_tmpl.taps_dup.data() : nullptr,
        path == SyncPath::Sparse ? sparse : nullptr,
        /*complex_dot=*/true);

    // Every non-interpolating kernel reads exactly L samples at lag 0.
    const size_t dot_extent = L;
    const double origin = static_cast<double>(origin_sample);
    if (provider) {
        // Include all four interpolation lags and clamp before converting.
        const double lo = std::floor(origin + symbol_begin * period_samples) - 1;
        const double hi = std::ceil(origin + (symbol_end - 1) * period_samples) + L + 3;
        provider->ensure(static_cast<size_t>(std::clamp(lo, 0.0, double(n))),
                         static_cast<size_t>(std::clamp(hi, 0.0, double(n))));
    }

    // Correlate consecutive integer lags q-1 .. q+2.  Returns false when the
    // window does not fit, which makes the caller stop the sequence instead of
    // reading out of bounds.
    auto gather_4lag = [&](size_t base, std::complex<float> z4[4]) -> bool {
        switch (path) {
        case SyncPath::Sparse:
            if (fits(base, L + 3, n)) {
                sparse_ternary_dot_4lag(rx + base, *sparse, z4);
                return true;
            }
            return false;
        case SyncPath::Real:
            if (fits(base, L + 3, n)) {
                real_template_dot_4lag(rx + base,
                                              real_tmpl.taps_dup.data(), L, z4);
                return true;
            }
            return false;
        case SyncPath::VecDot:
        default:
            if (fits(base, L + 3, n)) {
                for (size_t j = 0; j < 4; ++j)
                    z4[j] = conjugate_dot(rx + base + j,
                                                 template_wf.data(), L);
                return true;
            }
            return false;
        }
    };

    size_t produced = 0;
    for (size_t k = symbol_begin; k < symbol_end; ++k) {
        const double t = origin + static_cast<double>(k) * period_samples;
        std::complex<float> z(0.0f, 0.0f);
        bool ok = false;

        if (!use_fractional_interp) {
            int64_t pos = 0;
            if (to_int64_round(t, pos) && pos >= 0 &&
                fits(static_cast<size_t>(pos), dot_extent, n)) {
                z = mf.dot(rx + pos);
                ok = true;
            }
        } else {
            int64_t q = 0;
            if (to_int64_floor(t, q) && q >= 0 &&
                static_cast<uint64_t>(q) < static_cast<uint64_t>(n)) {
                const float d = static_cast<float>(t - std::floor(t));
                if (d < 1e-4f) {
                    // On the integer grid: no interpolation, no extra lags.
                    if (fits(static_cast<size_t>(q), dot_extent, n)) {
                        z = mf.dot(rx + q);
                        ok = true;
                    }
                } else if (q >= 1) {
                    // z(t) at lag q-1 .. q+2, then 4-tap Catmull-Rom.
                    std::complex<float> z4[4];
                    if (gather_4lag(static_cast<size_t>(q - 1), z4)) {
                        const CatmullRom4 w = catmull_rom_4(d);
                        z = w.wm1 * z4[0] + w.w0 * z4[1] + w.w1 * z4[2] +
                            w.w2 * z4[3];
                        ok = true;
                    }
                }
            }
        }

        // Contiguity contract: the first unsamplable symbol ends the run, so
        // out_z never contains a hole (the ML estimator assumes a uniform
        // grid across every sample it receives).
        if (!ok)
            break;
        out_z[produced++] = z;
    }
    return produced;
}

} // namespace openuwb::hrp::rx

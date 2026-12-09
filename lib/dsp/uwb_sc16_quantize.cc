/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/dsp/sc16_quantize.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace openuwb {
namespace dsp {

namespace {

inline int16_t clamp_round_i16(float val, size_t& saturated)
{
    const double d = static_cast<double>(val);
    if (std::isnan(d))
        return 0;
    if (d >= 32767.5) {
        ++saturated;
        return 32767;
    }
    if (d <= -32768.5) {
        ++saturated;
        return -32768;
    }
    return static_cast<int16_t>(std::llround(d));
}

} // namespace

bool quantize_cf32_to_sc16(const std::complex<float>* in,
                           size_t n,
                           float scale,
                           int16_t* out_iq,
                           Sc16QuantizeStats* stats)
{
    Sc16QuantizeStats local;
    if (stats)
        *stats = local;

    if (n == 0) {
        local.scale_used = (scale > 0.0f) ? scale : 1.0f;
        if (stats)
            *stats = local;
        return true;
    }
    if (!in || !out_iq)
        return false;
    if (!std::isfinite(scale))
        return false;

    float peak_component = 0.0f;
    float effective_scale = 1.0f;
    size_t saturated = 0;

    if (scale > 0.0f) {
        effective_scale = scale;
        for (size_t i = 0; i < n; ++i) {
            const float re = in[i].real();
            const float im = in[i].imag();
            if (!std::isfinite(re) || !std::isfinite(im)) {
                local.has_non_finite = true;
                if (stats)
                    *stats = local;
                return false;
            }
            const float are = std::fabs(re);
            const float aim = std::fabs(im);
            if (are > peak_component)
                peak_component = are;
            if (aim > peak_component)
                peak_component = aim;
            out_iq[2 * i] = clamp_round_i16(re * effective_scale, saturated);
            out_iq[2 * i + 1] = clamp_round_i16(im * effective_scale, saturated);
        }
    } else {
        for (size_t i = 0; i < n; ++i) {
            const float re = in[i].real();
            const float im = in[i].imag();
            if (!std::isfinite(re) || !std::isfinite(im)) {
                local.has_non_finite = true;
                if (stats)
                    *stats = local;
                return false;
            }
            const float are = std::fabs(re);
            const float aim = std::fabs(im);
            if (are > peak_component)
                peak_component = are;
            if (aim > peak_component)
                peak_component = aim;
        }

        effective_scale =
            (peak_component > 0.0f) ? (32767.0f * 0.99f / peak_component) : 1.0f;
        if (!std::isfinite(effective_scale) || effective_scale <= 0.0f)
            return false;

        for (size_t i = 0; i < n; ++i) {
            out_iq[2 * i] = clamp_round_i16(in[i].real() * effective_scale, saturated);
            out_iq[2 * i + 1] = clamp_round_i16(in[i].imag() * effective_scale, saturated);
        }
    }

    local.samples = n;
    local.saturated = saturated;
    local.peak_abs = peak_component;
    local.scale_used = effective_scale;
    if (stats)
        *stats = local;
    return true;
}

bool quantize_cf32_to_sc16(const std::complex<float>* in,
                           size_t n,
                           float scale,
                           std::complex<int16_t>* out,
                           Sc16QuantizeStats* stats)
{
    static_assert(sizeof(std::complex<int16_t>) == 2 * sizeof(int16_t),
                  "std::complex<int16_t> must be tightly packed");
    return quantize_cf32_to_sc16(
        in, n, scale, reinterpret_cast<int16_t*>(out), stats);
}

} // namespace dsp
} // namespace openuwb

// SPDX-License-Identifier: GPL-3.0-or-later
#include "packet_snr.h"

#include <openuwb/dsp/matched_filter.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/phy/hrp/rx/demodulator.h>

#include <algorithm>
#include <cmath>

namespace openuwb::hrp::rx {
namespace {

constexpr size_t kNoiseGuard = 64;    // skip filter transient / timing jitter
constexpr size_t kNoiseMaxLen = 2048; // cap: avoids extra provider tiles
constexpr size_t kNoiseMinLen = 256;
constexpr size_t kSignalSymbols = 16; // first SYNC symbols of the preamble

double symbol_period(double measured_period)
{
    if (std::isfinite(measured_period) && measured_period > 0.0)
        return measured_period;
    return static_cast<double>(kHrpSamplesPerSymbol);
}

} // namespace

PacketSnrEstimate estimate_snr_time_domain(
    const std::complex<float>* rx, size_t n, int64_t preamble_start_sample,
    double measured_period, const WorkSampleProvider* provider)
{
    PacketSnrEstimate out;
    if (!rx || n == 0 || preamble_start_sample < 0)
        return out;
    const size_t p0 = static_cast<size_t>(preamble_start_sample);
    if (p0 >= n)
        return out;

    const size_t noise_hi = (p0 > kNoiseGuard) ? (p0 - kNoiseGuard) : 0;
    if (noise_hi < kNoiseMinLen)
        return out;
    const size_t noise_len = std::min(noise_hi, kNoiseMaxLen);
    const size_t noise_lo = noise_hi - noise_len;

    const double period = symbol_period(measured_period);
    const size_t symbol = static_cast<size_t>(std::llround(period));
    if (symbol == 0 || n - p0 < symbol)
        return out;
    const size_t sig_len = std::min(n - p0, kSignalSymbols * symbol);

    if (provider) {
        provider->ensure(noise_lo, noise_hi);
        provider->ensure(p0, p0 + sig_len);
    }
    const double p_noise = static_cast<double>(
        openuwb::dsp::sample_power_sum(rx + noise_lo, noise_len)) /
        static_cast<double>(noise_len);
    const double p_total = static_cast<double>(
        openuwb::dsp::sample_power_sum(rx + p0, sig_len)) /
        static_cast<double>(sig_len);
    if (!std::isfinite(p_noise) || !std::isfinite(p_total) ||
        !(p_noise > 0.0))
        return out;
    out.noise = p_noise;
    out.excess = p_total - p_noise;
    if (!(out.excess > 0.0))
        return out;

    const double snr_db = 10.0 * std::log10((p_total - p_noise) / p_noise);
    if (!std::isfinite(snr_db))
        return out;
    out.valid = true;
    out.snr_db = static_cast<float>(snr_db);
    return out;
}

PacketSnrEstimate estimate_snr_from_cir(const CirResult& cir,
                                        double measured_period)
{
    PacketSnrEstimate out;
    const size_t count = cir.cir_raw_taps.size();
    if (!cir.ok || count == 0 || count > kMaxTapCount || cir.valid_repetitions == 0 ||
        cir.peak_tap >= count)
        return out;

    double power[kMaxTapCount];
    for (size_t q = 0; q < count; ++q) {
        power[q] = static_cast<double>(std::norm(cir.cir_raw_taps[q]));
        if (!std::isfinite(power[q]))
            return out;
    }

    // Quiet-tap noise floor, mirroring cir_noise_power() in cir_estimator.cc.
    double sigma2 = 0.0;
    const size_t pre_end = std::min({cir.peak_tap, cir.pre_samples, count});
    if (pre_end >= 6) {
        const size_t quiet = pre_end - 2;
        double sum = 0.0;
        for (size_t q = 0; q < quiet; ++q)
            sum += power[q];
        sigma2 = sum / static_cast<double>(quiet);
    } else {
        const size_t weakest = std::min(count, std::max<size_t>(4, count / 4));
        double sorted[kMaxTapCount];
        std::copy_n(power, count, sorted);
        if (weakest < count)
            std::nth_element(sorted, sorted + weakest, sorted + count);
        double sum = 0.0;
        for (size_t q = 0; q < weakest; ++q)
            sum += sorted[q];
        sigma2 = sum / static_cast<double>(weakest);
    }
    if (!std::isfinite(sigma2) || !(sigma2 > 0.0))
        return out;

    // Signal energy: taps at least 4x the floor, floor-subtracted.  Keeps
    // pure-noise taps from biasing the sum upward; if none qualifies, fall
    // back to the peak tap alone.
    double energy = 0.0;
    bool any = false;
    for (size_t q = 0; q < count; ++q) {
        if (power[q] >= 4.0 * sigma2) {
            energy += power[q] - sigma2;
            any = true;
        }
    }
    if (!any)
        energy = std::max(power[cir.peak_tap] - sigma2, 0.0);
    if (!std::isfinite(energy) || !(energy > 0.0))
        return out;

    const double ratio = energy /
        (static_cast<double>(cir.valid_repetitions) *
         symbol_period(measured_period) * sigma2);
    if (!std::isfinite(ratio) || !(ratio > 0.0))
        return out;
    const double snr_db = 10.0 * std::log10(ratio);
    if (!std::isfinite(snr_db))
        return out;
    out.valid = true;
    out.snr_db = static_cast<float>(snr_db);
    return out;
}

void estimate_packet_snr(DemodResult& res, const std::complex<float>* rx,
                         size_t n, const WorkSampleProvider* provider)
{
    if (res.snr_valid && std::isfinite(res.snr_db))
        return;
    if (res.timing.ok && res.snr_td_noise == 0.0) {
        const PacketSnrEstimate td = estimate_snr_time_domain(
            rx, n, res.timing.preamble_start_sample,
            res.timing.measured_period, provider);
        res.snr_td_noise = td.noise;
        res.snr_td_excess = td.excess;
        if (td.valid) {
            res.snr_db = td.snr_db;
            res.snr_valid = true;
            return;
        }
    }
    const PacketSnrEstimate cir_snr =
        estimate_snr_from_cir(res.cir, res.timing.measured_period);
    if (cir_snr.valid) {
        res.snr_from_cir = true;
        res.snr_db = cir_snr.snr_db;
        res.snr_valid = true;
    }
}

} // namespace openuwb::hrp::rx

// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/rx/demod_result.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace openuwb::hrp::rx {

struct WorkSampleProvider;

// Diagnostic-only per-packet work-domain SNR estimate.  The estimate is
// read-only with respect to demodulation: it never feeds back into any
// timing/CFO/SFD/CIR/PHR/payload decision.
struct PacketSnrEstimate {
    bool valid = false;
    double excess = 0.0;
    double noise = 0.0;
    float snr_db = std::numeric_limits<float>::quiet_NaN();
};

// Primary path: time-domain preamble power vs the quiet window ahead of the
// preamble.  `preamble_start_sample` is window-relative (inside rx[0..n)).
// When a provider is given, both windows are materialized via ensure()
// before they are read.  Returns an invalid estimate when the quiet window
// is shorter than 256 samples, the signal window holds less than one SYNC
// symbol, or the powers are non-finite / non-positive / Ptot <= Pn.
// Zero heap allocation; ~18k cf32 samples through sample_power_sum.
PacketSnrEstimate estimate_snr_time_domain(
    const std::complex<float>* rx, size_t n, int64_t preamble_start_sample,
    double measured_period, const WorkSampleProvider* provider = nullptr);

// Low-SNR fallback from the averaged CIR: signal energy above the quiet-tap
// noise floor (same floor recipe as cir_estimator's cir_noise_power),
// normalised by repetitions * symbol length * floor.  Approximate by
// construction (pulse/code scaling cancels only to first order); used only
// when the time-domain path cannot produce a value.
PacketSnrEstimate estimate_snr_from_cir(const CirResult& cir,
                                        double measured_period);

// Fill res.snr_db / res.snr_valid if not already valid: time-domain path
// first, CIR fallback second.  Safe to call repeatedly and at any stage
// whose inputs (timing / cir) are ready; retains signed TD power for pooling
// even when only the CIR can supply a per-packet dB value.
void estimate_packet_snr(DemodResult& res, const std::complex<float>* rx,
                         size_t n, const WorkSampleProvider* provider = nullptr);

} // namespace openuwb::hrp::rx

// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/phy/hrp/rx/detail/stage_aggregate.h>
#include <openuwb/phy/hrp/rx/detail/stage_cir_cmf.h>
#include <openuwb/phy/hrp/rx/detail/execution_plan.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>
#include "demodulator_internal.h"
// Stage C1 split of demodulator.cc (zero semantic change): see demodulator_internal.h.

namespace openuwb::hrp::rx::demodulator_detail {

// Diagnostic-only segmented FIR replay.  It is intentionally outside the
// lap/add_elapsed parents and only runs when the explicit diagnostic
// profile flag is set; formal timing runs leave it off.
void maybe_diagnose_fir(
    const openuwb::hrp::rx::DemodConfig& profile,
    size_t n,
    DemodScratch& scratch,
    DemodResult& res)
{
    if (!scratch.diagnose_fir_segments)
        return;
    if (!(res.cir.ok && res.ns_sfd.ok && res.phr.ok && res.payload.ok))
        return;
    const size_t tap_count = res.cir.cir_filter_taps.size();
    if (tap_count == 0 || tap_count > 64 || res.cir.soft_chip_count == 0)
        return;
    const int64_t chip_start =
        res.timing.preamble_start_sample + static_cast<int64_t>(tap_count) -
        static_cast<int64_t>(profile.cir.pre_samples) - 1;
    if (chip_start < 0)
        return;
    size_t payload_symbols = 0;
    if (res.phr.psdu_length > 0) {
        const size_t psdu_bits =
            static_cast<size_t>(res.phr.psdu_length) * 8;
        const size_t num_blocks = (psdu_bits + 329) / 330;
        payload_symbols = psdu_bits + 48 * num_blocks;
    }
    detail::SoftFirSegments segments;
    if (!detail::diagnose_softchip_fir_segments(
            scratch.derotated.data(), n, res.cir.cir_filter_taps.data(),
            tap_count, chip_start, res.cir.soft_chip_count,
            res.cir.samples_per_chip, res.ns_sfd, res.phr,
            payload_symbols, scratch.corr, segments))
        return;
    res.diag_fir_valid = 1;
    res.diag_fir_preamble_us = segments.preamble_us;
    res.diag_fir_sfd_us = segments.sfd_us;
    res.diag_fir_phr_us = segments.phr_us;
    res.diag_fir_payload_us = segments.payload_us;
    res.diag_fir_extra_us = segments.extra_us;
    res.diag_fir_preamble_chips = static_cast<uint32_t>(
        segments.preamble_chips);
    res.diag_fir_sfd_chips = static_cast<uint32_t>(segments.sfd_chips);
    res.diag_fir_phr_chips = static_cast<uint32_t>(segments.phr_chips);
    res.diag_fir_payload_chips = static_cast<uint32_t>(
        segments.payload_chips);
    res.diag_fir_extra_chips = static_cast<uint32_t>(segments.extra_chips);
}

} // namespace openuwb::hrp::rx::demodulator_detail

// SPDX-License-Identifier: GPL-3.0-or-later
// Live packet processing with range materialization for the SIC-off path.
// SIC uses the whole work window and commits any cancellation in place.

#include <openuwb/runtime/rx/rx_burst_processor.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace openuwb::runtime::rx {
namespace {

template<class Resampler>
struct WorkRanges {
    using Clock = std::chrono::steady_clock;
    struct Range { size_t lo, hi; };

    Resampler& rs;
    const std::complex<int16_t>* iq;
    size_t count;
    std::complex<float>* out;
    size_t length;
    size_t group;
    // One spare slot lets a new interval participate in the gap selection.
    std::array<Range, 9> covered{};
    size_t used = 0;
    size_t produced = 0;
    Clock::duration elapsed{};

    void materialize(size_t lo, size_t hi) noexcept
    {
        if (lo >= hi)
            return;
        const auto start = Clock::now();
        produced += std::visit([&](auto& core) {
            return core.process_range_sc16(iq, count, 1.f / 32768, out, length, lo, hi);
        }, rs);
        elapsed += Clock::now() - start;
    }

    void ensure(size_t lo, size_t hi) noexcept
    {
        hi = std::min(hi, length);
        if (lo >= hi)
            return;
        lo -= lo % group;
        if (hi % group)
            hi += std::min(group - hi % group, length - hi);
        size_t first = 0;
        while (first < used && covered[first].hi < lo)
            ++first;
        if (first < used && covered[first].lo <= lo && covered[first].hi >= hi)
            return;

        size_t pos = lo;
        size_t last = first;
        while (last < used && covered[last].lo <= hi) {
            materialize(pos, covered[last].lo);
            pos = std::max(pos, covered[last].hi);
            ++last;
        }
        materialize(pos, hi);

        if (last == first) {
            std::move_backward(covered.begin() + first, covered.begin() + used,
                               covered.begin() + used + 1);
            covered[first] = {lo, hi};
            ++used;
        } else {
            covered[first] = {std::min(lo, covered[first].lo), std::max(hi, pos)};
            std::move(covered.begin() + last, covered.begin() + used,
                      covered.begin() + first + 1);
            used -= last - first - 1;
        }

        if (used == covered.size()) {
            size_t nearest = 0;
            for (size_t i = 1; i + 1 < used; ++i) {
                if (covered[i + 1].lo - covered[i].hi <
                    covered[nearest + 1].lo - covered[nearest].hi)
                    nearest = i;
            }
            // A merged interval must contain real samples throughout.
            materialize(covered[nearest].hi, covered[nearest + 1].lo);
            covered[nearest].hi = covered[nearest + 1].hi;
            std::move(covered.begin() + nearest + 2, covered.begin() + used,
                      covered.begin() + nearest + 1);
            --used;
        }
    }
};

} // namespace

RxBurstProcessor::RxBurstProcessor(const std::vector<float>& taps,
                                 const std::vector<std::complex<float>>& tmpl,
                                 size_t max_native_samples,
                                 PacketSicOptions sic)
    : rs_(std::in_place_type<dsp::RationalResampler65_48Core>, taps),
      legacy_delay_(hrp::rx_delay_65x(taps.size())), template_(tmpl),
      work_(std::get<dsp::RationalResampler65_48Core>(rs_).expected_output_length(max_native_samples)),
      sic_(std::move(sic)) {
    auto& resampler = std::get<dsp::RationalResampler65_48Core>(rs_);
    resampler.set_kernel("transposed");
    resample_group_size_ = resampler.range_output_group_size();
    scratch_.reserve(work_.size());
    if (sic_.enabled) {
        // Buffer sizing is owned by the processor: the caller only
        // supplies the PHY/policy.  Prepare once here, never on the hot
        // path.
        if (sic_.config.max_window_samples == 0)
            sic_.config.max_window_samples = work_.size();
        if (sic_.config.max_packet_samples == 0)
            sic_.config.max_packet_samples = work_.size();
        // Blind acquisition: center the coarse search on the window and
        // let its margin cover the whole buffer.  The interferer position
        // is not known in a live target window, so a zero/zero ROI must
        // not mean "search nowhere".
        if (sic_.config.roi_hi <= sic_.config.roi_lo) {
            sic_.config.roi_lo = 0;
            sic_.config.roi_hi =
                static_cast<int64_t>(sic_.config.max_window_samples);
        }
        if (sic_.config.sub_roi_hi <= 0)
            sic_.config.sub_roi_hi =
                static_cast<int64_t>(sic_.config.max_window_samples);
        std::string err;
        if (!sic::prepare_sic_unified(sic_.config, sic_.templates,
                                      sic_scratch_, &err)) {
            throw std::runtime_error("SIC initialization failed: " + err);
        }
        sic_prepared_ = true;
    }
}

RxBurstProcessor::RxBurstProcessor(const std::vector<float>& stage1_taps,
                                   const std::vector<float>& stage2_taps,
                                   const std::vector<std::complex<float>>& tmpl,
                                   size_t max_native_samples)
    : rs_(std::in_place_type<dsp::Resampler1250To998p4>, stage1_taps, stage2_taps,
          max_native_samples),
      max_native_samples_1250_(max_native_samples), template_(tmpl)
{
    const auto& resampler = std::get<dsp::Resampler1250To998p4>(rs_);
    work_.resize(resampler.expected_output_length(max_native_samples));
    resample_group_size_ = resampler.range_output_group_size();
    scratch_.reserve(work_.size());
}

double RxBurstProcessor::work_from_native(double n) const noexcept
{
    if (auto* resampler = std::get_if<dsp::Resampler1250To998p4>(&rs_))
        return resampler->work_from_native(n);
    return hrp::rx_work_from_native_65_48(n, legacy_delay_);
}

double RxBurstProcessor::native_from_work(double w) const noexcept
{
    if (auto* resampler = std::get_if<dsp::Resampler1250To998p4>(&rs_))
        return resampler->native_from_work(w);
    return (w * 48 - legacy_delay_) / 65;
}

PacketProcessingResult RxBurstProcessor::process(
    const PacketRequest& request, const std::complex<int16_t>* iq, size_t count,
    const openuwb::hrp::rx::DemodConfig& profile, bool auto_cir,
    bool materialize_full_window) {
    using namespace openuwb::hrp::rx;
    if (std::holds_alternative<dsp::Resampler1250To998p4>(rs_) &&
        count > max_native_samples_1250_)
        throw std::length_error("1250 MS/s RX window exceeds configured capacity");

    const auto start = std::chrono::steady_clock::now();
    PacketProcessingResult out;
    const size_t expected = std::visit([count](const auto& rs) {
        return rs.expected_output_length(count);
    }, rs_);
    const bool eager = sic_prepared_ || materialize_full_window || expected > work_.size();
    size_t made = expected;
    if (eager) {
        made = std::visit([&](auto& rs) -> size_t {
            if constexpr (std::is_same_v<std::decay_t<decltype(rs)>, dsp::Resampler1250To998p4>) {
                return rs.process_range_sc16(iq, count, 1.f / 32768, work_.data(),
                                             work_.size(), 0, expected);
            } else {
                return dsp::resample_sc16_window(rs, iq, count, 1.f / 32768, work_);
            }
        }, rs_);
    }
    WorkRanges<Resampler> ranges{rs_, iq, count, work_.data(), made, resample_group_size_};
    const WorkSampleProvider provider{
        [](void* ctx, size_t lo, size_t hi) noexcept {
            static_cast<WorkRanges<Resampler>*>(ctx)->ensure(lo, hi);
        }, &ranges};
    const WorkSampleProvider* samples = eager ? nullptr : &provider;
    out.resample_end = eager ? std::chrono::steady_clock::now() : start;
    out.sic_end = out.resample_end;
    const std::complex<float>* demod_in = work_.data();

    // Fail-open is the contract: the unmodified work window is demodulated
    // unless SIC both succeeded AND reached L1/L2 with a committed
    // transaction.  A failed/L0 SIC never replaces the target samples.
    if (sic_prepared_ && made > 0) {
        out.sic_executed = true;
        // ROI bounds are window-relative and the prepared buffers are sized
        // for the largest window.  Clamp the per-call copy to the samples
        // actually produced: the reconstruction transaction rejects a
        // sub-ROI that reaches past `made`, and a centered ROI whose high
        // edge is inside the window keeps the Ipatov acquisition scan
        // bounded to real data.  The copy is a flat struct (no heap).
        sic::SicUnifiedConfig call_cfg = sic_.config;
        call_cfg.roi_lo = std::max<int64_t>(
            0, std::min<int64_t>(call_cfg.roi_lo,
                                 static_cast<int64_t>(made)));
        call_cfg.roi_hi = std::min<int64_t>(
            static_cast<int64_t>(made), call_cfg.roi_hi);
        if (call_cfg.roi_hi <= call_cfg.roi_lo) {
            call_cfg.roi_lo = 0;
            call_cfg.roi_hi = static_cast<int64_t>(made);
        }
        call_cfg.sub_roi_lo = std::max<int64_t>(
            0, std::min<int64_t>(call_cfg.sub_roi_lo,
                                 static_cast<int64_t>(made)));
        call_cfg.sub_roi_hi = std::min<int64_t>(
            static_cast<int64_t>(made), call_cfg.sub_roi_hi);
        if (call_cfg.sub_roi_hi <= call_cfg.sub_roi_lo) {
            call_cfg.sub_roi_lo = 0;
            call_cfg.sub_roi_hi = static_cast<int64_t>(made);
        }
        call_cfg.observed_end_sample = 0;
        sic::SicUnifiedResult sic_result;
        // In-place cancellation: SIC writes its cleaned window straight into
        // work_, so no per-worker ~4 MB sic_out_ copy buffer is needed and the
        // demodulated buffer is always work_.data() (L0/failure leaves work_
        // byte-untouched, committed L1/L2 holds y - i_hat).
        sic_result.out = work_.data();
        // The live path consumes `out` only on committed L1/L2.  Skipping
        // the L0/failure full-window copy and the unused i_hat zero-fill
        // removes ~0.58 ms/candidate of pure memory traffic on the common
        // no-interferer path.
        sic_result.copy_out_on_bypass = false;
        sic_result.i_hat = nullptr;
        out.sic_ok = sic::sic_process_unified(
            work_.data(), made, sic_.templates, call_cfg,
            sic_scratch_, sic_result);
        out.sic_end = std::chrono::steady_clock::now();
        out.sic_committed = out.sic_ok && sic_result.committed;
        out.sic_level = sic_result.level;
        out.sic_reason = sic_result.reason ? sic_result.reason : "";
        out.sic_suppression_db = sic_result.suppression_db;
        // demod_in stays work_.data(): SIC is in place, and a failed/L0
        // transaction never modifies it (fail-open).
    }

    out.decoded = demodulate_burst(demod_in, made, profile,
        request.id, request.predicted_rel_work, 0, template_, scratch_, &diag_, samples);
    out.diagnostics = &diag_;
    out.retried = should_retry_full_cir(out.decoded, profile, auto_cir);
    out.demod_end = std::chrono::steady_clock::now();
    const auto first_resampling = ranges.elapsed;
    if (out.retried && out.decoded.cfo.ok && out.decoded.cir.ok) {
        auto full = profile;
        full.cir.soft_chip_mode = openuwb::hrp::rx::CirSoftChipMode::Full;
        out.decoded = demodulate_burst_from_cir(demod_in, made, full, 0,
            std::move(out.decoded), scratch_, &diag_, samples);
    } else {
        out.retried = false;
    }
    last_work_len_ = eager ? made : (ranges.covered[0].lo == 0 ? ranges.covered[0].hi : 0);
    out.resampled_samples = eager ? made : ranges.produced;
    if (!eager) {
        // Account for interleaved resampling exactly once, including any
        // new field requested by the retry.
        out.resample_end = start + ranges.elapsed;
        out.sic_end = out.resample_end;
        out.demod_end += ranges.elapsed - first_resampling;
    }
    out.compute_end = std::chrono::steady_clock::now();
    return out;
}

} // namespace openuwb::runtime::rx

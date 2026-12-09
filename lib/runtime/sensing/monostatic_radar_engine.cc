/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/sensing/monostatic_radar_engine.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/support/condition_variable.h>
#include <openuwb/radio/fake_trx_echo_backend.h>
#if defined(UWB_HAVE_UHD) && (UWB_HAVE_UHD)
#include <openuwb/radio/uhd_trx_echo_backend.h>
#endif
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/dsp/resample_window.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/sensing/radar_meta.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace openuwb {
namespace runtime { namespace sensing {

namespace {

/// Per-worker private DSP processor (allocation-free on process()).
class RadarBurstProcessor {
public:
    RadarBurstProcessor(const MonostaticRadarConfig& cfg,
                        const std::vector<float>& rx_taps);
    ~RadarBurstProcessor();

    bool process(const RadarBurstMeta& meta,
                 const std::complex<int16_t>* rx_sc16,
                 size_t n_native,
                 double resampler_group_delay_work,
                 RadarBurstOutput& out);

private:
    double native_rate_hz_ = 0.0;
    openuwb::sensing::RadarCirConfig radar_cfg_;
    double sc16_scale_ = 1.0 / 32768.0;
    MonostaticCirOrigin cir_origin_ = MonostaticCirOrigin::TxClock;
    bool reuse_demod_cir_ = false;
    bool require_sfd_ = false;
    bool sic_prepared_ = false;
    std::string sic_sfd_storage_;
    sic::SicUnifiedConfig sic_cfg_;
    sic::SicUnifiedTemplates sic_templates_;
    std::vector<std::complex<float>> sic_sync_tmpl_;
    std::vector<std::complex<float>> sic_preamble_tmpl_;
    sic::SicUnifiedScratch sic_scratch_;

    std::unique_ptr<openuwb::dsp::RationalResampler65_48Core> rs_65_48_;
    std::unique_ptr<openuwb::dsp::RationalResampler65_32Core> rs_65_32_;
    std::vector<std::complex<float>> work_;

    openuwb::hrp::rx::DemodConfig demod_profile_;
    std::vector<std::complex<float>> demod_tmpl_;
    openuwb::hrp::rx::DemodScratch demod_scratch_;
    cir::PreparedSyncCode sync_code_;
    cir::SyncCirScratch sync_cir_scratch_;
};

/// Bounded pre-allocated slot pool for RX burst handoff.
class RadarBurstPool {
public:
    struct Slot {
        RadarBurstMeta meta;
        uint64_t commit_seq = 0;
        std::vector<std::complex<int16_t>> rx_sc16;
        size_t count = 0;
        explicit Slot(size_t cap) : rx_sc16(cap) {}
    };

    RadarBurstPool(size_t capacity, size_t max_samples);

    bool try_acquire_free(size_t& slot_idx);
    void publish_ready(size_t slot_idx, size_t count);
    bool pop_ready(size_t& slot_idx);
    void release_free(size_t slot_idx);
    void request_stop();
    Slot& slot(size_t idx) { return slots_[idx]; }

private:
    std::mutex mutex_;
    support::ConditionVariable cv_;
    std::vector<Slot> slots_;
    std::deque<size_t> free_;
    std::deque<size_t> ready_;
    bool stopping_ = false;
};

} // namespace

std::string resolve_rx_taps_path(double native_rate_hz,
                                 const std::string& explicit_res_dir)
{
    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, native_rate_hz, support::kUhdReadbackRateRelTol);
    const std::string dir_name = cg400 ? "resampler_65_32" : "resampler_65_48";
    return openuwb::runtime::resolve_resource_file(
        { dir_name + "/taps_realtime_minorder.txt" }, explicit_res_dir);
}

namespace {

RadarBurstProcessor::RadarBurstProcessor(const MonostaticRadarConfig& cfg,
                                         const std::vector<float>& rx_taps)
    : native_rate_hz_(cfg.native_rate_hz),
      radar_cfg_(cfg.radar_cfg),
      sc16_scale_(cfg.sc16_scale),
      cir_origin_(cfg.cir_origin),
      require_sfd_(cfg.require_sfd),
      sic_cfg_(cfg.sic_cfg)
{
    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, native_rate_hz_, support::kUhdReadbackRateRelTol);
    size_t max_work = 0;
    if (cg400) {
        rs_65_32_ = std::make_unique<openuwb::dsp::RationalResampler65_32Core>(rx_taps);
        rs_65_32_->set_kernel("transposed");
        max_work = rs_65_32_->expected_output_length(cfg.rx_window_samples) + 64;
    } else {
        rs_65_48_ = std::make_unique<openuwb::dsp::RationalResampler65_48Core>(rx_taps);
        rs_65_48_->set_kernel("transposed");
        max_work = rs_65_48_->expected_output_length(cfg.rx_window_samples) + 64;
    }
    work_.resize(max_work);

    openuwb::hrp::tx::ModConfig mod_cfg;
    mod_cfg.code_index = radar_cfg_.code_index;
    mod_cfg.sync_repetitions = 1;
    mod_cfg.sfd_mode = (radar_cfg_.sfd_mode && *radar_cfg_.sfd_mode)
        ? radar_cfg_.sfd_mode
        : "4z2";
    openuwb::hrp::tx::ModScratch mod_scratch;
    mod_scratch.reserve(1, 32 * 1016);
    std::vector<std::complex<float>> prefix(32 * 1016);
    size_t prefix_n = 0;
    if (!openuwb::hrp::tx::modulate_prefix_waveform(mod_cfg, mod_scratch, prefix.data(),
                                       prefix.size(), prefix_n) ||
        prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
        throw std::runtime_error(
            "failed to synthesize SYNC template for RadarBurstProcessor");
    }
    demod_tmpl_.assign(
        prefix.begin(),
        prefix.begin() + static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
    openuwb::dsp::uwb_l2_normalize(demod_tmpl_);

    demod_profile_ = openuwb::hrp::rx::DemodConfig::RealtimeFastDefault();
    demod_profile_.frame.code_index = radar_cfg_.code_index;
    demod_profile_.frame.sync_repetitions = radar_cfg_.sync_repetitions;
    demod_profile_.frame.sfd_mode = mod_cfg.sfd_mode;
    demod_profile_.cfo.carrier_freq_hz = cfg.center_freq_hz;
    if (cir_origin_ == MonostaticCirOrigin::FirstPath && !cfg.decode_payload) {
        demod_profile_.cir.pre_samples = radar_cfg_.cir_pre;
        demod_profile_.cir.post_samples = radar_cfg_.cir_post;
        demod_profile_.decode.stop_after_sfd = false;
        demod_profile_.decode.stop_after_cir = true;
        reuse_demod_cir_ = true;
    } else if (cir_origin_ == MonostaticCirOrigin::FirstPath &&
               cfg.decode_payload &&
               radar_cfg_.cir_pre == 8 &&
               radar_cfg_.cir_post == 30) {
        demod_profile_.cir.pre_samples = 8;
        demod_profile_.cir.post_samples = 30;
        demod_profile_.decode.stop_after_sfd = false;
        demod_profile_.decode.stop_after_cir = false;
        reuse_demod_cir_ = true;
    } else {
        demod_profile_.cir.pre_samples = 8;
        demod_profile_.cir.post_samples = 30;
        demod_profile_.decode.stop_after_sfd = !cfg.decode_payload;
        demod_profile_.decode.stop_after_cir = false;
        reuse_demod_cir_ = false;
    }
    demod_profile_.cir.skip_initial_repetitions = radar_cfg_.cir_skip_initial;
    demod_profile_.cir.repetitions = radar_cfg_.cir_repetitions;
    demod_profile_.cfo.locked_zero = true;
    demod_profile_.timing.sync_strategy = openuwb::hrp::rx::SyncStrategy::Locked;
    demod_profile_.timing.locked_roi_samples = std::clamp<size_t>(
        std::max<size_t>(256, radar_cfg_.cir_post + 128), 64, 480);

    demod_scratch_.reserve(work_.size());

    if (!reuse_demod_cir_) {
        const int8_t* hrp_code = openuwb::hrp::GetPreambleCode(radar_cfg_.code_index);
        if (!hrp_code || !cir::prepare_sync_cir_code(
                             hrp_code, openuwb::hrp::kHrpIpatovLength, sync_code_)) {
            throw std::runtime_error("prepare_sync_cir_code failed in RadarBurstProcessor");
        }
        sync_cir_scratch_.reserve(
            openuwb::hrp::kHrpSamplesPerSymbol,
            std::max<size_t>(1, radar_cfg_.cir_pre + radar_cfg_.cir_post));
    }

    if (cfg.sic_enable) {
        openuwb::hrp::tx::ModConfig sic_mod;
        sic_mod.code_index = cfg.sic_code_index;
        sic_mod.sync_repetitions = 1;
        sic_mod.sfd_mode = cfg.sic_sfd_mode.empty() ? "4z2" : cfg.sic_sfd_mode.c_str();
        sic_mod.peak_amplitude = 0.8f;
        std::vector<std::complex<float>> sic_prefix(32 * 1016);
        size_t sic_prefix_n = 0;
        if (!openuwb::hrp::tx::modulate_prefix_waveform(
                sic_mod, mod_scratch, sic_prefix.data(), sic_prefix.size(), sic_prefix_n) ||
            sic_prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
            throw std::runtime_error("failed to synthesize SIC template for RadarBurstProcessor");
        }
        sic_sync_tmpl_.assign(
            sic_prefix.begin(),
            sic_prefix.begin() + static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
        const size_t sic_reps = std::max<size_t>(1, cfg.sic_sync_reps);
        sic_preamble_tmpl_.reserve(sic_reps * sic_sync_tmpl_.size());
        for (size_t r = 0; r < sic_reps; ++r) {
            sic_preamble_tmpl_.insert(
                sic_preamble_tmpl_.end(),
                sic_sync_tmpl_.begin(), sic_sync_tmpl_.end());
        }
        sic_templates_.sync = sic_sync_tmpl_.data();
        sic_templates_.sync_len = sic_sync_tmpl_.size();
        sic_templates_.preamble = sic_preamble_tmpl_.data();
        sic_templates_.preamble_len = sic_preamble_tmpl_.size();

        sic_sfd_storage_ = cfg.sic_sfd_mode.empty() ? "4z2" : cfg.sic_sfd_mode;
        openuwb::runtime::rx::apply_realtime_sic_fast_defaults(sic_cfg_);
        sic_cfg_.comm_code = cfg.sic_code_index;
        sic_cfg_.sync_reps = sic_reps;
        sic_cfg_.sfd_mode = sic_sfd_storage_.c_str();
        sic_cfg_.sample_rate = openuwb::hrp::kHrpWorkSampleRateHz;
        sic_cfg_.samples_per_symbol = openuwb::hrp::kHrpSamplesPerSymbol;
        sic_cfg_.fit_skip_reps = (sic_reps >= 64) ? 16 : 1;
        sic_cfg_.fit_reps = std::min<size_t>(sic_reps, sic_cfg_.fit_skip_reps + 64);
        sic_cfg_.allow_partial_window_clip = true;
        sic_cfg_.enable_empirical_phase_tracking =
            (sic_cfg_.backend == sic::SicEstimatorBackend::Ipatov);

        if (sic_cfg_.max_window_samples == 0)
            sic_cfg_.max_window_samples = work_.size();
        if (sic_cfg_.max_packet_samples == 0)
            sic_cfg_.max_packet_samples = work_.size();
        if (sic_cfg_.roi_hi <= sic_cfg_.roi_lo) {
            sic_cfg_.roi_lo = 0;
            sic_cfg_.roi_hi = static_cast<int64_t>(sic_cfg_.max_window_samples);
        }
        if (sic_cfg_.sub_roi_hi <= sic_cfg_.sub_roi_lo) {
            sic_cfg_.sub_roi_lo = 0;
            sic_cfg_.sub_roi_hi = static_cast<int64_t>(sic_cfg_.max_window_samples);
        }
        std::string sic_err;
        if (!sic::prepare_sic_unified(sic_cfg_, sic_templates_, sic_scratch_, &sic_err)) {
            throw std::runtime_error("SIC prepare failed in RadarBurstProcessor: " + sic_err);
        }
        sic_prepared_ = true;
    }
}

RadarBurstProcessor::~RadarBurstProcessor() = default;

bool RadarBurstProcessor::process(const RadarBurstMeta& meta,
                                  const std::complex<int16_t>* rx_sc16,
                                  size_t n_native,
                                  double resampler_group_delay_work,
                                  RadarBurstOutput& out)
{
    out.schedule_index = meta.schedule_index;
    out.demod_psdu.clear();
    out.raw_taps.clear();
    out.norm_taps.clear();
    out.sic_executed = false;
    out.sic_committed = false;
    out.sic_suppression_db = 0.0f;

    const auto t0 = std::chrono::steady_clock::now();
    size_t work_n = 0;
    if (rs_65_32_) {
        work_n = openuwb::dsp::resample_sc16_window(
            *rs_65_32_, rx_sc16, n_native, static_cast<float>(sc16_scale_), work_);
    } else {
        work_n = openuwb::dsp::resample_sc16_window(
            *rs_65_48_, rx_sc16, n_native, static_cast<float>(sc16_scale_), work_);
    }

    if (sic_prepared_ && work_n > 0) {
        out.sic_executed = true;
        sic::SicUnifiedConfig call_cfg = sic_cfg_;
        call_cfg.roi_lo = std::max<int64_t>(
            0, std::min<int64_t>(call_cfg.roi_lo, static_cast<int64_t>(work_n)));
        call_cfg.roi_hi = std::min<int64_t>(
            static_cast<int64_t>(work_n), call_cfg.roi_hi);
        if (call_cfg.roi_hi <= call_cfg.roi_lo) {
            call_cfg.roi_lo = 0;
            call_cfg.roi_hi = static_cast<int64_t>(work_n);
        }
        call_cfg.sub_roi_lo = std::max<int64_t>(
            0, std::min<int64_t>(call_cfg.sub_roi_lo, static_cast<int64_t>(work_n)));
        call_cfg.sub_roi_hi = std::min<int64_t>(
            static_cast<int64_t>(work_n), call_cfg.sub_roi_hi);
        if (call_cfg.sub_roi_hi <= call_cfg.sub_roi_lo) {
            call_cfg.sub_roi_lo = 0;
            call_cfg.sub_roi_hi = static_cast<int64_t>(work_n);
        }
        call_cfg.observed_end_sample = 0;

        sic::SicUnifiedResult sic_res;
        sic_res.out = work_.data();
        sic_res.copy_out_on_bypass = false;
        if (sic::sic_process_unified(
                work_.data(), work_n, sic_templates_, call_cfg, sic_scratch_, sic_res)) {
            out.sic_committed = sic_res.committed;
            out.sic_suppression_db = static_cast<float>(sic_res.suppression_db);
        }
    }

    const int64_t tx_rel_native =
        (meta.tx_ticks - meta.rx_ticks) + meta.sense_tx_offset_native;
    const double cal_work = meta.cal_delay_native *
        (support::kWorkRate998p4MHz / native_rate_hz_);
    const double tx_work_d = static_cast<double>(tx_rel_native) *
        (support::kWorkRate998p4MHz / native_rate_hz_) +
        resampler_group_delay_work + cal_work;
    const int64_t tx_origin_work = std::llround(tx_work_d);

    const openuwb::hrp::rx::DemodResult d_res = openuwb::hrp::rx::demodulate_burst(
        work_.data(), work_n, demod_profile_, meta.schedule_index,
        tx_origin_work, 0, demod_tmpl_, demod_scratch_);

    out.demod_status = d_res.status;
    out.demod_sfd_ok = d_res.sfd.ok;
    out.demod_fcs_pass = (d_res.payload.ok && d_res.payload.fcs_pass);
    if (out.demod_fcs_pass) {
        out.demod_psdu = d_res.payload.bytes;
    }

    cir::CirRecord rec;
    rec.source_mode = cir::CirSourceMode::MonostaticRadar;
    rec.seq_id = meta.schedule_index;
    rec.pre_samples = radar_cfg_.cir_pre;
    rec.post_samples = radar_cfg_.cir_post;
    rec.cir_axis_origin = tx_origin_work;
    rec.detected_sync_origin = d_res.timing.preamble_start_sample;
    rec.cfo_hz = 0.0;
    rec.samples_per_symbol = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
    rec.center_freq_hz = meta.center_freq_hz;
    rec.freq_offset_hz = meta.freq_offset_hz;
    rec.rx_time_ticks = meta.rx_time_ticks;
    rec.sfd_metric = d_res.sfd.metric;
    rec.jam_delay_native = meta.jam_delay_native;
    rec.jam_overlap_reps = meta.jam_overlap_reps;
    rec.sense_preamble_reps = meta.sense_preamble_reps;
    rec.jam_preamble_reps = meta.jam_preamble_reps;
    rec.overlap_side = meta.overlap_side;

    bool cir_ok = false;
    if (require_sfd_ && !d_res.sfd.ok) {
        rec.status = cir::CirStatus::SfdFailed;
    } else if (reuse_demod_cir_) {
        if (d_res.cir.ok &&
            !d_res.cir.cir_raw_taps.empty() &&
            d_res.cir.cir_raw_taps.size() == d_res.cir.cir_norm_taps.size()) {
            cir_ok = true;
            rec.status = cir::CirStatus::Ok;
            rec.cir_axis_origin = d_res.cir.cir_axis_origin;
            rec.samples_per_symbol = (d_res.timing.measured_period > 0.0)
                ? d_res.timing.measured_period
                : static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
            rec.peak_tap = d_res.cir.peak_tap;
            rec.peak_abs = (d_res.cir.peak_tap < d_res.cir.cir_raw_taps.size())
                ? std::abs(d_res.cir.cir_raw_taps[d_res.cir.peak_tap])
                : d_res.cir.cir_peak_metric;
            rec.raw_l2_norm = d_res.cir.raw_l2_norm;
            rec.valid_repetitions = d_res.cir.valid_repetitions;
            rec.first_repetition = demod_profile_.cir.skip_initial_repetitions;
            rec.repetition_index = 0xFFFF;
            rec.repetition_count = static_cast<uint16_t>(d_res.cir.valid_repetitions);
            out.raw_taps = d_res.cir.cir_raw_taps;
            out.norm_taps = d_res.cir.cir_norm_taps;
        } else if (d_res.status == openuwb::hrp::rx::DemodStatus::SfdFailed) {
            rec.status = cir::CirStatus::SfdFailed;
        } else if (d_res.status == openuwb::hrp::rx::DemodStatus::TimingFailed) {
            rec.status = cir::CirStatus::TimingFailed;
        } else {
            rec.status = cir::CirStatus::CirFailed;
        }
    } else if (cir_origin_ == MonostaticCirOrigin::FirstPath &&
               (!d_res.timing.ok || d_res.timing.preamble_start_sample < 0)) {
        rec.status = (d_res.status == openuwb::hrp::rx::DemodStatus::SfdFailed)
            ? cir::CirStatus::SfdFailed
            : cir::CirStatus::TimingFailed;
    } else {
        cir::SyncCirRequest req;
        if (cir_origin_ == MonostaticCirOrigin::FirstPath) {
            req.cir_axis_origin = d_res.timing.preamble_start_sample;
            req.samples_per_symbol = (d_res.timing.measured_period > 0.0)
                ? d_res.timing.measured_period
                : static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
            rec.cir_axis_origin = req.cir_axis_origin;
            rec.samples_per_symbol = req.samples_per_symbol;
        } else {
            req.cir_axis_origin = tx_origin_work;
            req.samples_per_symbol = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
        }
        req.total_repetitions = radar_cfg_.sync_repetitions;
        req.skip_initial = radar_cfg_.cir_skip_initial;
        req.max_repetitions = radar_cfg_.cir_repetitions;
        req.pre = radar_cfg_.cir_pre;
        req.post = radar_cfg_.cir_post;
        req.cfo_hz = 0.0;
        req.sample_rate_hz = openuwb::hrp::kHrpWorkSampleRateHz;

        cir::SyncCirOutput sc_out;
        if (cir::estimate_sync_cir(
                work_.data(), work_n, req, sync_code_, sync_cir_scratch_, sc_out) &&
            sc_out.status == cir::CirStatus::Ok &&
            sc_out.tap_count > 0) {
            cir_ok = true;
            rec.status = cir::CirStatus::Ok;
            rec.peak_tap = sc_out.peak_tap;
            rec.peak_abs = sc_out.peak_abs;
            rec.raw_l2_norm = sc_out.raw_l2_norm;
            rec.valid_repetitions = sc_out.valid_repetitions;
            rec.first_repetition = sc_out.first_repetition;
            rec.repetition_index = 0xFFFF;
            rec.repetition_count = static_cast<uint16_t>(sc_out.valid_repetitions);
            out.raw_taps.assign(
                sync_cir_scratch_.raw_taps.begin(),
                sync_cir_scratch_.raw_taps.begin() +
                    static_cast<std::ptrdiff_t>(sc_out.tap_count));
            out.norm_taps.assign(
                sync_cir_scratch_.norm_taps.begin(),
                sync_cir_scratch_.norm_taps.begin() +
                    static_cast<std::ptrdiff_t>(sc_out.tap_count));
        } else {
            rec.status = cir::CirStatus::CirFailed;
        }
    }

    const uint32_t est_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t0).count());
    rec.estimator_us = est_us;
    out.cir_rec = rec;
    out.rebind_cir_ptrs();
    return cir_ok;
}

RadarBurstPool::RadarBurstPool(size_t capacity, size_t max_samples)
{
    slots_.reserve(capacity);
    for (size_t i = 0; i < capacity; ++i) {
        slots_.emplace_back(max_samples);
        free_.push_back(i);
    }
}

bool RadarBurstPool::try_acquire_free(size_t& slot_idx)
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (free_.empty())
        return false;
    slot_idx = free_.front();
    free_.pop_front();
    return true;
}

void RadarBurstPool::publish_ready(size_t slot_idx, size_t count)
{
    std::lock_guard<std::mutex> lk(mutex_);
    slots_[slot_idx].count = count;
    ready_.push_back(slot_idx);
    cv_.notify_one();
}

bool RadarBurstPool::pop_ready(size_t& slot_idx)
{
    std::unique_lock<std::mutex> lk(mutex_);
    cv_.wait(lk, [&] { return stopping_ || !ready_.empty(); });
    if (ready_.empty())
        return false;
    slot_idx = ready_.front();
    ready_.pop_front();
    return true;
}

void RadarBurstPool::release_free(size_t slot_idx)
{
    std::lock_guard<std::mutex> lk(mutex_);
    free_.push_back(slot_idx);
}

void RadarBurstPool::request_stop()
{
    std::lock_guard<std::mutex> lk(mutex_);
    stopping_ = true;
    cv_.notify_all();
}

} // namespace

MonostaticRadarEngine::MonostaticRadarEngine(
    const MonostaticRadarConfig& cfg,
    radio::ITrxEchoBackend& backend,
    ICirSink* sink)
    : cfg_(cfg), backend_(&backend), sink_(sink)
{
    // Keep the RX window aligned to the radio's samples-per-cycle group so
    // UHD never leaves an unconsumed tail that shifts the next burst's CIR
    // origin (see align_rx_window_samples()).
    cfg_.rx_window_samples =
        align_rx_window_samples(cfg_.rx_window_samples);
}

MonostaticRadarEngine::MonostaticRadarEngine(
    const MonostaticRadarConfig& cfg,
    ICirSink* sink)
    : cfg_(cfg), backend_(nullptr), sink_(sink)
{
    cfg_.rx_window_samples =
        align_rx_window_samples(cfg_.rx_window_samples);
}

void MonostaticRadarEngine::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
    if (backend_ != nullptr)
        backend_->request_stop();
}

bool MonostaticRadarEngine::run(
    const std::vector<std::complex<int16_t>>& tx_waveform,
    MonostaticRadarStats& stats_out,
    std::string& error)
{
    stats_out = MonostaticRadarStats{};
    error.clear();

    if (tx_waveform.empty()) {
        error = "tx_waveform must not be empty";
        return false;
    }
    if (!support::is_supported_uhd_native_rate(cfg_.native_rate_hz)) {
        error = "native_rate_hz must be 737.28 MS/s or 491.52 MS/s";
        return false;
    }

    // When constructed without an injected backend, own one selected from
    // cfg_.backend_kind; UHD builds fail closed when the backend is absent.
    std::unique_ptr<radio::ITrxEchoBackend> owned_backend;
    if (backend_ == nullptr) {
        if (cfg_.backend_kind == RadarBackendKind::Fake) {
            radio::FakeTrxEchoBackend::Config fcfg;
            fcfg.device_time_start = 0;
            fcfg.device_time_auto_advance =
                (cfg_.fake_auto_advance_ticks > 0)
                    ? cfg_.fake_auto_advance_ticks
                    : cfg_.scheduler.pri_num;
            owned_backend =
                std::make_unique<radio::FakeTrxEchoBackend>(fcfg);
        } else {
#if defined(UWB_HAVE_UHD) && (UWB_HAVE_UHD)
            owned_backend =
                std::make_unique<radio::UhdTrxEchoBackend>(cfg_.uhd_cfg);
#else
            error = "UHD support is disabled in this build "
                    "(use the fake backend or a replay file)";
            return false;
#endif
        }
    }
    radio::ITrxEchoBackend& backend = backend_ ? *backend_ : *owned_backend;

    const std::string taps_path = cfg_.rx_taps_path.empty()
        ? resolve_rx_taps_path(cfg_.native_rate_hz, cfg_.resource_dir)
        : cfg_.rx_taps_path;
    if (taps_path.empty()) {
        error = "cannot locate RX resampler taps file";
        return false;
    }
    std::vector<float> rx_taps;
    if (!openuwb::runtime::load_binary_vector<float>(taps_path, rx_taps, error))
        return false;

    const double decim = static_cast<double>(openuwb::sensing::native_decim(cfg_.native_rate_hz));
    const double group_delay_work =
        rx_taps.empty() ? 0.0 : (0.5 * static_cast<double>(rx_taps.size() - 1)) / decim;

    support::BurstSchedulePrepared sched_prep;
    if (!support::prepare_burst_schedule(cfg_.scheduler, sched_prep, &error))
        return false;

    if (!backend.prepare(error))
        return false;

    const int n_workers = std::max(1, cfg_.dsp_workers);
    RadarBurstPool pool(cfg_.pool_capacity, cfg_.rx_window_samples);

    std::atomic<uint64_t> cir_ok_count{ 0 };
    std::atomic<uint64_t> cir_fail_count{ 0 };
    std::atomic<uint64_t> demod_ok_count{ 0 };
    std::atomic<uint64_t> demod_fcs_ok_count{ 0 };
    std::atomic<uint64_t> demod_fail_count{ 0 };
    std::atomic<uint64_t> sic_committed_count{ 0 };
    std::atomic<int> ready_workers{ 0 };
    std::mutex init_mutex;
    support::ConditionVariable init_cv;
    std::string worker_err;

    std::mutex commit_mutex;
    uint64_t next_commit_seq = 0;
    bool publish_in_progress = false;
    std::deque<std::unique_ptr<RadarBurstOutput>> pending_outputs;

    auto commit_ordered = [&](uint64_t commit_seq,
                              std::unique_ptr<RadarBurstOutput> out) {
        {
            std::lock_guard<std::mutex> lk(commit_mutex);
            if (commit_seq < next_commit_seq)
                return;
            const size_t rel = static_cast<size_t>(commit_seq - next_commit_seq);
            if (pending_outputs.size() <= rel)
                pending_outputs.resize(rel + 1);
            pending_outputs[rel] = std::move(out);
            if (publish_in_progress)
                return;
            publish_in_progress = true;
        }

        std::vector<std::unique_ptr<RadarBurstOutput>> batch;
        while (true) {
            batch.clear();
            {
                std::lock_guard<std::mutex> lk(commit_mutex);
                while (!pending_outputs.empty() && pending_outputs.front()) {
                    batch.push_back(std::move(pending_outputs.front()));
                    pending_outputs.pop_front();
                    ++next_commit_seq;
                }
                if (batch.empty()) {
                    publish_in_progress = false;
                    break;
                }
            }
            for (auto& item : batch) {
                if (!item)
                    continue;
                item->rebind_cir_ptrs();
                if (sink_)
                    sink_->emit(item->cir_rec);
                if (output_cb_)
                    output_cb_(*item);
            }
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(static_cast<size_t>(n_workers));

    for (int w = 0; w < n_workers; ++w) {
        workers.emplace_back([&]() {
            std::unique_ptr<RadarBurstProcessor> proc;
            try {
                proc = std::make_unique<RadarBurstProcessor>(cfg_, rx_taps);
            } catch (const std::exception& e) {
                std::lock_guard<std::mutex> lk(init_mutex);
                if (worker_err.empty())
                    worker_err = e.what();
                init_cv.notify_all();
                return;
            }
            {
                std::lock_guard<std::mutex> lk(init_mutex);
                ready_workers.fetch_add(1, std::memory_order_release);
                init_cv.notify_all();
            }

            size_t slot_idx = 0;
            while (pool.pop_ready(slot_idx)) {
                auto& s = pool.slot(slot_idx);
                const uint64_t commit_seq = s.commit_seq;
                auto out = std::make_unique<RadarBurstOutput>();
                const bool cir_ok = proc->process(
                    s.meta, s.rx_sc16.data(), s.count, group_delay_work, *out);
                pool.release_free(slot_idx);

                if (cir_ok) {
                    cir_ok_count.fetch_add(1, std::memory_order_relaxed);
                } else {
                    cir_fail_count.fetch_add(1, std::memory_order_relaxed);
                }
                if (out->demod_status == openuwb::hrp::rx::DemodStatus::Success) {
                    demod_ok_count.fetch_add(1, std::memory_order_relaxed);
                    if (out->demod_fcs_pass)
                        demod_fcs_ok_count.fetch_add(1, std::memory_order_relaxed);
                } else {
                    demod_fail_count.fetch_add(1, std::memory_order_relaxed);
                }
                if (out->sic_committed) {
                    sic_committed_count.fetch_add(1, std::memory_order_relaxed);
                }
                commit_ordered(commit_seq, std::move(out));
            }
        });
    }

    std::string init_error;
    {
        std::unique_lock<std::mutex> lk(init_mutex);
        init_cv.wait(lk, [&] {
            return ready_workers.load(std::memory_order_acquire) == n_workers ||
                   !worker_err.empty();
        });
        // Snapshot under the lock (Stage C3a): a still-initialising worker
        // may write worker_err after this wait releases the mutex.
        init_error = worker_err;
    }
    if (!init_error.empty()) {
        pool.request_stop();
        for (auto& t : workers)
            t.join();
        error = init_error;
        return false;
    }

    const int64_t arm_ticks =
        std::max<int64_t>(sched_prep.pre_guard_ticks + 1,
                          std::llround(cfg_.arm_delay_s * cfg_.native_rate_hz));
    const int64_t now0 = backend.device_time_ticks();
    support::BurstScheduleGrid grid(sched_prep);
    if (!grid.arm(now0 + arm_ticks, 0)) {
        pool.request_stop();
        for (auto& t : workers)
            t.join();
        error = "failed to arm Monostatic BurstScheduleGrid";
        return false;
    }

    const uint64_t max_frag = std::max<uint64_t>(1, cfg_.scheduler.max_fragment_size);
    const uint64_t tx_total = tx_waveform.size();
    const uint64_t rx_total = cfg_.rx_window_samples;
    const size_t n_tx_frags = static_cast<size_t>((tx_total + max_frag - 1) / max_frag);
    const size_t n_rx_frags = static_cast<size_t>((rx_total + max_frag - 1) / max_frag);
    if (n_tx_frags == 0 || n_tx_frags > support::kBurstMaxFragmentsPerBurst ||
        n_rx_frags == 0 || n_rx_frags > support::kBurstMaxFragmentsPerBurst) {
        pool.request_stop();
        for (auto& t : workers)
            t.join();
        error = "fragment count exceeds support::kBurstMaxFragmentsPerBurst";
        return false;
    }

    std::array<radio::BurstFragment, support::kBurstMaxFragmentsPerBurst> tx_frags{};
    std::array<radio::BurstFragment, support::kBurstMaxFragmentsPerBurst> rx_frags{};
    std::vector<radio::TxBurstFragment> patched_multi_frags(
        support::kBurstMaxFragmentsPerBurst);
    const int16_t* tx_raw = reinterpret_cast<const int16_t*>(tx_waveform.data());

    std::vector<std::complex<int16_t>> discard_rx;
    const auto t_start = std::chrono::steady_clock::now();
    uint64_t seq = 0;
    uint64_t next_admit_seq = 0;
    double last_center_freq_hz = cfg_.center_freq_hz;

    while (!stop_requested() && !backend.stop_requested()) {
        if (cfg_.max_pulses > 0 && seq >= cfg_.max_pulses)
            break;
        if (cfg_.duration_s > 0.0) {
            const double dt = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t_start).count();
            if (dt >= cfg_.duration_s)
                break;
        }

        const int64_t now = backend.device_time_ticks();
        support::ScheduledBurstSlot slot;
        const auto st = grid.next_schedule(now, slot);
        if (st == support::BurstScheduleStatus::SkipLimitExceeded ||
            st == support::BurstScheduleStatus::GridOverflow ||
            st == support::BurstScheduleStatus::NotArmed) {
            error = "BurstScheduleGrid schedule failure";
            break;
        }
        stats_out.skipped_slots += slot.skipped;

        size_t pool_idx = 0;
        const bool have_slot = pool.try_acquire_free(pool_idx);
        int16_t* rx_raw = nullptr;
        if (have_slot) {
            rx_raw = reinterpret_cast<int16_t*>(pool.slot(pool_idx).rx_sc16.data());
        } else {
            if (discard_rx.size() < rx_total)
                discard_rx.resize(rx_total);
            rx_raw = reinterpret_cast<int16_t*>(discard_rx.data());
            ++stats_out.dropped_admission;
        }

        for (size_t i = 0; i < n_rx_frags; ++i) {
            const uint64_t off = static_cast<uint64_t>(i) * max_frag;
            const uint64_t cnt = std::min<uint64_t>(max_frag, rx_total - off);
            unsigned flags = 0;
            if (i == 0)
                flags |= radio::kFlagTimeSpec | radio::kFlagStartOfBurst;
            if (i + 1 == n_rx_frags)
                flags |= radio::kFlagEndOfBurst;
            rx_frags[i].tx_data = nullptr;
            rx_frags[i].rx_data = rx_raw + 2 * off;
            rx_frags[i].offset = off;
            rx_frags[i].count = cnt;
            rx_frags[i].flags = flags;
            rx_frags[i].device_ticks = (i == 0) ? slot.t_rx_whole : 0;
        }

        for (size_t i = 0; i < n_tx_frags; ++i) {
            const uint64_t off = static_cast<uint64_t>(i) * max_frag;
            const uint64_t cnt = std::min<uint64_t>(max_frag, tx_total - off);
            unsigned flags = 0;
            if (i == 0)
                flags |= radio::kFlagTimeSpec | radio::kFlagStartOfBurst;
            if (i + 1 == n_tx_frags)
                flags |= radio::kFlagEndOfBurst;
            tx_frags[i].tx_data = tx_raw + 2 * off;
            tx_frags[i].rx_data = nullptr;
            tx_frags[i].offset = off;
            tx_frags[i].count = cnt;
            tx_frags[i].flags = flags;
            tx_frags[i].device_ticks = (i == 0) ? slot.t_tx_whole : 0;
        }

        radio::RxCommand rx_cmd;
        rx_cmd.schedule_index = slot.index;
        rx_cmd.rx_ticks = slot.t_rx_whole;
        rx_cmd.total_samples = rx_total;
        rx_cmd.fragments = rx_frags.data();
        rx_cmd.fragment_count = n_rx_frags;

        radio::TxCommand tx_cmd;
        tx_cmd.schedule_index = slot.index;
        tx_cmd.tx_ticks = slot.t_tx_whole;
        tx_cmd.total_samples = tx_total;
        tx_cmd.fragments = tx_frags.data();
        tx_cmd.fragment_count = n_tx_frags;
        tx_cmd.tx_channel_count = 1;

        RadarBurstMeta meta;
        meta.schedule_index = slot.index;
        meta.tx_ticks = slot.t_tx_whole;
        meta.rx_ticks = slot.t_rx_whole;
        meta.center_freq_hz = cfg_.center_freq_hz;
        meta.cal_delay_native = cfg_.cal_delay_native;
        meta.sense_preamble_reps = static_cast<uint16_t>(cfg_.radar_cfg.sync_repetitions);

        if (boundary_hook_) {
            if (!boundary_hook_(slot.index, backend, meta, tx_cmd, error)) {
                if (have_slot)
                    pool.release_free(pool_idx);
                break;
            }
            const int64_t now_after = backend.device_time_ticks();
            if (std::abs(meta.center_freq_hz - last_center_freq_hz) > 0.5 ||
                now_after >= slot.t_rx_whole) {
                if (!grid.arm(now_after + arm_ticks, slot.index)) {
                    error = "failed to re-arm BurstScheduleGrid after boundary hook";
                    if (have_slot)
                        pool.release_free(pool_idx);
                    break;
                }
                const auto st2 = grid.next_schedule(now_after, slot);
                if (st2 == support::BurstScheduleStatus::SkipLimitExceeded ||
                    st2 == support::BurstScheduleStatus::GridOverflow ||
                    st2 == support::BurstScheduleStatus::NotArmed) {
                    error = "BurstScheduleGrid schedule failure";
                    if (have_slot)
                        pool.release_free(pool_idx);
                    break;
                }
                stats_out.skipped_slots += slot.skipped;
                rx_cmd.rx_ticks = slot.t_rx_whole;
                rx_frags[0].device_ticks = slot.t_rx_whole;
                tx_cmd.tx_ticks = slot.t_tx_whole;
                tx_frags[0].device_ticks = slot.t_tx_whole;
                meta.rx_ticks = slot.t_rx_whole;
                meta.tx_ticks = slot.t_tx_whole;
                if (tx_cmd.tx_multi_fragments != nullptr &&
                    tx_cmd.fragment_count > 0 &&
                    tx_cmd.fragment_count <= patched_multi_frags.size()) {
                    std::copy_n(tx_cmd.tx_multi_fragments,
                                tx_cmd.fragment_count,
                                patched_multi_frags.begin());
                    patched_multi_frags[0].device_ticks = slot.t_tx_whole;
                    tx_cmd.tx_multi_fragments = patched_multi_frags.data();
                }
            }
            last_center_freq_hz = meta.center_freq_hz;
        }

        ++stats_out.bursts_attempted;
        std::string io_err;
        const auto rx_st = backend.issue_rx(rx_cmd, io_err);
        if (rx_st != radio::BurstStatus::Ok) {
            ++stats_out.echo_fail;
            if (rx_st == radio::BurstStatus::LateCommand)
                ++stats_out.late_commands;
            if (have_slot)
                pool.release_free(pool_idx);
            if (rx_st == radio::BurstStatus::StopDuringIo)
                break;
            ++seq;
            continue;
        }

        const auto tx_st = backend.issue_tx(tx_cmd, io_err);
        if (tx_st != radio::BurstStatus::Ok) {
            backend.abort_rx();
            ++stats_out.echo_fail;
            if (tx_st == radio::BurstStatus::LateCommand)
                ++stats_out.late_commands;
            if (have_slot)
                pool.release_free(pool_idx);
            if (tx_st == radio::BurstStatus::StopDuringIo)
                break;
            ++seq;
            continue;
        }

        radio::BurstResult bres;
        if (!backend.collect_result(slot.index, cfg_.collect_wait_ms, bres)) {
            backend.abort_rx();
            ++stats_out.echo_fail;
            if (have_slot)
                pool.release_free(pool_idx);
            ++seq;
            continue;
        }

        if (bres.status == radio::BurstStatus::Ok ||
            bres.status == radio::BurstStatus::PartialHandled) {
            ++stats_out.echo_ok;
            meta.rx_time_ticks = bres.rx_time_ticks;
            if (have_slot) {
                pool.slot(pool_idx).meta = meta;
                pool.slot(pool_idx).commit_seq = next_admit_seq++;
                pool.publish_ready(pool_idx, static_cast<size_t>(bres.rx_samples_received));
            }
        } else {
            ++stats_out.echo_fail;
            if (bres.status == radio::BurstStatus::LateCommand)
                ++stats_out.late_commands;
            if (have_slot)
                pool.release_free(pool_idx);
            if (bres.status == radio::BurstStatus::StopDuringIo)
                break;
        }
        ++seq;
    }

    pool.request_stop();
    for (auto& t : workers)
        t.join();

    if (sink_)
        sink_->flush();

    stats_out.cir_ok = cir_ok_count.load(std::memory_order_relaxed);
    stats_out.cir_fail = cir_fail_count.load(std::memory_order_relaxed);
    stats_out.demod_ok = demod_ok_count.load(std::memory_order_relaxed);
    stats_out.demod_fcs_ok = demod_fcs_ok_count.load(std::memory_order_relaxed);
    stats_out.demod_fail = demod_fail_count.load(std::memory_order_relaxed);
    stats_out.sic_committed = sic_committed_count.load(std::memory_order_relaxed);
    stats_out.elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - t_start).count();
    stats_out.tx_async = backend.tx_async_counts();
    return error.empty();
}

} } // namespace runtime::sensing
} // namespace openuwb

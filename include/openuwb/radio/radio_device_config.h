/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UHD-free radio device capability vocabulary shared by every radio
 * backend (UHD, file, fake) and by the consumers that need to reason about
 * a device without linking UHD.
 *
 * The radio layer accepts any finite positive sample rate and any valid
 * centre frequency; the hardware is responsible for the actual master
 * clock rate and every rate/frequency is verified by strict read-back in
 * the UHD implementation.  This header therefore describes *capabilities*
 * (what the device actually reports) rather than imposing a fixed native
 * rate whitelist — that whitelist stays in the DSP/PHY/runtime layers,
 * which own the resampler kernels.
 */

#pragma once

#include <openuwb/support/api.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>

namespace openuwb {
namespace radio {

/// Recognised USRP families.  AutoDetect asks the UHD implementation to
/// classify the device from its mboard/product string; Generic is the
/// safe fallback for any device (or no device) the layer does not know.
enum class RadioDeviceModel : uint8_t {
    AutoDetect = 0,
    X410,
    X440,
    X310,
    N310,
    N320,
    B210,
    Generic,
    X420,
};

/// Optional UHD stream-argument tuning.  Every field is 0 = "let UHD use
/// its default"; a non-zero value is forwarded verbatim into
/// stream_args_t::args (spp / recv_frame_size / num_recv_frames /
/// send_frame_size / num_send_frames).
struct RadioTransportTuning {
    size_t spp = 0;
    size_t recv_frame_size = 0;
    size_t num_recv_frames = 0;
    size_t send_frame_size = 0;
    size_t num_send_frames = 0;
};

/// Hard caps for RadioTransportTuning validation.  They exist to reject
/// obviously bogus values (typos like 1e18) rather than to whitelist a
/// device configuration; any sane value fits well below the caps.
inline constexpr size_t kRadioMaxSpp = 1u << 20;
inline constexpr size_t kRadioMaxFrameSize = 1u << 26; // 64 MiB
inline constexpr size_t kRadioMaxFrames = 1u << 16;

/// Device capabilities reported by a prepared backend.  All rates are the
/// values read back from the device (never the requested values), so a
/// consumer can pick a resampler or fail closed from real hardware truth.
struct RadioDeviceCapabilities {
    RadioDeviceModel model = RadioDeviceModel::Generic;
    std::string product_name; ///< e.g. "x410", "x310", "b210" (device truth)
    double master_clock_rate_hz = 0.0;
    double actual_rx_rate_hz = 0.0;
    double actual_tx_rate_hz = 0.0;
    size_t rx_samples_per_cycle = 1; ///< X410 = 8, X420 = 4, most others = 1
    size_t rx_max_num_samps = 0;     ///< rx_stream->get_max_num_samps()
    size_t tx_max_num_samps = 0;     ///< tx_stream->get_max_num_samps()
    int64_t tx_rx_delay_ticks = 0;   ///< calibrated hardware TX->RX offset
};

/// Canonical lower-case name for a model (diagnostics / QA).
inline const char* radio_device_model_name(RadioDeviceModel model)
{
    switch (model) {
    case RadioDeviceModel::AutoDetect:
        return "auto";
    case RadioDeviceModel::X410:
        return "x410";
    case RadioDeviceModel::X420:
        return "x420";
    case RadioDeviceModel::X440:
        return "x440";
    case RadioDeviceModel::X310:
        return "x310";
    case RadioDeviceModel::N310:
        return "n310";
    case RadioDeviceModel::N320:
        return "n320";
    case RadioDeviceModel::B210:
        return "b210";
    case RadioDeviceModel::Generic:
        return "generic";
    }
    return "generic";
}

/// Classify a device product/mboard string (case-insensitive substring
/// match).  Unknown / empty strings map to Generic.
inline RadioDeviceModel detect_radio_device_model(const std::string& product)
{
    auto contains = [&product](const char* needle) {
        const std::string n(needle);
        for (size_t i = 0; i + n.size() <= product.size(); ++i) {
            bool match = true;
            for (size_t k = 0; k < n.size(); ++k) {
                char a = product[i + k];
                char b = n[k];
                if (a >= 'A' && a <= 'Z')
                    a = static_cast<char>(a - 'A' + 'a');
                if (a != b) {
                    match = false;
                    break;
                }
            }
            if (match)
                return true;
        }
        return false;
    };
    if (contains("x410"))
        return RadioDeviceModel::X410;
    if (contains("x420"))
        return RadioDeviceModel::X420;
    if (contains("x440"))
        return RadioDeviceModel::X440;
    if (contains("x310") || contains("x300"))
        return RadioDeviceModel::X310;
    if (contains("n320") || contains("n321"))
        return RadioDeviceModel::N320;
    if (contains("n310"))
        return RadioDeviceModel::N310;
    if (contains("b210") || contains("b200"))
        return RadioDeviceModel::B210;
    return RadioDeviceModel::Generic;
}

/// RX samples emitted per device cycle. X420 was measured on CG_1000 at
/// 1250 MS/s using RFNoC Radio get_spc() on both channels.
inline size_t default_rx_samples_per_cycle(RadioDeviceModel model)
{
    switch (model) {
    case RadioDeviceModel::X410: return 8;
    case RadioDeviceModel::X420: return 4;
    default: return 1;
    }
}

/// Validate optional stream tuning.  Zero means "UHD default"; non-zero
/// values must be sane and within the hard caps above.
inline bool validate_radio_transport_tuning(
    const RadioTransportTuning& tuning, std::string* error = nullptr)
{
    auto fail = [&](const char* what) {
        if (error)
            *error = what;
        return false;
    };
    if (tuning.spp > kRadioMaxSpp)
        return fail("transport.spp exceeds the sane maximum");
    if (tuning.recv_frame_size > kRadioMaxFrameSize)
        return fail("transport.recv_frame_size exceeds the sane maximum");
    if (tuning.send_frame_size > kRadioMaxFrameSize)
        return fail("transport.send_frame_size exceeds the sane maximum");
    if (tuning.num_recv_frames > kRadioMaxFrames)
        return fail("transport.num_recv_frames exceeds the sane maximum");
    if (tuning.num_send_frames > kRadioMaxFrames)
        return fail("transport.num_send_frames exceeds the sane maximum");
    if (error)
        error->clear();
    return true;
}

/// Optional device fields shared by every backend config (kept in one
/// helper so the three backends cannot drift apart).
struct RadioDeviceOptions {
    RadioDeviceModel device_model = RadioDeviceModel::AutoDetect;
    double master_clock_rate_hz = 0.0; ///< 0 = device default
    bool allow_rate_coercion = false;  ///< false = strict read-back, fail closed
    RadioTransportTuning transport;
};

/// Validate the shared optional device fields (model enum always valid,
/// MCR must be finite and >= 0, transport sane).
inline bool validate_radio_device_options(const RadioDeviceOptions& opts,
                                          std::string* error = nullptr)
{
    if (!std::isfinite(opts.master_clock_rate_hz) ||
        opts.master_clock_rate_hz < 0.0) {
        if (error)
            *error = "master_clock_rate_hz must be finite and >= 0";
        return false;
    }
    return validate_radio_transport_tuning(opts.transport, error);
}

} // namespace radio
} // namespace openuwb

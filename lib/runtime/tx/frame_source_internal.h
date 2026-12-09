/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Internal shared helpers for the split TX frame source translation units.
 */
#pragma once

#include <openuwb/runtime/tx/tx_frame_source.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime {
namespace tx {
namespace detail {

inline constexpr size_t kMaxPsduBytes = 125;
inline constexpr size_t kStreamHeaderBytes = 6; // 4 B seq + 2 B len
inline constexpr size_t kMaxSyncRepetitions = 2048;
inline constexpr size_t kUdpScratchBytes = 65536;
inline constexpr double kUpperBoundNativeRateHz = support::kNativeRate737p28MHz;
inline constexpr uint32_t kResamplerInterp737 = 48;
inline constexpr uint32_t kResamplerInterp491 = 32;
inline constexpr uint32_t kResamplerDecim = 65;
inline constexpr size_t kResamplerTaps = 2707;

bool is_blank(const std::string& s);
void write_le16(uint8_t* p, uint16_t v);
void write_le32(uint8_t* p, uint32_t v);
void copy_mod_cfg(openuwb::hrp::tx::ModConfig& dst,
                  const openuwb::hrp::tx::ModConfig& src);
void assign_psdu(std::vector<uint8_t>& dst, const uint8_t* src, size_t n);
void resize_psdu_deterministic(std::vector<uint8_t>& v, size_t n);
bool valid_pulse_spec(const openuwb::hrp::tx::PulseSpec& pulse);
bool validate_mod_cfg(const openuwb::hrp::tx::ModConfig& cfg,
                      std::string& error);
bool validate_psdu_size(size_t n, bool append_fcs, std::string& error);
bool validate_sync_value(size_t sync, std::string& error);
size_t stream_payload_capacity(const StreamFrameSourceConfig& cfg);
bool validate_stream_cfg(const StreamFrameSourceConfig& cfg,
                         std::string& error);
void fill_base_spec(const StreamFrameSourceConfig& cfg,
                    uint64_t seq,
                    openuwb::runtime::tx::TxFrameScheduleSpec& out);
void emit_idle_frame(const StreamFrameSourceConfig& cfg,
                     uint64_t seq,
                     openuwb::runtime::tx::TxFrameScheduleSpec& out);
void emit_sliced_frame(const StreamFrameSourceConfig& cfg,
                       uint64_t seq,
                       const uint8_t* payload,
                       size_t n,
                       bool pad,
                       openuwb::runtime::tx::TxFrameScheduleSpec& out);
int open_udp_socket(const std::string& bind_ip,
                    uint16_t port,
                    size_t rcvbuf_hint,
                    std::string& error);

} // namespace detail
} // namespace tx
} // namespace runtime
} // namespace openuwb

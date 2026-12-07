/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * TX frame sources: pull-model frame descriptors for the real-time TX
 * pipeline.  See include/openuwb/runtime/tx/tx_frame_source.h for the frozen
 * contract.
 *
 * Implementation notes
 * --------------------
 *   - Every source reserves/reuses the caller's openuwb::hrp::tx::TxFrameSpec::psdu storage.
 *     After the first next_frame() the steady-state path only resizes within
 *     the already reserved capacity.
 *   - File / stdin / UDP / queue input is sliced into fixed-size frames.
 *     A partial frame at EOF is emitted once (padded or short); a temporary
 *     underrun follows the configured TxUnderrunPolicy.
 *   - ScheduleFrameSource keeps all const char* SFD spellings in an owning
 *     pool so the pointer copied into HrpModConfig stays valid across calls.
 *   - JSONL is parsed with a tiny self-contained scanner (no third-party
 *     dependency).  Files/sockets/JSON are explicitly on the slow path and
 *     may allocate.
 */

#include <openuwb/runtime/tx/tx_frame_source.h>

#include <openuwb/radio/uhd_backend_config.h>

#include <algorithm>
#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <limits>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace openuwb {
namespace runtime { namespace tx {

namespace {

constexpr size_t kMaxPsduBytes = 125;
constexpr size_t kStreamHeaderBytes = 6; // 4 B seq + 2 B len
constexpr size_t kMaxSyncRepetitions = 2048;
constexpr size_t kUdpScratchBytes = 65536;
// Static/Dynamic/Stream configs do not carry a native rate.  The 737.28 MS/s
// 48/65 direction produces more samples than 32/65, so it is a safe upper
// bound for either supported native rate.
constexpr double kUpperBoundNativeRateHz = support::kNativeRate737p28MHz;
constexpr uint32_t kResamplerInterp737 = 48;
constexpr uint32_t kResamplerInterp491 = 32;
constexpr uint32_t kResamplerDecim = 65;
constexpr size_t kResamplerTaps = 2707;

bool is_blank(const std::string& s)
{
    for (char c : s) {
        if (!std::isspace(static_cast<unsigned char>(c)))
            return false;
    }
    return true;
}

void write_le16(uint8_t* p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

void write_le32(uint8_t* p, uint32_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

/// Known SFD spellings point at string literals so their lifetime is
/// process-wide.  Unknown spellings are returned untouched (the caller owns
/// them); ScheduleFrameSource additionally interns its JSONL vocabulary.
const char* canonical_sfd(const char* sfd)
{
    static const char* const kKnown[] = {
        "ieee", "decawave", "4z1", "4z2", "4z3", "4z4"
    };
    if (!sfd)
        return sfd;
    for (const char* k : kKnown) {
        if (std::strcmp(sfd, k) == 0)
            return k;
    }
    return sfd;
}

/// Copy an HrpModConfig without the vector reallocation that a plain
/// assignment would perform once out.mod_cfg already has capacity.
void copy_mod_cfg(openuwb::hrp::tx::HrpModConfig& dst, const openuwb::hrp::tx::HrpModConfig& src)
{
    dst.code_index = src.code_index;
    dst.sync_repetitions = src.sync_repetitions;
    dst.sfd_mode = canonical_sfd(src.sfd_mode);
    dst.insert_sts = src.insert_sts;
    dst.peak_amplitude = src.peak_amplitude;
    dst.ranging = src.ranging;
    dst.pulse = src.pulse;
    if (dst.external_taps.size() != src.external_taps.size())
        dst.external_taps.resize(src.external_taps.size());
    if (!src.external_taps.empty()) {
        std::copy(src.external_taps.begin(), src.external_taps.end(),
                  dst.external_taps.begin());
    }
}

void assign_psdu(std::vector<uint8_t>& dst, const uint8_t* src, size_t n)
{
    if (n == 0) {
        dst.clear();
        return;
    }
    if (dst.capacity() < n)
        dst.reserve(n);
    dst.assign(src, src + n);
}

/// Deterministic filler for psdu_bytes_seq / JSONL psdu_bytes growth:
/// byte i (index within the PSDU) is i & 0xff, so the result is reproducible
/// and independent of the previous frame's contents.
void resize_psdu_deterministic(std::vector<uint8_t>& v, size_t n)
{
    const size_t old = v.size();
    if (v.capacity() < n)
        v.reserve(n);
    v.resize(n);
    for (size_t i = old; i < n; ++i)
        v[i] = static_cast<uint8_t>(i & 0xffu);
}

bool valid_pulse_spec(const openuwb::hrp::tx::PulseSpec& pulse)
{
    switch (pulse.shape) {
    case openuwb::hrp::tx::PulseShape::Gaussian:
        return std::isfinite(pulse.gaussian_sigma_ns) &&
               pulse.gaussian_sigma_ns > 0.0f;
    case openuwb::hrp::tx::PulseShape::Blackman:
        return std::isfinite(pulse.blackman_bw_mhz) &&
               pulse.blackman_bw_mhz > 0.0f &&
               pulse.blackman_bw_mhz < 499.2f;
    case openuwb::hrp::tx::PulseShape::External:
        return pulse.external_n_taps >= 2 &&
               pulse.external_n_taps <= openuwb::hrp::tx::kMaxExternalPulseTaps;
    default:
        return true;
    }
}

bool validate_mod_cfg(const openuwb::hrp::tx::HrpModConfig& cfg, std::string& error)
{
    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!openuwb::hrp::tx::detail::sfd_lookup(cfg.sfd_mode, sfd, n_sfd) || n_sfd == 0) {
        error = "invalid SFD mode";
        return false;
    }
    if (cfg.sync_repetitions > kMaxSyncRepetitions) {
        error = "sync_repetitions exceeds 2048";
        return false;
    }
    if (!valid_pulse_spec(cfg.pulse)) {
        error = "invalid pulse specification";
        return false;
    }
    if (cfg.pulse.shape == openuwb::hrp::tx::PulseShape::External &&
        cfg.external_taps.size() != cfg.pulse.external_n_taps) {
        error = "external pulse tap count does not match external_n_taps";
        return false;
    }
    return true;
}

bool validate_psdu_size(size_t n, bool /*append_fcs*/, std::string& error)
{
    if (n > kMaxPsduBytes) {
        error = "PSDU length exceeds 125 bytes";
        return false;
    }
    return true;
}

bool validate_sync_value(size_t sync, std::string& error)
{
    if (sync == 0 || sync > kMaxSyncRepetitions) {
        error = "sync must be in 1..2048";
        return false;
    }
    return true;
}

size_t stream_payload_capacity(const StreamFrameSourceConfig& cfg)
{
    return cfg.stream_header ? cfg.psdu_bytes - kStreamHeaderBytes
                             : cfg.psdu_bytes;
}

bool validate_stream_cfg(const StreamFrameSourceConfig& cfg,
                         std::string& error)
{
    if (cfg.psdu_bytes < 1 || cfg.psdu_bytes > kMaxPsduBytes) {
        error = "psdu_bytes must be in 1..125";
        return false;
    }
    if (cfg.stream_header && cfg.psdu_bytes < kStreamHeaderBytes + 1) {
        error = "stream_header requires psdu_bytes >= 7";
        return false;
    }
    if (!validate_psdu_size(cfg.psdu_bytes, true, error))
        return false;
    if (!validate_mod_cfg(cfg.mod_cfg, error))
        return false;
    return true;
}

/// Shared by StreamDataFrameSource and PushQueueTxSource: copy the
/// configuration-only part of a frame spec.
void fill_base_spec(const StreamFrameSourceConfig& cfg,
                    uint64_t seq,
                    openuwb::hrp::tx::TxFrameSpec& out)
{
    out.seq = seq;
    copy_mod_cfg(out.mod_cfg, cfg.mod_cfg);
    // StreamFrameSourceConfig has no append_fcs switch: stream frames keep
    // the builder's default FCS behaviour.
    out.append_fcs = true;
    out.gain_mode = cfg.gain_mode;
    out.amplitude_scale = cfg.amplitude_scale;
    out.sc16_scale = cfg.sc16_scale;
    out.nominal_peak = cfg.nominal_peak;
    out.digital_cfo_hz = cfg.digital_cfo_hz;
    out.pri_ticks_override = 0;
    out.center_freq_hz_override = 0.0;
}

/// Emit an all-zero idle PSDU of the configured frame size.
void emit_idle_frame(const StreamFrameSourceConfig& cfg,
                     uint64_t seq,
                     openuwb::hrp::tx::TxFrameSpec& out)
{
    fill_base_spec(cfg, seq, out);
    const size_t total = cfg.psdu_bytes;
    if (out.psdu.capacity() < total)
        out.psdu.reserve(total);
    out.psdu.assign(total, 0);
}

/// Emit one sliced frame from an assembled staging buffer.
///   n      number of payload bytes actually present (header excluded)
///   pad    zero-pad the PSDU to the full configured size
void emit_sliced_frame(const StreamFrameSourceConfig& cfg,
                       uint64_t seq,
                       const uint8_t* payload,
                       size_t n,
                       bool pad,
                       openuwb::hrp::tx::TxFrameSpec& out)
{
    fill_base_spec(cfg, seq, out);

    const bool hdr = cfg.stream_header;
    const size_t off = hdr ? kStreamHeaderBytes : 0;
    const size_t total = pad
                             ? cfg.psdu_bytes
                             : (hdr ? kStreamHeaderBytes + n : n);

    if (out.psdu.capacity() < total)
        out.psdu.reserve(total);
    out.psdu.resize(total);

    if (hdr) {
        write_le32(out.psdu.data(), static_cast<uint32_t>(seq));
        write_le16(out.psdu.data() + 4, static_cast<uint16_t>(n));
    }
    if (n > 0)
        std::copy(payload, payload + n, out.psdu.begin() + off);
    if (total > off + n)
        std::fill(out.psdu.begin() + off + n, out.psdu.end(), 0);
}

int open_udp_socket(const std::string& bind_ip,
                    uint16_t port,
                    size_t rcvbuf_hint,
                    std::string& error)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        error = "failed to create UDP socket: ";
        error += std::strerror(errno);
        return -1;
    }

    int one = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    if (rcvbuf_hint > 0) {
        const size_t want = std::max<size_t>(65536, std::min<size_t>(
            rcvbuf_hint, 8u * 1024u * 1024u));
        int sz = static_cast<int>(want);
        (void)::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &sz, sizeof(sz));
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    const std::string ip = bind_ip.empty() ? "0.0.0.0" : bind_ip;
    if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
        error = "invalid UDP bind address: " + ip;
        ::close(fd);
        return -1;
    }
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        error = "failed to bind UDP socket " + ip + ":" +
                std::to_string(port) + ": " + std::strerror(errno);
        ::close(fd);
        return -1;
    }

    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0) {
        error = "failed to make UDP socket non-blocking";
        ::close(fd);
        return -1;
    }
    return fd;
}

bool wait_readable(int fd, const std::atomic<bool>& stop)
{
    // Short timeout so request_stop() wakes a Block underrun without needing
    // a self-pipe (and so a closed fd cannot spin forever).
    for (;;) {
        if (stop.load(std::memory_order_acquire))
            return false;
        pollfd p{};
        p.fd = fd;
        p.events = POLLIN;
        const int r = ::poll(&p, 1, 50);
        if (r > 0)
            return true;
        if (r < 0 && errno != EINTR)
            return true; // let the following read() report the error
        if (r == 0)
            continue;
    }
}

// ---------------------------------------------------------------------------
// Minimal strict-JSONL scanner (one object per line, whitespace tolerant).
// ---------------------------------------------------------------------------

struct JsonOverride {
    bool has_code = false;
    size_t code = 0;

    bool has_sync = false;
    size_t sync = 0;

    bool has_sfd = false;
    std::string sfd;

    bool has_sts = false;
    bool sts = false;

    enum class PsduMode : uint8_t { None, Bytes, Hex };
    PsduMode psdu_mode = PsduMode::None;
    size_t psdu_bytes = 0;
    std::vector<uint8_t> psdu_hex;

    bool has_scale = false;
    float scale = 1.0f;

    bool has_pri_ms = false;
    double pri_ms = 0.0;

    bool has_cfo_hz = false;
    double cfo_hz = 0.0;

    bool has_freq_hz = false;
    double freq_hz = 0.0;

    bool has_gain_mode = false;
    hrp::tx::TxGainMode gain_mode = hrp::tx::TxGainMode::FixedNominal;

    void reset()
    {
        has_code = false;
        has_sync = false;
        has_sfd = false;
        has_sts = false;
        psdu_mode = PsduMode::None;
        psdu_bytes = 0;
        psdu_hex.clear();
        has_scale = false;
        has_pri_ms = false;
        has_cfo_hz = false;
        has_freq_hz = false;
        has_gain_mode = false;
        sfd.clear();
    }

    void merge_from(const JsonOverride& o)
    {
        if (o.has_code) {
            has_code = true;
            code = o.code;
        }
        if (o.has_sync) {
            has_sync = true;
            sync = o.sync;
        }
        if (o.has_sfd) {
            has_sfd = true;
            sfd = o.sfd;
        }
        if (o.has_sts) {
            has_sts = true;
            sts = o.sts;
        }
        if (o.psdu_mode != PsduMode::None) {
            psdu_mode = o.psdu_mode;
            if (o.psdu_mode == PsduMode::Bytes) {
                psdu_bytes = o.psdu_bytes;
            } else {
                psdu_bytes = 0;
                psdu_hex.assign(o.psdu_hex.begin(), o.psdu_hex.end());
            }
        }
        if (o.has_scale) {
            has_scale = true;
            scale = o.scale;
        }
        if (o.has_pri_ms) {
            has_pri_ms = true;
            pri_ms = o.pri_ms;
        }
        if (o.has_cfo_hz) {
            has_cfo_hz = true;
            cfo_hz = o.cfo_hz;
        }
        if (o.has_freq_hz) {
            has_freq_hz = true;
            freq_hz = o.freq_hz;
        }
        if (o.has_gain_mode) {
            has_gain_mode = true;
            gain_mode = o.gain_mode;
        }
    }
};

struct JsonScanner {
    const std::string& s;
    size_t i = 0;

    void ws()
    {
        while (i < s.size() &&
               std::isspace(static_cast<unsigned char>(s[i])))
            ++i;
    }

    bool at_end() const { return i == s.size(); }

    char peek() const { return i < s.size() ? s[i] : '\0'; }

    bool eat(char c)
    {
        if (peek() == c) {
            ++i;
            return true;
        }
        return false;
    }

    bool fail(std::string& error, const char* msg) const
    {
        error = std::string(msg) + " at offset " + std::to_string(i);
        return false;
    }

    bool string_lit(std::string& out, std::string& error)
    {
        out.clear();
        if (!eat('"'))
            return fail(error, "expected string");
        while (i < s.size()) {
            const unsigned char c = static_cast<unsigned char>(s[i++]);
            if (c == '"')
                return true;
            if (c == '\\') {
                if (i >= s.size())
                    return fail(error, "unterminated escape");
                const char e = s[i++];
                switch (e) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    if (i + 4 > s.size())
                        return fail(error, "bad \\u escape");
                    // Keys/values in this vocabulary are ASCII; preserve a
                    // visible placeholder for non-ASCII code units.
                    int v = 0;
                    for (int k = 0; k < 4; ++k) {
                        const char h = s[i + static_cast<size_t>(k)];
                        int d;
                        if (h >= '0' && h <= '9')
                            d = h - '0';
                        else if (h >= 'a' && h <= 'f')
                            d = h - 'a' + 10;
                        else if (h >= 'A' && h <= 'F')
                            d = h - 'A' + 10;
                        else
                            return fail(error, "bad \\u escape");
                        v = (v << 4) | d;
                    }
                    i += 4;
                    out.push_back(v < 0x80 ? static_cast<char>(v) : '?');
                    break;
                }
                default:
                    return fail(error, "bad escape");
                }
            } else {
                out.push_back(static_cast<char>(c));
            }
        }
        return fail(error, "unterminated string");
    }

    bool parse_uint(double v, size_t lo, size_t hi,
                    const char* name, size_t& out, std::string& error)
    {
        if (!std::isfinite(v) || v < 0.0 ||
            v != std::floor(v) ||
            v < static_cast<double>(lo) ||
            v > static_cast<double>(hi)) {
            error = std::string(name) + " is out of range";
            return false;
        }
        out = static_cast<size_t>(v);
        return true;
    }

    bool member(const std::string& key, JsonOverride& ov, std::string& error)
    {
        if (peek() == '"') {
            std::string val;
            if (!string_lit(val, error))
                return false;
            if (key == "sfd") {
                const int8_t* data = nullptr;
                size_t n = 0;
                if (!openuwb::hrp::tx::detail::sfd_lookup(val.c_str(), data, n) || n == 0) {
                    error = "unknown sfd mode: " + val;
                    return false;
                }
                ov.has_sfd = true;
                ov.sfd = val;
            } else if (key == "gain_mode") {
                if (val == "auto") {
                    ov.has_gain_mode = true;
                    ov.gain_mode = hrp::tx::TxGainMode::AutoPeak;
                } else if (val == "fixed") {
                    ov.has_gain_mode = true;
                    ov.gain_mode = hrp::tx::TxGainMode::FixedNominal;
                } else if (val == "explicit") {
                    ov.has_gain_mode = true;
                    ov.gain_mode = hrp::tx::TxGainMode::ExplicitScale;
                } else {
                    error = "unknown gain_mode: " + val;
                    return false;
                }
            } else if (key == "psdu_hex") {
                std::string hex;
                for (char c : val) {
                    if (!std::isspace(static_cast<unsigned char>(c)))
                        hex.push_back(c);
                }
                if (hex.size() >= 2 && hex[0] == '0' &&
                    (hex[1] == 'x' || hex[1] == 'X'))
                    hex.erase(0, 2);
                if (hex.size() % 2 != 0) {
                    error = "psdu_hex must contain whole bytes";
                    return false;
                }
                if (hex.size() / 2 > kMaxPsduBytes) {
                    error = "psdu_hex exceeds 125 bytes";
                    return false;
                }
                std::vector<uint8_t> bytes;
                bytes.reserve(hex.size() / 2);
                for (size_t k = 0; k < hex.size(); k += 2) {
                    auto nibble = [](char c, int& out) {
                        if (c >= '0' && c <= '9') {
                            out = c - '0';
                            return true;
                        }
                        if (c >= 'a' && c <= 'f') {
                            out = c - 'a' + 10;
                            return true;
                        }
                        if (c >= 'A' && c <= 'F') {
                            out = c - 'A' + 10;
                            return true;
                        }
                        return false;
                    };
                    int hi = 0;
                    int lo = 0;
                    if (!nibble(hex[k], hi) || !nibble(hex[k + 1], lo)) {
                        error = "psdu_hex contains a non-hex digit";
                        return false;
                    }
                    bytes.push_back(static_cast<uint8_t>((hi << 4) | lo));
                }
                ov.psdu_mode = JsonOverride::PsduMode::Hex;
                ov.psdu_bytes = 0;
                ov.psdu_hex.assign(bytes.begin(), bytes.end());
            }
            // Unknown string keys are ignored.
            return true;
        }

        if (s.compare(i, 4, "true") == 0) {
            i += 4;
            if (key == "sts") {
                ov.has_sts = true;
                ov.sts = true;
            }
            return true;
        }
        if (s.compare(i, 5, "false") == 0) {
            i += 5;
            if (key == "sts") {
                ov.has_sts = true;
                ov.sts = false;
            }
            return true;
        }
        if (s.compare(i, 4, "null") == 0) {
            i += 4;
            return true;
        }

        const char* begin = s.c_str() + i;
        char* end = nullptr;
        const double v = std::strtod(begin, &end);
        if (end == begin)
            return fail(error, "expected a JSON value");
        i += static_cast<size_t>(end - begin);
        if (!std::isfinite(v)) {
            error = "non-finite number";
            return false;
        }

        if (key == "code") {
            size_t n = 0;
            if (!parse_uint(v, 0, 255, "code", n, error))
                return false;
            ov.has_code = true;
            ov.code = n;
        } else if (key == "sync") {
            size_t n = 0;
            if (!parse_uint(v, 1, kMaxSyncRepetitions, "sync", n, error))
                return false;
            ov.has_sync = true;
            ov.sync = n;
        } else if (key == "sts") {
            ov.has_sts = true;
            ov.sts = v != 0.0;
        } else if (key == "psdu_bytes") {
            size_t n = 0;
            if (!parse_uint(v, 0, kMaxPsduBytes, "psdu_bytes", n, error))
                return false;
            ov.psdu_mode = JsonOverride::PsduMode::Bytes;
            ov.psdu_bytes = n;
            ov.psdu_hex.clear();
        } else if (key == "scale") {
            ov.has_scale = true;
            ov.scale = static_cast<float>(v);
        } else if (key == "pri_ms") {
            if (v < 0.0) {
                error = "pri_ms must be >= 0";
                return false;
            }
            ov.has_pri_ms = true;
            ov.pri_ms = v;
        } else if (key == "cfo_hz") {
            ov.has_cfo_hz = true;
            ov.cfo_hz = v;
        } else if (key == "freq_hz") {
            ov.has_freq_hz = true;
            ov.freq_hz = v;
        }
        // Unknown numeric keys are ignored.
        return true;
    }

    bool parse_object(JsonOverride& ov, std::string& error)
    {
        ws();
        if (!eat('{'))
            return fail(error, "expected '{'");
        ws();
        if (eat('}')) {
            ws();
            return at_end() || fail(error, "trailing characters");
        }
        for (;;) {
            ws();
            std::string key;
            if (!string_lit(key, error))
                return false;
            ws();
            if (!eat(':'))
                return fail(error, "expected ':'");
            ws();
            if (!member(key, ov, error))
                return false;
            ws();
            if (eat(','))
                continue;
            if (eat('}'))
                break;
            return fail(error, "expected ',' or '}'");
        }
        ws();
        if (!at_end())
            return fail(error, "trailing characters");
        return true;
    }
};

bool parse_json_line(const std::string& line,
                     JsonOverride& ov,
                     std::string& error)
{
    JsonScanner sc{line, 0};
    return sc.parse_object(ov, error);
}

} // namespace

// ---------------------------------------------------------------------------
// estimate_native_tx_samples
// ---------------------------------------------------------------------------

size_t estimate_native_tx_samples(const openuwb::hrp::tx::HrpModConfig& cfg,
                                  size_t psdu_bytes,
                                  bool append_fcs,
                                  double native_rate_hz)
{
    if (psdu_bytes > kMaxPsduBytes || !std::isfinite(native_rate_hz))
        return 0;

    std::string ignored;
    if (!validate_mod_cfg(cfg, ignored))
        return 0;

    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    if (!openuwb::hrp::tx::detail::sfd_lookup(cfg.sfd_mode, sfd, n_sfd) || n_sfd == 0)
        return 0;

    const size_t wire = psdu_bytes + (append_fcs ? 2u : 0u);
    const size_t work =
        openuwb::hrp::tx::packet_samples_998p4(cfg.sync_repetitions, n_sfd, wire,
                                  cfg.insert_sts, &cfg.pulse);
    if (work == 0)
        return 0;

    uint32_t interp = 0;
    if (support::rate_matches_strict(support::kNativeRate737p28MHz, native_rate_hz,
                                 support::kUhdReadbackRateRelTol)) {
        interp = kResamplerInterp737;
    } else if (support::rate_matches_strict(support::kNativeRate491p52MHz, native_rate_hz,
                                        support::kUhdReadbackRateRelTol)) {
        interp = kResamplerInterp491;
    } else {
        return 0;
    }

    const int64_t num = (static_cast<int64_t>(work) - 1) *
                            static_cast<int64_t>(interp) +
                        static_cast<int64_t>(kResamplerTaps);
    if (num <= 0)
        return 0;
    return static_cast<size_t>(
        (num + static_cast<int64_t>(kResamplerDecim) - 1) /
        static_cast<int64_t>(kResamplerDecim));
}

// ---------------------------------------------------------------------------
// StaticFrameSource
// ---------------------------------------------------------------------------

StaticFrameSource::StaticFrameSource(const StaticFrameSourceConfig& cfg)
    : cfg_(cfg)
{
    hint_ = estimate_native_tx_samples(cfg_.mod_cfg, cfg_.psdu.size(),
                                       cfg_.append_fcs,
                                       kUpperBoundNativeRateHz);
}

bool StaticFrameSource::prepare(std::string& error)
{
    error.clear();
    if (!validate_psdu_size(cfg_.psdu.size(), cfg_.append_fcs, error))
        return false;
    if (!validate_mod_cfg(cfg_.mod_cfg, error))
        return false;
    hint_ = estimate_native_tx_samples(cfg_.mod_cfg, cfg_.psdu.size(),
                                       cfg_.append_fcs,
                                       kUpperBoundNativeRateHz);
    if (hint_ == 0) {
        error = "invalid static frame configuration";
        return false;
    }
    return true;
}

TxFrameStatus StaticFrameSource::next_frame(uint64_t seq,
                                            openuwb::hrp::tx::TxFrameSpec& out,
                                            std::string& error)
{
    error.clear();
    const size_t n = std::min(cfg_.psdu.size(), kMaxPsduBytes);
    assign_psdu(out.psdu, cfg_.psdu.data(), n);
    out.seq = seq;
    copy_mod_cfg(out.mod_cfg, cfg_.mod_cfg);
    out.append_fcs = cfg_.append_fcs;
    out.gain_mode = cfg_.gain_mode;
    out.amplitude_scale = cfg_.amplitude_scale;
    out.sc16_scale = cfg_.sc16_scale;
    out.nominal_peak = 0.0f;
    out.digital_cfo_hz = cfg_.digital_cfo_hz;
    out.pri_ticks_override = 0;
    out.center_freq_hz_override = 0.0;
    return TxFrameStatus::Ready;
}

// ---------------------------------------------------------------------------
// DynamicSeqFrameSource
// ---------------------------------------------------------------------------

DynamicSeqFrameSource::DynamicSeqFrameSource(
    const DynamicSeqFrameSourceConfig& cfg)
    : cfg_(cfg)
{
}

size_t DynamicSeqFrameSource::max_native_samples_hint() const
{
    const size_t n =
        std::min(kMaxPsduBytes, std::max<size_t>(cfg_.psdu.size(), 4));
    return estimate_native_tx_samples(cfg_.mod_cfg, n, cfg_.append_fcs,
                                      kUpperBoundNativeRateHz);
}

bool DynamicSeqFrameSource::prepare(std::string& error)
{
    error.clear();
    if (!validate_psdu_size(cfg_.psdu.size(), cfg_.append_fcs, error))
        return false;
    if (!validate_mod_cfg(cfg_.mod_cfg, error))
        return false;
    if (max_native_samples_hint() == 0) {
        error = "invalid dynamic-seq frame configuration";
        return false;
    }
    return true;
}

TxFrameStatus DynamicSeqFrameSource::next_frame(uint64_t seq,
                                                openuwb::hrp::tx::TxFrameSpec& out,
                                                std::string& error)
{
    error.clear();
    const size_t base_n = std::min(cfg_.psdu.size(), kMaxPsduBytes);
    const size_t n = std::max<size_t>(base_n, 4);
    if (out.psdu.capacity() < n)
        out.psdu.reserve(n);
    out.psdu.resize(n);
    if (base_n > 0)
        std::copy(cfg_.psdu.begin(), cfg_.psdu.begin() + base_n,
                  out.psdu.begin());
    if (n > base_n)
        std::fill(out.psdu.begin() + base_n, out.psdu.end(), 0);

    write_le32(out.psdu.data(), static_cast<uint32_t>(seq));

    out.seq = seq;
    copy_mod_cfg(out.mod_cfg, cfg_.mod_cfg);
    out.append_fcs = cfg_.append_fcs;
    out.gain_mode = cfg_.gain_mode;
    out.amplitude_scale = cfg_.amplitude_scale;
    out.sc16_scale = cfg_.sc16_scale;
    out.nominal_peak = 0.0f;
    out.digital_cfo_hz = cfg_.digital_cfo_hz;
    out.pri_ticks_override = 0;
    out.center_freq_hz_override = 0.0;
    return TxFrameStatus::Ready;
}

// ---------------------------------------------------------------------------
// StreamDataFrameSource
// ---------------------------------------------------------------------------

struct StreamDataFrameSource::Impl {
    explicit Impl(const StreamFrameSourceConfig& c)
        : cfg(c)
    {
        std::string ignored;
        if (validate_stream_cfg(cfg, ignored)) {
            cap = stream_payload_capacity(cfg);
            hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                              true,
                                              kUpperBoundNativeRateHz);
        }
    }

    ~Impl() { close(); }

    enum class ChunkState { Data, Eof, Again, Stopped, Error };
    enum class CollectState {
        Full,
        ShortEof,
        EmptyEof,
        Underrun,
        Stopped,
        Error
    };

    StreamFrameSourceConfig cfg;
    size_t hint = 0;
    size_t cap = 0;

    int fd = -1;
    bool own_fd = false;
    bool stdin_nonblock = false;
    int stdin_saved_flags = -1;

    bool prepared = false;
    bool eof = false;

    std::atomic<bool> stop{false};
    std::vector<uint8_t> stage;
    size_t stage_len = 0;

    // UDP leftover after a datagram larger than the current frame.
    std::vector<uint8_t> pending;
    size_t pending_off = 0;
    std::vector<uint8_t> udp_scratch;

    void close()
    {
        if (fd >= 0) {
            if (own_fd)
                ::close(fd);
            fd = -1;
        }
        own_fd = false;
        if (stdin_nonblock) {
            if (stdin_saved_flags >= 0)
                (void)::fcntl(STDIN_FILENO, F_SETFL, stdin_saved_flags);
            stdin_nonblock = false;
            stdin_saved_flags = -1;
        }
        clear_pending();
    }

    void clear_pending()
    {
        pending.clear();
        pending_off = 0;
    }

    void set_stdin_nonblock(std::string& error)
    {
        const int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
        if (flags < 0) {
            error = "failed to read stdin flags: ";
            error += std::strerror(errno);
            return;
        }
        if (!stdin_nonblock) {
            stdin_saved_flags = flags;
            stdin_nonblock = true;
        }
        if (::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) != 0) {
            error = "failed to set stdin non-blocking: ";
            error += std::strerror(errno);
        }
    }

    // Fill the staging buffer up to cap() bytes.  Block waits; the other
    // policies return Underrun while leaving already-staged bytes intact so a
    // SkipSlot / Idle frame does not lose stream data.
    CollectState collect(std::string& error)
    {
        while (stage_len < cap) {
            if (stop.load(std::memory_order_acquire))
                return CollectState::Stopped;

            size_t got = 0;
            const ChunkState st =
                read_chunk(stage.data() + stage_len, cap - stage_len, got,
                           error);
            switch (st) {
            case ChunkState::Data:
                stage_len += got;
                continue;
            case ChunkState::Eof:
                eof = true;
                return stage_len > 0 ? CollectState::ShortEof
                                     : CollectState::EmptyEof;
            case ChunkState::Stopped:
                return CollectState::Stopped;
            case ChunkState::Error:
                return CollectState::Error;
            case ChunkState::Again:
                if (cfg.underrun != TxUnderrunPolicy::Block)
                    return CollectState::Underrun;
                if (!wait_readable(fd, stop)) {
                    if (stop.load(std::memory_order_acquire))
                        return CollectState::Stopped;
                }
                continue;
            }
        }
        return CollectState::Full;
    }

    ChunkState read_chunk(uint8_t* dst, size_t need, size_t& got,
                          std::string& error)
    {
        got = 0;
        if (cfg.input == TxStreamInput::Udp)
            return read_udp(dst, need, got, error);
        return read_fd(dst, need, got, error);
    }

    ChunkState read_fd(uint8_t* dst, size_t need, size_t& got,
                       std::string& error)
    {
        ssize_t r;
        do {
            r = ::read(fd, dst, need);
        } while (r < 0 && errno == EINTR);
        if (r > 0) {
            got = static_cast<size_t>(r);
            return ChunkState::Data;
        }
        if (r == 0)
            return ChunkState::Eof;
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return ChunkState::Again;
        error = "stream read failed: ";
        error += std::strerror(errno);
        return ChunkState::Error;
    }

    ChunkState read_udp(uint8_t* dst, size_t need, size_t& got,
                        std::string& error)
    {
        if (pending_off < pending.size()) {
            const size_t take = std::min(need, pending.size() - pending_off);
            std::memcpy(dst, pending.data() + pending_off, take);
            pending_off += take;
            if (pending_off == pending.size()) {
                pending.clear();
                pending_off = 0;
            }
            got = take;
            return ChunkState::Data;
        }

        ssize_t r;
        do {
            r = ::recvfrom(fd, udp_scratch.data(), udp_scratch.size(), 0,
                           nullptr, nullptr);
        } while (r < 0 && errno == EINTR);
        if (r < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
                return ChunkState::Again;
            error = "UDP receive failed: ";
            error += std::strerror(errno);
            return ChunkState::Error;
        }
        if (r == 0)
            return ChunkState::Again; // zero-length datagram: keep waiting

        pending.assign(udp_scratch.begin(), udp_scratch.begin() + r);
        pending_off = 0;
        const size_t take = std::min(need, pending.size());
        std::memcpy(dst, pending.data(), take);
        pending_off = take;
        if (pending_off == pending.size()) {
            pending.clear();
            pending_off = 0;
        }
        got = take;
        return ChunkState::Data;
    }

    TxFrameStatus end_of_input_policy(uint64_t seq, openuwb::hrp::tx::TxFrameSpec& out)
    {
        switch (cfg.underrun) {
        case TxUnderrunPolicy::Block:
        case TxUnderrunPolicy::Stop:
            return TxFrameStatus::EndOfStream;
        case TxUnderrunPolicy::Skip:
            return TxFrameStatus::SkipSlot;
        case TxUnderrunPolicy::Idle:
            emit_idle_frame(cfg, seq, out);
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::EndOfStream;
    }

    bool prepare(std::string& error)
    {
        close();
        error.clear();
        stop.store(false, std::memory_order_release);
        prepared = false;
        eof = false;
        stage_len = 0;

        if (!validate_stream_cfg(cfg, error))
            return false;
        cap = stream_payload_capacity(cfg);
        hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                          true,
                                          kUpperBoundNativeRateHz);
        if (hint == 0) {
            error = "invalid stream frame configuration";
            return false;
        }

        stage.assign(cap, 0);
        stage_len = 0;
        pending.clear();
        pending_off = 0;

        switch (cfg.input) {
        case TxStreamInput::File:
            if (cfg.path.empty()) {
                error = "data file path is empty";
                return false;
            }
            fd = ::open(cfg.path.c_str(), O_RDONLY);
            if (fd < 0) {
                error = "cannot open data file " + cfg.path + ": " +
                        std::strerror(errno);
                return false;
            }
            own_fd = true;
            break;
        case TxStreamInput::Stdin:
            fd = STDIN_FILENO;
            own_fd = false;
            set_stdin_nonblock(error);
            if (!error.empty())
                return false;
            break;
        case TxStreamInput::Udp:
            if (cfg.udp_port == 0) {
                error = "udp_port must be non-zero";
                return false;
            }
            fd = open_udp_socket(cfg.udp_bind, cfg.udp_port,
                                 cfg.queue_depth * 1024, error);
            if (fd < 0)
                return false;
            own_fd = true;
            udp_scratch.assign(kUdpScratchBytes, 0);
            pending.reserve(kUdpScratchBytes);
            break;
        case TxStreamInput::PushQueue:
            error = "StreamDataFrameSource does not own a push queue; "
                    "use PushQueueTxSource";
            return false;
        }

        prepared = true;
        return true;
    }

    TxFrameStatus next_frame(uint64_t seq, openuwb::hrp::tx::TxFrameSpec& out,
                             std::string& error)
    {
        error.clear();
        if (!prepared) {
            error = "StreamDataFrameSource::next_frame before prepare()";
            return TxFrameStatus::Error;
        }
        if (stop.load(std::memory_order_acquire))
            return TxFrameStatus::EndOfStream;

        // Reserve the caller's PSDU storage once; subsequent calls only
        // resize within it.
        if (out.psdu.capacity() < cfg.psdu_bytes)
            out.psdu.reserve(cfg.psdu_bytes);

        if (eof && stage_len == 0)
            return end_of_input_policy(seq, out);

        const CollectState st = collect(error);
        switch (st) {
        case CollectState::Error:
            return TxFrameStatus::Error;
        case CollectState::Stopped:
            return TxFrameStatus::EndOfStream;
        case CollectState::Underrun:
            // Stage bytes (if any) survive for the next slot.
            return end_of_input_policy(seq, out);
        case CollectState::EmptyEof:
            return end_of_input_policy(seq, out);
        case CollectState::ShortEof: {
            const size_t n = stage_len;
            emit_sliced_frame(cfg, seq, stage.data(), n,
                              cfg.pad_short_tail, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        case CollectState::Full:
            emit_sliced_frame(cfg, seq, stage.data(), cap, false, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::Error;
    }
};

StreamDataFrameSource::StreamDataFrameSource(const StreamFrameSourceConfig& cfg)
    : impl_(new Impl(cfg))
{
}

StreamDataFrameSource::~StreamDataFrameSource() = default;

size_t StreamDataFrameSource::max_native_samples_hint() const
{
    return impl_->hint;
}

bool StreamDataFrameSource::prepare(std::string& error)
{
    return impl_->prepare(error);
}

TxFrameStatus StreamDataFrameSource::next_frame(uint64_t seq,
                                                openuwb::hrp::tx::TxFrameSpec& out,
                                                std::string& error)
{
    return impl_->next_frame(seq, out, error);
}

void StreamDataFrameSource::request_stop()
{
    impl_->stop.store(true, std::memory_order_release);
}

bool StreamDataFrameSource::stop_requested() const
{
    return impl_->stop.load(std::memory_order_acquire);
}

// ---------------------------------------------------------------------------
// PushQueueTxSource
// ---------------------------------------------------------------------------

struct PushQueueTxSource::Impl {
    explicit Impl(const StreamFrameSourceConfig& c)
        : cfg(c)
    {
        std::string ignored;
        if (validate_stream_cfg(cfg, ignored)) {
            cap = stream_payload_capacity(cfg);
            hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                              true,
                                              kUpperBoundNativeRateHz);
        }
    }

    enum class CollectState {
        Full,
        ShortEof,
        EmptyEof,
        Underrun,
        Stopped
    };

    StreamFrameSourceConfig cfg;
    size_t hint = 0;
    size_t cap = 0;
    std::atomic<bool> prepared{ false };

    std::mutex mu;
    std::condition_variable cv;
    std::deque<uint8_t> queue;
    // One entry per successful push_bytes() call.  queue_depth counts those
    // chunks (see the header comment in this file), not raw bytes: the
    // default 64 is a sane backlog of producer writes, whereas 64 bytes would
    // not even hold one 125-byte PSDU.
    std::deque<size_t> chunk_sizes;
    bool closed = false;

    std::atomic<bool> stop{false};
    std::vector<uint8_t> stage;
    size_t stage_len = 0;

    size_t depth() const
    {
        return cfg.queue_depth ? cfg.queue_depth : 1;
    }

    bool prepare(std::string& error)
    {
        error.clear();
        stop.store(false, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lk(mu);
            queue.clear();
            chunk_sizes.clear();
            closed = false;
        }
        cv.notify_all();
        prepared.store(false, std::memory_order_release);
        stage_len = 0;

        if (!validate_stream_cfg(cfg, error))
            return false;
        if (cfg.queue_depth == 0) {
            error = "queue_depth must be >= 1";
            return false;
        }
        cap = stream_payload_capacity(cfg);
        hint = estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu_bytes,
                                          true,
                                          kUpperBoundNativeRateHz);
        if (hint == 0) {
            error = "invalid push-queue frame configuration";
            return false;
        }
        stage.assign(cap, 0);
        stage_len = 0;
        prepared.store(true, std::memory_order_release);
        return true;
    }

    bool push_bytes(const uint8_t* data, size_t len, std::string& error)
    {
        error.clear();
        if (!prepared.load(std::memory_order_acquire)) {
            error = "PushQueueTxSource::push_bytes before prepare()";
            return false;
        }
        if (len == 0)
            return true;
        if (!data) {
            error = "push_bytes: null data";
            return false;
        }

        std::unique_lock<std::mutex> lk(mu);
        if (cfg.underrun == TxUnderrunPolicy::Block) {
            cv.wait(lk, [&] {
                return stop.load(std::memory_order_acquire) || closed ||
                       chunk_sizes.size() < depth();
            });
        }
        if (stop.load(std::memory_order_acquire)) {
            error = "push_bytes: source stopped";
            return false;
        }
        if (closed) {
            error = "push_bytes: input closed";
            return false;
        }
        if (chunk_sizes.size() >= depth())
            return false; // full; caller retries (non-Block contract)

        queue.insert(queue.end(), data, data + len);
        chunk_sizes.push_back(len);
        cv.notify_all();
        return true;
    }

    void close_input()
    {
        {
            std::lock_guard<std::mutex> lk(mu);
            closed = true;
        }
        cv.notify_all();
    }

    CollectState collect(std::string& error)
    {
        (void)error;
        if (stage_len >= cap)
            return CollectState::Full;

        std::unique_lock<std::mutex> lk(mu);
        while (stage_len < cap) {
            if (stop.load(std::memory_order_acquire))
                return CollectState::Stopped;

            if (!queue.empty()) {
                size_t front = chunk_sizes.empty() ? queue.size()
                                                   : chunk_sizes.front();
                const size_t take = std::min(
                    {cap - stage_len, front, queue.size()});
                for (size_t k = 0; k < take; ++k) {
                    stage[stage_len++] = queue.front();
                    queue.pop_front();
                }
                if (!chunk_sizes.empty()) {
                    chunk_sizes.front() -= take;
                    if (chunk_sizes.front() == 0)
                        chunk_sizes.pop_front();
                }
                cv.notify_all();
                continue;
            }

            if (closed)
                return stage_len > 0 ? CollectState::ShortEof
                                     : CollectState::EmptyEof;

            switch (cfg.underrun) {
            case TxUnderrunPolicy::Block:
                cv.wait_for(lk, std::chrono::milliseconds(50));
                continue;
            case TxUnderrunPolicy::Skip:
            case TxUnderrunPolicy::Idle:
            case TxUnderrunPolicy::Stop:
                return CollectState::Underrun;
            }
        }
        return CollectState::Full;
    }

    TxFrameStatus end_of_input_policy(uint64_t seq, openuwb::hrp::tx::TxFrameSpec& out)
    {
        switch (cfg.underrun) {
        case TxUnderrunPolicy::Block:
        case TxUnderrunPolicy::Stop:
            return TxFrameStatus::EndOfStream;
        case TxUnderrunPolicy::Skip:
            return TxFrameStatus::SkipSlot;
        case TxUnderrunPolicy::Idle:
            emit_idle_frame(cfg, seq, out);
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::EndOfStream;
    }

    TxFrameStatus next_frame(uint64_t seq, openuwb::hrp::tx::TxFrameSpec& out,
                             std::string& error)
    {
        error.clear();
        if (!prepared.load(std::memory_order_acquire)) {
            error = "PushQueueTxSource::next_frame before prepare()";
            return TxFrameStatus::Error;
        }
        if (stop.load(std::memory_order_acquire))
            return TxFrameStatus::EndOfStream;

        if (out.psdu.capacity() < cfg.psdu_bytes)
            out.psdu.reserve(cfg.psdu_bytes);

        const CollectState st = collect(error);
        switch (st) {
        case CollectState::Stopped:
            return TxFrameStatus::EndOfStream;
        case CollectState::Underrun:
            return end_of_input_policy(seq, out);
        case CollectState::EmptyEof:
            return end_of_input_policy(seq, out);
        case CollectState::ShortEof: {
            const size_t n = stage_len;
            emit_sliced_frame(cfg, seq, stage.data(), n,
                              cfg.pad_short_tail, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        case CollectState::Full:
            emit_sliced_frame(cfg, seq, stage.data(), cap, false, out);
            stage_len = 0;
            return TxFrameStatus::Ready;
        }
        return TxFrameStatus::Error;
    }
};

PushQueueTxSource::PushQueueTxSource(const StreamFrameSourceConfig& cfg)
    : impl_(new Impl(cfg))
{
}

PushQueueTxSource::~PushQueueTxSource()
{
    impl_->stop.store(true, std::memory_order_release);
    impl_->cv.notify_all();
}

bool PushQueueTxSource::prepare(std::string& error)
{
    return impl_->prepare(error);
}

size_t PushQueueTxSource::max_native_samples_hint() const
{
    return impl_->hint;
}

TxFrameStatus PushQueueTxSource::next_frame(uint64_t seq,
                                            openuwb::hrp::tx::TxFrameSpec& out,
                                            std::string& error)
{
    return impl_->next_frame(seq, out, error);
}

void PushQueueTxSource::request_stop()
{
    impl_->stop.store(true, std::memory_order_release);
    impl_->cv.notify_all();
}

bool PushQueueTxSource::stop_requested() const
{
    return impl_->stop.load(std::memory_order_acquire);
}

bool PushQueueTxSource::push_bytes(const uint8_t* data, size_t len,
                                   std::string& error)
{
    return impl_->push_bytes(data, len, error);
}

void PushQueueTxSource::close_input()
{
    impl_->close_input();
}

// ---------------------------------------------------------------------------
// ScheduleFrameSource
// ---------------------------------------------------------------------------

struct ScheduleFrameSource::Impl {
    explicit Impl(const TxScheduleConfig& c)
        : cfg(c)
    {
        // Own the base SFD spelling so the pointer copied into every spec
        // never depends on the caller's string lifetime.
        if (cfg.base_mod_cfg.sfd_mode)
            cfg.base_mod_cfg.sfd_mode = intern_sfd(cfg.base_mod_cfg.sfd_mode);

        std::string ignored;
        if (validate_mod_cfg(cfg.base_mod_cfg, ignored)) {
            size_t max_sync = cfg.base_mod_cfg.sync_repetitions;
            for (size_t v : cfg.sync_seq)
                max_sync = std::max(max_sync, v);
            size_t max_psdu = cfg.base_psdu.size();
            for (size_t v : cfg.psdu_bytes_seq)
                max_psdu = std::max(max_psdu, v);
            bool any_sts = cfg.base_mod_cfg.insert_sts;
            for (uint8_t v : cfg.sts_seq)
                any_sts = any_sts || v != 0;
            openuwb::hrp::tx::HrpModConfig hcfg = cfg.base_mod_cfg;
            hcfg.sync_repetitions = max_sync;
            hcfg.insert_sts = any_sts;
            hint = estimate_native_tx_samples(
                hcfg, std::min(max_psdu, kMaxPsduBytes), cfg.append_fcs,
                cfg.native_rate_hz);
        }
    }

    ~Impl() { close_io(); }

    TxScheduleConfig cfg;
    size_t hint = 0;
    size_t max_psdu = kMaxPsduBytes;

    bool prepared = false;
    std::atomic<bool> stop{false};

    // Owning pool for every SFD spelling that may be copied into a spec.
    // std::deque keeps references (and therefore c_str() pointers) valid when
    // later entries are appended.
    std::deque<std::string> sfd_pool;
    std::vector<const char*> sfd_rotation;

    // JSONL schedule file.
    std::ifstream sched_file;
    std::string sched_line;
    JsonOverride sched_state;
    JsonOverride sched_line_ov;
    JsonOverride ctrl_ov;

    // Live control streams.
    int ctrl_udp_fd = -1;
    std::string ctrl_buf;
    bool ctrl_stdin_nonblock = false;
    int ctrl_stdin_saved_flags = -1;
    bool ctrl_stdin_eof = false;

    const char* intern_sfd(const std::string& s)
    {
        for (const auto& owned : sfd_pool) {
            if (owned == s)
                return owned.c_str();
        }
        sfd_pool.push_back(s);
        return sfd_pool.back().c_str();
    }

    void close_io()
    {
        if (sched_file.is_open())
            sched_file.close();
        if (ctrl_udp_fd >= 0) {
            ::close(ctrl_udp_fd);
            ctrl_udp_fd = -1;
        }
        if (ctrl_stdin_nonblock) {
            if (ctrl_stdin_saved_flags >= 0)
                (void)::fcntl(STDIN_FILENO, F_SETFL,
                              ctrl_stdin_saved_flags);
            ctrl_stdin_nonblock = false;
            ctrl_stdin_saved_flags = -1;
        }
    }

    int64_t ms_to_ticks(double ms) const
    {
        if (!(ms > 0.0) || !std::isfinite(ms))
            return 0;
        const double ticks = ms * 1e-3 * cfg.native_rate_hz;
        if (!std::isfinite(ticks))
            return std::numeric_limits<int64_t>::max();
        if (ticks >= static_cast<double>(
                         std::numeric_limits<int64_t>::max()))
            return std::numeric_limits<int64_t>::max();
        return static_cast<int64_t>(std::llround(ticks));
    }

    void apply_json(const JsonOverride& o, openuwb::hrp::tx::TxFrameSpec& out)
    {
        if (o.has_code)
            out.mod_cfg.code_index = o.code;
        if (o.has_sync)
            out.mod_cfg.sync_repetitions = o.sync;
        if (o.has_sfd)
            out.mod_cfg.sfd_mode = intern_sfd(o.sfd);
        if (o.has_sts)
            out.mod_cfg.insert_sts = o.sts;

        if (o.psdu_mode == JsonOverride::PsduMode::Bytes)
            resize_psdu_deterministic(out.psdu, o.psdu_bytes);
        else if (o.psdu_mode == JsonOverride::PsduMode::Hex)
            assign_psdu(out.psdu, o.psdu_hex.data(), o.psdu_hex.size());

        if (o.has_scale)
            out.amplitude_scale = o.scale;
        if (o.has_pri_ms)
            out.pri_ticks_override = ms_to_ticks(o.pri_ms);
        if (o.has_cfo_hz)
            out.digital_cfo_hz = o.cfo_hz;
        if (o.has_freq_hz)
            out.center_freq_hz_override = o.freq_hz;
        if (o.has_gain_mode)
            out.gain_mode = o.gain_mode;
    }

    void apply_rotation(uint64_t step, openuwb::hrp::tx::TxFrameSpec& out)
    {
        auto idx = [step](size_t n) { return static_cast<size_t>(step % n); };

        if (!cfg.code_seq.empty())
            out.mod_cfg.code_index = cfg.code_seq[idx(cfg.code_seq.size())];
        if (!cfg.sync_seq.empty())
            out.mod_cfg.sync_repetitions =
                cfg.sync_seq[idx(cfg.sync_seq.size())];
        if (!sfd_rotation.empty())
            out.mod_cfg.sfd_mode = sfd_rotation[idx(sfd_rotation.size())];
        if (!cfg.sts_seq.empty())
            out.mod_cfg.insert_sts =
                cfg.sts_seq[idx(cfg.sts_seq.size())] != 0;
        if (!cfg.psdu_bytes_seq.empty()) {
            resize_psdu_deterministic(
                out.psdu,
                cfg.psdu_bytes_seq[idx(cfg.psdu_bytes_seq.size())]);
        }
        if (!cfg.amplitude_scale_seq.empty()) {
            out.amplitude_scale =
                cfg.amplitude_scale_seq[idx(cfg.amplitude_scale_seq.size())];
        }
        if (!cfg.cfo_hz_seq.empty())
            out.digital_cfo_hz =
                cfg.cfo_hz_seq[idx(cfg.cfo_hz_seq.size())];
        if (!cfg.pri_ms_seq.empty())
            out.pri_ticks_override =
                ms_to_ticks(cfg.pri_ms_seq[idx(cfg.pri_ms_seq.size())]);
    }

    /// Read the next non-blank schedule line.  Returns false at terminal EOF
    /// or on error; *terminal is set for the EOF case.
    bool next_sched_line(JsonOverride& ov, bool& terminal, std::string& error)
    {
        terminal = false;
        unsigned rewinds = 0;
        for (;;) {
            if (!std::getline(sched_file, sched_line)) {
                if (sched_file.bad()) {
                    error = "schedule file read error";
                    return false;
                }
                if (!cfg.loop) {
                    terminal = true;
                    return false;
                }
                sched_file.clear();
                sched_file.seekg(0, std::ios::beg);
                if (!sched_file) {
                    error = "cannot rewind schedule file";
                    return false;
                }
                // A new loop starts from the CLI rotation only, so the last
                // overrides of the previous loop cannot leak forward.
                sched_state.reset();
                if (++rewinds > 1) {
                    error = "schedule file is empty";
                    return false;
                }
                continue;
            }
            if (!sched_line.empty() && sched_line.back() == '\r')
                sched_line.pop_back();
            if (is_blank(sched_line))
                continue;

            sched_line_ov.reset();
            std::string parse_error;
            if (!parse_json_line(sched_line, sched_line_ov, parse_error)) {
                error = "schedule file: " + parse_error;
                return false;
            }
            ov.merge_from(sched_line_ov);
            return true;
        }
    }

    bool set_control_stdin(std::string& error)
    {
        const int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
        if (flags < 0) {
            error = "failed to read stdin flags: ";
            error += std::strerror(errno);
            return false;
        }
        if (!ctrl_stdin_nonblock) {
            ctrl_stdin_saved_flags = flags;
            ctrl_stdin_nonblock = true;
        }
        if (::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) != 0) {
            error = "failed to set stdin non-blocking: ";
            error += std::strerror(errno);
            return false;
        }
        return true;
    }

    bool drain_control(JsonOverride& ov, std::string& error)
    {
        if (cfg.control_stdin && !ctrl_stdin_eof) {
            std::array<char, 4096> buf{};
            for (;;) {
                ssize_t r;
                do {
                    r = ::read(STDIN_FILENO, buf.data(), buf.size());
                } while (r < 0 && errno == EINTR);
                if (r > 0) {
                    ctrl_buf.append(buf.data(), static_cast<size_t>(r));
                    continue;
                }
                if (r == 0) {
                    ctrl_stdin_eof = true;
                    break;
                }
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    break;
                error = "control stdin read failed: ";
                error += std::strerror(errno);
                return false;
            }
        }

        if (ctrl_udp_fd >= 0) {
            std::array<char, 65536> buf{};
            for (;;) {
                ssize_t r;
                do {
                    r = ::recvfrom(ctrl_udp_fd, buf.data(), buf.size(), 0,
                                   nullptr, nullptr);
                } while (r < 0 && errno == EINTR);
                if (r > 0) {
                    ctrl_buf.append(buf.data(), static_cast<size_t>(r));
                    continue;
                }
                if (r == 0)
                    continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    break;
                error = "control UDP receive failed: ";
                error += std::strerror(errno);
                return false;
            }
        }

        // Extract complete lines; a line applies to the next frame only.
        size_t start = 0;
        for (;;) {
            const size_t nl = ctrl_buf.find('\n', start);
            if (nl == std::string::npos)
                break;
            std::string line = ctrl_buf.substr(start, nl - start);
            start = nl + 1;
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            if (is_blank(line))
                continue;
            JsonOverride line_ov;
            std::string parse_error;
            if (!parse_json_line(line, line_ov, parse_error)) {
                error = "control stream: " + parse_error;
                return false;
            }
            ov.merge_from(line_ov);
        }
        if (start > 0)
            ctrl_buf.erase(0, start);
        if (ctrl_buf.size() > 262144) {
            error = "control stream line exceeds 256 KiB";
            return false;
        }
        return true;
    }

    void scan_schedule_file(size_t& max_sync,
                            size_t& max_psdu,
                            bool& any_sts,
                            std::string& error)
    {
        std::ifstream scan(cfg.schedule_file);
        if (!scan) {
            error = "cannot open schedule file: " + cfg.schedule_file;
            return;
        }
        std::string line;
        JsonOverride tmp;
        size_t line_no = 0;
        size_t count = 0;
        while (std::getline(scan, line)) {
            ++line_no;
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            if (is_blank(line))
                continue;
            tmp.reset();
            std::string parse_error;
            if (!parse_json_line(line, tmp, parse_error)) {
                error = "schedule file line " + std::to_string(line_no) +
                        ": " + parse_error;
                return;
            }
            ++count;
            if (tmp.has_sync)
                max_sync = std::max(max_sync, tmp.sync);
            if (tmp.psdu_mode == JsonOverride::PsduMode::Bytes)
                max_psdu = std::max(max_psdu, tmp.psdu_bytes);
            else if (tmp.psdu_mode == JsonOverride::PsduMode::Hex)
                max_psdu = std::max(max_psdu, tmp.psdu_hex.size());
            if (tmp.has_sts && tmp.sts)
                any_sts = true;
        }
        if (count == 0) {
            error = "schedule file is empty";
            return;
        }
    }

    bool prepare(std::string& error)
    {
        close_io();
        error.clear();
        prepared = false;
        stop.store(false, std::memory_order_release);
        sched_state.reset();
        sched_line_ov.reset();
        ctrl_ov.reset();
        ctrl_buf.clear();
        ctrl_stdin_eof = false;
        // Do not clear sfd_pool: pointers already handed to in-flight specs
        // must stay valid across a prepare()/restart.
        sfd_rotation.clear();

        if (!validate_psdu_size(cfg.base_psdu.size(), cfg.append_fcs, error))
            return false;
        if (!validate_mod_cfg(cfg.base_mod_cfg, error))
            return false;
        if (!support::is_supported_uhd_native_rate(cfg.native_rate_hz)) {
            error = "native_rate_hz must be 737.28 MS/s or 491.52 MS/s";
            return false;
        }

        // Validate and intern base/rotation SFDs.
        if (cfg.base_mod_cfg.sfd_mode) {
            const int8_t* data = nullptr;
            size_t n = 0;
            if (!openuwb::hrp::tx::detail::sfd_lookup(cfg.base_mod_cfg.sfd_mode, data,
                                         n) || n == 0) {
                error = "invalid base SFD mode";
                return false;
            }
        }
        for (const auto& s : cfg.sfd_seq) {
            const int8_t* data = nullptr;
            size_t n = 0;
            if (!openuwb::hrp::tx::detail::sfd_lookup(s.c_str(), data, n) || n == 0) {
                error = "invalid sfd_seq entry: " + s;
                return false;
            }
            sfd_rotation.push_back(intern_sfd(s));
        }

        size_t max_sync = cfg.base_mod_cfg.sync_repetitions;
        size_t max_psdu = cfg.base_psdu.size();
        bool any_sts = cfg.base_mod_cfg.insert_sts;

        for (size_t v : cfg.sync_seq) {
            if (!validate_sync_value(v, error))
                return false;
            max_sync = std::max(max_sync, v);
        }
        for (size_t v : cfg.psdu_bytes_seq) {
            if (v > kMaxPsduBytes) {
                error = "psdu_bytes_seq exceeds 125";
                return false;
            }
            max_psdu = std::max(max_psdu, v);
        }
        for (uint8_t v : cfg.sts_seq) {
            if (v != 0)
                any_sts = true;
        }
        for (double v : cfg.pri_ms_seq) {
            if (!std::isfinite(v) || v < 0.0) {
                error = "pri_ms_seq contains an invalid value";
                return false;
            }
        }

        if (!cfg.schedule_file.empty()) {
            scan_schedule_file(max_sync, max_psdu, any_sts, error);
            if (!error.empty())
                return false;
        }

        const bool live_control =
            cfg.control_stdin || cfg.control_udp_port != 0;
        if (live_control) {
            // A live control line can raise sync/length arbitrarily; reserve
            // the largest synthesizer-supported frame as an upper bound.
            max_sync = std::max<size_t>(max_sync, kMaxSyncRepetitions);
            max_psdu = kMaxPsduBytes;
            any_sts = true;
        }
        if (max_sync > kMaxSyncRepetitions) {
            error = "sync override exceeds 2048";
            return false;
        }

        max_psdu = std::min(max_psdu, kMaxPsduBytes);
        const size_t hint_psdu = max_psdu;
        // Always reserve storage for a full PSDU: JSONL/control hex payloads
        // can still produce up to 125 bytes on any later frame.
        max_psdu = kMaxPsduBytes;

        openuwb::hrp::tx::HrpModConfig hint_cfg = cfg.base_mod_cfg;
        hint_cfg.sync_repetitions = max_sync;
        hint_cfg.insert_sts = any_sts;
        hint = estimate_native_tx_samples(hint_cfg, hint_psdu, cfg.append_fcs,
                                          cfg.native_rate_hz);
        if (hint == 0) {
            error = "invalid schedule frame configuration";
            return false;
        }

        if (!cfg.schedule_file.empty()) {
            sched_file.open(cfg.schedule_file, std::ios::in);
            if (!sched_file) {
                error = "cannot open schedule file: " + cfg.schedule_file;
                return false;
            }
        }

        if (cfg.control_stdin) {
            if (!set_control_stdin(error))
                return false;
        }
        if (cfg.control_udp_port != 0) {
            ctrl_udp_fd = open_udp_socket(cfg.control_udp_bind,
                                          cfg.control_udp_port, 65536, error);
            if (ctrl_udp_fd < 0)
                return false;
        }

        prepared = true;
        return true;
    }

    TxFrameStatus next_frame(uint64_t seq, openuwb::hrp::tx::TxFrameSpec& out,
                             std::string& error)
    {
        error.clear();
        if (!prepared) {
            error = "ScheduleFrameSource::next_frame before prepare()";
            return TxFrameStatus::Error;
        }
        if (stop.load(std::memory_order_acquire))
            return TxFrameStatus::EndOfStream;

        if (out.psdu.capacity() < max_psdu)
            out.psdu.reserve(max_psdu);

        out.seq = seq;
        copy_mod_cfg(out.mod_cfg, cfg.base_mod_cfg);
        assign_psdu(out.psdu, cfg.base_psdu.data(), cfg.base_psdu.size());
        out.append_fcs = cfg.append_fcs;
        out.gain_mode = cfg.gain_mode;
        out.amplitude_scale = cfg.base_amplitude_scale;
        out.sc16_scale = cfg.base_sc16_scale;
        out.nominal_peak = cfg.base_nominal_peak;
        out.digital_cfo_hz = cfg.base_digital_cfo_hz;
        out.pri_ticks_override = 0;
        out.center_freq_hz_override = 0.0;

        apply_rotation(seq, out);

        if (!cfg.schedule_file.empty()) {
            JsonOverride line_ov;
            bool terminal = false;
            if (!next_sched_line(line_ov, terminal, error))
                return terminal ? TxFrameStatus::EndOfStream
                                : TxFrameStatus::Error;
            sched_state.merge_from(line_ov);
        }
        apply_json(sched_state, out);

        if (cfg.control_stdin || ctrl_udp_fd >= 0) {
            ctrl_ov.reset();
            if (!drain_control(ctrl_ov, error))
                return TxFrameStatus::Error;
            apply_json(ctrl_ov, out);
        }

        return TxFrameStatus::Ready;
    }
};

ScheduleFrameSource::ScheduleFrameSource(const TxScheduleConfig& cfg)
    : impl_(new Impl(cfg))
{
    hint_ = impl_->hint;
}

ScheduleFrameSource::~ScheduleFrameSource() = default;

bool ScheduleFrameSource::prepare(std::string& error)
{
    const bool ok = impl_->prepare(error);
    hint_ = impl_->hint;
    return ok;
}

TxFrameStatus ScheduleFrameSource::next_frame(uint64_t seq,
                                              openuwb::hrp::tx::TxFrameSpec& out,
                                              std::string& error)
{
    return impl_->next_frame(seq, out, error);
}

void ScheduleFrameSource::request_stop()
{
    impl_->stop.store(true, std::memory_order_release);
}

bool ScheduleFrameSource::stop_requested() const
{
    return impl_->stop.load(std::memory_order_acquire);
}

// ---------------------------------------------------------------------------
// CompositeFrameSource
// ---------------------------------------------------------------------------

CompositeFrameSource::CompositeFrameSource(
    std::shared_ptr<ITxFrameSource> payload,
    std::shared_ptr<ITxFrameSource> schedule)
    : payload_(std::move(payload)), schedule_(std::move(schedule))
{
    if (payload_ && schedule_) {
        hint_ = std::max(payload_->max_native_samples_hint(),
                         schedule_->max_native_samples_hint());
    }
}

CompositeFrameSource::~CompositeFrameSource() = default;

size_t CompositeFrameSource::max_native_samples_hint() const
{
    return hint_;
}

bool CompositeFrameSource::prepare(std::string& error)
{
    error.clear();
    hint_ = 0;
    if (!payload_) {
        error = "composite payload source is null";
        return false;
    }
    if (!schedule_) {
        error = "composite schedule source is null";
        return false;
    }
    if (!payload_->prepare(error))
        return false;
    if (!schedule_->prepare(error))
        return false;
    hint_ = std::max(payload_->max_native_samples_hint(),
                     schedule_->max_native_samples_hint());
    return true;
}

TxFrameStatus CompositeFrameSource::next_frame(uint64_t seq,
                                               openuwb::hrp::tx::TxFrameSpec& out,
                                               std::string& error)
{
    error.clear();
    const TxFrameStatus ps = payload_->next_frame(seq, out, error);
    if (ps != TxFrameStatus::Ready)
        return ps;

    // Reuse one spec buffer across calls: schedule sources reserve their
    // PSDU storage on the first call, and a stack-local spec would reallocate
    // every frame.
    static thread_local openuwb::hrp::tx::TxFrameSpec sched;
    std::string sched_error;
    const TxFrameStatus ss = schedule_->next_frame(seq, sched, sched_error);
    if (ss == TxFrameStatus::Error) {
        error = sched_error;
        return TxFrameStatus::Error;
    }
    if (ss == TxFrameStatus::SkipSlot)
        return TxFrameStatus::SkipSlot;
    if (ss == TxFrameStatus::EndOfStream) {
        // Payload bytes remain authoritative; fall back to the payload's own
        // base PHY/gain fields.  (The schedule contributed nothing; the
        // payload is still Ready, so this is not an end-of-stream frame.)
        return TxFrameStatus::Ready;
    }

    // Schedule owns the PHY/RF description only; payload owns seq/psdu/FCS.
    copy_mod_cfg(out.mod_cfg, sched.mod_cfg);
    out.gain_mode = sched.gain_mode;
    out.amplitude_scale = sched.amplitude_scale;
    out.sc16_scale = sched.sc16_scale;
    out.nominal_peak = sched.nominal_peak;
    out.digital_cfo_hz = sched.digital_cfo_hz;
    out.pri_ticks_override = sched.pri_ticks_override;
    out.center_freq_hz_override = sched.center_freq_hz_override;
    return TxFrameStatus::Ready;
}

void CompositeFrameSource::request_stop()
{
    if (payload_)
        payload_->request_stop();
    if (schedule_)
        schedule_->request_stop();
}

bool CompositeFrameSource::stop_requested() const
{
    return (payload_ && payload_->stop_requested()) ||
           (schedule_ && schedule_->stop_requested());
}

} } // namespace runtime::tx
} // namespace openuwb

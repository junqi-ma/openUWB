/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * TX frame sources: pull-model frame descriptors for the real-time TX
 * pipeline.  See include/openuwb/runtime/tx/tx_frame_source.h for the frozen
 * contract.
 *
 * Implementation notes
 * --------------------
 *   - Every source reserves/reuses the caller's openuwb::runtime::tx::TxFrameScheduleSpec::synth.psdu storage.
 *     After the first next_frame() the steady-state path only resizes within
 *     the already reserved capacity.
 *   - File / stdin / UDP / queue input is sliced into fixed-size frames.
 *     A partial frame at EOF is emitted once (padded or short); a temporary
 *     underrun follows the configured TxUnderrunPolicy.
 *   - ScheduleFrameSource keeps all const char* SFD spellings in an owning
 *     pool so the pointer copied into ModConfig stays valid across calls.
 *   - JSONL is parsed with a tiny self-contained scanner (no third-party
 *     dependency).  Files/sockets/JSON are explicitly on the slow path and
 *     may allocate.
 */

#include <openuwb/runtime/tx/tx_frame_source.h>

#include <openuwb/radio/uhd_config.h>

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

#include "frame_source_internal.h"

namespace openuwb {
namespace runtime { namespace tx {

using namespace detail;

namespace {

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
    hrp::tx::GainMode gain_mode = hrp::tx::GainMode::FixedNominal;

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
                    ov.gain_mode = hrp::tx::GainMode::AutoPeak;
                } else if (val == "fixed") {
                    ov.has_gain_mode = true;
                    ov.gain_mode = hrp::tx::GainMode::FixedNominal;
                } else if (val == "explicit") {
                    ov.has_gain_mode = true;
                    ov.gain_mode = hrp::tx::GainMode::ExplicitScale;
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
            size_t max_psdu_local = cfg.base_psdu.size();
            for (size_t v : cfg.psdu_bytes_seq)
                max_psdu_local = std::max(max_psdu_local, v);
            bool any_sts = cfg.base_mod_cfg.insert_sts;
            for (uint8_t v : cfg.sts_seq)
                any_sts = any_sts || v != 0;
            openuwb::hrp::tx::ModConfig hcfg = cfg.base_mod_cfg;
            hcfg.sync_repetitions = max_sync;
            hcfg.insert_sts = any_sts;
            hint = estimate_native_tx_samples(
                hcfg, std::min(max_psdu_local, kMaxPsduBytes), cfg.append_fcs,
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

    void apply_json(const JsonOverride& o, openuwb::runtime::tx::TxFrameScheduleSpec& out)
    {
        if (o.has_code)
            out.synth.mod_cfg.code_index = o.code;
        if (o.has_sync)
            out.synth.mod_cfg.sync_repetitions = o.sync;
        if (o.has_sfd)
            out.synth.mod_cfg.sfd_mode = intern_sfd(o.sfd);
        if (o.has_sts)
            out.synth.mod_cfg.insert_sts = o.sts;

        if (o.psdu_mode == JsonOverride::PsduMode::Bytes)
            resize_psdu_deterministic(out.synth.psdu, o.psdu_bytes);
        else if (o.psdu_mode == JsonOverride::PsduMode::Hex)
            assign_psdu(out.synth.psdu, o.psdu_hex.data(), o.psdu_hex.size());

        if (o.has_scale)
            out.synth.amplitude_scale = o.scale;
        if (o.has_pri_ms)
            out.pri_ticks_override = ms_to_ticks(o.pri_ms);
        if (o.has_cfo_hz)
            out.synth.digital_cfo_hz = o.cfo_hz;
        if (o.has_freq_hz)
            out.center_freq_hz_override = o.freq_hz;
        if (o.has_gain_mode)
            out.synth.gain_mode = o.gain_mode;
    }

    void apply_rotation(uint64_t step, openuwb::runtime::tx::TxFrameScheduleSpec& out)
    {
        auto idx = [step](size_t n) { return static_cast<size_t>(step % n); };

        if (!cfg.code_seq.empty())
            out.synth.mod_cfg.code_index = cfg.code_seq[idx(cfg.code_seq.size())];
        if (!cfg.sync_seq.empty())
            out.synth.mod_cfg.sync_repetitions =
                cfg.sync_seq[idx(cfg.sync_seq.size())];
        if (!sfd_rotation.empty())
            out.synth.mod_cfg.sfd_mode = sfd_rotation[idx(sfd_rotation.size())];
        if (!cfg.sts_seq.empty())
            out.synth.mod_cfg.insert_sts =
                cfg.sts_seq[idx(cfg.sts_seq.size())] != 0;
        if (!cfg.psdu_bytes_seq.empty()) {
            resize_psdu_deterministic(
                out.synth.psdu,
                cfg.psdu_bytes_seq[idx(cfg.psdu_bytes_seq.size())]);
        }
        if (!cfg.amplitude_scale_seq.empty()) {
            out.synth.amplitude_scale =
                cfg.amplitude_scale_seq[idx(cfg.amplitude_scale_seq.size())];
        }
        if (!cfg.cfo_hz_seq.empty())
            out.synth.digital_cfo_hz =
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
                            size_t& max_psdu_out,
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
                max_psdu_out = std::max(max_psdu_out, tmp.psdu_bytes);
            else if (tmp.psdu_mode == JsonOverride::PsduMode::Hex)
                max_psdu_out = std::max(max_psdu_out, tmp.psdu_hex.size());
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
        size_t max_psdu_local = cfg.base_psdu.size();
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
            max_psdu_local = std::max(max_psdu_local, v);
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
            scan_schedule_file(max_sync, max_psdu_local, any_sts, error);
            if (!error.empty())
                return false;
        }

        const bool live_control =
            cfg.control_stdin || cfg.control_udp_port != 0;
        if (live_control) {
            // A live control line can raise sync/length arbitrarily; reserve
            // the largest synthesizer-supported frame as an upper bound.
            max_sync = std::max<size_t>(max_sync, kMaxSyncRepetitions);
            max_psdu_local = kMaxPsduBytes;
            any_sts = true;
        }
        if (max_sync > kMaxSyncRepetitions) {
            error = "sync override exceeds 2048";
            return false;
        }

        max_psdu_local = std::min(max_psdu_local, kMaxPsduBytes);
        const size_t hint_psdu = max_psdu_local;
        // Always reserve storage for a full PSDU: JSONL/control hex payloads
        // can still produce up to 125 bytes on any later frame.
        max_psdu_local = kMaxPsduBytes;

        openuwb::hrp::tx::ModConfig hint_cfg = cfg.base_mod_cfg;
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

    TxFrameStatus next_frame(uint64_t seq, openuwb::runtime::tx::TxFrameScheduleSpec& out,
                             std::string& error)
    {
        error.clear();
        if (!prepared) {
            error = "ScheduleFrameSource::next_frame before prepare()";
            return TxFrameStatus::Error;
        }
        if (stop.load(std::memory_order_acquire))
            return TxFrameStatus::EndOfStream;

        if (out.synth.psdu.capacity() < max_psdu)
            out.synth.psdu.reserve(max_psdu);

        out.seq = seq;
        copy_mod_cfg(out.synth.mod_cfg, cfg.base_mod_cfg);
        assign_psdu(out.synth.psdu, cfg.base_psdu.data(), cfg.base_psdu.size());
        out.synth.append_fcs = cfg.append_fcs;
        out.synth.gain_mode = cfg.gain_mode;
        out.synth.amplitude_scale = cfg.base_amplitude_scale;
        out.synth.sc16_scale = cfg.base_sc16_scale;
        out.synth.nominal_peak = cfg.base_nominal_peak;
        out.synth.digital_cfo_hz = cfg.base_digital_cfo_hz;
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
                                              openuwb::runtime::tx::TxFrameScheduleSpec& out,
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
                                               openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                               std::string& error)
{
    error.clear();
    const TxFrameStatus ps = payload_->next_frame(seq, out, error);
    if (ps != TxFrameStatus::Ready)
        return ps;

    // Reuse one spec buffer across calls: schedule sources reserve their
    // PSDU storage on the first call, and a stack-local spec would reallocate
    // every frame.
    static thread_local openuwb::runtime::tx::TxFrameScheduleSpec sched;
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
    copy_mod_cfg(out.synth.mod_cfg, sched.synth.mod_cfg);
    out.synth.gain_mode = sched.synth.gain_mode;
    out.synth.amplitude_scale = sched.synth.amplitude_scale;
    out.synth.sc16_scale = sched.synth.sc16_scale;
    out.synth.nominal_peak = sched.synth.nominal_peak;
    out.synth.digital_cfo_hz = sched.synth.digital_cfo_hz;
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

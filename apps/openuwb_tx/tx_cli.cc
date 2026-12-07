/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "tx_cli.h"

#include <openuwb/phy/hrp/common/hrp_codec.h>
#include <openuwb/runtime/tx/tx_frame_source.h>
#include <openuwb/phy/hrp/common/frame_params.h>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>

namespace openuwb {
namespace apps {

namespace {

bool parse_hex_bytes(const std::string& hex,
                     std::vector<uint8_t>& out,
                     std::string& error)
{
    std::string clean;
    clean.reserve(hex.size());
    for (char c : hex) {
        if (c == ' ' || c == ':' || c == '-')
            continue;
        clean.push_back(c);
    }
    if (clean.size() % 2 != 0) {
        error = "--psdu-hex must have an even number of hex digits";
        return false;
    }
    out.clear();
    for (size_t i = 0; i < clean.size(); i += 2) {
        const std::string byte_str = clean.substr(i, 2);
        char* end = nullptr;
        const unsigned long v = std::strtoul(byte_str.c_str(), &end, 16);
        if (!end || *end != '\0' || v > 255) {
            error = "invalid hex byte in --psdu-hex: " + byte_str;
            return false;
        }
        out.push_back(static_cast<uint8_t>(v));
    }
    return true;
}

bool parse_double(const char* s, double& out)
{
    if (!s || !*s)
        return false;
    char* end = nullptr;
    out = std::strtod(s, &end);
    return end && *end == '\0' && std::isfinite(out);
}

bool parse_u64(const char* s, uint64_t& out)
{
    if (!s || !*s)
        return false;
    char* end = nullptr;
    out = std::strtoull(s, &end, 10);
    return end && *end == '\0';
}

std::vector<std::string> split_csv(const std::string& s)
{
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) {
        if (c == ',') {
            out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

bool parse_size_list(const std::string& s,
                     std::vector<size_t>& out,
                     std::string& error,
                     size_t lo,
                     size_t hi)
{
    out.clear();
    for (const auto& tok : split_csv(s)) {
        char* end = nullptr;
        const unsigned long long v = std::strtoull(tok.c_str(), &end, 10);
        if (!end || *end != '\0' || v < lo || v > hi) {
            error = "invalid list element: " + tok;
            return false;
        }
        out.push_back(static_cast<size_t>(v));
    }
    return !out.empty();
}

bool parse_u8_list(const std::string& s,
                   std::vector<uint8_t>& out,
                   std::string& error)
{
    std::vector<size_t> tmp;
    if (!parse_size_list(s, tmp, error, 0, 1))
        return false;
    out.assign(tmp.begin(), tmp.end());
    return true;
}

bool parse_double_list(const std::string& s,
                       std::vector<double>& out,
                       std::string& error,
                       bool require_positive)
{
    out.clear();
    for (const auto& tok : split_csv(s)) {
        char* end = nullptr;
        const double v = std::strtod(tok.c_str(), &end);
        if (!end || *end != '\0' || !std::isfinite(v) ||
            (require_positive && !(v > 0.0))) {
            error = "invalid list element: " + tok;
            return false;
        }
        out.push_back(v);
    }
    return !out.empty();
}

bool parse_float_list(const std::string& s,
                      std::vector<float>& out,
                      std::string& error)
{
    std::vector<double> tmp;
    if (!parse_double_list(s, tmp, error, true))
        return false;
    out.assign(tmp.begin(), tmp.end());
    return true;
}

bool parse_sfd_list(const std::string& s,
                    std::vector<std::string>& out,
                    std::string& error)
{
    out.clear();
    for (const auto& tok : split_csv(s)) {
        if (tok != "ieee" && tok != "decawave" && tok != "4z1" &&
            tok != "4z2" && tok != "4z3" && tok != "4z4") {
            error = "unsupported --sfd-seq element: " + tok;
            return false;
        }
        out.push_back(tok);
    }
    return !out.empty();
}

bool parse_gain_mode(const char* s, hrp::tx::TxGainMode& out)
{
    if (!s)
        return false;
    if (std::string(s) == "auto") {
        out = hrp::tx::TxGainMode::AutoPeak;
        return true;
    }
    if (std::string(s) == "fixed") {
        out = hrp::tx::TxGainMode::FixedNominal;
        return true;
    }
    if (std::string(s) == "explicit") {
        out = hrp::tx::TxGainMode::ExplicitScale;
        return true;
    }
    return false;
}

bool parse_underrun(const char* s, openuwb::runtime::tx::TxUnderrunPolicy& out)
{
    if (!s)
        return false;
    if (std::string(s) == "block") {
        out = openuwb::runtime::tx::TxUnderrunPolicy::Block;
        return true;
    }
    if (std::string(s) == "skip") {
        out = openuwb::runtime::tx::TxUnderrunPolicy::Skip;
        return true;
    }
    if (std::string(s) == "idle") {
        out = openuwb::runtime::tx::TxUnderrunPolicy::Idle;
        return true;
    }
    if (std::string(s) == "stop") {
        out = openuwb::runtime::tx::TxUnderrunPolicy::Stop;
        return true;
    }
    return false;
}

bool parse_endpoint(const char* s,
                    std::string& bind,
                    uint16_t& port,
                    std::string& error)
{
    if (!s || !*s) {
        error = "empty UDP endpoint";
        return false;
    }
    std::string text(s);
    std::string port_text = text;
    const size_t colon = text.rfind(':');
    if (colon != std::string::npos) {
        bind = text.substr(0, colon);
        port_text = text.substr(colon + 1);
        if (bind.empty())
            bind = "0.0.0.0";
    } else {
        bind = "0.0.0.0";
    }
    char* end = nullptr;
    const unsigned long v = std::strtoul(port_text.c_str(), &end, 10);
    if (!end || *end != '\0' || v == 0 || v > 65535) {
        error = "invalid UDP port: " + port_text;
        return false;
    }
    port = static_cast<uint16_t>(v);
    return true;
}

} // namespace

void print_openuwb_tx_usage(const char* prog)
{
    std::cout
        << "Usage: " << (prog ? prog : "openuwb_tx") << " [options]\n"
        << "  --args STR          UHD device args (default: addr=192.168.10.2)\n"
        << "  --rate HZ           Native rate: 737280000 or 491520000 (default: 737280000)\n"
        << "  --freq HZ           Center frequency in Hz (default: 6489600000)\n"
        << "  --channel N         TX physical channel (default: 0)\n"
        << "  --antenna STR       TX antenna (default: TX/RX0)\n"
        << "  --gain DB           TX gain in dB (default: 40)\n"
        << "  --clock-source STR  Clock source (default: internal)\n"
        << "  --time-source STR   Time source (default: internal)\n"
        << "  --code N            HRP preamble code 9..12 (default: 10)\n"
        << "  --sync-reps N       SYNC repetitions (default: 64)\n"
        << "  --sfd MODE          ieee|decawave|4z1|4z2|4z3|4z4 (default: 4z2)\n"
        << "  --pulse SHAPE       legacy|gaussian|blackman (default: legacy)\n"
        << "  --sts               Enable SP1 STS (requires 4z* SFD)\n"
        << "  --psdu-hex HEX      Explicit PSDU payload bytes\n"
        << "  --psdu-bytes N      Random/zero PSDU data byte count (default: 16)\n"
        << "  --dynamic-seq       Overwrite first 4 bytes of PSDU with sequence counter\n"
        << "  --no-fcs            Do not append IEEE 802.15.4 16-bit FCS\n"
        << "  --input-file PATH   Send pre-built .sc16 or .cf32 waveform file\n"
        << "  --sc16-scale VAL    Explicit CF32->SC16 scale (0 = auto peak scale)\n"
        << "  --pri-ms MS         Burst repetition interval in ms (default: 5.0)\n"
        << "  --pulses N          Number of bursts to transmit (0 = unlimited)\n"
        << "  --duration-s SEC    Run duration in seconds (0 = unlimited)\n"
        << "  --arm-delay-s SEC   Initial timed arm lead in seconds (default: 0.05)\n"
        << "  --untimed           Send bursts immediately without device time_spec\n"
        << "  --sink-file PATH    Write continuous SC16 output to file instead of UHD\n"
        << "  --fake-backend      Use deterministic FakeTxBurstSink (no hardware)\n"
        << "  --dry-run           Validate config, print JSON plan, and exit 0\n"
        << "  --res-dir PATH      Override resource directory for TX resampler taps\n"
        << "\nReal-time frame generation:\n"
        << "  --gain-mode M       auto|fixed|explicit (dynamic default: fixed)\n"
        << "  --amplitude-scale F Per-frame digital amplitude scale (default: 1.0)\n"
        << "  --cfo-hz HZ         Per-frame digital CFO in Hz (default: 0)\n"
        << "  --synth-workers N   Synthesis worker threads, 1..8 (default: 1)\n"
        << "  --slot-depth N      Preallocated slot ring depth, 2..32 (default: 6)\n"
        << "  --no-sparse         Disable the sparse synthesizer (legacy dense path)\n"
        << "  --code-seq LIST      Rotating code list, e.g. 9,10,11,12\n"
        << "  --sync-seq LIST      Rotating sync-repetition list\n"
        << "  --sfd-seq LIST       Rotating SFD list\n"
        << "  --sts-seq LIST       Rotating STS enable list (0/1)\n"
        << "  --psdu-bytes-seq L   Rotating payload length list\n"
        << "  --scale-seq LIST     Rotating amplitude scale list\n"
        << "  --pri-ms-seq LIST    Rotating PRI list in ms\n"
        << "  --cfo-hz-seq LIST    Rotating digital CFO list in Hz\n"
        << "\nStreaming payload:\n"
        << "  --data-file PATH     Slice a file byte stream into PSDU frames\n"
        << "  --data-stdin         Slice stdin into PSDU frames\n"
        << "  --data-udp [B:]PORT  Slice UDP datagrams into PSDU frames\n"
        << "  --stream-header      Prepend 4B seq + 2B len header to each PSDU\n"
        << "  --underrun-policy P  block|skip|idle|stop (default: block)\n"
        << "  --schedule-file P    JSONL incremental override file\n"
        << "  --schedule-loop      Loop the schedule file (default: on)\n"
        << "  --no-schedule-loop   Stop at the end of the schedule file\n"
        << "  --control-udp [B:]P  JSONL live control stream over UDP\n"
        << "  --control-stdin      JSONL live control stream from stdin\n"
        << "  -h, --help           Show this help\n";
}

bool parse_openuwb_tx_args(int argc,
                           char** argv,
                           OpenUwbTxOptions& out,
                           std::string& error)
{
    out = OpenUwbTxOptions{};
    error.clear();

    std::string device_args = "addr=192.168.10.2";
    double rate_hz = support::kNativeRate737p28MHz;
    double freq_hz = 6489.6e6;
    uint64_t channel = 0;
    std::string antenna = "TX/RX0";
    double gain_db = 40.0;
    std::string clock_source = "internal";
    std::string time_source = "internal";

    uint64_t code_index = 10;
    uint64_t sync_reps = 64;
    std::string sfd_mode = "4z2";
    std::string pulse_shape = "legacy";
    bool insert_sts = false;
    std::string psdu_hex;
    uint64_t psdu_bytes = 16;
    bool psdu_bytes_set = false;
    bool append_fcs = true;
    double pri_ms = 5.0;

    bool gain_mode_set = false;
    hrp::tx::TxGainMode gain_mode = hrp::tx::TxGainMode::FixedNominal;
    double amplitude_scale = 1.0;
    double digital_cfo_hz = 0.0;

    std::string data_file;
    bool data_stdin = false;
    std::string data_udp;
    bool stream_header = false;
    openuwb::runtime::tx::TxUnderrunPolicy underrun = openuwb::runtime::tx::TxUnderrunPolicy::Block;
    std::string schedule_file;
    bool schedule_loop = true;
    std::string control_udp;
    bool control_stdin = false;

    std::vector<size_t> code_seq;
    std::vector<size_t> sync_seq;
    std::vector<std::string> sfd_seq;
    std::vector<uint8_t> sts_seq;
    std::vector<size_t> psdu_bytes_seq;
    std::vector<float> scale_seq;
    std::vector<double> pri_ms_seq;
    std::vector<double> cfo_hz_seq;

    auto need_val = [&](int& i, const char* opt) -> const char* {
        if (i + 1 >= argc) {
            error = std::string("missing value for ") + opt;
            return nullptr;
        }
        return argv[++i];
    };

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            out.show_help = true;
            return true;
        } else if (a == "--args") {
            if (const char* v = need_val(i, "--args")) device_args = v;
            else return false;
        } else if (a == "--rate") {
            const char* v = need_val(i, "--rate");
            if (!v || !parse_double(v, rate_hz)) {
                error = "invalid --rate";
                return false;
            }
        } else if (a == "--freq") {
            const char* v = need_val(i, "--freq");
            if (!v || !parse_double(v, freq_hz)) {
                error = "invalid --freq";
                return false;
            }
        } else if (a == "--channel") {
            const char* v = need_val(i, "--channel");
            if (!v || !parse_u64(v, channel)) {
                error = "invalid --channel";
                return false;
            }
        } else if (a == "--antenna") {
            if (const char* v = need_val(i, "--antenna")) antenna = v;
            else return false;
        } else if (a == "--gain") {
            const char* v = need_val(i, "--gain");
            if (!v || !parse_double(v, gain_db)) {
                error = "invalid --gain";
                return false;
            }
        } else if (a == "--clock-source") {
            if (const char* v = need_val(i, "--clock-source")) clock_source = v;
            else return false;
        } else if (a == "--time-source") {
            if (const char* v = need_val(i, "--time-source")) time_source = v;
            else return false;
        } else if (a == "--code") {
            const char* v = need_val(i, "--code");
            if (!v || !parse_u64(v, code_index) ||
                !hrp::is_valid_hrp_code_index(code_index)) {
                error = "invalid --code (must be 9..12)";
                return false;
            }
        } else if (a == "--sync-reps") {
            const char* v = need_val(i, "--sync-reps");
            if (!v || !parse_u64(v, sync_reps) ||
                !hrp::sync_reps_supported(sync_reps)) {
                error = "invalid --sync-reps";
                return false;
            }
        } else if (a == "--sfd") {
            if (const char* v = need_val(i, "--sfd")) sfd_mode = v;
            else return false;
        } else if (a == "--pulse") {
            if (const char* v = need_val(i, "--pulse")) pulse_shape = v;
            else return false;
        } else if (a == "--sts") {
            insert_sts = true;
        } else if (a == "--psdu-hex") {
            if (const char* v = need_val(i, "--psdu-hex")) psdu_hex = v;
            else return false;
        } else if (a == "--psdu-bytes") {
            const char* v = need_val(i, "--psdu-bytes");
            if (!v || !parse_u64(v, psdu_bytes) || psdu_bytes > 125) {
                error = "invalid --psdu-bytes (must be 0..125)";
                return false;
            }
            psdu_bytes_set = true;
        } else if (a == "--dynamic-seq") {
            out.pipeline.dynamic_seq = true;
        } else if (a == "--no-fcs") {
            append_fcs = false;
        } else if (a == "--input-file") {
            if (const char* v = need_val(i, "--input-file"))
                out.pipeline.waveform_file = v;
            else return false;
        } else if (a == "--sc16-scale") {
            const char* v = need_val(i, "--sc16-scale");
            double d = 0.0;
            if (!v || !parse_double(v, d) || d < 0.0) {
                error = "invalid --sc16-scale";
                return false;
            }
            out.pipeline.waveform.sc16_scale = static_cast<float>(d);
        } else if (a == "--pri-ms") {
            const char* v = need_val(i, "--pri-ms");
            if (!v || !parse_double(v, pri_ms) || pri_ms <= 0.0) {
                error = "invalid --pri-ms";
                return false;
            }
        } else if (a == "--pulses") {
            const char* v = need_val(i, "--pulses");
            if (!v || !parse_u64(v, out.pipeline.max_pulses)) {
                error = "invalid --pulses";
                return false;
            }
        } else if (a == "--duration-s") {
            const char* v = need_val(i, "--duration-s");
            if (!v || !parse_double(v, out.pipeline.duration_s) ||
                out.pipeline.duration_s < 0.0) {
                error = "invalid --duration-s";
                return false;
            }
        } else if (a == "--arm-delay-s") {
            const char* v = need_val(i, "--arm-delay-s");
            if (!v || !parse_double(v, out.pipeline.arm_delay_s) ||
                out.pipeline.arm_delay_s < 0.0) {
                error = "invalid --arm-delay-s";
                return false;
            }
        } else if (a == "--untimed") {
            out.pipeline.burst.timed_mode = false;
        } else if (a == "--sink-file") {
            if (const char* v = need_val(i, "--sink-file")) out.sink_file = v;
            else return false;
        } else if (a == "--fake-backend") {
            out.use_fake_backend = true;
        } else if (a == "--dry-run") {
            out.dry_run = true;
            out.pipeline.dry_run = true;
        } else if (a == "--res-dir") {
            if (const char* v = need_val(i, "--res-dir"))
                out.pipeline.resource_dir = v;
            else return false;
        } else if (a == "--gain-mode") {
            const char* v = need_val(i, "--gain-mode");
            if (!v || !parse_gain_mode(v, gain_mode)) {
                error = "invalid --gain-mode (auto|fixed|explicit)";
                return false;
            }
            gain_mode_set = true;
        } else if (a == "--amplitude-scale") {
            const char* v = need_val(i, "--amplitude-scale");
            if (!v || !parse_double(v, amplitude_scale) ||
                !(amplitude_scale > 0.0)) {
                error = "invalid --amplitude-scale";
                return false;
            }
        } else if (a == "--cfo-hz") {
            const char* v = need_val(i, "--cfo-hz");
            if (!v || !parse_double(v, digital_cfo_hz)) {
                error = "invalid --cfo-hz";
                return false;
            }
        } else if (a == "--synth-workers") {
            const char* v = need_val(i, "--synth-workers");
            uint64_t n = 0;
            if (!v || !parse_u64(v, n) || n < 1 || n > 8) {
                error = "invalid --synth-workers (1..8)";
                return false;
            }
            out.pipeline.synth_workers = static_cast<size_t>(n);
        } else if (a == "--slot-depth") {
            const char* v = need_val(i, "--slot-depth");
            uint64_t n = 0;
            if (!v || !parse_u64(v, n) || n < 2 || n > 32) {
                error = "invalid --slot-depth (2..32)";
                return false;
            }
            out.pipeline.slot_depth = static_cast<size_t>(n);
        } else if (a == "--no-sparse") {
            out.pipeline.enable_sparse_synth = false;
        } else if (a == "--code-seq") {
            const char* v = need_val(i, "--code-seq");
            if (!v || !parse_size_list(v, code_seq, error, 9, 12) ||
                !hrp::is_valid_hrp_code_index(code_seq.front())) {
                if (error.empty())
                    error = "invalid --code-seq";
                return false;
            }
        } else if (a == "--sync-seq") {
            const char* v = need_val(i, "--sync-seq");
            if (!v || !parse_size_list(v, sync_seq, error, 1, 2048)) {
                error = error.empty() ? "invalid --sync-seq" : error;
                return false;
            }
            for (size_t s : sync_seq) {
                if (!hrp::sync_reps_supported(s)) {
                    error = "invalid --sync-seq element";
                    return false;
                }
            }
        } else if (a == "--sfd-seq") {
            const char* v = need_val(i, "--sfd-seq");
            if (!v || !parse_sfd_list(v, sfd_seq, error))
                return false;
        } else if (a == "--sts-seq") {
            const char* v = need_val(i, "--sts-seq");
            if (!v || !parse_u8_list(v, sts_seq, error))
                return false;
        } else if (a == "--psdu-bytes-seq") {
            const char* v = need_val(i, "--psdu-bytes-seq");
            if (!v || !parse_size_list(v, psdu_bytes_seq, error, 0, 125))
                return false;
        } else if (a == "--scale-seq") {
            const char* v = need_val(i, "--scale-seq");
            if (!v || !parse_float_list(v, scale_seq, error))
                return false;
        } else if (a == "--pri-ms-seq") {
            const char* v = need_val(i, "--pri-ms-seq");
            if (!v || !parse_double_list(v, pri_ms_seq, error, true))
                return false;
        } else if (a == "--cfo-hz-seq") {
            const char* v = need_val(i, "--cfo-hz-seq");
            if (!v || !parse_double_list(v, cfo_hz_seq, error, false))
                return false;
        } else if (a == "--data-file") {
            if (const char* v = need_val(i, "--data-file")) data_file = v;
            else return false;
        } else if (a == "--data-stdin") {
            data_stdin = true;
        } else if (a == "--data-udp") {
            if (const char* v = need_val(i, "--data-udp")) data_udp = v;
            else return false;
        } else if (a == "--stream-header") {
            stream_header = true;
        } else if (a == "--underrun-policy") {
            const char* v = need_val(i, "--underrun-policy");
            if (!v || !parse_underrun(v, underrun)) {
                error = "invalid --underrun-policy (block|skip|idle|stop)";
                return false;
            }
        } else if (a == "--schedule-file") {
            if (const char* v = need_val(i, "--schedule-file"))
                schedule_file = v;
            else return false;
        } else if (a == "--schedule-loop") {
            schedule_loop = true;
        } else if (a == "--no-schedule-loop") {
            schedule_loop = false;
        } else if (a == "--control-udp") {
            if (const char* v = need_val(i, "--control-udp")) control_udp = v;
            else return false;
        } else if (a == "--control-stdin") {
            control_stdin = true;
        } else {
            error = "unknown option: " + a;
            return false;
        }
    }

    auto& wf = out.pipeline.waveform;
    wf.native_rate_hz = rate_hz;
    wf.mod_cfg.code_index = code_index;
    wf.mod_cfg.sync_repetitions = sync_reps;
    if (sfd_mode == "ieee") wf.mod_cfg.sfd_mode = "ieee";
    else if (sfd_mode == "decawave") wf.mod_cfg.sfd_mode = "decawave";
    else if (sfd_mode == "4z1") wf.mod_cfg.sfd_mode = "4z1";
    else if (sfd_mode == "4z2") wf.mod_cfg.sfd_mode = "4z2";
    else if (sfd_mode == "4z3") wf.mod_cfg.sfd_mode = "4z3";
    else if (sfd_mode == "4z4") wf.mod_cfg.sfd_mode = "4z4";
    else {
        error = "unsupported --sfd: " + sfd_mode;
        return false;
    }

    if (pulse_shape == "legacy") wf.mod_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Legacy;
    else if (pulse_shape == "gaussian") wf.mod_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Gaussian;
    else if (pulse_shape == "blackman") wf.mod_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Blackman;
    else {
        error = "unsupported --pulse: " + pulse_shape;
        return false;
    }
    wf.mod_cfg.insert_sts = insert_sts;
    wf.append_fcs = append_fcs;

    if (!psdu_hex.empty()) {
        if (!parse_hex_bytes(psdu_hex, wf.psdu, error))
            return false;
    } else if (psdu_bytes_set || out.pipeline.waveform_file.empty()) {
        wf.psdu = openuwb::hrp::tx::make_random_psdu(psdu_bytes, 20261205u, false);
    }
    if (wf.psdu.size() + (append_fcs ? 2 : 0) > 127) {
        error = "PSDU (+ optional FCS) exceeds 127 bytes";
        return false;
    }

    if (gain_mode_set && gain_mode == hrp::tx::TxGainMode::ExplicitScale &&
        !(wf.sc16_scale > 0.0f)) {
        error = "--gain-mode explicit requires --sc16-scale > 0";
        return false;
    }

    auto& b = out.pipeline.burst;
    b.device_args = device_args;
    b.rate_hz = rate_hz;
    b.clock_source = clock_source;
    b.time_source = time_source;
    b.channels.push_back(radio::UhdTxChannelConfig{
        static_cast<size_t>(channel), antenna, gain_db, freq_hz});

    if (!openuwb::radio::validate_tx_burst_config(b, &error))
        return false;

    const int64_t pri_ticks = std::llround(pri_ms * 1e-3 * rate_hz);
    if (pri_ticks <= 0) {
        error = "--pri-ms results in non-positive ticks";
        return false;
    }
    out.pipeline.scheduler.pri_num = pri_ticks;
    out.pipeline.scheduler.pri_den = 1;
    out.pipeline.scheduler.pre_guard_ticks = 0;

    // ------------------------------------------------------------------
    // Frame source selection.
    // ------------------------------------------------------------------
    const int stream_inputs = (!data_file.empty() ? 1 : 0) +
                              (data_stdin ? 1 : 0) +
                              (!data_udp.empty() ? 1 : 0);
    if (stream_inputs > 1) {
        error = "only one of --data-file/--data-stdin/--data-udp may be used";
        return false;
    }
    if (data_stdin && control_stdin) {
        error = "--data-stdin and --control-stdin cannot share stdin";
        return false;
    }

    const bool has_seq = !code_seq.empty() || !sync_seq.empty() ||
                         !sfd_seq.empty() || !sts_seq.empty() ||
                         !psdu_bytes_seq.empty() || !scale_seq.empty() ||
                         !pri_ms_seq.empty() || !cfo_hz_seq.empty();
    const bool has_control = control_stdin || !control_udp.empty();
    const bool has_schedule = !schedule_file.empty() || has_control || has_seq;
    const bool has_stream = stream_inputs > 0;

    if (!gain_mode_set) {
        gain_mode = (has_stream || has_schedule || out.pipeline.dynamic_seq)
            ? hrp::tx::TxGainMode::FixedNominal
            : hrp::tx::TxGainMode::AutoPeak;
    }

    const float amp = static_cast<float>(amplitude_scale);
    const float sc16_scale = wf.sc16_scale;

    auto build_schedule = [&]() -> std::shared_ptr<openuwb::runtime::tx::ITxFrameSource> {
        openuwb::runtime::tx::TxScheduleConfig sc;
        sc.base_mod_cfg = wf.mod_cfg;
        sc.base_psdu = wf.psdu;
        sc.append_fcs = append_fcs;
        sc.code_seq = code_seq;
        sc.sync_seq = sync_seq;
        sc.sfd_seq = sfd_seq;
        sc.sts_seq = sts_seq;
        sc.psdu_bytes_seq = psdu_bytes_seq;
        sc.amplitude_scale_seq = scale_seq;
        sc.cfo_hz_seq = cfo_hz_seq;
        sc.pri_ms_seq = pri_ms_seq;
        sc.schedule_file = schedule_file;
        sc.loop = schedule_loop;
        sc.control_stdin = control_stdin;
        if (!control_udp.empty()) {
            if (!parse_endpoint(control_udp.c_str(), sc.control_udp_bind,
                                sc.control_udp_port, error))
                return nullptr;
        }
        sc.gain_mode = gain_mode;
        sc.base_amplitude_scale = amp;
        sc.base_sc16_scale = sc16_scale;
        sc.base_digital_cfo_hz = digital_cfo_hz;
        sc.native_rate_hz = rate_hz;
        return std::make_shared<openuwb::runtime::tx::ScheduleFrameSource>(sc);
    };

    if (!out.pipeline.waveform_file.empty()) {
        out.source_kind = "input_file";
    } else if (has_stream) {
        openuwb::runtime::tx::StreamFrameSourceConfig sc;
        if (!data_file.empty()) {
            sc.input = openuwb::runtime::tx::TxStreamInput::File;
            sc.path = data_file;
            out.data_input = "file:" + data_file;
        } else if (data_stdin) {
            sc.input = openuwb::runtime::tx::TxStreamInput::Stdin;
            out.data_input = "stdin";
        } else {
            sc.input = openuwb::runtime::tx::TxStreamInput::Udp;
            if (!parse_endpoint(data_udp.c_str(), sc.udp_bind, sc.udp_port,
                                error))
                return false;
            out.data_input = "udp:" + sc.udp_bind + ":" +
                             std::to_string(sc.udp_port);
        }
        sc.psdu_bytes = static_cast<size_t>(psdu_bytes);
        sc.stream_header = stream_header;
        if (sc.stream_header && sc.psdu_bytes < 7) {
            error = "--stream-header requires --psdu-bytes >= 7";
            return false;
        }
        if (sc.psdu_bytes == 0) {
            error = "streaming requires --psdu-bytes > 0";
            return false;
        }
        sc.underrun = underrun;
        sc.mod_cfg = wf.mod_cfg;
        sc.gain_mode = gain_mode;
        sc.amplitude_scale = amp;
        sc.sc16_scale = sc16_scale;
        sc.nominal_peak = 0.0f;
        sc.digital_cfo_hz = digital_cfo_hz;

        auto stream = std::make_shared<openuwb::runtime::tx::StreamDataFrameSource>(sc);
        out.stream_enabled = true;
        if (has_schedule) {
            auto sched = build_schedule();
            if (!sched)
                return false;
            out.pipeline.frame_source =
                std::make_shared<openuwb::runtime::tx::CompositeFrameSource>(stream, sched);
            out.source_kind = "stream+schedule";
            out.schedule_enabled = true;
        } else {
            out.pipeline.frame_source = std::move(stream);
            out.source_kind = "stream";
        }
    } else if (has_schedule) {
        auto sched = build_schedule();
        if (!sched)
            return false;
        out.pipeline.frame_source = std::move(sched);
        out.source_kind = "schedule";
        out.schedule_enabled = true;
    } else if (out.pipeline.dynamic_seq) {
        openuwb::runtime::tx::DynamicSeqFrameSourceConfig dc;
        dc.mod_cfg = wf.mod_cfg;
        dc.psdu = wf.psdu;
        dc.append_fcs = append_fcs;
        dc.gain_mode = gain_mode;
        dc.amplitude_scale = amp;
        dc.sc16_scale = sc16_scale;
        dc.digital_cfo_hz = digital_cfo_hz;
        out.pipeline.frame_source =
            std::make_shared<openuwb::runtime::tx::DynamicSeqFrameSource>(dc);
        out.source_kind = "dynamic_seq";
    } else if (!out.pipeline.waveform_file.empty()) {
        out.source_kind = "input_file";
    } else if (gain_mode_set || std::fabs(amp - 1.0f) > 1e-6f ||
               digital_cfo_hz != 0.0) {
        openuwb::runtime::tx::StaticFrameSourceConfig sc;
        sc.mod_cfg = wf.mod_cfg;
        sc.psdu = wf.psdu;
        sc.append_fcs = append_fcs;
        sc.gain_mode = gain_mode;
        sc.amplitude_scale = amp;
        sc.sc16_scale = sc16_scale;
        sc.digital_cfo_hz = digital_cfo_hz;
        out.pipeline.frame_source =
            std::make_shared<openuwb::runtime::tx::StaticFrameSource>(sc);
        out.source_kind = "static";
    } else {
        out.source_kind = "static";
    }

    out.control_stream_enabled = has_control;
    out.pipeline.estimate_device_time =
        (out.sink_file.empty() && !out.use_fake_backend);
    return true;
}

} // namespace apps
} // namespace openuwb

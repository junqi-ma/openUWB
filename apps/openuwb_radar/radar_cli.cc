/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "radar_cli.h"

#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/tx/hrp_mod_core.h>
#include <openuwb/phy/hrp/common/frame_params.h>

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace openuwb {
namespace apps {

namespace {

constexpr double kSpeedOfLight = 299792458.0;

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

bool parse_hex_bytes(const std::string& hex,
                     std::vector<uint8_t>& out,
                     std::string& error)
{
    std::string clean;
    for (char c : hex) {
        if (c == ' ' || c == ':' || c == '-')
            continue;
        clean.push_back(c);
    }
    if (clean.size() % 2 != 0) {
        error = "--psdu-hex must have even length";
        return false;
    }
    out.clear();
    for (size_t i = 0; i < clean.size(); i += 2) {
        char* end = nullptr;
        const unsigned long v = std::strtoul(clean.substr(i, 2).c_str(), &end, 16);
        if (!end || *end != '\0' || v > 255) {
            error = "invalid hex in --psdu-hex";
            return false;
        }
        out.push_back(static_cast<uint8_t>(v));
    }
    return true;
}

} // namespace

void print_openuwb_radar_usage(const char* prog)
{
    std::cout
        << "Usage: " << (prog ? prog : "openuwb_radar") << " [options]\n"
        << "  --mode STR            monostatic | bistatic (default: monostatic)\n"
        << "  --args STR            UHD device args (default: addr=192.168.10.2)\n"
        << "  --native-rate HZ      737280000 or 491520000 (default: 737280000)\n"
        << "  --freq HZ             Center frequency Hz (default: 6489600000)\n"
        << "  --tx-channel N        TX physical channel (default: 0)\n"
        << "  --rx-channel N        RX physical channel (default: 1)\n"
        << "  --tx-antenna STR      TX antenna (default: TX/RX0)\n"
        << "  --rx-antenna STR      RX antenna (default: RX1)\n"
        << "  --gain-tx DB          TX gain dB (default: 50)\n"
        << "  --gain-rx DB          RX gain dB (default: 50)\n"
        << "  --clock-source STR    Clock source (default: internal)\n"
        << "  --time-source STR     Time source (default: internal)\n"
        << "  --code N              HRP preamble code 9..12 (default: 9)\n"
        << "  --sync-reps N         SYNC repetitions (default: 64)\n"
        << "  --sfd MODE            4z2 | 4z1 | 4z3 | 4z4 | ieee | decawave (default: 4z2)\n"
        << "  --psdu-hex HEX        Explicit PSDU bytes\n"
        << "  --pri-ms MS           Pulse repetition interval in ms (default: 5.0)\n"
        << "  --pre-guard-us US     RX lead before TX in us (default: 2.0)\n"
        << "  --range-m M           Max target range in meters (default: 15.0)\n"
        << "  --tail-guard-us US    RX tail guard in us (default: 4.1)\n"
        << "  --cal-delay-native N  Calibration delay in native samples (default: 0)\n"
        << "  --cir-pre N           CIR pre taps (default: 16)\n"
        << "  --cir-post N          CIR post taps (default: 100)\n"
        << "  --cir-skip N          Initial SYNCs skipped (default: 10)\n"
        << "  --cir-origin MODE     Monostatic CIR zero-point: tx | first-path (default: tx)\n"
        << "  --require-sfd         Require SFD/Timing gate instead of predicted timing\n"
        << "  --decode-payload MODE on | off (default: on)\n"
        << "  --sic MODE            on | off (default: off)\n"
        << "  --sic-code N          SIC interferer HRP code 9..12 (default: 10)\n"
        << "  --sic-reps N          SIC interferer SYNC reps (default: 64)\n"
        << "  --sic-sfd MODE        SIC interferer SFD mode (default: 4z2)\n"
        << "  --workers N           DSP worker threads (default: 1)\n"
        << "  --udp-host HOST       Send UCR5 complex CIR UDP to host (optional)\n"
        << "  --udp-port PORT       UCR5 UDP port (default: 9999)\n"
        << "  --output PREFIX       Write <PREFIX>.ucr4 and <PREFIX>.jsonl\n"
        << "  --replay PATH         Bistatic replay .sc16 file\n"
        << "  --pulses N            Stop after N bursts (0 = unlimited)\n"
        << "  --duration-s SEC      Stop after SEC seconds (0 = unlimited)\n"
        << "  --fake-backend        Use deterministic FakeTrxEchoBackend (no hardware)\n"
        << "  --freq-mode MODE      fixed | scan | manual (default: fixed)\n"
        << "  --freq-start HZ       Scan start Hz\n"
        << "  --freq-stop HZ        Scan stop Hz\n"
        << "  --freq-step HZ        Scan step Hz\n"
        << "  --freq-dwell N        Pulses per freq step (default: 1)\n"
        << "  --jam-enable          Enable dual-TX HRP jammer\n"
        << "  --jam-channel N       Jammer TX physical channel (default: 1)\n"
        << "  --jam-code N          Jammer HRP code 9..12 (default: 10)\n"
        << "  --jam-scale F         Jammer scale factor (default: 0.3)\n"
        << "  --jam-delay-us US     Jammer delay in us (default: 0)\n"
        << "  --jam-delay-random-us US  Random uniform delay half-span in us\n"
        << "  --jam-freq-offsets CSV    Comma-separated jammer offsets in Hz\n"
        << "  --jam-dwell N         Pulses per jammer offset (default: 50)\n"
        << "  --peak-target-tap N   Closed-loop peak alignment target tap (>0 enables)\n"
        << "  --dry-run             Print JSON plan and exit 0\n"
        << "  --res-dir PATH        Override resource directory\n"
        << "  -h, --help            Show help\n";
}

bool parse_openuwb_radar_args(int argc,
                              char** argv,
                              OpenUwbRadarOptions& out,
                              std::string& error)
{
    out = OpenUwbRadarOptions{};
    error.clear();

    double rate_hz = support::kNativeRate737p28MHz;
    double freq_hz = 6489.6e6;
    std::string device_args = "addr=192.168.10.2";
    uint64_t tx_ch = 0, rx_ch = 1;
    std::string tx_ant = "TX/RX0", rx_ant = "RX1";
    double gain_tx = 50.0, gain_rx = 50.0;
    std::string clock_src = "internal", time_src = "internal";
    uint64_t code_idx = 9, sync_reps = 64;
    std::string sfd_mode = "4z2";
    std::string psdu_hex;
    double pri_ms = 5.0;
    double pre_guard_us = 2.0;
    double range_m = 15.0;
    double tail_guard_us = 4.1;
    double cal_delay_native = 0.0;
    uint64_t cir_pre = 16, cir_post = 100, cir_skip = 10;
    std::string cir_origin = "tx";
    bool require_sfd = false;
    bool decode_payload = true;
    bool sic_enable = false;
    uint64_t sic_code = 10, sic_reps = 64;
    std::string sic_sfd = "4z2";
    uint64_t workers = 1;
    std::string freq_mode = "fixed";
    double freq_start = 0.0, freq_stop = 0.0, freq_step = 0.0;
    uint64_t freq_dwell = 1;
    bool jam_enable = false;
    uint64_t jam_ch = 1, jam_code = 10, jam_dwell = 50;
    double jam_scale = 0.3, jam_delay_us = 0.0, jam_delay_random_us = 0.0;
    std::string jam_offsets_csv;
    double peak_target_tap = 0.0;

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
        } else if (a == "--mode") {
            if (const char* v = need_val(i, "--mode")) out.mode = v;
            else return false;
        } else if (a == "--args") {
            if (const char* v = need_val(i, "--args")) device_args = v;
            else return false;
        } else if (a == "--native-rate" || a == "--rate") {
            const char* v = need_val(i, "--native-rate");
            if (!v || !parse_double(v, rate_hz)) {
                error = "invalid --native-rate";
                return false;
            }
        } else if (a == "--freq") {
            const char* v = need_val(i, "--freq");
            if (!v || !parse_double(v, freq_hz)) {
                error = "invalid --freq";
                return false;
            }
        } else if (a == "--tx-channel") {
            const char* v = need_val(i, "--tx-channel");
            if (!v || !parse_u64(v, tx_ch)) {
                error = "invalid --tx-channel";
                return false;
            }
        } else if (a == "--rx-channel") {
            const char* v = need_val(i, "--rx-channel");
            if (!v || !parse_u64(v, rx_ch)) {
                error = "invalid --rx-channel";
                return false;
            }
        } else if (a == "--tx-antenna") {
            if (const char* v = need_val(i, "--tx-antenna")) tx_ant = v;
            else return false;
        } else if (a == "--rx-antenna") {
            if (const char* v = need_val(i, "--rx-antenna")) rx_ant = v;
            else return false;
        } else if (a == "--gain-tx") {
            const char* v = need_val(i, "--gain-tx");
            if (!v || !parse_double(v, gain_tx)) {
                error = "invalid --gain-tx";
                return false;
            }
        } else if (a == "--gain-rx") {
            const char* v = need_val(i, "--gain-rx");
            if (!v || !parse_double(v, gain_rx)) {
                error = "invalid --gain-rx";
                return false;
            }
        } else if (a == "--clock-source") {
            if (const char* v = need_val(i, "--clock-source")) clock_src = v;
            else return false;
        } else if (a == "--time-source") {
            if (const char* v = need_val(i, "--time-source")) time_src = v;
            else return false;
        } else if (a == "--code") {
            const char* v = need_val(i, "--code");
            if (!v || !parse_u64(v, code_idx) ||
                !hrp::is_valid_hrp_code_index(code_idx)) {
                error = "invalid --code";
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
        } else if (a == "--psdu-hex") {
            if (const char* v = need_val(i, "--psdu-hex")) psdu_hex = v;
            else return false;
        } else if (a == "--pri-ms") {
            const char* v = need_val(i, "--pri-ms");
            if (!v || !parse_double(v, pri_ms) || pri_ms <= 0.0) {
                error = "invalid --pri-ms";
                return false;
            }
        } else if (a == "--pre-guard-us") {
            const char* v = need_val(i, "--pre-guard-us");
            if (!v || !parse_double(v, pre_guard_us) || pre_guard_us < 0.0) {
                error = "invalid --pre-guard-us";
                return false;
            }
        } else if (a == "--range-m") {
            const char* v = need_val(i, "--range-m");
            if (!v || !parse_double(v, range_m) || range_m < 0.0) {
                error = "invalid --range-m";
                return false;
            }
        } else if (a == "--tail-guard-us") {
            const char* v = need_val(i, "--tail-guard-us");
            if (!v || !parse_double(v, tail_guard_us) || tail_guard_us < 0.0) {
                error = "invalid --tail-guard-us";
                return false;
            }
        } else if (a == "--cal-delay-native") {
            const char* v = need_val(i, "--cal-delay-native");
            if (!v || !parse_double(v, cal_delay_native)) {
                error = "invalid --cal-delay-native";
                return false;
            }
        } else if (a == "--cir-pre") {
            const char* v = need_val(i, "--cir-pre");
            if (!v || !parse_u64(v, cir_pre)) {
                error = "invalid --cir-pre";
                return false;
            }
        } else if (a == "--cir-post") {
            const char* v = need_val(i, "--cir-post");
            if (!v || !parse_u64(v, cir_post)) {
                error = "invalid --cir-post";
                return false;
            }
        } else if (a == "--cir-skip") {
            const char* v = need_val(i, "--cir-skip");
            if (!v || !parse_u64(v, cir_skip)) {
                error = "invalid --cir-skip";
                return false;
            }
        } else if (a == "--cir-origin") {
            const char* v = need_val(i, "--cir-origin");
            if (!v) return false;
            const std::string sv(v);
            if (sv == "tx" || sv == "first-path") {
                cir_origin = sv;
            } else {
                error = "--cir-origin must be tx or first-path";
                return false;
            }
        } else if (a == "--require-sfd") {
            require_sfd = true;
        } else if (a == "--workers") {
            const char* v = need_val(i, "--workers");
            if (!v || !parse_u64(v, workers) || workers == 0) {
                error = "invalid --workers";
                return false;
            }
        } else if (a == "--udp-host") {
            if (const char* v = need_val(i, "--udp-host")) out.udp_host = v;
            else return false;
        } else if (a == "--udp-port") {
            uint64_t p = 0;
            const char* v = need_val(i, "--udp-port");
            if (!v || !parse_u64(v, p) || p == 0 || p > 65535) {
                error = "invalid --udp-port";
                return false;
            }
            out.udp_port = static_cast<uint16_t>(p);
        } else if (a == "--output") {
            if (const char* v = need_val(i, "--output")) out.output_prefix = v;
            else return false;
        } else if (a == "--replay") {
            if (const char* v = need_val(i, "--replay")) out.replay_file = v;
            else return false;
        } else if (a == "--pulses") {
            const char* v = need_val(i, "--pulses");
            if (!v || !parse_u64(v, out.echo_cfg.max_pulses)) {
                error = "invalid --pulses";
                return false;
            }
        } else if (a == "--duration-s") {
            const char* v = need_val(i, "--duration-s");
            if (!v || !parse_double(v, out.echo_cfg.duration_s) ||
                out.echo_cfg.duration_s < 0.0) {
                error = "invalid --duration-s";
                return false;
            }
        } else if (a == "--fake-backend") {
            out.use_fake_backend = true;
        } else if (a == "--freq-mode") {
            const char* v = need_val(i, "--freq-mode");
            if (!v) return false;
            freq_mode = v;
            if (freq_mode != "fixed" && freq_mode != "scan" &&
                freq_mode != "manual") {
                error = "invalid --freq-mode (expected fixed|scan|manual)";
                return false;
            }
        } else if (a == "--freq-start") {
            const char* v = need_val(i, "--freq-start");
            if (!v || !parse_double(v, freq_start)) { error = "invalid --freq-start"; return false; }
        } else if (a == "--freq-stop") {
            const char* v = need_val(i, "--freq-stop");
            if (!v || !parse_double(v, freq_stop)) { error = "invalid --freq-stop"; return false; }
        } else if (a == "--freq-step") {
            const char* v = need_val(i, "--freq-step");
            if (!v || !parse_double(v, freq_step)) { error = "invalid --freq-step"; return false; }
        } else if (a == "--freq-dwell") {
            const char* v = need_val(i, "--freq-dwell");
            if (!v || !parse_u64(v, freq_dwell) || freq_dwell == 0) { error = "invalid --freq-dwell"; return false; }
        } else if (a == "--jam-enable") {
            jam_enable = true;
        } else if (a == "--jam-channel") {
            const char* v = need_val(i, "--jam-channel");
            if (!v || !parse_u64(v, jam_ch)) { error = "invalid --jam-channel"; return false; }
        } else if (a == "--jam-code") {
            const char* v = need_val(i, "--jam-code");
            if (!v || !parse_u64(v, jam_code) || !hrp::is_valid_hrp_code_index(jam_code)) { error = "invalid --jam-code"; return false; }
        } else if (a == "--jam-scale") {
            const char* v = need_val(i, "--jam-scale");
            if (!v || !parse_double(v, jam_scale) || jam_scale < 0.0) { error = "invalid --jam-scale"; return false; }
        } else if (a == "--jam-delay-us") {
            const char* v = need_val(i, "--jam-delay-us");
            if (!v || !parse_double(v, jam_delay_us)) { error = "invalid --jam-delay-us"; return false; }
        } else if (a == "--jam-delay-random-us") {
            const char* v = need_val(i, "--jam-delay-random-us");
            if (!v || !parse_double(v, jam_delay_random_us) || jam_delay_random_us < 0.0) { error = "invalid --jam-delay-random-us"; return false; }
        } else if (a == "--jam-freq-offsets") {
            if (const char* v = need_val(i, "--jam-freq-offsets")) jam_offsets_csv = v;
            else return false;
        } else if (a == "--jam-dwell") {
            const char* v = need_val(i, "--jam-dwell");
            if (!v || !parse_u64(v, jam_dwell) || jam_dwell == 0) { error = "invalid --jam-dwell"; return false; }
        } else if (a == "--peak-target-tap") {
            const char* v = need_val(i, "--peak-target-tap");
            if (!v || !parse_double(v, peak_target_tap) || peak_target_tap < 0.0) { error = "invalid --peak-target-tap"; return false; }
        } else if (a == "--decode-payload") {
            const char* v = need_val(i, "--decode-payload");
            if (!v) return false;
            const std::string sv(v);
            if (sv == "on" || sv == "1" || sv == "true") decode_payload = true;
            else if (sv == "off" || sv == "0" || sv == "false") decode_payload = false;
            else { error = "--decode-payload must be on or off"; return false; }
        } else if (a == "--sic") {
            const char* v = need_val(i, "--sic");
            if (!v) return false;
            const std::string sv(v);
            if (sv == "on" || sv == "1" || sv == "true") sic_enable = true;
            else if (sv == "off" || sv == "0" || sv == "false") sic_enable = false;
            else { error = "--sic must be on or off"; return false; }
        } else if (a == "--sic-code") {
            const char* v = need_val(i, "--sic-code");
            if (!v || !parse_u64(v, sic_code) || !hrp::is_valid_hrp_code_index(sic_code)) {
                error = "invalid --sic-code"; return false;
            }
        } else if (a == "--sic-reps") {
            const char* v = need_val(i, "--sic-reps");
            if (!v || !parse_u64(v, sic_reps) || !hrp::sync_reps_supported(sic_reps)) {
                error = "invalid --sic-reps"; return false;
            }
        } else if (a == "--sic-sfd") {
            if (const char* v = need_val(i, "--sic-sfd")) sic_sfd = v;
            else return false;
        } else if (a == "--dry-run") {
            out.dry_run = true;
        } else if (a == "--res-dir") {
            if (const char* v = need_val(i, "--res-dir")) {
                out.echo_cfg.resource_dir = v;
            } else {
                return false;
            }
        } else {
            error = "unknown option: " + a;
            return false;
        }
    }

    if (out.mode != "monostatic" && out.mode != "bistatic") {
        error = "--mode must be monostatic or bistatic";
        return false;
    }
    if (!support::is_supported_uhd_native_rate(rate_hz)) {
        error = "--native-rate must be 737280000 or 491520000";
        return false;
    }

    out.tx_waveform.native_rate_hz = rate_hz;
    out.tx_waveform.mod_cfg.code_index = code_idx;
    out.tx_waveform.mod_cfg.sync_repetitions = sync_reps;
    if (sfd_mode == "4z2") out.tx_waveform.mod_cfg.sfd_mode = "4z2";
    else if (sfd_mode == "4z1") out.tx_waveform.mod_cfg.sfd_mode = "4z1";
    else if (sfd_mode == "4z3") out.tx_waveform.mod_cfg.sfd_mode = "4z3";
    else if (sfd_mode == "4z4") out.tx_waveform.mod_cfg.sfd_mode = "4z4";
    else if (sfd_mode == "ieee") out.tx_waveform.mod_cfg.sfd_mode = "ieee";
    else if (sfd_mode == "decawave") out.tx_waveform.mod_cfg.sfd_mode = "decawave";
    else {
        error = "unsupported --sfd";
        return false;
    }
    if (!psdu_hex.empty()) {
        if (!parse_hex_bytes(psdu_hex, out.tx_waveform.psdu, error))
            return false;
    }

    out.uhd_cfg.device_args = device_args;
    out.uhd_cfg.sample_rate_hz = rate_hz;
    out.uhd_cfg.center_freq_hz = freq_hz;
    out.uhd_cfg.tx_channel = static_cast<size_t>(tx_ch);
    out.uhd_cfg.rx_channel = static_cast<size_t>(rx_ch);
    out.uhd_cfg.tx_antenna = tx_ant;
    out.uhd_cfg.rx_antenna = rx_ant;
    out.uhd_cfg.tx_gain_db = gain_tx;
    out.uhd_cfg.rx_gain_db = gain_rx;
    out.uhd_cfg.clock_source = clock_src;
    out.uhd_cfg.time_source = time_src;

    out.echo_cfg.native_rate_hz = rate_hz;
    out.echo_cfg.center_freq_hz = freq_hz;
    out.echo_cfg.cal_delay_native = cal_delay_native;
    out.echo_cfg.dsp_workers = static_cast<int>(workers);
    out.echo_cfg.scheduler.pri_num = std::llround(pri_ms * 1e-3 * rate_hz);
    out.echo_cfg.scheduler.pri_den = 1;
    out.echo_cfg.scheduler.pre_guard_ticks = std::llround(pre_guard_us * 1e-6 * rate_hz);

    auto& rc = out.echo_cfg.radar_cfg;
    rc.code_index = code_idx;
    rc.sync_repetitions = sync_reps;
    rc.sfd_mode = out.tx_waveform.mod_cfg.sfd_mode;
    rc.cir_pre = cir_pre;
    rc.cir_post = cir_post;
    rc.cir_skip_initial = cir_skip;
    rc.cir_repetitions = (sync_reps > cir_skip) ? (sync_reps - cir_skip) : 1;
    rc.use_predicted_timing = !require_sfd;

    out.echo_cfg.cir_origin = (cir_origin == "first-path")
        ? runtime::sensing::MonostaticCirOrigin::FirstPath
        : runtime::sensing::MonostaticCirOrigin::TxClock;
    out.echo_cfg.decode_payload = decode_payload;
    out.echo_cfg.require_sfd = require_sfd;
    out.echo_cfg.sic_enable = sic_enable;
    out.echo_cfg.sic_code_index = static_cast<size_t>(sic_code);
    out.echo_cfg.sic_sync_reps = static_cast<size_t>(sic_reps);
    out.echo_cfg.sic_sfd_mode = sic_sfd;

    const double pre_samps = pre_guard_us * 1e-6 * rate_hz;
    const double two_way_samps = (2.0 * range_m / kSpeedOfLight) * rate_hz;
    const double tail_samps = tail_guard_us * 1e-6 * rate_hz;
    const size_t sfd_syms = openuwb::hrp::GetSfdSequence(rc.sfd_mode).size();
    const size_t psdu_with_fcs = std::max<size_t>(out.tx_waveform.psdu.size(), 16) + 2;
    const size_t frame_work_samps = openuwb::hrp::tx::packet_samples_998p4(
        sync_reps, sfd_syms > 0 ? sfd_syms : 8, psdu_with_fcs);
    const double frame_native_samps =
        static_cast<double>(frame_work_samps) * (rate_hz / support::kWorkRate998p4MHz);
    out.echo_cfg.rx_window_samples = runtime::sensing::align_rx_window_samples(
        static_cast<size_t>(
            std::ceil(pre_samps + frame_native_samps + two_way_samps +
                      tail_samps + cal_delay_native + 1024.0)));

    out.freq_plan.mode = freq_mode;
    out.freq_plan.nominal_hz = freq_hz;
    out.freq_plan.start_hz = (freq_start > 0.0) ? freq_start : freq_hz;
    out.freq_plan.stop_hz = (freq_stop > 0.0) ? freq_stop : freq_hz;
    out.freq_plan.step_hz = freq_step;
    out.freq_plan.dwell_pulses = static_cast<size_t>(freq_dwell);

    out.jam_plan.enable = jam_enable;
    out.jam_plan.native_rate_hz = rate_hz;
    out.jam_plan.jam_channel = static_cast<size_t>(jam_ch);
    out.jam_plan.delay_us = jam_delay_us;
    out.jam_plan.delay_random_us = jam_delay_random_us;
    out.jam_plan.delay_mode = (jam_delay_random_us > 0.0)
        ? radio::JamDelayMode::Uniform
        : radio::JamDelayMode::Fixed;
    out.jam_plan.dwell_pulses = static_cast<size_t>(jam_dwell);
    out.jam_plan.sense_preamble_reps = static_cast<uint16_t>(sync_reps);
    out.jam_plan.jam_preamble_reps = static_cast<uint16_t>(sync_reps);
    out.jam_code = static_cast<size_t>(jam_code);
    out.jam_scale = static_cast<float>(jam_scale);
    if (!jam_offsets_csv.empty()) {
        size_t pos = 0;
        while (pos < jam_offsets_csv.size()) {
            const size_t comma = jam_offsets_csv.find(',', pos);
            const std::string tok = jam_offsets_csv.substr(
                pos, comma == std::string::npos ? std::string::npos : comma - pos);
            double off_hz = 0.0;
            if (!tok.empty()) {
                if (!parse_double(tok.c_str(), off_hz)) {
                    error = "invalid number in --jam-freq-offsets";
                    return false;
                }
                out.jam_plan.freq_offsets_hz.push_back(off_hz);
            }
            if (comma == std::string::npos)
                break;
            pos = comma + 1;
        }
    }
    if (jam_enable) {
        out.uhd_cfg.tx_channels.push_back(radio::UhdTxChannelConfig{
            static_cast<size_t>(tx_ch), tx_ant, gain_tx, freq_hz});
        out.uhd_cfg.tx_channels.push_back(radio::UhdTxChannelConfig{
            static_cast<size_t>(jam_ch), tx_ant, gain_tx, freq_hz});
    }

    out.peak_align.enable = (peak_target_tap > 0.0);
    out.peak_align.target_tap = peak_target_tap;
    out.peak_align.native_rate_hz = rate_hz;

    return true;
}

} // namespace apps
} // namespace openuwb

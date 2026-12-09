/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * End-to-end per-frame TX -> native-rate resample -> demodulate_burst loopback.
 *
 * This is the real-time counterpart of qa_uwb_hrp_mod_rx_loopback.cc: every
 * frame goes through openuwb::hrp::tx::WaveformSynthesizer::synthesize() (sparse synthesizer),
 * is upsampled from 737.28 to 998.4 MS/s with the frozen 65/48 RX core, and
 * decoded with the real receiver.  Varying code/sync/SFD/pulse/PSDU length
 * must all pass FCS.
 */

#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/phy/hrp/common/hrp_codec.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/tx/tx_frame_source.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <boost/test/unit_test.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

using namespace openuwb;

namespace {

std::string data_root()
{
    const char* env_res = std::getenv("UWB_RESOURCE_DIR");
    if (env_res && *env_res)
        return std::string(env_res) + "/";
#ifdef UWB_SOURCE_DATA_DIR
    return std::string(UWB_SOURCE_DATA_DIR) + "/";
#else
    return "../../../data/";
#endif
}

std::vector<float> load_text_taps(const std::string& path)
{
    // The shipped taps_*.txt fixtures are raw little-endian float32, not
    // decimal text (see uwb_monostatic_echo_pipeline.cc::load_txt_taps).
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f)
        return {};
    const auto bytes = f.tellg();
    if (bytes <= 0 || static_cast<size_t>(bytes) % sizeof(float) != 0)
        return {};
    std::vector<float> out(static_cast<size_t>(bytes) / sizeof(float));
    f.seekg(0);
    if (!f.read(reinterpret_cast<char*>(out.data()), bytes))
        return {};
    return out;
}

std::vector<std::complex<float>> run_resampler(
    openuwb::dsp::RationalResampler65_48Core& rs,
    const std::complex<float>* in,
    size_t n)
{
    rs.reset();
    std::vector<std::complex<float>> out(rs.expected_output_length(n));
    size_t produced = rs.process(in, n, out.data(), out.size()).produced;
    while (produced < out.size() && !rs.flush_complete()) {
        const size_t more = rs.flush(out.data() + produced,
                                     out.size() - produced);
        if (more == 0)
            break;
        produced += more;
    }
    out.resize(produced);
    return out;
}

std::vector<uint8_t> wire_psdu(const std::vector<uint8_t>& payload)
{
    std::vector<uint8_t> wire = payload;
    if (!wire.empty()) {
        const uint16_t crc = hrp::codec::crc16_802154(wire.data(), wire.size());
        wire.push_back(static_cast<uint8_t>(crc & 0xFFu));
        wire.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));
    } else {
        // 0-byte payload still carries the 2-byte FCS.
        const uint16_t crc = hrp::codec::crc16_802154(nullptr, 0);
        wire.push_back(static_cast<uint8_t>(crc & 0xFFu));
        wire.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));
    }
    return wire;
}

struct LoopbackResult {
    bool ok = false;
    bool fcs = false;
    size_t bytes = 0;
};

LoopbackResult decode_frame(const std::vector<std::complex<int16_t>>& sc16,
                            const openuwb::hrp::tx::ModConfig& cfg,
                            const std::vector<uint8_t>& payload,
                            const std::vector<float>& rx_taps)
{
    LoopbackResult res;

    // Native SC16 -> CF32 (the demod normalises amplitude itself).
    std::vector<std::complex<float>> native(sc16.size());
    for (size_t i = 0; i < sc16.size(); ++i) {
        native[i] = std::complex<float>(
            static_cast<float>(sc16[i].real()) / 32767.0f,
            static_cast<float>(sc16[i].imag()) / 32767.0f);
    }

    const size_t t0 = 8192;
    std::vector<std::complex<float>> in(t0 + native.size() + 2048);
    std::copy(native.begin(), native.end(), in.begin() + t0);

    openuwb::dsp::RationalResampler65_48Core rs(rx_taps);
    auto work = run_resampler(rs, in.data(), in.size());

    // Ideal work-rate preamble template.
    const auto wire = wire_psdu(payload);
    openuwb::hrp::tx::ModScratch scratch;
    const size_t packet = openuwb::hrp::tx::packet_samples_998p4(
        cfg.sync_repetitions, 8, wire.size(), cfg.insert_sts, &cfg.pulse);
    scratch.reserve(wire.size(), packet);
    std::vector<std::complex<float>> ideal(packet);
    size_t ideal_n = 0;
    if (!openuwb::hrp::tx::modulate_waveform(wire.data(), wire.size(), cfg, scratch,
                           ideal.data(), ideal.size(), ideal_n)) {
        return res;
    }
    std::vector<std::complex<float>> tmpl(
        ideal.begin(), ideal.begin() + std::min<size_t>(1016, ideal_n));
    double energy = 0.0;
    for (const auto& z : tmpl)
        energy += static_cast<double>(z.real()) * z.real() +
                  static_cast<double>(z.imag()) * z.imag();
    const float inv = energy > 0.0
        ? static_cast<float>(1.0 / std::sqrt(energy))
        : 1.0f;
    for (auto& z : tmpl)
        z *= inv;

    openuwb::hrp::rx::DemodConfig prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.code_index = cfg.code_index;
    prof.frame.sync_repetitions = cfg.sync_repetitions;
    prof.frame.sfd_mode = cfg.sfd_mode;
    prof.frame.max_psdu_bytes = 127;
    prof.cir.skip_initial_repetitions =
        std::min<size_t>(10, std::max<size_t>(1, cfg.sync_repetitions / 4));
    prof.cir.repetitions = std::max<size_t>(
        4, cfg.sync_repetitions - prof.cir.skip_initial_repetitions);
    prof.cfo.skip_initial_repetitions =
        std::min<size_t>(24, std::max<size_t>(1, cfg.sync_repetitions / 2));
    prof.cfo.min_fit_repetitions =
        std::max<size_t>(4, std::min<size_t>(32, cfg.sync_repetitions / 2));

    openuwb::hrp::rx::DemodScratch dscratch;
    dscratch.reserve(work.size());
    const int64_t predicted = static_cast<int64_t>(
        std::llround(static_cast<double>(t0) * 65.0 / 48.0 + 28.0));
    const auto dres = openuwb::hrp::rx::demodulate_burst(
        work.data(), work.size(), prof, 1, predicted, 0, tmpl, dscratch);

    res.ok = dres.status == openuwb::hrp::rx::DemodStatus::Success;
    res.fcs = dres.payload.fcs_pass;
    res.bytes = dres.payload.bytes.size();
    if (res.ok && res.fcs) {
        // The decoder returns the wire PSDU (payload + FCS).
        if (dres.payload.bytes.size() < payload.size() ||
            !std::equal(payload.begin(), payload.end(),
                        dres.payload.bytes.begin())) {
            res.fcs = false;
        }
    }
    return res;
}

} // namespace

BOOST_AUTO_TEST_SUITE(tx_rx_loopback)

BOOST_AUTO_TEST_CASE(tx_realtime_rx_loopback_matrix)
{
    const std::string root = data_root();
    const auto rx_taps =
        load_text_taps(root + "resampler_65_48/taps_realtime_minorder.txt");
    BOOST_REQUIRE_MESSAGE(!rx_taps.empty(), "missing RX 65/48 taps");

    openuwb::hrp::tx::SynthConfig wf;
    wf.native_rate_hz = support::kNativeRate737p28MHz;
    wf.mod_cfg.code_index = 10;
    wf.mod_cfg.sync_repetitions = 64;
    wf.mod_cfg.sfd_mode = "4z2";
    wf.psdu = {0x01, 0x02, 0x03, 0x04};
    wf.append_fcs = true;
    wf.enable_sparse_synth = true;
    wf.max_native_samples_hint = 900000;
    std::string err;
    const std::string tx_taps = data_root() + "resampler_tx/tx_48_65.f32";
    BOOST_REQUIRE_MESSAGE(runtime::load_binary_vector(
                              tx_taps, wf.resampler_taps, err), err);

    openuwb::hrp::tx::WaveformSynthesizer builder(wf);
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);

    const size_t syncs[] = {16, 64};
    const size_t codes[] = {9, 10, 12};
    const char* sfds[] = {"4z2", "ieee"};
    const size_t lengths[] = {1, 16, 32};

    for (size_t sync : syncs) {
        for (size_t code : codes) {
            for (const char* sfd : sfds) {
                for (size_t len : lengths) {
                    for (int pulse = 0; pulse < 2; ++pulse) {
                        openuwb::hrp::tx::FrameSynthSpec spec;
                        spec.mod_cfg.code_index = code;
                        spec.mod_cfg.sync_repetitions = sync;
                        spec.mod_cfg.sfd_mode = sfd;
                        spec.mod_cfg.insert_sts = false;
                        if (pulse == 0)
                            spec.mod_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Legacy;
                        else
                            spec.mod_cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Gaussian;
                        spec.psdu.resize(len);
                        for (size_t i = 0; i < len; ++i)
                            spec.psdu[i] = static_cast<uint8_t>(0x40 + i + code);
                        spec.append_fcs = true;
                        spec.gain_mode = hrp::tx::GainMode::FixedNominal;
                        spec.amplitude_scale = 1.0f;

                        std::vector<std::complex<int16_t>> sc16;
                        openuwb::hrp::tx::SynthDiagnostics bstats;
                        std::string berr;
                        BOOST_REQUIRE_MESSAGE(
                            builder.synthesize(spec, sc16, &bstats, nullptr, &berr),
                            "synthesize code=" << code << " sync=" << sync
                                                << " len=" << len << ": "
                                                << berr);
                        BOOST_CHECK_MESSAGE(bstats.used_sparse,
                                            "sparse path not used");

                        const auto res = decode_frame(sc16, spec.mod_cfg,
                                                      spec.psdu, rx_taps);
                        BOOST_CHECK_MESSAGE(
                            res.ok && res.fcs,
                            "loopback failed code=" << code << " sync=" << sync
                                                    << " sfd=" << sfd
                                                    << " len=" << len
                                                    << " pulse=" << pulse
                                                    << " status_ok=" << res.ok
                                                    << " fcs=" << res.fcs);
                    }
                }
            }
        }
    }
}

BOOST_AUTO_TEST_SUITE_END()

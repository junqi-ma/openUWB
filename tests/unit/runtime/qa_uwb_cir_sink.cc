/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/runtime/rx/cir_sink.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

using namespace openuwb;

BOOST_AUTO_TEST_SUITE(cir_sink)

BOOST_AUTO_TEST_CASE(ucr5_encode_preserves_complex_taps_and_header)
{
    std::vector<std::complex<float>> raw = {
        {0.1f, -0.2f},
        {1.0f, 0.5f},
        {-0.4f, 0.3f},
    };
    std::vector<std::complex<float>> norm = raw;

    cir::CirRecord rec;
    rec.status = cir::CirStatus::Ok;
    rec.raw_taps = raw.data();
    rec.norm_taps = norm.data();
    rec.tap_count = raw.size();
    rec.pre_samples = 1;
    rec.post_samples = 2;
    rec.peak_tap = 1;
    rec.peak_abs = std::abs(raw[1]);
    rec.seq_id = 123;
    rec.center_freq_hz = 6489.6e6;
    rec.freq_offset_hz = 245.67e3;
    rec.jam_delay_native = 42;
    rec.jam_overlap_reps = 16;
    rec.sense_preamble_reps = 64;
    rec.jam_preamble_reps = 64;
    rec.overlap_side = 1;

    std::vector<uint8_t> dgram;
    BOOST_REQUIRE(runtime::rx::encode_ucr5_datagram(rec, dgram));
    BOOST_REQUIRE_EQUAL(dgram.size(), 64u + raw.size() * 4u);
    BOOST_CHECK_EQUAL(dgram[0], 'U');
    BOOST_CHECK_EQUAL(dgram[1], 'C');
    BOOST_CHECK_EQUAL(dgram[2], 'R');
    BOOST_CHECK_EQUAL(dgram[3], '5');

    float cir_scale = 0.0f;
    std::memcpy(&cir_scale, dgram.data() + 48, sizeof(float));
    BOOST_CHECK_GT(cir_scale, 0.0f);

    for (size_t i = 0; i < raw.size(); ++i) {
        int16_t qi = 0, qq = 0;
        std::memcpy(&qi, dgram.data() + 64 + 4 * i, sizeof(int16_t));
        std::memcpy(&qq, dgram.data() + 64 + 4 * i + 2, sizeof(int16_t));
        const float rec_re = static_cast<float>(qi) * cir_scale;
        const float rec_im = static_cast<float>(qq) * cir_scale;
        BOOST_CHECK_SMALL(rec_re - raw[i].real(), 1e-4f);
        BOOST_CHECK_SMALL(rec_im - raw[i].imag(), 1e-4f);
    }
}

BOOST_AUTO_TEST_CASE(file_and_udp_cir_sinks_roundtrip)
{
    std::vector<std::complex<float>> raw(16, {0.25f, -0.5f});
    cir::CirRecord rec;
    rec.status = cir::CirStatus::Ok;
    rec.raw_taps = raw.data();
    rec.norm_taps = raw.data();
    rec.tap_count = raw.size();
    rec.seq_id = 7;

    // 1. File sink
    const std::string prefix = "qa_cir_sink_tmp";
    std::remove((prefix + ".ucr4").c_str());
    std::remove((prefix + ".jsonl").c_str());
    {
        runtime::rx::FileCirSink fsink(prefix);
        std::string err;
        BOOST_REQUIRE_MESSAGE(fsink.open(err), err);
        BOOST_REQUIRE(fsink.emit(rec));
        fsink.flush();
        fsink.close();
        BOOST_CHECK_EQUAL(fsink.stats().emitted, 1u);
    }
    std::ifstream fu(prefix + ".ucr4", std::ios::binary | std::ios::ate);
    BOOST_REQUIRE(static_cast<bool>(fu));
    BOOST_CHECK_EQUAL(static_cast<size_t>(fu.tellg()), 64u + 16u * 4u);
    std::remove((prefix + ".ucr4").c_str());
    std::remove((prefix + ".jsonl").c_str());

    // 2. UDP loopback
    int rx_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    BOOST_REQUIRE_GE(rx_fd, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    BOOST_REQUIRE_EQUAL(::bind(rx_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
    socklen_t alen = sizeof(addr);
    BOOST_REQUIRE_EQUAL(::getsockname(rx_fd, reinterpret_cast<sockaddr*>(&addr), &alen), 0);
    const uint16_t port = ntohs(addr.sin_port);

    runtime::rx::Ucr5UdpCirSink usink("127.0.0.1", port);
    std::string err;
    BOOST_REQUIRE_MESSAGE(usink.open(err), err);
    BOOST_REQUIRE(usink.emit(rec));
    usink.flush();
    usink.close();
    BOOST_CHECK_EQUAL(usink.stats().emitted, 1u);

    uint8_t rxbuf[512];
    const ssize_t n = ::recv(rx_fd, rxbuf, sizeof(rxbuf), 0);
    ::close(rx_fd);
    BOOST_REQUIRE_EQUAL(n, static_cast<ssize_t>(64u + 16u * 4u));
    BOOST_CHECK_EQUAL(rxbuf[0], 'U');
    BOOST_CHECK_EQUAL(rxbuf[3], '5');
}

BOOST_AUTO_TEST_CASE(file_cir_sink_flush_persists_before_close)
{
    const auto ts = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::string prefix = "/tmp/qa_uwb_cir_flush_" + std::to_string(ts);

    runtime::rx::FileCirSink sink(prefix, 16);
    std::string err;
    BOOST_REQUIRE_MESSAGE(sink.open(err), err);

    std::vector<std::complex<float>> taps(16, std::complex<float>(1.0f, -0.5f));
    cir::CirRecord rec;
    rec.seq_id = 42;
    rec.status = cir::CirStatus::Ok;
    rec.raw_taps = taps.data();
    rec.norm_taps = taps.data();
    rec.tap_count = taps.size();
    rec.peak_tap = 4;
    rec.peak_abs = 1.5f;
    BOOST_REQUIRE(sink.emit(rec));
    sink.flush();

    // Immediately after flush() (while sink is still open), both files must be
    // non-empty on disk.
    BOOST_CHECK_EQUAL(sink.stats().emitted, 1u);
    {
        std::ifstream f_ucr4(prefix + ".ucr4", std::ios::binary | std::ios::ate);
        BOOST_REQUIRE(f_ucr4.is_open());
        BOOST_CHECK_GT(f_ucr4.tellg(), std::streampos(0));

        std::ifstream f_jsonl(prefix + ".jsonl", std::ios::ate);
        BOOST_REQUIRE(f_jsonl.is_open());
        BOOST_CHECK_GT(f_jsonl.tellg(), std::streampos(0));
    }

    sink.close();
    std::remove((prefix + ".ucr4").c_str());
    std::remove((prefix + ".jsonl").c_str());
}

BOOST_AUTO_TEST_SUITE_END()

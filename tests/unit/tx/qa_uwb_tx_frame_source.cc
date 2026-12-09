/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for the TX frame sources (openuwb_runtime_tx).
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/runtime/tx/tx_frame_source.h>

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace openuwb;

namespace {

std::vector<uint8_t> make_bytes(size_t n, uint8_t start = 0)
{
    std::vector<uint8_t> v(n);
    for (size_t i = 0; i < n; ++i)
        v[i] = static_cast<uint8_t>(start + i);
    return v;
}

std::string make_temp_file(const std::string& tag,
                           const std::vector<uint8_t>& data)
{
    static std::atomic<unsigned> counter{0};
    const auto path = std::filesystem::temp_directory_path() /
                      ("openuwb_txfs_" + std::to_string(::getpid()) + "_" +
                       std::to_string(counter.fetch_add(1)) + "_" + tag);
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!data.empty()) {
        f.write(reinterpret_cast<const char*>(data.data()),
                static_cast<std::streamsize>(data.size()));
    }
    return path.string();
}

std::string make_temp_text(const std::string& tag, const std::string& text)
{
    static std::atomic<unsigned> counter{0};
    const auto path = std::filesystem::temp_directory_path() /
                      ("openuwb_txfs_" + std::to_string(::getpid()) + "_" +
                       std::to_string(counter.fetch_add(1)) + "_" + tag);
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    f << text;
    return path.string();
}

void remove_file(const std::string& path)
{
    std::error_code ec;
    std::filesystem::remove(path, ec);
}

uint16_t reserve_udp_port()
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    BOOST_REQUIRE(fd >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    BOOST_REQUIRE_EQUAL(::bind(fd, reinterpret_cast<sockaddr*>(&addr),
                               sizeof(addr)),
                        0);
    socklen_t len = sizeof(addr);
    BOOST_REQUIRE_EQUAL(
        ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len), 0);
    const uint16_t port = ntohs(addr.sin_port);
    ::close(fd);
    return port;
}

void udp_send(uint16_t port, const uint8_t* data, size_t len)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    BOOST_REQUIRE(fd >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    BOOST_REQUIRE_EQUAL(
        ::sendto(fd, data, len, 0, reinterpret_cast<sockaddr*>(&addr),
                 sizeof(addr)),
        static_cast<ssize_t>(len));
    ::close(fd);
}

uint32_t read_le32(const std::vector<uint8_t>& b)
{
    return static_cast<uint32_t>(b[0]) |
           (static_cast<uint32_t>(b[1]) << 8) |
           (static_cast<uint32_t>(b[2]) << 16) |
           (static_cast<uint32_t>(b[3]) << 24);
}

uint16_t read_le16(const std::vector<uint8_t>& b, size_t off)
{
    return static_cast<uint16_t>(b[off]) |
           static_cast<uint16_t>(b[off + 1] << 8);
}

openuwb::hrp::tx::ModConfig base_mod_cfg()
{
    openuwb::hrp::tx::ModConfig cfg;
    cfg.code_index = 9;
    cfg.sync_repetitions = 64;
    cfg.sfd_mode = "4z2";
    cfg.insert_sts = false;
    return cfg;
}

size_t n_sfd_4z2()
{
    const int8_t* data = nullptr;
    size_t n = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::detail::sfd_lookup("4z2", data, n));
    return n;
}

size_t expected_length(size_t work, uint32_t interp)
{
    return (static_cast<size_t>(work - 1) * interp + 2707 + 64) / 65;
}

void check_capacity_reuse(openuwb::runtime::tx::ITxFrameSource& src,
                          openuwb::runtime::tx::TxFrameScheduleSpec& out,
                          uint64_t seq0)
{
    std::string err;
    const auto st = src.next_frame(seq0, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    const size_t cap = out.synth.psdu.capacity();
    BOOST_CHECK_GE(cap, out.synth.psdu.size());
}

struct StubSource : public openuwb::runtime::tx::ITxFrameSource {
    openuwb::runtime::tx::TxFrameStatus status = openuwb::runtime::tx::TxFrameStatus::Ready;
    std::vector<uint8_t> psdu{0x51, 0x52};
    openuwb::hrp::tx::ModConfig cfg = base_mod_cfg();
    bool append_fcs = false;
    hrp::tx::GainMode gain = hrp::tx::GainMode::FixedNominal;
    float scale = 1.0f;
    double cfo = 0.0;
    int64_t pri = 0;

    bool is_static() const override { return false; }
    size_t max_native_samples_hint() const override { return 4096; }
    bool prepare(std::string&) override { return true; }

    openuwb::runtime::tx::TxFrameStatus next_frame(uint64_t seq,
                                 openuwb::runtime::tx::TxFrameScheduleSpec& out,
                                 std::string&) override
    {
        if (status != openuwb::runtime::tx::TxFrameStatus::Ready)
            return status;
        out.seq = seq;
        out.synth.mod_cfg = cfg;
        out.synth.psdu = psdu;
        out.synth.append_fcs = append_fcs;
        out.synth.gain_mode = gain;
        out.synth.amplitude_scale = scale;
        out.synth.digital_cfo_hz = cfo;
        out.pri_ticks_override = pri;
        return openuwb::runtime::tx::TxFrameStatus::Ready;
    }
};

} // namespace

// ---------------------------------------------------------------------------
// estimate_native_tx_samples
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_SUITE(tx_frame_source)

BOOST_AUTO_TEST_CASE(tx_frame_source_estimate_native_samples)
{
    openuwb::hrp::tx::ModConfig cfg = base_mod_cfg();
    const size_t nsfd = n_sfd_4z2();

    for (size_t psdu : {size_t(0), size_t(1), size_t(125)}) {
        const size_t wire = psdu + 2;
        const size_t work =
            openuwb::hrp::tx::packet_samples_998p4(cfg.sync_repetitions, nsfd, wire, false,
                                      &cfg.pulse);
        BOOST_CHECK_EQUAL(
            openuwb::runtime::tx::estimate_native_tx_samples(cfg, psdu, true, 737280000.0),
            expected_length(work, 48));
        BOOST_CHECK_EQUAL(
            openuwb::runtime::tx::estimate_native_tx_samples(cfg, psdu, true, 491520000.0),
            expected_length(work, 32));
    }

    // FCS adds two coded bytes and therefore more samples.
    BOOST_CHECK_GT(openuwb::runtime::tx::estimate_native_tx_samples(cfg, 16, true, 737280000.0),
                   openuwb::runtime::tx::estimate_native_tx_samples(cfg, 16, false,
                                                  737280000.0));

    // 737.28 MS/s (48/65) yields more native samples than 491.52 (32/65).
    BOOST_CHECK_GT(openuwb::runtime::tx::estimate_native_tx_samples(cfg, 16, true, 737280000.0),
                   openuwb::runtime::tx::estimate_native_tx_samples(cfg, 16, true, 491520000.0));

    // Invalid rate / SFD / PSDU length all fail closed.
    BOOST_CHECK_EQUAL(
        openuwb::runtime::tx::estimate_native_tx_samples(cfg, 16, true, 998400000.0), 0u);
    cfg.sfd_mode = "not-a-mode";
    BOOST_CHECK_EQUAL(
        openuwb::runtime::tx::estimate_native_tx_samples(cfg, 16, true, 737280000.0), 0u);
    cfg = base_mod_cfg();
    BOOST_CHECK_EQUAL(
        openuwb::runtime::tx::estimate_native_tx_samples(cfg, 126, true, 737280000.0), 0u);
}

// ---------------------------------------------------------------------------
// StaticFrameSource / DynamicSeqFrameSource
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_static)
{
    openuwb::runtime::tx::StaticFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.mod_cfg.code_index = 10;
    cfg.psdu = {0x01, 0x02, 0x03, 0x04, 0x05};
    cfg.append_fcs = false;
    cfg.gain_mode = hrp::tx::GainMode::AutoPeak;
    cfg.amplitude_scale = 0.75f;
    cfg.digital_cfo_hz = 1250.0;

    openuwb::runtime::tx::StaticFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
    BOOST_CHECK(src.is_static());
    BOOST_CHECK_EQUAL(
        src.max_native_samples_hint(),
        openuwb::runtime::tx::estimate_native_tx_samples(cfg.mod_cfg, cfg.psdu.size(),
                                       cfg.append_fcs, 737280000.0));

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    openuwb::runtime::tx::TxFrameStatus st = src.next_frame(7, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    BOOST_CHECK_EQUAL(out.seq, 7u);
    BOOST_CHECK(out.synth.psdu == cfg.psdu);
    BOOST_CHECK_EQUAL(out.synth.append_fcs, false);
    BOOST_CHECK(out.synth.gain_mode == hrp::tx::GainMode::AutoPeak);
    BOOST_CHECK_CLOSE(out.synth.amplitude_scale, 0.75f, 1e-6);
    BOOST_CHECK_CLOSE(out.synth.digital_cfo_hz, 1250.0, 1e-9);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 10u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 64u);
    BOOST_CHECK_EQUAL(std::string(out.synth.mod_cfg.sfd_mode), "4z2");

    const size_t cap = out.synth.psdu.capacity();
    st = src.next_frame(8, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    BOOST_CHECK_EQUAL(out.seq, 8u);
    BOOST_CHECK(out.synth.psdu == cfg.psdu);
    BOOST_CHECK_GE(out.synth.psdu.capacity(), cap);
}

BOOST_AUTO_TEST_CASE(tx_frame_source_dynamic_seq)
{
    openuwb::runtime::tx::DynamicSeqFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.psdu = {0xAA, 0xBB}; // grows to the 4-byte seq prefix
    cfg.append_fcs = true;

    openuwb::runtime::tx::DynamicSeqFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
    BOOST_CHECK(!src.is_static());
    BOOST_CHECK_GE(src.max_native_samples_hint(),
                   openuwb::runtime::tx::estimate_native_tx_samples(cfg.mod_cfg, 4, true,
                                                  737280000.0));

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    openuwb::runtime::tx::TxFrameStatus st = src.next_frame(0x11223344ull, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 4u);
    BOOST_CHECK_EQUAL(out.synth.psdu[0], 0x44);
    BOOST_CHECK_EQUAL(out.synth.psdu[1], 0x33);
    BOOST_CHECK_EQUAL(out.synth.psdu[2], 0x22);
    BOOST_CHECK_EQUAL(out.synth.psdu[3], 0x11);
    BOOST_CHECK_EQUAL(out.synth.append_fcs, true);

    const size_t cap = out.synth.psdu.capacity();
    st = src.next_frame(1, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    BOOST_CHECK_EQUAL(out.seq, 1u);
    BOOST_CHECK_GE(out.synth.psdu.capacity(), cap);

    // Longer base PSDU keeps bytes beyond the 4-byte prefix.
    openuwb::runtime::tx::DynamicSeqFrameSourceConfig cfg2 = cfg;
    cfg2.psdu = {0, 0, 0, 0, 0x5A, 0x5B, 0x5C, 0x5D};
    openuwb::runtime::tx::DynamicSeqFrameSource src2(cfg2);
    BOOST_REQUIRE_MESSAGE(src2.prepare(err), err);
    st = src2.next_frame(0x01020304ull, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 8u);
    BOOST_CHECK_EQUAL(out.synth.psdu[0], 0x04);
    BOOST_CHECK_EQUAL(out.synth.psdu[1], 0x03);
    BOOST_CHECK_EQUAL(out.synth.psdu[2], 0x02);
    BOOST_CHECK_EQUAL(out.synth.psdu[3], 0x01);
    BOOST_CHECK_EQUAL(out.synth.psdu[4], 0x5A);
    BOOST_CHECK_EQUAL(out.synth.psdu[7], 0x5D);

    openuwb::runtime::tx::DynamicSeqFrameSourceConfig bad = cfg;
    bad.psdu.assign(126, 0);
    openuwb::runtime::tx::DynamicSeqFrameSource bad_src(bad);
    BOOST_CHECK(!bad_src.prepare(err));
}

// ---------------------------------------------------------------------------
// StreamDataFrameSource: file slicing
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_stream_exact_and_short_tail)
{
    openuwb::runtime::tx::StreamFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.psdu_bytes = 8;
    cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Block;

    // Exact multiple: 16 bytes -> two full frames, then EOF.
    {
        const std::string path = make_temp_file("exact.bin", make_bytes(16));
        cfg.input = openuwb::runtime::tx::TxStreamInput::File;
        cfg.path = path;
        cfg.pad_short_tail = false;
        openuwb::runtime::tx::StreamDataFrameSource src(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

        openuwb::runtime::tx::TxFrameScheduleSpec out;
        openuwb::runtime::tx::TxFrameStatus st = src.next_frame(0, out, err);
        BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
        BOOST_CHECK(out.synth.psdu == make_bytes(8, 0));
        const size_t cap = out.synth.psdu.capacity();

        st = src.next_frame(1, out, err);
        BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
        BOOST_CHECK(out.synth.psdu == make_bytes(8, 8));
        BOOST_CHECK_GE(out.synth.psdu.capacity(), cap);

        st = src.next_frame(2, out, err);
        BOOST_CHECK(st == openuwb::runtime::tx::TxFrameStatus::EndOfStream);
        remove_file(path);
    }

    // Short tail, padded.
    {
        const std::string path = make_temp_file("short_pad.bin", make_bytes(13));
        cfg.path = path;
        cfg.pad_short_tail = true;
        openuwb::runtime::tx::StreamDataFrameSource src(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_REQUIRE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_CHECK(out.synth.psdu == make_bytes(8, 0));
        BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 8u);
        for (size_t i = 0; i < 5; ++i)
            BOOST_CHECK_EQUAL(out.synth.psdu[i], 8 + i);
        for (size_t i = 5; i < 8; ++i)
            BOOST_CHECK_EQUAL(out.synth.psdu[i], 0u);
        BOOST_CHECK(src.next_frame(2, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::EndOfStream);
        remove_file(path);
    }

    // Short tail, actual length.
    {
        const std::string path = make_temp_file("short_raw.bin", make_bytes(13));
        cfg.path = path;
        cfg.pad_short_tail = false;
        openuwb::runtime::tx::StreamDataFrameSource src(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_REQUIRE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 5u);
        BOOST_CHECK(out.synth.psdu == make_bytes(5, 8));
        BOOST_CHECK(src.next_frame(2, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::EndOfStream);
        remove_file(path);
    }
}

BOOST_AUTO_TEST_CASE(tx_frame_source_stream_header)
{
    openuwb::runtime::tx::StreamFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.input = openuwb::runtime::tx::TxStreamInput::File;
    cfg.psdu_bytes = 10; // 6-byte header + 4 payload bytes
    cfg.stream_header = true;
    cfg.pad_short_tail = true;
    cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Block;
    const std::string path = make_temp_file("header.bin", make_bytes(6, 0xA0));
    cfg.path = path;

    openuwb::runtime::tx::StreamDataFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    openuwb::runtime::tx::TxFrameStatus st = src.next_frame(0x01020304ull, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 10u);
    BOOST_CHECK_EQUAL(read_le32(out.synth.psdu), 0x01020304u);
    BOOST_CHECK_EQUAL(read_le16(out.synth.psdu, 4), 4u);
    BOOST_CHECK(out.synth.psdu[6] == 0xA0 && out.synth.psdu[9] == 0xA3);

    st = src.next_frame(0x05060708ull, out, err);
    BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 10u);
    BOOST_CHECK_EQUAL(read_le32(out.synth.psdu), 0x05060708u);
    BOOST_CHECK_EQUAL(read_le16(out.synth.psdu, 4), 2u);
    BOOST_CHECK(out.synth.psdu[6] == 0xA4 && out.synth.psdu[7] == 0xA5);
    BOOST_CHECK(out.synth.psdu[8] == 0 && out.synth.psdu[9] == 0);
    BOOST_CHECK(src.next_frame(9, out, err) ==
                openuwb::runtime::tx::TxFrameStatus::EndOfStream);
    remove_file(path);

    // With stream_header the header must fit.
    openuwb::runtime::tx::StreamFrameSourceConfig bad = cfg;
    bad.psdu_bytes = 6;
    openuwb::runtime::tx::StreamDataFrameSource bad_src(bad);
    BOOST_CHECK(!bad_src.prepare(err));
}

// ---------------------------------------------------------------------------
// Underrun policies + PushQueue back-pressure
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_underrun_policies)
{
    openuwb::runtime::tx::StreamFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.input = openuwb::runtime::tx::TxStreamInput::PushQueue;
    cfg.psdu_bytes = 4;
    cfg.queue_depth = 8;

    const std::vector<uint8_t> four{1, 2, 3, 4};

    // Skip: no data -> SkipSlot, then Ready after a push.
    {
        cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Skip;
        openuwb::runtime::tx::PushQueueFrameSource src(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_CHECK(src.next_frame(0, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::SkipSlot);
        BOOST_REQUIRE_MESSAGE(src.push_bytes(four.data(), four.size(), err),
                              err);
        BOOST_REQUIRE(src.next_frame(1, out, err) ==
                      openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_CHECK(out.synth.psdu == four);
    }

    // Stop: no data -> EndOfStream immediately.
    {
        cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Stop;
        openuwb::runtime::tx::PushQueueFrameSource src(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_CHECK(src.next_frame(0, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::EndOfStream);
    }

    // Idle: no data -> Ready with an all-zero idle frame.
    {
        cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Idle;
        openuwb::runtime::tx::PushQueueFrameSource src(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_REQUIRE(src.next_frame(0, out, err) ==
                      openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 4u);
        for (uint8_t b : out.synth.psdu)
            BOOST_CHECK_EQUAL(b, 0u);
        BOOST_REQUIRE_MESSAGE(src.push_bytes(four.data(), four.size(), err),
                              err);
        BOOST_REQUIRE(src.next_frame(1, out, err) ==
                      openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_CHECK(out.synth.psdu == four);
    }
}

BOOST_AUTO_TEST_CASE(tx_frame_source_push_queue_backpressure)
{
    openuwb::runtime::tx::StreamFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.input = openuwb::runtime::tx::TxStreamInput::PushQueue;
    cfg.psdu_bytes = 4;
    cfg.queue_depth = 2; // two queued push_bytes() chunks
    cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Skip;

    openuwb::runtime::tx::PushQueueFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    const std::vector<uint8_t> a{1, 2, 3, 4};
    const std::vector<uint8_t> b{5, 6, 7, 8};
    const std::vector<uint8_t> c{9, 10, 11, 12};

    BOOST_REQUIRE(src.push_bytes(a.data(), a.size(), err));
    BOOST_REQUIRE(src.push_bytes(b.data(), b.size(), err));
    BOOST_CHECK(!src.push_bytes(c.data(), c.size(), err)); // full

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    BOOST_REQUIRE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu == a);

    // One chunk was consumed, so the producer gets headroom again.
    BOOST_REQUIRE(src.push_bytes(c.data(), c.size(), err));
    BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu == b);
    BOOST_REQUIRE(src.next_frame(2, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu == c);

    src.close_input();
    BOOST_CHECK(src.next_frame(3, out, err) ==
                openuwb::runtime::tx::TxFrameStatus::SkipSlot);
    BOOST_CHECK(!src.push_bytes(a.data(), a.size(), err));
}

BOOST_AUTO_TEST_CASE(tx_frame_source_push_queue_block_and_close)
{
    openuwb::runtime::tx::StreamFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.input = openuwb::runtime::tx::TxStreamInput::PushQueue;
    cfg.psdu_bytes = 4;
    cfg.queue_depth = 4;
    cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Block;

    openuwb::runtime::tx::PushQueueFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    // A blocked consumer wakes up when push_bytes() supplies a frame.
    openuwb::runtime::tx::TxFrameScheduleSpec out;
    std::string thread_err;
    std::atomic<int> result{-1};
    std::thread consumer([&] {
        const auto st = src.next_frame(11, out, thread_err);
        result.store(static_cast<int>(st));
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    const std::vector<uint8_t> bytes{0xDE, 0xAD, 0xBE, 0xEF};
    BOOST_REQUIRE_MESSAGE(src.push_bytes(bytes.data(), bytes.size(), err),
                          err);
    consumer.join();
    BOOST_CHECK_EQUAL(result.load(),
                      static_cast<int>(openuwb::runtime::tx::TxFrameStatus::Ready));
    BOOST_CHECK(out.synth.psdu == bytes);

    // close_input(): the queued frame is still emitted, then EOF.
    const std::vector<uint8_t> tail{0x01, 0x02, 0x03, 0x04};
    BOOST_REQUIRE_MESSAGE(src.push_bytes(tail.data(), tail.size(), err), err);
    src.close_input();
    BOOST_REQUIRE(src.next_frame(12, out, err) ==
                  openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu == tail);
    BOOST_CHECK(src.next_frame(13, out, err) ==
                openuwb::runtime::tx::TxFrameStatus::EndOfStream);
}

BOOST_AUTO_TEST_CASE(tx_frame_source_push_queue_stop_wakes_consumer)
{
    openuwb::runtime::tx::StreamFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.input = openuwb::runtime::tx::TxStreamInput::PushQueue;
    cfg.psdu_bytes = 4;
    cfg.queue_depth = 4;
    cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Block;

    openuwb::runtime::tx::PushQueueFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    std::atomic<int> result{-1};
    std::thread consumer([&] {
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        std::string e;
        result.store(static_cast<int>(src.next_frame(0, out, e)));
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    src.request_stop();
    consumer.join();
    BOOST_CHECK_EQUAL(result.load(),
                      static_cast<int>(openuwb::runtime::tx::TxFrameStatus::EndOfStream));
    BOOST_CHECK(src.stop_requested());
}

// ---------------------------------------------------------------------------
// StreamDataFrameSource / ScheduleFrameSource: UDP and live control
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_stream_udp)
{
    const uint16_t port = reserve_udp_port();

    openuwb::runtime::tx::StreamFrameSourceConfig cfg;
    cfg.mod_cfg = base_mod_cfg();
    cfg.input = openuwb::runtime::tx::TxStreamInput::Udp;
    cfg.udp_bind = "127.0.0.1";
    cfg.udp_port = port;
    cfg.psdu_bytes = 4;
    cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Skip;

    // No-data behaviour with the Skip policy.
    {
        openuwb::runtime::tx::StreamDataFrameSource src(cfg);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_CHECK(src.next_frame(0, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::SkipSlot);
        src.request_stop();
        BOOST_CHECK(src.next_frame(1, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::EndOfStream);
    }

    // Data delivery uses Block so the test does not race the UDP stack.
    cfg.underrun = openuwb::runtime::tx::TxUnderrunPolicy::Block;
    openuwb::runtime::tx::StreamDataFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    const std::vector<uint8_t> data = make_bytes(8, 0x10);
    udp_send(port, data.data(), data.size());

    BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu == std::vector<uint8_t>({0x10, 0x11, 0x12, 0x13}));
    BOOST_REQUIRE(src.next_frame(2, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu == std::vector<uint8_t>({0x14, 0x15, 0x16, 0x17}));

    src.request_stop();
    BOOST_CHECK(src.next_frame(4, out, err) ==
                openuwb::runtime::tx::TxFrameStatus::EndOfStream);
}

BOOST_AUTO_TEST_CASE(tx_frame_source_control_udp)
{
    const uint16_t port = reserve_udp_port();

    openuwb::runtime::tx::TxScheduleConfig cfg;
    cfg.base_mod_cfg = base_mod_cfg();
    cfg.base_psdu.assign(4, 0);
    cfg.native_rate_hz = 737280000.0;
    cfg.control_udp_bind = "127.0.0.1";
    cfg.control_udp_port = port;

    openuwb::runtime::tx::ScheduleFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    BOOST_REQUIRE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 9u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 64u);

    const std::string line = "{\"code\": 42, \"sync\": 16}\n";
    udp_send(port, reinterpret_cast<const uint8_t*>(line.data()),
             line.size());
    // Loopback delivery is asynchronous; give the packet time to land before
    // asking for the next frame.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // The control line applies to exactly the next frame.
    BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 42u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 16u);
    BOOST_REQUIRE(src.next_frame(2, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 9u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 64u);
}

// ---------------------------------------------------------------------------
// ScheduleFrameSource: CLI rotation
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_schedule_rotation)
{
    openuwb::runtime::tx::TxScheduleConfig cfg;
    cfg.base_mod_cfg = base_mod_cfg();
    cfg.base_psdu.assign(16, 0);
    cfg.append_fcs = true;
    cfg.native_rate_hz = 737280000.0;
    cfg.code_seq = {9, 10, 11, 12};
    cfg.sync_seq = {16, 64};
    cfg.sfd_seq = {"ieee", "4z2"};
    cfg.pri_ms_seq = {2.0, 4.0};
    cfg.cfo_hz_seq = {1000.0, -500.0};
    cfg.amplitude_scale_seq = {0.5f, 0.75f};

    openuwb::runtime::tx::ScheduleFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
    BOOST_CHECK(!src.is_static());
    BOOST_CHECK_GE(src.max_native_samples_hint(),
                   openuwb::runtime::tx::estimate_native_tx_samples(cfg.base_mod_cfg, 16, true,
                                                  737280000.0));

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    size_t cap = 0;
    for (uint64_t i = 0; i < 4; ++i) {
        const auto st = src.next_frame(i, out, err);
        BOOST_REQUIRE_MESSAGE(st == openuwb::runtime::tx::TxFrameStatus::Ready, err);
        BOOST_CHECK_EQUAL(out.seq, i);
        BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 9 + i);
        BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions,
                          (i % 2 == 0) ? 16u : 64u);
        BOOST_CHECK_EQUAL(std::string(out.synth.mod_cfg.sfd_mode),
                          (i % 2 == 0) ? "ieee" : "4z2");
        BOOST_CHECK_EQUAL(out.pri_ticks_override,
                          static_cast<int64_t>(std::llround(
                              (i % 2 == 0 ? 2.0 : 4.0) * 1e-3 * 737280000.0)));
        BOOST_CHECK_CLOSE(out.synth.digital_cfo_hz,
                          (i % 2 == 0) ? 1000.0 : -500.0, 1e-12);
        BOOST_CHECK_CLOSE(out.synth.amplitude_scale,
                          (i % 2 == 0) ? 0.5f : 0.75f, 1e-6);
        BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 16u);
        if (i == 0)
            cap = out.synth.psdu.capacity();
        BOOST_CHECK_GE(out.synth.psdu.capacity(), cap);
    }
}

BOOST_AUTO_TEST_CASE(tx_frame_source_schedule_psdu_bytes_seq)
{
    openuwb::runtime::tx::TxScheduleConfig cfg;
    cfg.base_mod_cfg = base_mod_cfg();
    cfg.base_psdu.clear();
    cfg.psdu_bytes_seq = {8, 4};
    cfg.native_rate_hz = 737280000.0;

    openuwb::runtime::tx::ScheduleFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    BOOST_REQUIRE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 8u);
    for (size_t i = 0; i < 8; ++i)
        BOOST_CHECK_EQUAL(out.synth.psdu[i], static_cast<uint8_t>(i));

    BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 4u);
    for (size_t i = 0; i < 4; ++i)
        BOOST_CHECK_EQUAL(out.synth.psdu[i], static_cast<uint8_t>(i));
}

// ---------------------------------------------------------------------------
// ScheduleFrameSource: JSONL
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_schedule_jsonl)
{
    const std::string text =
        "{\"code\": 10}\n"
        "{\"code\": 11, \"sync\": 32, \"cfo_hz\": 2500}\n"
        "{\"psdu_hex\": \"0102ff\"}\n"
        "{\"pri_ms\": 1.5, \"gain_mode\": \"auto\", \"scale\": 0.5}\n"
        "{\"freq_hz\": 6489600000, \"sfd\": \"ieee\", \"sts\": 1}\n";
    const std::string path = make_temp_text("schedule.jsonl", text);

    openuwb::runtime::tx::TxScheduleConfig cfg;
    cfg.base_mod_cfg = base_mod_cfg();
    cfg.base_psdu.assign(16, 0xEE);
    cfg.append_fcs = true;
    cfg.native_rate_hz = 737280000.0;
    cfg.schedule_file = path;
    cfg.loop = false;

    openuwb::runtime::tx::ScheduleFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    // Frame 0: only code=10 is overridden.
    BOOST_REQUIRE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 10u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 64u);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 16u);

    // Frame 1: code/sync/cfo accumulate on top of frame 0.
    BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 11u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 32u);
    BOOST_CHECK_CLOSE(out.synth.digital_cfo_hz, 2500.0, 1e-12);

    // Frame 2: psdu_hex replaces the length and bytes.
    BOOST_REQUIRE(src.next_frame(2, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 3u);
    BOOST_CHECK_EQUAL(out.synth.psdu[0], 0x01);
    BOOST_CHECK_EQUAL(out.synth.psdu[1], 0x02);
    BOOST_CHECK_EQUAL(out.synth.psdu[2], 0xFF);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 11u);

    // Frame 3: timing/gain overrides; PSDU state persists.
    BOOST_REQUIRE(src.next_frame(3, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_EQUAL(out.pri_ticks_override,
                      static_cast<int64_t>(
                          std::llround(1.5e-3 * 737280000.0)));
    BOOST_CHECK(out.synth.gain_mode == hrp::tx::GainMode::AutoPeak);
    BOOST_CHECK_CLOSE(out.synth.amplitude_scale, 0.5f, 1e-6);
    BOOST_REQUIRE_EQUAL(out.synth.psdu.size(), 3u);

    // Frame 4: frequency/SFD/STS override.
    BOOST_REQUIRE(src.next_frame(4, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_CLOSE(out.center_freq_hz_override, 6489600000.0, 1e-9);
    BOOST_CHECK_EQUAL(std::string(out.synth.mod_cfg.sfd_mode), "ieee");
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.insert_sts, true);

    // The file is exhausted.
    BOOST_CHECK(src.next_frame(5, out, err) ==
                openuwb::runtime::tx::TxFrameStatus::EndOfStream);
    remove_file(path);
}

BOOST_AUTO_TEST_CASE(tx_frame_source_schedule_jsonl_loop)
{
    const std::string text =
        "{\"code\": 10}\n"
        "{\"code\": 11, \"sync\": 16}\n";
    const std::string path = make_temp_text("schedule_loop.jsonl", text);

    openuwb::runtime::tx::TxScheduleConfig cfg;
    cfg.base_mod_cfg = base_mod_cfg();
    cfg.base_psdu.assign(8, 0);
    cfg.native_rate_hz = 737280000.0;
    cfg.schedule_file = path;
    cfg.loop = true;

    openuwb::runtime::tx::ScheduleFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    const unsigned want_code[4] = {10, 11, 10, 11};
    const size_t want_sync[4] = {64, 16, 64, 16};
    for (uint64_t i = 0; i < 4; ++i) {
        BOOST_REQUIRE_MESSAGE(src.next_frame(i, out, err) ==
                                  openuwb::runtime::tx::TxFrameStatus::Ready,
                              err);
        BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, want_code[i]);
        BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, want_sync[i]);
    }
    remove_file(path);
}

// ---------------------------------------------------------------------------
// CompositeFrameSource
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_composite)
{
    auto payload = std::make_shared<openuwb::runtime::tx::StaticFrameSource>(
        [] {
            openuwb::runtime::tx::StaticFrameSourceConfig c;
            c.mod_cfg = base_mod_cfg();
            c.mod_cfg.code_index = 9;
            c.mod_cfg.sync_repetitions = 16;
            c.psdu = {0xDE, 0xAD, 0xBE, 0xEF};
            c.append_fcs = false;
            c.gain_mode = hrp::tx::GainMode::AutoPeak;
            c.amplitude_scale = 0.9f;
            c.digital_cfo_hz = 0.0;
            return c;
        }());

    openuwb::runtime::tx::TxScheduleConfig scfg;
    scfg.base_mod_cfg = base_mod_cfg();
    scfg.base_psdu = {0x01, 0x02}; // ignored by the composite
    scfg.native_rate_hz = 737280000.0;
    scfg.code_seq = {9, 10};
    scfg.sync_seq = {16, 64};
    scfg.cfo_hz_seq = {1000.0, 2000.0};
    scfg.amplitude_scale_seq = {0.25f, 0.5f};
    auto schedule = std::make_shared<openuwb::runtime::tx::ScheduleFrameSource>(scfg);

    openuwb::runtime::tx::CompositeFrameSource src(payload, schedule);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
    BOOST_CHECK(!src.is_static());
    BOOST_CHECK_GE(src.max_native_samples_hint(),
                   payload->max_native_samples_hint());

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    BOOST_REQUIRE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu ==
                std::vector<uint8_t>({0xDE, 0xAD, 0xBE, 0xEF}));
    BOOST_CHECK_EQUAL(out.synth.append_fcs, false);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 9u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 16u);
    BOOST_CHECK_CLOSE(out.synth.digital_cfo_hz, 1000.0, 1e-12);
    BOOST_CHECK_CLOSE(out.synth.amplitude_scale, 0.25f, 1e-6);

    BOOST_REQUIRE(src.next_frame(1, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK(out.synth.psdu == std::vector<uint8_t>({0xDE, 0xAD, 0xBE, 0xEF}));
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, 10u);
    BOOST_CHECK_EQUAL(out.synth.mod_cfg.sync_repetitions, 64u);
    BOOST_CHECK_CLOSE(out.synth.digital_cfo_hz, 2000.0, 1e-12);
    BOOST_CHECK_CLOSE(out.synth.amplitude_scale, 0.5f, 1e-6);
}

BOOST_AUTO_TEST_CASE(tx_frame_source_composite_schedule_eof_and_skip)
{
    auto payload = std::make_shared<StubSource>();
    payload->psdu = {0x11, 0x22, 0x33};

    // Schedule ending: keep the payload bytes and base payload PHY fields.
    {
        auto schedule = std::make_shared<StubSource>();
        schedule->status = openuwb::runtime::tx::TxFrameStatus::EndOfStream;
        openuwb::runtime::tx::CompositeFrameSource src(payload, schedule);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_REQUIRE(src.next_frame(0, out, err) ==
                      openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_CHECK(out.synth.psdu == payload->psdu);
        BOOST_CHECK_EQUAL(out.synth.mod_cfg.code_index, payload->cfg.code_index);
    }

    // Schedule skipping: the composite reports SkipSlot.
    {
        auto schedule = std::make_shared<StubSource>();
        schedule->status = openuwb::runtime::tx::TxFrameStatus::SkipSlot;
        openuwb::runtime::tx::CompositeFrameSource src(payload, schedule);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_CHECK(src.next_frame(0, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::SkipSlot);
    }

    // Payload ending: propagate EndOfStream.
    {
        auto done = std::make_shared<StubSource>();
        done->status = openuwb::runtime::tx::TxFrameStatus::EndOfStream;
        auto schedule = std::make_shared<StubSource>();
        openuwb::runtime::tx::CompositeFrameSource src(done, schedule);
        std::string err;
        BOOST_REQUIRE_MESSAGE(src.prepare(err), err);
        openuwb::runtime::tx::TxFrameScheduleSpec out;
        BOOST_CHECK(src.next_frame(0, out, err) ==
                    openuwb::runtime::tx::TxFrameStatus::EndOfStream);
    }
}

// ---------------------------------------------------------------------------
// Capacity reuse sweep
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_frame_source_capacity_reuse)
{
    openuwb::runtime::tx::TxFrameScheduleSpec out;
    std::string err;

    openuwb::runtime::tx::StaticFrameSourceConfig scfg;
    scfg.mod_cfg = base_mod_cfg();
    scfg.psdu.assign(125, 0x5A);
    openuwb::runtime::tx::StaticFrameSource ssrc(scfg);
    BOOST_REQUIRE_MESSAGE(ssrc.prepare(err), err);
    check_capacity_reuse(ssrc, out, 0);
    const size_t scap = out.synth.psdu.capacity();
    for (uint64_t i = 1; i < 4; ++i) {
        BOOST_REQUIRE(ssrc.next_frame(i, out, err) ==
                      openuwb::runtime::tx::TxFrameStatus::Ready);
        BOOST_CHECK_GE(out.synth.psdu.capacity(), scap);
    }

    openuwb::runtime::tx::DynamicSeqFrameSourceConfig dcfg;
    dcfg.mod_cfg = base_mod_cfg();
    dcfg.psdu.assign(125, 0);
    openuwb::runtime::tx::DynamicSeqFrameSource dsrc(dcfg);
    BOOST_REQUIRE_MESSAGE(dsrc.prepare(err), err);
    check_capacity_reuse(dsrc, out, 0);
    const size_t dcap = out.synth.psdu.capacity();
    BOOST_REQUIRE(dsrc.next_frame(1, out, err) ==
                  openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_GE(out.synth.psdu.capacity(), dcap);

    openuwb::runtime::tx::TxScheduleConfig sccfg;
    sccfg.base_mod_cfg = base_mod_cfg();
    sccfg.base_psdu.assign(125, 0);
    sccfg.native_rate_hz = 737280000.0;
    sccfg.psdu_bytes_seq = {1, 125};
    openuwb::runtime::tx::ScheduleFrameSource sched(sccfg);
    BOOST_REQUIRE_MESSAGE(sched.prepare(err), err);
    check_capacity_reuse(sched, out, 0);
    const size_t sccap = out.synth.psdu.capacity();
    BOOST_REQUIRE(sched.next_frame(1, out, err) ==
                  openuwb::runtime::tx::TxFrameStatus::Ready);
    BOOST_CHECK_GE(out.synth.psdu.capacity(), sccap);
}

BOOST_AUTO_TEST_CASE(tx_frame_source_schedule_preserves_base_gain_and_cfo)
{
    openuwb::runtime::tx::TxScheduleConfig cfg;
    cfg.base_mod_cfg = base_mod_cfg();
    cfg.base_psdu.assign(8, 0x42);
    cfg.native_rate_hz = 737280000.0;
    cfg.gain_mode = hrp::tx::GainMode::ExplicitScale;
    cfg.base_amplitude_scale = 0.5f;
    cfg.base_sc16_scale = 1234.0f;
    cfg.base_nominal_peak = 0.75f;
    cfg.base_digital_cfo_hz = 12500.0;

    openuwb::runtime::tx::ScheduleFrameSource src(cfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(src.prepare(err), err);

    openuwb::runtime::tx::TxFrameScheduleSpec out;
    BOOST_REQUIRE_MESSAGE(src.next_frame(0, out, err) == openuwb::runtime::tx::TxFrameStatus::Ready,
                          err);
    BOOST_CHECK(out.synth.gain_mode == hrp::tx::GainMode::ExplicitScale);
    BOOST_CHECK_CLOSE(out.synth.amplitude_scale, 0.5f, 1e-6f);
    BOOST_CHECK_CLOSE(out.synth.sc16_scale, 1234.0f, 1e-6f);
    BOOST_CHECK_CLOSE(out.synth.nominal_peak, 0.75f, 1e-6f);
    BOOST_CHECK_CLOSE(out.synth.digital_cfo_hz, 12500.0, 1e-9);
}

BOOST_AUTO_TEST_SUITE_END()

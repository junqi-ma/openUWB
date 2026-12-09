/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for the openuwb_tx command-line surface: backward compatibility,
 * real-time frame-source selection, list parsing and fail-closed validation.
 */

#include "tx_cli.h"

#include <boost/test/unit_test.hpp>

#include <initializer_list>
#include <string>
#include <vector>

using openuwb::apps::OpenUwbTxOptions;
using openuwb::apps::parse_openuwb_tx_args;

namespace {

bool parse(std::initializer_list<const char*> args,
           OpenUwbTxOptions& out,
           std::string& err)
{
    std::vector<char*> v;
    v.push_back(const_cast<char*>("openuwb_tx"));
    for (const char* a : args)
        v.push_back(const_cast<char*>(a));
    return parse_openuwb_tx_args(static_cast<int>(v.size()), v.data(), out,
                                 err);
}

} // namespace

BOOST_AUTO_TEST_SUITE(tx_cli)

BOOST_AUTO_TEST_CASE(tx_cli_backward_compatible_static)
{
    OpenUwbTxOptions o;
    std::string err;
    BOOST_REQUIRE(parse({"--code", "11", "--sync-reps", "64", "--sfd", "4z2",
                         "--psdu-bytes", "16", "--pri-ms", "5"},
                        o, err));
    BOOST_CHECK_EQUAL(o.pipeline.waveform.mod_cfg.code_index, 11u);
    BOOST_CHECK_EQUAL(o.pipeline.waveform.mod_cfg.sync_repetitions, 64u);
    BOOST_CHECK_EQUAL(o.pipeline.waveform.psdu.size(), 16u);
    BOOST_CHECK_EQUAL(o.source_kind, "static");
    BOOST_CHECK(o.pipeline.frame_source == nullptr);
    BOOST_CHECK_EQUAL(o.pipeline.scheduler.pri_num, 3686400);
}

BOOST_AUTO_TEST_CASE(tx_cli_dynamic_seq_source)
{
    OpenUwbTxOptions o;
    std::string err;
    BOOST_REQUIRE(parse({"--dynamic-seq", "--psdu-bytes", "8"}, o, err));
    BOOST_CHECK_EQUAL(o.source_kind, "dynamic_seq");
    BOOST_REQUIRE(o.pipeline.frame_source != nullptr);
    BOOST_CHECK(!o.pipeline.frame_source->is_static());
}

BOOST_AUTO_TEST_CASE(tx_cli_schedule_lists)
{
    OpenUwbTxOptions o;
    std::string err;
    BOOST_REQUIRE(parse({"--code-seq", "9,10,11,12", "--sync-seq", "16,64",
                         "--sfd-seq", "ieee,4z2", "--pri-ms-seq", "2,4",
                         "--scale-seq", "1.0,0.5", "--cfo-hz-seq", "0,10000"},
                        o, err));
    BOOST_CHECK_EQUAL(o.source_kind, "schedule");
    BOOST_CHECK(o.schedule_enabled);
    BOOST_REQUIRE(o.pipeline.frame_source != nullptr);
}

BOOST_AUTO_TEST_CASE(tx_cli_stream_and_composite)
{
    OpenUwbTxOptions o;
    std::string err;
    BOOST_REQUIRE(parse({"--data-file", "/tmp/payload.bin", "--psdu-bytes",
                         "16", "--underrun-policy", "skip"},
                        o, err));
    BOOST_CHECK_EQUAL(o.source_kind, "stream");
    BOOST_CHECK(o.stream_enabled);
    BOOST_CHECK(o.data_input.find("file:") == 0);

    OpenUwbTxOptions c;
    std::string cerr;
    BOOST_REQUIRE(parse({"--data-stdin", "--psdu-bytes", "16", "--code-seq",
                         "9,10"},
                        c, cerr));
    BOOST_CHECK_EQUAL(c.source_kind, "stream+schedule");
    BOOST_CHECK(c.stream_enabled);
    BOOST_CHECK(c.schedule_enabled);
}

BOOST_AUTO_TEST_CASE(tx_cli_udp_endpoint)
{
    OpenUwbTxOptions o;
    std::string err;
    BOOST_REQUIRE(parse({"--data-udp", "127.0.0.1:23456", "--psdu-bytes",
                         "16"},
                        o, err));
    BOOST_CHECK_EQUAL(o.source_kind, "stream");
    BOOST_CHECK(o.data_input.find("udp:127.0.0.1:23456") == 0);
}

BOOST_AUTO_TEST_CASE(tx_cli_explicit_gain_requires_scale)
{
    OpenUwbTxOptions o;
    std::string err;
    BOOST_CHECK(!parse({"--gain-mode", "explicit"}, o, err));
    BOOST_CHECK(err.find("explicit") != std::string::npos);

    OpenUwbTxOptions ok;
    std::string oerr;
    BOOST_REQUIRE(parse({"--gain-mode", "explicit", "--sc16-scale", "1000"},
                        ok, oerr));
    BOOST_CHECK_EQUAL(ok.source_kind, "static");
    BOOST_REQUIRE(ok.pipeline.frame_source != nullptr);
}

BOOST_AUTO_TEST_CASE(tx_cli_fail_closed_validation)
{
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--synth-workers", "0"}, o, err));
    }
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--slot-depth", "33"}, o, err));
    }
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--underrun-policy", "bogus"}, o, err));
    }
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--data-file", "x", "--stream-header",
                             "--psdu-bytes", "5"}, o, err));
    }
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--data-stdin", "--control-stdin"}, o, err));
    }
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--data-file", "a", "--data-stdin"}, o, err));
    }
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--data-udp", "not-a-port"}, o, err));
    }
    {
        OpenUwbTxOptions o;
        std::string err;
        BOOST_CHECK(!parse({"--code-seq", "8,9"}, o, err));
    }
}

BOOST_AUTO_TEST_CASE(tx_cli_help)
{
    OpenUwbTxOptions o;
    std::string err;
    BOOST_REQUIRE(parse({"--help"}, o, err));
    BOOST_CHECK(o.show_help);
}

BOOST_AUTO_TEST_SUITE_END()

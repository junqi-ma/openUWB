// Copyright (c) 2026 OpenUWB Contributors
// SPDX-License-Identifier: GPL-3.0-or-later
//
// The single master-test-suite TU of every aggregated QA binary.
// BOOST_TEST_MODULE is supplied per binary on this TU's command line
// (see openuwb_create_test_binary in tests/CMakeLists.txt); every other
// TU of the binary only sees BOOST_TEST_DYN_LINK, so exactly one TU
// generates the Boost.Test entry point.  This file must never reuse a
// PCH: the PCH prototype is built without BOOST_TEST_MODULE and GCC
// rejects a PCH whose macro set differs from the consuming TU.
#define BOOST_TEST_DYN_LINK
#include <boost/test/unit_test.hpp>

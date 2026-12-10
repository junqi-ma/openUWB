#!/usr/bin/env python3
# Copyright (c) 2026 OpenUWB Contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify OpenUWB domain DAG, UHD isolation, and CMake boundaries.

The ``twr`` DAG entry is retained as an architecture layer position only:
the TWR prototype is archived on branch ``archive/twr-prototype`` (tag
``archive/twr-prototype-2026-12``) and ``main`` carries placeholder READMEs.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from pathlib import Path

ALLOWED_DAG: dict[str, set[str]] = {
    "support": set(),
    "dsp": {"support"},
    "phy/hrp/common": {"support", "dsp"},
    "phy/hrp/tx": {"support", "dsp", "phy/hrp/common"},
    "phy/hrp/rx": {"support", "dsp", "phy/hrp/common"},
    "sic": {"support", "dsp", "phy/hrp/common", "phy/hrp/tx", "phy/hrp/rx"},
    "sensing": {"support", "dsp", "phy/hrp/common", "phy/hrp/tx", "phy/hrp/rx"},
    # Reserved layer position (prototype archived to archive/twr-prototype).
    "twr": {"support", "dsp", "phy/hrp/common", "phy/hrp/tx", "phy/hrp/rx"},
    "radio": {"support"},
    "runtime/core": {"support", "radio"},
    "runtime/tx": {"support", "dsp", "phy/hrp/common", "phy/hrp/tx", "radio", "runtime/core"},
    "runtime/rx": {
        "support",
        "dsp",
        "phy/hrp/common",
        "phy/hrp/tx",
        "phy/hrp/rx",
        "sic",
        "sensing",
        "radio",
        "runtime/core",
    },
    "runtime/sensing": {
        "support",
        "dsp",
        "phy/hrp/common",
        "phy/hrp/tx",
        "phy/hrp/rx",
        "sic",
        "sensing",
        "radio",
        "runtime/core",
        "runtime/rx",
    },
}

ALLOWED_UHD_INCLUDE_PREFIXES = ("lib/radio/",)
ALLOWED_UHD_INCLUDE_FILES = {"tests/unit/radio/qa_uwb_uhd_backend_device.cc"}

OPENUWB_INC_RE = re.compile(
    r'#\s*include\s+[<"](openuwb/((?:runtime/[^/">]+)|(?:phy/hrp/(?:common|tx|rx))|(?:[^/">]+))/[^>"]+)[>"]'
)
UHD_INC_RE = re.compile(r'#\s*include\s+[<"]uhd/[^>"]+[>"]')
LEGACY_INC_RE = re.compile(r'#\s*include\s+[<"](?:gnuradio/uwb|pmt)/[^>"]+[>"]')
STALE_GUARD_RE = re.compile(
    r"#\s*ifndef\s+INCLUDED_|INCLUDED_GNURADIO_UWB_|#\s*ifndef\s+OPENUWB_|#\s*ifndef\s+GR_UWB_"
)

# [APP-BOUNDARY]/[APP-SIGNAL]: the three main application shells must not reach
# into the radio layer, branch on UWB_HAVE_UHD, or install raw signal handlers.
# Backend construction and no-UHD fail-closed logic belong to the runtime.
MAIN_APP_DIRS = ("apps/openuwb_rx", "apps/openuwb_tx", "apps/openuwb_radar")
APP_RADIO_INC_RE = re.compile(r'#\s*include\s*[<"]openuwb/radio/')
APP_UHD_MACRO_RE = re.compile(
    r"#\s*(?:if|ifdef|ifndef|elif)\b[^\n]*\bUWB_HAVE_UHD\b"
)
APP_SIGNAL_RE = re.compile(r"\bstd::signal\s*\(")

# Retired support header: the native complex sample type is std::complex<float>
# everywhere; the compatibility spelling was deleted (2026-12-08).
RETIRED_SUPPORT_INC_RE = re.compile(
    r'#\s*include\s+[<"]openuwb/support/gr_complex\.h[>"]'
)

# Phase 4: historical flat/experimental namespaces are forbidden.
LEGACY_NS_RE = re.compile(
    r"\bopenuwb::(?:mod|demod|rxopt|live|pipeline|experiment|uhd|echo|radar|radar_meta|core|codec)\b|"
    r"\bhrp::rx::core\b"
)
LEGACY_NS_DECL_RE = re.compile(
    r"\bnamespace\s+(?:mod|demod|rxopt|live|pipeline|experiment|uhd|echo|radar|radar_meta|core|codec)\s*\{"
)

# Layer 1A is pure: no file, environment, filesystem, or thread/mutex access.
BASEBAND_IO_RE = re.compile(
    r"#\s*include\s*<(?:fstream|thread|mutex|condition_variable)>|\bstd::ifstream\b|\bstd::ofstream\b|"
    r"\bstd::getenv\b|\bgetenv\s*\(|\bfopen\s*\(|\bstd::filesystem\b"
)

# Headers under lib/phy/hrp/rx/ are private to the PHY RX implementation
# and white-box tests; include/openuwb/phy/hrp/rx/detail/
# must not exist and no code anywhere may include openuwb/phy/hrp/rx/detail/*.
DETAIL_INC_RE = re.compile(
    r'#\s*include\s+[<"]openuwb/phy/hrp/rx/detail/[^>"]+[>"]'
)
RX_INTERNAL_INC_RE = re.compile(
    r'#\s*include\s+[<"](?:[^>"]*lib/phy/hrp/rx/[^>"]+|'
    r'(?:[^>"]*/)?(?:execution_plan|rx_pipeline|cir_estimator|cir_fir_kernels|'
    r'bpm_correlator|bpm_simd_kernels|frame_decoder|payload_timing|'
    r'cfo_estimator|sfd_locator|timing_sync|demodulator_internal)\.h)[>"]'
)

# TX internal implementation headers are private to phy/hrp/tx and dedicated
# single-module QA; no other domain, app or installed consumer may include
# them.
TX_DETAIL_INC_RE = re.compile(
    r'#\s*include\s+[<"]openuwb/phy/hrp/tx/detail/[^>"]+[>"]'
)
TX_DETAIL_ALLOWED_PREFIXES = (
    "include/openuwb/phy/hrp/tx/",
    "lib/phy/hrp/tx/",
    "tests/",
)


def domain_of(rel_path: str) -> str:
    parts = rel_path.split("/")
    if len(parts) >= 5 and parts[0] == "include" and parts[1] == "openuwb" and parts[2] == "phy" and parts[3] == "hrp":
        if parts[4] in ("common", "tx", "rx"):
            return f"phy/hrp/{parts[4]}"
    if len(parts) >= 4 and parts[0] == "lib" and parts[1] == "phy" and parts[2] == "hrp":
        if parts[3] in ("common", "tx", "rx"):
            return f"phy/hrp/{parts[3]}"
        if parts[3].startswith("uwb_demod_"):
            return "phy/hrp/rx"
    if len(parts) >= 4 and parts[0] == "include" and parts[1] == "openuwb" and parts[2] == "runtime":
        return f"runtime/{parts[3]}"
    if len(parts) >= 3 and parts[0] == "lib" and parts[1] == "runtime":
        return f"runtime/{parts[2]}"
    if len(parts) >= 3 and parts[0] == "include" and parts[1] == "openuwb":
        return parts[2]
    if len(parts) >= 2 and parts[0] == "lib":
        return parts[1]
    return parts[0]


# Layer 2 (runtime) must stay CLI-agnostic: no command-line option text may be
# embedded in string literals.  Comments are ignored on purpose (they may quote
# an option such as `--tone-when-locked` when documenting behaviour).
CLI_LITERAL_RE = re.compile(r"--[a-z][a-z0-9-]*")

# P0 regression guard: native UHD types must never be referenced through the
# openuwb::radio namespace (a past refactor mis-rewrote ::uhd:: -> ::radio::
# in 51 places and only a UHD-enabled build could catch it).
UHD_MISPLACED_NS_RE = re.compile(
    r"\bradio::(?:usrp|rx_streamer|tx_streamer|rx_metadata_t|tx_metadata_t|"
    r"async_metadata_t|stream_args_t|stream_cmd_t|tune_request_t|time_spec_t|"
    r"device_addr_t|ref_vector)\b"
)

# [SIMD] compile-time ISA contract for all four math domains (dsp, phy, sic,
# sensing): they must use the UWB_SIMD_HAVE_AVX2 switch from
# <openuwb/support/simd_config.h>, never runtime CPUID, function target
# attributes or a bare __AVX2__ gate.  The three isolated AVX-512 translation
# units below are the single whitelist: their target("avx512...") attributes
# keep wide kernels out of the AVX2/FMA baseline until the runtime capability
# check passes (see cmake/Modules/UwbSimd.cmake); CPUID and bare __AVX2__
# remain forbidden even there.
SIMD_CPUID_RE = re.compile(r"__builtin_cpu_supports")
SIMD_TARGET_ATTR_RE = re.compile(r"__attribute__\s*\(\s*\(\s*target\s*\(")
SIMD_BARE_AVX2_RE = re.compile(r"#\s*(?:if|ifdef|elif)\b[^\n]*\b__AVX2__\b")
SIMD_AVX512_WHITELIST = {
    "lib/dsp/simd_kernels_avx512.cc",
    "lib/dsp/uwb_rational_resampler_avx512.cc",
    "lib/dsp/uwb_resampler_transposed_avx512.cc",
}

# [LOG] diagnostic output in the radio/runtime layers and the three main app
# shells must go through <openuwb/support/log.h> (UWB_LOG_*), never bare
# std::cerr / fprintf(stderr, ...).  The historical offline tools under
# apps/tools/ keep their interactive std::cerr output and stay out of scope.
LOG_DIRS = (
    "lib/radio",
    "lib/runtime",
    "apps/openuwb_rx",
    "apps/openuwb_tx",
    "apps/openuwb_radar",
)
LOG_CERR_RE = re.compile(r"std::cerr\b")
LOG_FPRINTF_STDERR_RE = re.compile(r"fprintf\s*\(\s*stderr\b")

# [COMPLEX] the retired GNU Radio spelling of the native complex sample type
# must not return: public headers and libraries write std::complex<float>.
# (Historical mentions in docs/ are prose and stay out of scope.)
GR_COMPLEX_RE = re.compile(r"\bgr_complex\b")

# [VOLK] libvolk is removed (Stage B1): no volk header, link target, package
# lookup or volk_* kernel symbol may reappear in build/code sources.
VOLK_RE = re.compile(
    r"volk/volk\.h|Volk::volk|find_package\s*\(\s*Volk\b|"
    r"volk_(?:32f|64f|get_alignment)|-lvolk\b"
)

# [PUBLIC_INTRIN] installed public headers must be ISA-neutral (Stage B2):
# no intrinsics header may be included outside */detail/*.
PUBLIC_INTRIN_RE = re.compile(
    r'#\s*include\s*[<"][^>"]*(?:immintrin|x86intrin|mmintrin)\.h[>"]'
)


# [INTERNAL] private SIC/sensing implementation headers must stay private.
INTERNAL_PRIVATE_INC_RE = re.compile(
    r'#\s*include\s+[<"][^>"]*(?:lib/)?(?:sic|sensing)/internal/[^>"]+[>"]'
)


def strip_comments_and_strings(text: str) -> str:
    """Blank out comments and string/char literals, keeping newlines intact.

    Line numbers therefore stay aligned with the original source, and the
    UHD-namespace guard only sees executable code (a comment or an error
    string that mentions ``radio::...`` cannot trip it).
    """
    out: list[str] = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            j = text.find("\n", i)
            if j < 0:
                j = n
            out.append(" " * (j - i))
            i = j
        elif c == "/" and i + 1 < n and text[i + 1] == "*":
            j = text.find("*/", i + 2)
            end = n if j < 0 else j + 2
            out.append(
                "".join("\n" if ch == "\n" else " " for ch in text[i:end])
            )
            i = end
        elif c == '"' or c == "'":
            quote = c
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == quote:
                    j += 1
                    break
                j += 1
            out.append(
                "".join("\n" if ch == "\n" else " " for ch in text[i:j])
            )
            i = j
        else:
            out.append(c)
            i += 1
    return "".join(out)



def iter_string_literals(text: str):
    """Yield (line_number, literal_body) for C++ string literals outside comments."""
    i, n, line = 0, len(text), 1
    while i < n:
        c = text[i]
        if c == "\n":
            line += 1
            i += 1
        elif text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            end = n if j < 0 else j + 2
            line += text.count("\n", i, end)
            i = end
        elif c == '"':
            j = i + 1
            body: list[str] = []
            while j < n:
                if text[j] == "\\":
                    body.append(text[j : j + 2])
                    j += 2
                    continue
                if text[j] == '"':
                    break
                if text[j] == "\n":
                    line += 1
                body.append(text[j])
                j += 1
            yield line, "".join(body)
            i = j + 1
        elif c == "'":
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == "'":
                    break
                j += 1
            i = j + 1
        else:
            i += 1


def iter_cpp_files(root: Path, subdirs: tuple[str, ...]) -> list[tuple[str, Path]]:
    result: list[tuple[str, Path]] = []
    for sub in subdirs:
        base = root / sub
        if not base.exists():
            continue
        for dirpath, _, filenames in os.walk(base):
            for fn in sorted(filenames):
                if fn.endswith((".h", ".hpp", ".c", ".cc", ".cpp")):
                    p = Path(dirpath) / fn
                    result.append((p.relative_to(root).as_posix(), p))
    return sorted(result)


def check_repo(root: Path) -> list[str]:
    errors: list[str] = []

    # 1. Domain DAG across include/openuwb/ and lib/
    for rel, path in iter_cpp_files(root, ("include/openuwb", "lib")):
        src_dom = domain_of(rel)
        if src_dom not in ALLOWED_DAG:
            continue
        allowed = ALLOWED_DAG[src_dom]
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            m = OPENUWB_INC_RE.search(line)
            if not m:
                continue
            inc_path, dst_dom = m.group(1), m.group(2)
            if dst_dom != src_dom and dst_dom not in allowed:
                errors.append(
                    f"[DAG] {rel}:{lineno}: domain '{src_dom}' must not include "
                    f"'{dst_dom}' ({inc_path})"
                )

    # 2. UHD isolation and 3. Zero legacy GNU Radio / PMT includes
    for rel, path in iter_cpp_files(root, ("include", "lib", "apps", "tests")):
        text = path.read_text(encoding="utf-8", errors="ignore")
        uhd_allowed = rel in ALLOWED_UHD_INCLUDE_FILES or any(
            rel.startswith(prefix) for prefix in ALLOWED_UHD_INCLUDE_PREFIXES
        )
        for lineno, line in enumerate(text.splitlines(), 1):
            if not uhd_allowed and UHD_INC_RE.search(line):
                errors.append(
                    f"[UHD] {rel}:{lineno}: direct UHD include outside lib/radio/: "
                    f"{line.strip()}"
                )
            if LEGACY_INC_RE.search(line):
                errors.append(
                    f"[LEGACY] {rel}:{lineno}: forbidden GNU Radio / PMT include: "
                    f"{line.strip()}"
                )
            if RETIRED_SUPPORT_INC_RE.search(line):
                errors.append(
                    f"[RETIRED] {rel}:{lineno}: retired support header "
                    f"(use <complex> and std::complex<float>): {line.strip()}"
                )

    # 4. No legacy #ifndef INCLUDED_* or INCLUDED_GNURADIO_UWB_ guards under include/openuwb/
    for rel, path in iter_cpp_files(root, ("include/openuwb",)):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if STALE_GUARD_RE.search(line):
                errors.append(
                    f"[GUARD] {rel}:{lineno}: legacy include guard (use #pragma once): "
                    f"{line.strip()}"
                )

    # 4b. Phase 4 namespace normalisation: no historical flat namespaces.
    for rel, path in iter_cpp_files(root, ("include", "lib", "apps", "tests")):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if LEGACY_NS_RE.search(line) or LEGACY_NS_DECL_RE.search(line):
                errors.append(
                    f"[NAMESPACE] {rel}:{lineno}: legacy namespace: {line.strip()}"
                )

    # 4c. Layer 1A purity: dsp/phy/sic/sensing must not read files, env, or use threads/mutexes.
    for rel, path in iter_cpp_files(
        root,
        (
            "include/openuwb/dsp",
            "lib/dsp",
            "include/openuwb/phy",
            "lib/phy",
            "include/openuwb/sic",
            "lib/sic",
            "include/openuwb/sensing",
            "lib/sensing",
        ),
    ):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if BASEBAND_IO_RE.search(line):
                errors.append(
                    f"[PURE] {rel}:{lineno}: file/environment/thread I/O in baseband: "
                    f"{line.strip()}"
                )

    # 4d. Retired include/openuwb/phy/hrp/rx/detail/ must not exist, and
    # private lib/phy/hrp/rx/ headers must not leak across domains/apps.
    if (root / "include/openuwb/phy/hrp/rx/detail").exists():
        errors.append(
            "[DETAIL] include/openuwb/phy/hrp/rx/detail/ must not exist "
            "(RX internal headers live under lib/phy/hrp/rx/)"
        )
    for rel, path in iter_cpp_files(root, ("include", "lib", "apps", "tests")):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if DETAIL_INC_RE.search(line):
                errors.append(
                    f"[DETAIL] {rel}:{lineno}: retired RX detail include: "
                    f"{line.strip()}"
                )
    for rel, path in iter_cpp_files(root, ("include", "lib", "apps")):
        if rel.startswith("lib/phy/hrp/rx/"):
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if RX_INTERNAL_INC_RE.search(line):
                errors.append(
                    f"[DETAIL] {rel}:{lineno}: private RX internal include outside PHY RX: "
                    f"{line.strip()}"
                )

    # 4e. Private TX detail headers must not leak across domains/apps.
    for rel, path in iter_cpp_files(root, ("include", "lib", "apps")):
        if any(rel.startswith(prefix) for prefix in TX_DETAIL_ALLOWED_PREFIXES):
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if TX_DETAIL_INC_RE.search(line):
                errors.append(
                    f"[DETAIL] {rel}:{lineno}: private TX detail include outside phy/hrp/tx: "
                    f"{line.strip()}"
                )

    # 4f. Layer 2 runtime must not embed CLI option text in string literals.
    for rel, path in iter_cpp_files(root, ("include/openuwb/runtime", "lib/runtime")):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, literal in iter_string_literals(text):
            m = CLI_LITERAL_RE.search(literal)
            if m:
                errors.append(
                    f"[RTCLI] {rel}:{lineno}: runtime layer must not embed CLI "
                    f"option text '{m.group(0)}'"
                )

    # 4g. Misplaced UHD namespace guard ([UHDNS]): the native UHD types must be
    # referenced as ::uhd::, never as radio:: (executable code only; comments
    # and string literals are blanked first so documentation cannot trip it).
    for rel, path in iter_cpp_files(root, ("include/openuwb", "lib")):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, code_line in enumerate(
            strip_comments_and_strings(text).splitlines(), 1
        ):
            m = UHD_MISPLACED_NS_RE.search(code_line)
            if m:
                errors.append(
                    f"[UHDNS] {rel}:{lineno}: native UHD type referenced via "
                    f"radio namespace (use ::uhd::): {m.group(0)}"
                )

    # 4h. [SIMD] compile-time ISA contract in all four math domains.
    for rel, path in iter_cpp_files(
        root,
        (
            "include/openuwb/dsp",
            "lib/dsp",
            "include/openuwb/phy",
            "lib/phy",
            "include/openuwb/sic",
            "lib/sic",
            "include/openuwb/sensing",
            "lib/sensing",
        ),
    ):
        text = strip_comments_and_strings(
            path.read_text(encoding="utf-8", errors="ignore")
        )
        avx512_whitelisted = rel in SIMD_AVX512_WHITELIST
        for lineno, code_line in enumerate(text.splitlines(), 1):
            if SIMD_CPUID_RE.search(code_line):
                errors.append(
                    f"[SIMD] {rel}:{lineno}: runtime CPUID dispatch is forbidden "
                    f"(use UWB_SIMD_HAVE_AVX2): {code_line.strip()}"
                )
            if not avx512_whitelisted and SIMD_TARGET_ATTR_RE.search(code_line):
                errors.append(
                    f"[SIMD] {rel}:{lineno}: function target attribute is forbidden "
                    f"(use UWB_SIMD_HAVE_AVX2): {code_line.strip()}"
                )
            if SIMD_BARE_AVX2_RE.search(code_line):
                errors.append(
                    f"[SIMD] {rel}:{lineno}: bare __AVX2__ gate is forbidden "
                    f"(use UWB_SIMD_HAVE_AVX2): {code_line.strip()}"
                )

    # 4i. [INTERNAL] private SIC/sensing implementation headers must not leak.
    for rel, path in iter_cpp_files(root, ("include", "apps", "tests")):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if INTERNAL_PRIVATE_INC_RE.search(line):
                errors.append(
                    f"[INTERNAL] {rel}:{lineno}: private SIC/sensing internal header "
                    f"included outside its domain: {line.strip()}"
                )

    # 4j. [APP-BOUNDARY]/[APP-SIGNAL] main apps stay radio-free and async-signal-safe.
    for rel, path in iter_cpp_files(root, MAIN_APP_DIRS):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if APP_RADIO_INC_RE.search(line):
                errors.append(
                    f"[APP-BOUNDARY] {rel}:{lineno}: main app must not include "
                    f"openuwb/radio headers: {line.strip()}"
                )
            if APP_UHD_MACRO_RE.search(line):
                errors.append(
                    f"[APP-BOUNDARY] {rel}:{lineno}: main app must not branch on "
                    f"UWB_HAVE_UHD: {line.strip()}"
                )
        for lineno, code_line in enumerate(
            strip_comments_and_strings(text).splitlines(), 1
        ):
            if APP_SIGNAL_RE.search(code_line):
                errors.append(
                    f"[APP-SIGNAL] {rel}:{lineno}: use runtime::SignalStopGuard, "
                    f"not a raw std::signal handler: {code_line.strip()}"
                )

    # 4k. [LOG] diagnostics must go through <openuwb/support/log.h>.
    for rel, path in iter_cpp_files(root, LOG_DIRS):
        text = strip_comments_and_strings(
            path.read_text(encoding="utf-8", errors="ignore")
        )
        for lineno, code_line in enumerate(text.splitlines(), 1):
            if LOG_CERR_RE.search(code_line):
                errors.append(
                    f"[LOG] {rel}:{lineno}: bare std::cerr is forbidden "
                    f"(use UWB_LOG_* from <openuwb/support/log.h>): "
                    f"{code_line.strip()}"
                )
            if LOG_FPRINTF_STDERR_RE.search(code_line):
                errors.append(
                    f"[LOG] {rel}:{lineno}: fprintf(stderr, ...) is forbidden "
                    f"(use UWB_LOG_* from <openuwb/support/log.h>): "
                    f"{code_line.strip()}"
                )

    # 4l. [COMPLEX] no gr_complex spelling under include/ or lib/.
    for rel, path in iter_cpp_files(root, ("include", "lib")):
        text = strip_comments_and_strings(
            path.read_text(encoding="utf-8", errors="ignore")
        )
        for lineno, code_line in enumerate(text.splitlines(), 1):
            if GR_COMPLEX_RE.search(code_line):
                errors.append(
                    f"[COMPLEX] {rel}:{lineno}: gr_complex is forbidden "
                    f"(use std::complex<float>): {code_line.strip()}"
                )


    # 4m. [VOLK] no libvolk anywhere in build or code sources.
    _volk_files: list[tuple[str, Path]] = list(
        iter_cpp_files(root, ("include", "lib", "apps"))
    )
    for _cmake_rel in ("CMakeLists.txt",):
        _p = root / _cmake_rel
        if _p.exists():
            _volk_files.append((_cmake_rel, _p))
    for _base in (root / "cmake", root / "lib", root / "apps", root / "include"):
        if not _base.exists():
            continue
        for _dirpath, _dirs, _fns in os.walk(_base):
            _dirs[:] = [d for d in _dirs if d not in ("build", ".git")]
            for _fn in sorted(_fns):
                if _fn == "CMakeLists.txt" or _fn.endswith((".cmake", ".cmake.in")):
                    _p = Path(_dirpath) / _fn
                    _volk_files.append((_p.relative_to(root).as_posix(), _p))
    for rel, path in sorted(set(_volk_files)):
        raw = path.read_text(encoding="utf-8", errors="ignore")
        if path.suffix in (".h", ".hpp", ".c", ".cc", ".cpp"):
            scan_text = strip_comments_and_strings(raw)
        else:
            scan_text = "\n".join(
                ln.split("#", 1)[0] if not ln.lstrip().startswith("#") else ""
                for ln in raw.splitlines()
            )
        for lineno, code_line in enumerate(scan_text.splitlines(), 1):
            if VOLK_RE.search(code_line):
                errors.append(
                    f"[VOLK] {rel}:{lineno}: libvolk is forbidden "
                    f"(use openuwb::dsp vec_ops): {code_line.strip()}"
                )


    # 4n. [PUBLIC_INTRIN] no intrinsics includes in installed public headers.
    for rel, path in iter_cpp_files(root, ("include/openuwb",)):
        if "/detail/" in f"/{rel}":
            continue
        raw = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(raw.splitlines(), 1):
            if PUBLIC_INTRIN_RE.search(line):
                errors.append(
                    f"[PUBLIC_INTRIN] {rel}:{lineno}: installed public headers "
                    f"must not include intrinsics headers: {line.strip()}"
                )

    # 5. CMake link boundary checks
    radio_cm = root / "lib/radio/CMakeLists.txt"
    if radio_cm.exists():
        rc_text = radio_cm.read_text(encoding="utf-8", errors="ignore")
        if re.search(r"PUBLIC\s+UHD::UHD", rc_text):
            errors.append("[CMAKE] lib/radio/CMakeLists.txt: UHD::UHD must be PRIVATE, not PUBLIC")
        if "openuwb_dsp" in rc_text:
            errors.append("[CMAKE] lib/radio/CMakeLists.txt: openuwb_radio must not link openuwb_dsp")

    runtime_cm = root / "lib/runtime/CMakeLists.txt"
    if runtime_cm.exists():
        rt_text = runtime_cm.read_text(encoding="utf-8", errors="ignore")
        m_rt_sens = re.search(r"target_link_libraries\s*\(\s*openuwb_runtime_sensing\b([^)]*)\)", rt_text, re.S)
        if m_rt_sens and "openuwb_runtime_tx" in m_rt_sens.group(1):
            errors.append("[CMAKE] lib/runtime/CMakeLists.txt: openuwb_runtime_sensing must not link openuwb_runtime_tx")

    apps_cm = root / "apps/CMakeLists.txt"
    if apps_cm.exists():
        ap_text = apps_cm.read_text(encoding="utf-8", errors="ignore")
        m_radar = re.search(r"target_link_libraries\s*\(\s*openuwb_radar\b([^)]*)\)", ap_text, re.S)
        if m_radar and "openuwb_runtime_tx" in m_radar.group(1):
            errors.append("[CMAKE] apps/CMakeLists.txt: openuwb_radar must not link openuwb_runtime_tx")

    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help="Repository root directory",
    )
    args = parser.parse_args(argv)
    root = args.root.resolve()

    errors = check_repo(root)
    if errors:
        for err in errors:
            print(err, file=sys.stderr)
        print(f"FAIL: {len(errors)} layer boundary violation(s) found.", file=sys.stderr)
        return 1

    print(
        f"OK: domain DAG, UHD/CMake isolation, legacy-compat removal, "
        f"namespace normalisation, Layer-1A purity, private detail headers, "
        f"all-domain SIMD ISA + internal-header + log + complex gates, retired support "
        f"headers and radio header guards verified ({root})."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

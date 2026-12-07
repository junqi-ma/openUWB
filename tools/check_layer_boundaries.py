#!/usr/bin/env python3
# Copyright (c) 2026 OpenUWB Contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify OpenUWB domain DAG, UHD isolation, TWR-core isolation, and CMake boundaries."""

from __future__ import annotations

import argparse
import os
import re
import sys
from pathlib import Path

ALLOWED_DAG: dict[str, set[str]] = {
    "support": set(),
    "dsp": {"support"},
    "phy": {"support", "dsp"},
    "sic": {"support", "dsp", "phy"},
    "sensing": {"support", "dsp", "phy"},
    "twr": {"support", "dsp", "phy"},
    "radio": {"support"},
    "runtime/core": {"support", "radio"},
    "runtime/tx": {"support", "dsp", "phy", "radio", "runtime/core"},
    "runtime/rx": {"support", "dsp", "phy", "sic", "sensing", "radio", "runtime/core"},
    "runtime/sensing": {
        "support",
        "dsp",
        "phy",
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
    r'#\s*include\s+[<"](openuwb/((?:runtime/[^/">]+)|(?:[^/">]+))/[^>"]+)[>"]'
)
UHD_INC_RE = re.compile(r'#\s*include\s+[<"]uhd/[^>"]+[>"]')
LEGACY_INC_RE = re.compile(r'#\s*include\s+[<"](?:gnuradio/uwb|pmt)/[^>"]+[>"]')
STALE_GUARD_RE = re.compile(r"INCLUDED_GNURADIO_UWB_")

# Phase 4: the historical flat namespaces are gone.  `core` is still allowed as
# a nested implementation namespace (e.g. openuwb::hrp::rx::core), so only the
# fully-qualified openuwb::core spelling is rejected.
LEGACY_NS_RE = re.compile(
    r"\bopenuwb::(?:mod|demod|live|pipeline|uhd|echo|radar|radar_meta|core|codec)\b"
)
LEGACY_NS_DECL_RE = re.compile(
    r"\bnamespace\s+(?:mod|demod|live|pipeline|uhd|echo|radar|radar_meta|codec)\s*\{"
)

# Layer 1A is pure: no file, environment or filesystem access.
BASEBAND_IO_RE = re.compile(
    r"#\s*include\s*<fstream>|\bstd::ifstream\b|\bstd::ofstream\b|"
    r"\bstd::getenv\b|\bgetenv\s*\(|\bfopen\s*\(|\bstd::filesystem\b"
)

# Internal RX stage headers are private to the PHY implementation and its
# single-stage QA; no other domain or installed consumer may include them.
DETAIL_INC_RE = re.compile(
    r'#\s*include\s+[<"]openuwb/phy/hrp/rx/detail/[^>"]+[>"]'
)

TWR_CORE_SOURCES = {
    "lib/twr/uwb_twr_core.cc",
    "lib/twr/uwb_twr_config_frame.cc",
    "lib/twr/uwb_twr_math_time.cc",
}
TWR_NON_CORE_HEADERS = {
    "include/openuwb/twr/twr_phy.h",
    "include/openuwb/twr/twr_fake_link.h",
    "include/openuwb/twr/twr_test_output.h",
}
TWR_CORE_FORBIDDEN_INC_RE = re.compile(
    r'#\s*include\s+[<"]openuwb/(?:phy/|dsp/|twr/twr_phy\.h|twr/twr_fake_link\.h)'
)


def domain_of(rel_path: str) -> str:
    parts = rel_path.split("/")
    if len(parts) >= 4 and parts[0] == "include" and parts[1] == "openuwb" and parts[2] == "runtime":
        return f"runtime/{parts[3]}"
    if len(parts) >= 3 and parts[0] == "lib" and parts[1] == "runtime":
        return f"runtime/{parts[2]}"
    if len(parts) >= 3 and parts[0] == "include" and parts[1] == "openuwb":
        return parts[2]
    if len(parts) >= 2 and parts[0] == "lib":
        return parts[1]
    return parts[0]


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

    # 1b. twr_core isolation (must not depend on phy/dsp/twr_phy/twr_fake_link)
    for rel, path in iter_cpp_files(root, ("include/openuwb/twr", "lib/twr")):
        is_twr_core = (
            rel in TWR_CORE_SOURCES
            or (rel.startswith("include/openuwb/twr/") and rel not in TWR_NON_CORE_HEADERS)
        )
        if not is_twr_core:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if TWR_CORE_FORBIDDEN_INC_RE.search(line):
                errors.append(
                    f"[TWR_CORE] {rel}:{lineno}: twr_core must not include PHY/DSP/twr_phy: "
                    f"{line.strip()}"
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

    # 4. No stale INCLUDED_GNURADIO_UWB_ guards in include/openuwb/radio/
    for rel, path in iter_cpp_files(root, ("include/openuwb/radio",)):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if STALE_GUARD_RE.search(line):
                errors.append(
                    f"[GUARD] {rel}:{lineno}: stale guard 'INCLUDED_GNURADIO_UWB_': "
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

    # 4c. Layer 1A purity: dsp/phy must not read files or the environment.
    for rel, path in iter_cpp_files(
        root, ("include/openuwb/dsp", "lib/dsp", "include/openuwb/phy", "lib/phy")
    ):
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if BASEBAND_IO_RE.search(line):
                errors.append(
                    f"[PURE] {rel}:{lineno}: file/environment I/O in baseband: "
                    f"{line.strip()}"
                )

    # 4d. Private RX detail headers must not leak across domains/apps.
    for rel, path in iter_cpp_files(root, ("include", "lib", "apps")):
        if rel.startswith("include/openuwb/phy/hrp/rx/") or rel.startswith(
            "lib/phy/hrp/"
        ):
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if DETAIL_INC_RE.search(line):
                errors.append(
                    f"[DETAIL] {rel}:{lineno}: private RX detail include outside PHY: "
                    f"{line.strip()}"
                )

    # 5. CMake link boundary checks
    radio_cm = root / "lib/radio/CMakeLists.txt"
    if radio_cm.exists():
        rc_text = radio_cm.read_text(encoding="utf-8", errors="ignore")
        if re.search(r"PUBLIC\s+UHD::UHD", rc_text):
            errors.append("[CMAKE] lib/radio/CMakeLists.txt: UHD::UHD must be PRIVATE, not PUBLIC")
        if "openuwb_dsp" in rc_text:
            errors.append("[CMAKE] lib/radio/CMakeLists.txt: openuwb_radio must not link openuwb_dsp")

    twr_cm = root / "lib/twr/CMakeLists.txt"
    if twr_cm.exists():
        tc_text = twr_cm.read_text(encoding="utf-8", errors="ignore")
        m_twr_core = re.search(r"target_link_libraries\s*\(\s*openuwb_twr_core\b([^)]*)\)", tc_text, re.S)
        if m_twr_core and "openuwb_phy_hrp" in m_twr_core.group(1):
            errors.append("[CMAKE] lib/twr/CMakeLists.txt: openuwb_twr_core must not link openuwb_phy_hrp")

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
        f"OK: domain DAG, twr_core/UHD/CMake isolation, legacy-compat removal, "
        f"namespace normalisation, Layer-1A purity, private detail headers and "
        f"radio header guards verified ({root})."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

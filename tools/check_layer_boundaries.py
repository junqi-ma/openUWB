#!/usr/bin/env python3
# Copyright (c) 2026 OpenUWB Contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify OpenUWB domain DAG, UHD isolation, and legacy-compat removal."""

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
    "radio": {"support", "dsp"},
    "tx": {"support", "dsp", "phy", "radio"},
    "runtime": {"support", "dsp", "phy", "sic", "sensing", "radio", "twr", "tx"},
}

ALLOWED_UHD_INCLUDE_PREFIXES = ("lib/radio/",)
ALLOWED_UHD_INCLUDE_FILES = {"tests/unit/radio/qa_uwb_uhd_backend_device.cc"}

OPENUWB_INC_RE = re.compile(r'#\s*include\s+[<"](openuwb/([^/">]+)/[^>"]+)[>"]')
UHD_INC_RE = re.compile(r'#\s*include\s+[<"]uhd/[^>"]+[>"]')
LEGACY_INC_RE = re.compile(r'#\s*include\s+[<"](?:gnuradio/uwb|pmt)/[^>"]+[>"]')
STALE_GUARD_RE = re.compile(r"INCLUDED_GNURADIO_UWB_")


def domain_of(rel_path: str) -> str:
    parts = rel_path.split("/")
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
        f"OK: domain DAG, UHD isolation, legacy-compat removal, and radio header "
        f"guards verified ({root})."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
# Copyright (c) 2026 OpenUWB Contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify AVX-512 (zmm) instructions stay inside the whitelisted TUs.

In a ``release-avx512`` build only the three AVX-512 kernel translation
units may contain zmm-register instructions; every other object —
in particular the baseline-ISA ``openuwb_support`` probe and the common
code paths — must stay free of them, so binaries do not SIGILL on AVX-512
hosts' less-capable siblings.  The whitelist mirrors
``SIMD_AVX512_WHITELIST`` in ``tools/check_layer_boundaries.py``.

Usage: check_avx512_isolation.py [--build-dir build/release-avx512]
Exit code 0 means isolation holds; 1 means a leak (or a whitelisted TU
that contains no zmm at all, i.e. the AVX-512 backend silently degraded).
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

WHITELIST_STEMS = (
    "simd_kernels_avx512",
    "uwb_rational_resampler_avx512",
    "uwb_resampler_transposed_avx512",
)

ZMM_RE = re.compile(r"\bzmm[0-9]+\b")


def is_excluded(path: Path) -> bool:
    parts = path.parts
    return any(
        part.startswith("CompilerId") or part == "CMakeTmp" for part in parts
    )


def whitelisted_stem(path: Path) -> str | None:
    for stem in WHITELIST_STEMS:
        if path.name.startswith(stem + "."):
            return stem
    return None


def zmm_lines(obj: Path) -> list[str]:
    proc = subprocess.run(
        ["objdump", "-d", str(obj)],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"objdump failed for {obj}: {proc.stderr.strip()}")
    return [line.strip() for line in proc.stdout.splitlines() if ZMM_RE.search(line)]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--build-dir",
        type=Path,
        default=Path("build/release-avx512"),
        help="Build tree to scan (default: build/release-avx512)",
    )
    args = parser.parse_args(argv)
    build_dir = args.build_dir.resolve()

    if not build_dir.is_dir():
        print(f"FAIL: build dir not found: {build_dir}", file=sys.stderr)
        return 1

    objects = sorted(
        p for p in build_dir.rglob("*.o") if p.suffix == ".o" and not is_excluded(p)
    )
    if not objects:
        print(f"FAIL: no object files under {build_dir}", file=sys.stderr)
        return 1

    errors: list[str] = []
    whitelist_hits: dict[str, int] = {stem: 0 for stem in WHITELIST_STEMS}
    scanned = 0
    for obj in objects:
        rel = obj.relative_to(build_dir).as_posix()
        try:
            hits = zmm_lines(obj)
        except RuntimeError as exc:
            errors.append(str(exc))
            continue
        scanned += 1
        stem = whitelisted_stem(obj)
        if stem is not None:
            whitelist_hits[stem] += len(hits)
        elif hits:
            errors.append(
                f"[AVX512-ISOLATION] {rel}: {len(hits)} zmm instruction(s) "
                f"outside the AVX-512 whitelist, first: {hits[0]}"
            )

    for stem, count in whitelist_hits.items():
        if count == 0:
            errors.append(
                f"[AVX512-ISOLATION] whitelisted TU {stem}*.o contains no zmm "
                "instruction (AVX-512 backend missing or silently degraded)"
            )

    if errors:
        for err in errors:
            print(err, file=sys.stderr)
        print(
            f"FAIL: {len(errors)} AVX-512 isolation violation(s) "
            f"({scanned} objects scanned under {build_dir}).",
            file=sys.stderr,
        )
        return 1

    summary = ", ".join(f"{s}={c}" for s, c in whitelist_hits.items())
    print(
        f"OK: zmm confined to the 3 whitelisted AVX-512 TUs "
        f"({summary}; {scanned} objects scanned under {build_dir})."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

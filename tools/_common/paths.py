"""Shared path discovery for the openUWB tools.

Phase 3 lifted the CMake project to the repository root, renamed the
applications to ``openuwb_*`` and standardised the preset output on
``<repo>/build/<preset>``.  Scripts that used to hard-code
``gr-uwb/build-something/apps/uwb_dw3000_live`` should ask this module
instead, so a fresh checkout works without editing the script.

Resolution order for a build directory
--------------------------------------
1. ``$OPENUWB_BUILD_DIR`` (explicit override, used by CI and ABBA drivers).
2. ``<repo>/build/<preset>`` for the presets that actually have a CMakeCache,
   preferring ``native-avx2``.
"""

from __future__ import annotations

import os
from pathlib import Path

__all__ = [
    "PRESETS",
    "repo_root",
    "build_dirs",
    "build_dir",
    "find_app",
    "find_binary",
]

PRESETS = ("native-avx2", "native-avx512", "no-uhd", "scalar-debug")

_BINARY_SUBDIRS = ("apps",)


def repo_root() -> Path:
    """Repository root (``tools/_common/paths.py`` -> three levels up)."""
    return Path(__file__).resolve().parents[2]


def build_dirs() -> list[Path]:
    """Candidate build directories, most-preferred first."""
    override = os.environ.get("OPENUWB_BUILD_DIR", "").strip()
    if override:
        return [Path(override).expanduser().resolve()]
    root = repo_root()
    return [root / "build" / preset for preset in PRESETS]


def _is_build_dir(path: Path) -> bool:
    return (path / "CMakeCache.txt").is_file()


def build_dir(required: bool = True) -> Path | None:
    """First configured build directory, or ``None`` when ``required`` is false."""
    for candidate in build_dirs():
        if _is_build_dir(candidate):
            return candidate
    if not required:
        return None
    raise SystemExit(
        "no configured build directory found; configure one with "
        "`cmake --preset native-avx2` or set OPENUWB_BUILD_DIR"
    )


def find_binary(name: str, required: bool = True) -> Path | None:
    """Locate an executable by exact name across the known build trees."""
    for directory in build_dirs():
        for sub in _BINARY_SUBDIRS:
            candidate = directory / sub / name
            if candidate.is_file() and os.access(candidate, os.X_OK):
                return candidate
        candidate = directory / name
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    if not required:
        return None
    raise SystemExit(
        f"cannot find executable {name!r} in any of: "
        + ", ".join(str(d) for d in build_dirs())
        + " (build it, or set OPENUWB_BUILD_DIR)"
    )


def find_app(name: str, required: bool = True) -> Path | None:
    """Locate an official application executable."""
    return find_binary(name, required=required)

#!/bin/sh
# Native (GNU-Radio-free) installed-consumer proof (2026-11-15 native cleanup).
#
# Compiles uwb_native_consumer.cc against an install prefix ONLY -- no source
# tree, no build tree, no GNU Radio headers on the include path -- links the
# installed uwb_native / uwb_core archives, runs the consumer, and then proves
# with readelf/ldd that the produced binary has NO libgnuradio-* / pmt NEEDED
# entry.  A GNU Radio development package is NOT required for any of this.
#
# Usage:
#   run_native_install_consumer.sh --prefix <install-prefix>
#
# Exit codes:
#   0   consumer compiled, ran and passed; dependency check clean
#   1   consumer failed or the dependency check found GNU Radio
#   77  no install prefix supplied/available: SKIPPED (CTest SKIP_RETURN_CODE)
#
# `set -e` matters: without it a failing consumer would fall through to the
# "ALL OK" line.
set -eu

ROOT=$(cd "$(dirname "$0")" && pwd)

PREFIX=""
while [ $# -gt 0 ]; do
    case "$1" in
        --prefix)   PREFIX=${2:-}; shift 2 ;;
        --prefix=*) PREFIX=${1#--prefix=}; shift ;;
        --help|-h)  sed -n '2,20p' "$0"; exit 0 ;;
        *) echo "run_native_install_consumer.sh: unexpected argument: $1" >&2; exit 2 ;;
    esac
done

if [ -z "$PREFIX" ]; then
    echo "SKIP: no install prefix supplied (--prefix)."
    echo "      Install the native build and re-run, e.g."
    echo "        cmake --preset release-full"
    echo "        cmake --build --preset release-full && cmake --install build/release-full --prefix <prefix>"
    echo "        $0 --prefix <prefix>"
    exit 77
fi

INCDIR="$PREFIX/include"
LIBDIR=""
for d in "$PREFIX/lib" "$PREFIX/lib64"; do
    if [ -d "$d" ]; then LIBDIR="$d"; break; fi
done
if [ ! -d "$INCDIR/openuwb" ] || [ -z "$LIBDIR" ]; then
    echo "SKIP: '$PREFIX' does not look like an install prefix" >&2
    echo "      (need $INCDIR/openuwb and a lib dir)" >&2
    exit 77
fi
for l in libopenuwb_support.a libopenuwb_dsp.a libopenuwb_phy_hrp.a \
         libopenuwb_radio.a libopenuwb_runtime_core.a libopenuwb_runtime_tx.a \
         libopenuwb_runtime_rx.a libopenuwb_runtime_sensing.a; do
    if [ ! -f "$LIBDIR/$l" ]; then
        echo "FAIL: installed archive missing: $LIBDIR/$l" >&2
        exit 1
    fi
done
for h in openuwb/phy/hrp/rx/demodulator.h \
         openuwb/runtime/core/timed_rx_plan.h openuwb/runtime/core/stop_token.h \
         openuwb/runtime/rx/scheduled_rx_engine.h \
         openuwb/runtime/rx/replay_rx_stream_source.h openuwb/runtime/rx/window_ring_pool.h \
         openuwb/runtime/tx/tx_engine.h openuwb/runtime/sensing/monostatic_radar_engine.h \
         openuwb/runtime/sensing/bistatic_radar_engine.h openuwb/runtime/sensing/radar_control.h \
         openuwb/runtime/tx/tx_frame_source.h \
         openuwb/support/simd.h openuwb/support/simd_config.h \
         openuwb/dsp/vec_ops.h openuwb/dsp/sliding_energy.h \
         openuwb/phy/hrp/common/sync_kernels.h \
         openuwb/support/timing_config.h \
         openuwb/runtime/rx/rx_trace.h \
         openuwb/radio/timed_burst_rx_backend.h openuwb/runtime/rx/timed_uhd_rx_source.h \
         openuwb/support/hash.h openuwb/support/checked_math.h \
         openuwb/support/parse.h \
         openuwb/radio/radio_device_config.h \
         openuwb/dsp/rational_resampler.h; do
    if [ ! -f "$INCDIR/$h" ]; then
        echo "FAIL: installed primary header missing: $INCDIR/$h" >&2
        exit 1
    fi
done
# Installed headers must be ISA-neutral (Stage B2): no intrinsics or volk
# includes anywhere in the installed tree.
if grep -rnE '#[[:space:]]*include[[:space:]]*[<"][^>"]*(immintrin|x86intrin|mmintrin)\.h|volk/volk\.h' "$INCDIR/openuwb" >/dev/null 2>&1; then
    echo "FAIL: installed headers include intrinsics/volk headers:" >&2
    grep -rnE '#[[:space:]]*include[[:space:]]*[<"][^>"]*(immintrin|x86intrin|mmintrin)\.h|volk/volk\.h' "$INCDIR/openuwb" >&2
    exit 1
fi
for h in openuwb/radio/fake_trx_echo_backend.h openuwb/radio/fake_tx_burst_sink.h \
         openuwb/phy/hrp/rx/detail \
         openuwb/phy/hrp/rx/detail/stage_cir_cmf.h \
         openuwb/dsp/cir_fir_simd.h openuwb/phy/hrp/rx/detail/cir_fir_simd.h; do
    if [ -e "$INCDIR/$h" ]; then
        echo "FAIL: QA/internal header must not be installed: $INCDIR/$h" >&2
        exit 1
    fi
done

WORK=$(mktemp -d "${TMPDIR:-/tmp}/uwb_native_consumer.XXXXXX")
trap 'rm -rf "$WORK"' EXIT

CXX=${CXX:-c++}
# PRIMARY: find_package(OpenUWB CONFIG REQUIRED), openuwb::* targets, only
# <openuwb/...> includes.
mkdir -p "$WORK/primary"
cat > "$WORK/primary/tx_runtime_consumer.cc" <<'EOF'
#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/runtime/tx/tx_engine.h>
#include <openuwb/runtime/tx/tx_frame_source.h>

int main()
{
    openuwb::runtime::tx::TxEngineConfig cfg;
    if (!(cfg.arm_delay_s > 0.0))
        return 1;
    openuwb::runtime::StopToken token;
    if (token.stop_requested())
        return 1;
    {
        openuwb::runtime::SignalStopGuard guard;
        if (guard.triggered())
            return 1;
    }
    return 0;
}
EOF
cat > "$WORK/primary/CMakeLists.txt" <<EOF
cmake_minimum_required(VERSION 3.16)
project(openuwb_package_consumer_check CXX)
find_package(OpenUWB CONFIG REQUIRED)
add_executable(openuwb_package_consumer "$ROOT/openuwb_package_consumer.cc")
target_link_libraries(openuwb_package_consumer PRIVATE
    openuwb::runtime_rx openuwb::phy_hrp)
add_executable(uwb_native_consumer "$ROOT/uwb_native_consumer.cc")
target_link_libraries(uwb_native_consumer PRIVATE
    openuwb::runtime_rx openuwb::phy_hrp)
add_executable(tx_runtime_consumer "$WORK/primary/tx_runtime_consumer.cc")
target_link_libraries(tx_runtime_consumer PRIVATE openuwb::runtime_tx)
EOF

echo "configuring consumers via find_package(OpenUWB CONFIG) against prefix only: $PREFIX"
cmake -S "$WORK/primary" -B "$WORK/primary/build" -DCMAKE_PREFIX_PATH="$PREFIX" \
    -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "$WORK/primary/build" >/dev/null

PRIMARY_BIN="$WORK/primary/build/openuwb_package_consumer"
BIN="$WORK/primary/build/uwb_native_consumer"
echo "running consumers"
"$PRIMARY_BIN"
"$BIN"
"$WORK/primary/build/tx_runtime_consumer"

# Dependency proof, for BOTH packages: no GNU Radio / PMT in the direct
# NEEDED set, and none transitively.
for _bin in "$PRIMARY_BIN" "$BIN"; do
    if command -v readelf >/dev/null 2>&1; then
        NEEDED=$(readelf -d "$_bin" | sed -n 's/.*NEEDED.*\[\(.*\)\]/\1/p')
    else
        NEEDED=$(ldd "$_bin" | awk '{print $3}' | grep -v '^$')
    fi
    echo "NEEDED entries ($_bin): $NEEDED"
    if echo "$NEEDED" | grep -Eq 'gnuradio|pmt'; then
        echo "FAIL: consumer binary depends on GNU Radio/PMT: $_bin" >&2
        echo "$NEEDED" | grep -E 'gnuradio|pmt' >&2
        exit 1
    fi
    # uwb_native/uwb_core are static archives, so there is nothing to recurse
    # into, but check ldd anyway.
    if command -v ldd >/dev/null 2>&1; then
        if ldd "$_bin" | grep -Eq 'gnuradio|pmt'; then
            echo "FAIL: transitive dependency on GNU Radio/PMT: $_bin" >&2
            ldd "$_bin" >&2
            exit 1
        fi
    fi
done

# Header-independence proof: preprocessing the consumer must not pull in any
# GNU Radio / PMT header even though the machine has them installed.
if command -v "$CXX" >/dev/null 2>&1; then
    for _src in "$ROOT/openuwb_package_consumer.cc" "$ROOT/uwb_native_consumer.cc"; do
        # -H writes included files to stderr with leading dots; extract paths.
        HDRS=$("$CXX" -std=c++17 -I"$INCDIR" -E -H -x c++ \
            "$_src" -o /dev/null 2>&1 >/dev/null | \
            sed -n 's/^\.* \(\/.*\)$/\1/p' | sort -u || true)
        if echo "$HDRS" | grep -E '/gnuradio/|/pmt/|intrin\.h|/volk/' | grep -q .; then
            echo "FAIL: consumer pulls in GNU Radio/PMT/intrinsics/volk headers ($_src):" >&2
            echo "$HDRS" | grep -E '/gnuradio/|/pmt/|intrin\.h|/volk/' >&2
            exit 1
        fi
    done
fi

# No-AVX2 proof (Stage B2): a TU including dsp/sic/sensing public headers
# must compile with plain -std=c++17 (no -mavx2/-mfma) against the installed
# tree alone.  Compile-only: the header-inline/template surface is what is
# under test; library code was compiled with the configured backend.
if command -v "$CXX" >/dev/null 2>&1; then
    cat > "$WORK/no_avx2_consumer.cc" <<'EOF'
#include <openuwb/dsp/matched_filter.h>
#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/dsp/vec_ops.h>
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/phy/hrp/common/sync_kernels.h>
#include <openuwb/sic/sic_unified.h>
#include <openuwb/sensing/radar_cir_estimator.h>

#include <array>

int main()
{
    const std::array<std::complex<float>, 2> a{{{1.0f, 0.0f}, {0.0f, 1.0f}}};
    const auto dot = openuwb::dsp::conjugate_dot_scalar(a.data(), a.data(), a.size());
    if (dot != std::complex<float>(2.0f, 0.0f))
        return 1;
    if (openuwb::hrp::rx::seed_refine_radius(3, 1) < 0)
        return 1;
    // Take the address only: vec_ops definitions live in the library.
    auto* vec_dot = &openuwb::dsp::conjugate_dot_cf32;
    return vec_dot == nullptr ? 1 : 0;
}
EOF
    "$CXX" -std=c++17 -I"$INCDIR" -c "$WORK/no_avx2_consumer.cc" \
        -o "$WORK/no_avx2_consumer.o" || {
        echo "FAIL: no-AVX2 consumer TU does not compile against installed headers" >&2
        exit 1
    }
    NHDRS=$("$CXX" -std=c++17 -I"$INCDIR" -E -H -x c++ \
        "$WORK/no_avx2_consumer.cc" -o /dev/null 2>&1 >/dev/null | \
        sed -n 's/^\.* \(\/.*\)$/\1/p' | sort -u || true)
    if echo "$NHDRS" | grep -E 'intrin\.h|/volk/' | grep -q .; then
        echo "FAIL: no-AVX2 consumer pulls in intrinsics/volk headers:" >&2
        echo "$NHDRS" | grep -E 'intrin\.h|/volk/' >&2
        exit 1
    fi
fi

echo "NATIVE INSTALL CONSUMER: ALL OK (prefix=$PREFIX, OpenUWB, no GNU Radio)"

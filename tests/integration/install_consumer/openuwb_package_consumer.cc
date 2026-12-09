/*
 * Installed-consumer proof for the PRIMARY openUWB package.
 *
 * Unlike the legacy consumers next to this file, this one uses only the new
 * public tree (<openuwb/...>), the new namespace (openuwb::) and the new
 * CMake package (find_package(OpenUWB)), and links the openuwb:: target
 * spellings.  It must build against an install prefix alone.
 */

#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/runtime/rx/replay_rx_stream_source.h>
#include <openuwb/runtime/rx/scheduled_rx_engine.h>
#include <openuwb/support/simd.h>

#include <cstdio>
#include <cstring>

int
main()
{
    std::printf("openUWB installed package consumer (openuwb:: targets)\n");

    std::printf("  simd=%s\n", openuwb::support::simd::backend_name());

    // Touch one type from each linked layer so the archives are really used:
    // runtime (pipeline config) and phy_hrp (take the demodulation entry
    // point's address, which forces a real reference into
    // libopenuwb_phy_hrp.a).
    openuwb::runtime::rx::ScheduledRxConfig pipeline;
    auto* demod_entry = &openuwb::hrp::rx::demodulate_burst;
    (void)pipeline;
    (void)demod_entry;

    const bool ok = std::strlen(openuwb::support::simd::backend_name()) > 0;
    std::printf("  result: %s\n", ok ? "ALL OK" : "FAILED");
    return ok ? 0 : 1;
}

// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>
#include <cstddef>

namespace openuwb::radio::detail {
// CG_1000 at 1250 MS/s can repeat the burst timestamp on every packet.
// UHD adds only the fragment offset when recv starts inside a packet.
struct X420RxClock {
    int64_t anchor = 0, next = 0;
    bool active = false;

    int64_t observe(int64_t ticks, std::size_t fragment, std::size_t count,
                    bool valid, bool eob)
    {
        if (!valid || !count || ticks < 0) {
            active = false;
            return ticks;
        }
        if (!active) {
            anchor = ticks;
            active = fragment == 0;
        } else if (ticks >= anchor && uint64_t(ticks - anchor) == fragment &&
                   ticks < next) {
            ticks = next;
        } else {
            // An advancing packet clock stays subject to strict checks.
            active = false;
        }
        if (eob || count > uint64_t(INT64_MAX - ticks)) active = false;
        if (active) next = ticks + int64_t(count);
        return ticks;
    }
};
}

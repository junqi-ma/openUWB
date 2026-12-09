/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "reorder_commit_buffer.h"

#include <openuwb/runtime/rx/scheduled_rx_engine.h>
#include <openuwb/support/log.h>

#include <fstream>

namespace openuwb {
namespace runtime { namespace rx {

bool write_window_iq_dump(const std::string& dir, const std::string& tag,
                          uint64_t window_id,
                          const std::complex<float>* data, size_t n)
{
    // Diagnostic dumps carry their own, non-parsing-hostile tag: the
    // comparison tool requires win_<id>_<tag>.cf32 with a non-empty tag.
    const std::string use_tag = tag.empty() ? std::string("dump") : tag;
    const std::string path = dir + "/win_" + std::to_string(window_id) +
                             "_" + use_tag + ".cf32";

    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f) {
        UWB_LOG_ERR("uhd_pipeline",
                    "ScheduledRxEngine: cannot open IQ dump '" << path << "'");
        return false;
    }
    f.write(reinterpret_cast<const char*>(data),
            static_cast<std::streamsize>(n * sizeof(std::complex<float>)));
    if (!f) {
        UWB_LOG_ERR("uhd_pipeline",
                    "ScheduledRxEngine: failed writing IQ dump '" << path
                        << "' (" << n << " samples)");
        return false;
    }
    f.close();
    if (!f) {
        UWB_LOG_ERR("uhd_pipeline",
                    "ScheduledRxEngine: failed closing IQ dump '" << path
                        << "'");
        return false;
    }
    return true;
}

// Explicit instantiation for the engine's result type (the template itself
// lives in the header so the engine TU sees the *_locked primitives).
template class ReorderCommitBuffer<WindowResult>;

} // namespace rx
} // namespace runtime
} // namespace openuwb

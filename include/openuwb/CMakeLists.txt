# Copyright (c) 2026 OpenUWB Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

########################################################################
# Install public header files (Stage B2: explicit manifest).
#
# Every installed header is listed by name below, grouped by directory, so a
# new internal/detail header can never enter the install tree by accident.
# Excluded on purpose: phy/hrp/tx/detail/* (private implementation headers;
# phy/hrp/rx internal headers live under lib/phy/hrp/rx/) and
# radio/fake_* (test-only mock backends).
# When adding a public header, add it here as well; the install_consumer
# gate verifies the installed tree carries no intrinsics includes.
########################################################################

# --- dsp (15 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/cfo_rotator.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/fixed_tone_canceller.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/matched_filter.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/near_unity_resampler.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/resampler_1250_998p4.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/rational_resampler.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/rational_resampler_avx512.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/resample_window.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/resampler_transposed.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/sc16_quantize.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/simd_kernels_avx512.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/sliding_energy.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/tone_canceller.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/vec_ops.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/window_crop.h
    DESTINATION include/openuwb/dsp
)

# --- phy/hrp/common (6 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/common/cir_record.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/common/frame_params.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/common/grid_math.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/common/hrp_codec.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/common/sync_cir_core.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/common/sync_kernels.h
    DESTINATION include/openuwb/phy/hrp/common
)

# --- phy/hrp/rx/acq (3 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/rx/acq/folded_preamble_acquirer.h
    DESTINATION include/openuwb/phy/hrp/rx/acq
)

# --- phy/hrp/rx (6 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/rx/demod_config.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/rx/demod_diagnostics.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/rx/demod_result.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/rx/demod_scratch.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/rx/demodulator.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/rx/periodic_lock_tracker.h
    DESTINATION include/openuwb/phy/hrp/rx
)

# --- phy/hrp/tx (4 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/tx/modulator.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/tx/pulse.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/tx/pulse_event.h
    ${CMAKE_CURRENT_SOURCE_DIR}/phy/hrp/tx/waveform_synthesizer.h
    DESTINATION include/openuwb/phy/hrp/tx
)

# --- radio ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/echo_multitx.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/file_tx_burst_sink.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/radio_device_config.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/rx_stream_source.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/timed_burst_rx_backend.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/trx_echo_backend.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/tx_burst_sink.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/uhd_config.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/uhd_rx_stream_source.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/uhd_trx_echo_backend.h
    ${CMAKE_CURRENT_SOURCE_DIR}/radio/uhd_tx_burst_sink.h
    DESTINATION include/openuwb/radio
)

# --- runtime/core (6 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/core/bounded_slot_pool.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/core/resource_locator.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/core/scheduled_dump_io.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/core/stop_token.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/core/timed_rx_plan.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/core/worker_affinity.h
    DESTINATION include/openuwb/runtime/core
)

# --- runtime/rx ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/cir_sink.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/continuous_rx_engine.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/lock_feedback_queue.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/replay_rx_stream_source.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/rx_burst_processor.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/rx_trace.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/rx_worker_pool.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/scan_gate.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/scheduled_rx_engine.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/timed_replay_source.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/timed_uhd_rx_source.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/tone_cancel_source.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/rx/window_ring_pool.h
    DESTINATION include/openuwb/runtime/rx
)

# --- runtime/sensing (4 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/sensing/bistatic_radar_engine.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/sensing/monostatic_radar_engine.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/sensing/monostatic_radar_session.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/sensing/radar_control.h
    DESTINATION include/openuwb/runtime/sensing
)

# --- runtime/tx (2 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/tx/tx_engine.h
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/tx/tx_frame_source.h
    DESTINATION include/openuwb/runtime/tx
)

# --- sensing (5 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/sensing/radar_cir_core.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sensing/radar_cir_estimator.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sensing/radar_meta.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sensing/radar_sfd_core.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sensing/radar_timing_core.h
    DESTINATION include/openuwb/sensing
)

# --- sic (5 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/sic/discrete_cir_sic.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sic/fullpacket_sic_core.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sic/preamble_sic_core.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sic/sic_unified.h
    ${CMAKE_CURRENT_SOURCE_DIR}/sic/sparse_complex_kernels.h
    DESTINATION include/openuwb/sic
)

# --- support (15 headers) ---
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/support/api.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/condition_variable.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/burst_schedule_grid.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/checked_math.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/defaults.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/hash.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/kernel_backend.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/linear_fit.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/log.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/parse.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/result.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/sample_rate.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/sc16_scale.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/simd.h
    ${CMAKE_CURRENT_SOURCE_DIR}/support/timing.h
    DESTINATION include/openuwb/support
)

# The compile-time SIMD backend header is GENERATED by CMake (UwbSimd.cmake)
# into the build tree.  Install that generated copy, not the .in template, so
# an installed consumer sees the same backend the library was built with.
install(FILES
    ${PROJECT_BINARY_DIR}/include/openuwb/support/simd_config.h
    DESTINATION include/openuwb/support
)
# Same rule for the generated openuwb::timing default (UWB_ENABLE_TIMING):
# the installed consumer must see the identical compile-time default the
# library was built with, or ScopedNs<> would disagree across TUs.
install(FILES
    ${PROJECT_BINARY_DIR}/include/openuwb/support/timing_config.h
    DESTINATION include/openuwb/support
)

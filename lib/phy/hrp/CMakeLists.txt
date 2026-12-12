# phy/hrp: the HRP demodulation pipeline implementation.
#
# The demodulation stages used to be header-only; Wave 3 (2026-11-21) moved
# the coarse stage/batch entry points into these translation units so that a
# change to an implementation rebuilds one object instead of every consumer.
#
# Scope (2026-11-21): a TX-only build (UWB_DEV_SCOPE=tx) needs only the
# modulator core.  Keeping the receive demodulation TUs out of that archive
# avoids compiling five heavy files that nothing in the TX tree references.
# UWB_ENABLE_RX=ON (the default and every delivery preset) builds the complete
# archive exactly as before.
set(_uwb_phy_hrp_sources
    common/sync_cir_core.cc
    common/sync_kernels.cc
    tx/modulator.cc
    tx/modulator_encode.cc
    tx/modulator_symbols.cc
    tx/sparse_synth.cc
    tx/sparse_synth_plan.cc
    tx/waveform_synthesizer.cc
    tx/sparse_kernels.cc)
if(UWB_ENABLE_RX)
    list(APPEND _uwb_phy_hrp_sources
        rx/tracking/periodic_lock_tracker.cc
        rx/acq/folded_preamble_acquirer.cc
        rx/burst_demodulator.cc
        rx/packet_snr.cc
        rx/demodulator_plan.cc
        rx/demodulator_diag.cc
        rx/simd/rx_simd_ops.cc
        rx/sync/timing_sync.cc
        rx/sync/fold_acquire.cc
        rx/sync/cfo_sfd.cc
        rx/sync/sfd_locator.cc
        rx/sync/cfo_sampler.cc
        rx/sync/cfo_ml.cc
        rx/channel/cir_estimator.cc
        rx/channel/softchip_filter.cc
        rx/bpm/bpm_correlator.cc
        rx/fec/frame_decoder.cc
        rx/fec/secded.cc
        rx/fec/viterbi_biorth.cc
        rx/fec/rs63_55.cc)
endif()

add_library(openuwb_phy_hrp ${UWB_LIBRARY_TYPE} ${_uwb_phy_hrp_sources})
if(NOT TARGET openuwb::phy_hrp)
    add_library(openuwb::phy_hrp ALIAS openuwb_phy_hrp)
endif()
target_link_libraries(openuwb_phy_hrp PUBLIC openuwb_dsp)
set_target_properties(openuwb_phy_hrp PROPERTIES POSITION_INDEPENDENT_CODE ON)
uwb_simd_apply(openuwb_phy_hrp)
if(UWB_ENABLE_RX)
    target_compile_definitions(openuwb_phy_hrp PRIVATE UWB_PHY_HRP_HAVE_RX_SIMD=1)
endif()

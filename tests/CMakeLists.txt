# Copyright (c) 2026 OpenUWB Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

########################################################################
# Test Architecture v2 (2026-12-09) -- aggregated domain test binaries.
#
# The former 70+ per-file QA executables (uwb_register_qa) are replaced by
# nine aggregated Boost.Test binaries, at most seven of which exist in any
# one configure:
#
#   openuwb_test_support   openuwb_test_dsp      openuwb_test_phy
#   openuwb_test_sic       openuwb_test_sensing  openuwb_test_radio
#   openuwb_test_runtime   openuwb_test_uhd_device (UHD only)
#   openuwb_test_legacy    (UWB_BUILD_EXPERIMENTS only)
#
# Every .cc wraps its cases in BOOST_AUTO_TEST_SUITE(<suite>) so CTest can
# address one file's cases with --run_test=<suite> and run suites from the
# same binary in parallel.  Boost.Test stays the only framework
# (BOOST_CHECK_CLOSE keeps its percentage-tolerance semantics); the single
# TU that may define BOOST_TEST_MODULE is tests/common/test_main.cc,
# compiled per binary as a tiny OBJECT library.
#
# CTest registration is centralized here (the single test truth source):
# suite tests are named <domain>.<suite> and carry orthogonal labels
# tier:{unit,integration,mc,device,legacy} x
# domain:{support,dsp,phy,sic,sensing,radio,runtime,infra}.
# Register through openuwb_register_suite(); do not add_test() elsewhere.
########################################################################

set(UWB_UNIT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/unit)
set(UWB_BENCH_DIR ${CMAKE_CURRENT_SOURCE_DIR}/benchmarks)
set(UWB_INTEGRATION_DIR ${CMAKE_CURRENT_SOURCE_DIR}/integration)
set(UWB_APPS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../apps)

set(UWB_QA_WORKING_DIRECTORY "${CMAKE_BINARY_DIR}/qa_work")
file(MAKE_DIRECTORY "${UWB_QA_WORKING_DIRECTORY}")

# QA fixtures resolve via the compile-time UWB_TESTDATA_DIR macro defined
# below, so both in-tree preset builds and arbitrary out-of-tree builds locate
# testdata/ reliably.
add_compile_definitions(
    "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\""
    "UWB_SOURCE_DATA_DIR=\"${CMAKE_SOURCE_DIR}/data\"")

########################################################################
# PCH prototypes.  Only BOOST_TEST_DYN_LINK is carried now -- never
# BOOST_TEST_MAIN/BOOST_TEST_MODULE, which the per-binary test_main TU
# owns (a PCH built with a different macro set is rejected by GCC).
########################################################################
set(UWB_QA_PCH_PUBLIC_HEADERS
    <boost/test/unit_test.hpp>
    <vector> <complex> <algorithm> <functional> <memory> <string>
    <cstdint> <cstddef> <new> <stdexcept>
    <openuwb/phy/hrp/common/frame_params.h>
    <openuwb/phy/hrp/rx/demod_config.h>)

if(UWB_ENABLE_PCH)
    set(OPENUWB_QA_PCH_PROTO_TU
        ${CMAKE_CURRENT_SOURCE_DIR}/unit/openuwb_qa_pch_proto.cc)
    add_library(uwb_qa_pch_plain STATIC ${OPENUWB_QA_PCH_PROTO_TU})
    target_include_directories(uwb_qa_pch_plain PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../include ${CMAKE_BINARY_DIR}/include)
    target_compile_definitions(uwb_qa_pch_plain PUBLIC BOOST_TEST_DYN_LINK)
    target_link_libraries(uwb_qa_pch_plain PRIVATE Boost::unit_test_framework)
    target_precompile_headers(uwb_qa_pch_plain
        PUBLIC ${UWB_QA_PCH_PUBLIC_HEADERS})
    uwb_simd_apply(uwb_qa_pch_plain)

    add_library(uwb_qa_pch_simd STATIC ${OPENUWB_QA_PCH_PROTO_TU})
    target_include_directories(uwb_qa_pch_simd PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../include ${CMAKE_BINARY_DIR}/include)
    target_compile_definitions(uwb_qa_pch_simd PUBLIC BOOST_TEST_DYN_LINK)
    target_link_libraries(uwb_qa_pch_simd PRIVATE Boost::unit_test_framework)
    target_precompile_headers(uwb_qa_pch_simd
        PUBLIC ${UWB_QA_PCH_PUBLIC_HEADERS} <immintrin.h>)
    uwb_simd_apply(uwb_qa_pch_simd)
endif()

########################################################################
# Shared test infrastructure: cached fixtures + AWGN helper.
########################################################################
add_library(openuwb_test_common STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/common/test_fixtures.cc)
target_include_directories(openuwb_test_common PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(openuwb_test_common PROPERTIES
    POSITION_INDEPENDENT_CODE ON)

########################################################################
# Binary factory + suite registration.
#
# openuwb_create_test_binary(<target> [PCH plain|simd])
#   Wires BOOST_TEST_DYN_LINK, uwb_simd_apply(), the chosen PCH prototype
#   and the per-binary test_main OBJECT library (the only TU defining
#   BOOST_TEST_MODULE, value = the target name).  The OBJECT library never
#   reuses a PCH.
#
# openuwb_register_suite(<target> <suite>
#     TIER <unit|mc|integration|device|legacy>
#     DOMAIN <support|dsp|phy|sic|sensing|radio|runtime|infra>
#     [COST <n>] [TIMEOUT <sec>] [RUN_SERIAL] [RUN_TEST <expr>]
#     [NAME_SUFFIX <suffix>])
#   Registers CTest "<domain>.<suite><suffix>" running
#   $<TARGET_FILE>:--run_test=<expr or suite> with tier/domain labels.
########################################################################
function(openuwb_create_test_binary target)
    cmake_parse_arguments(ARG "" "PCH" "" ${ARGN})
    if(NOT ARG_PCH)
        set(ARG_PCH plain)
    endif()
    target_compile_definitions(${target} PRIVATE BOOST_TEST_DYN_LINK)
    uwb_simd_apply(${target})

    add_library(openuwb_test_main_${target} OBJECT
        ${CMAKE_CURRENT_SOURCE_DIR}/common/test_main.cc)
    # BOOST_TEST_DYN_LINK is defined by test_main.cc itself, before the
    # include, so it is not repeated on the command line (that would be a
    # macro redefinition under -Werror).
    target_compile_definitions(openuwb_test_main_${target} PRIVATE
        "BOOST_TEST_MODULE=${target}")
    target_link_libraries(${target} PRIVATE
        openuwb_test_main_${target} Boost::unit_test_framework)

    if(UWB_ENABLE_PCH)
        if(ARG_PCH STREQUAL "simd" AND TARGET uwb_qa_pch_simd)
            target_precompile_headers(${target} REUSE_FROM uwb_qa_pch_simd)
        elseif(TARGET uwb_qa_pch_plain)
            target_precompile_headers(${target} REUSE_FROM uwb_qa_pch_plain)
        endif()
    endif()
endfunction()

function(openuwb_register_suite target suite)
    cmake_parse_arguments(ARG "RUN_SERIAL"
        "TIER;DOMAIN;COST;TIMEOUT;RUN_TEST;NAME_SUFFIX" "" ${ARGN})
    if(NOT ARG_RUN_TEST)
        set(ARG_RUN_TEST "${suite}")
    endif()
    set(_name "${ARG_DOMAIN}.${suite}${ARG_NAME_SUFFIX}")
    add_test(NAME "${_name}"
        COMMAND $<TARGET_FILE:${target}> "--run_test=${ARG_RUN_TEST}"
        WORKING_DIRECTORY "${UWB_QA_WORKING_DIRECTORY}")
    set(_props "")
    if(ARG_COST)
        list(APPEND _props COST "${ARG_COST}")
    endif()
    if(ARG_TIMEOUT)
        list(APPEND _props TIMEOUT "${ARG_TIMEOUT}")
    endif()
    if(ARG_RUN_SERIAL)
        list(APPEND _props RUN_SERIAL TRUE)
    endif()
    # Keep the semicolon label list a single quoted argument: expanding it
    # through a list variable would split it into two property values.
    set_tests_properties("${_name}" PROPERTIES ${_props}
        LABELS "tier:${ARG_TIER};domain:${ARG_DOMAIN}")
endfunction()

# Canonical suite name for a QA source file: strip the historical
# qa_uwb_/qa_/test_/uwb_ prefix.  Registration loops over the *compiled*
# source list through this helper, so a scope-filtered source can never
# leave a dangling CTest entry for a suite that was not compiled.
function(openuwb_suite_name_for_source qa_source out_var)
    get_filename_component(_stem "${qa_source}" NAME_WE)
    string(REGEX REPLACE "^qa_uwb_" "" _stem "${_stem}")
    string(REGEX REPLACE "^qa_" "" _stem "${_stem}")
    string(REGEX REPLACE "^test_" "" _stem "${_stem}")
    string(REGEX REPLACE "^uwb_" "" _stem "${_stem}")
    set(${out_var} "${_stem}" PARENT_SCOPE)
endfunction()

########################################################################
# openuwb_test_support -- always configured.
########################################################################
add_executable(openuwb_test_support
    ${UWB_UNIT_DIR}/support/qa_uwb_log.cc
    ${UWB_UNIT_DIR}/support/qa_uwb_support_utils.cc
    ${UWB_UNIT_DIR}/support/qa_uwb_timing.cc
    ${UWB_UNIT_DIR}/support/test_result.cc)
target_link_libraries(openuwb_test_support PRIVATE openuwb_support)
openuwb_create_test_binary(openuwb_test_support)
# Suites are named support_* (not log/timing): bare log/timing would
# collide with the openuwb::log / openuwb::timing namespaces the files use.
openuwb_register_suite(openuwb_test_support support_log
    TIER unit DOMAIN support)
openuwb_register_suite(openuwb_test_support support_utils
    TIER unit DOMAIN support)
openuwb_register_suite(openuwb_test_support support_timing
    TIER unit DOMAIN support)
openuwb_register_suite(openuwb_test_support support_result
    TIER unit DOMAIN support)

########################################################################
# openuwb_test_dsp -- pure DSP kernels/resamplers.  Cross-layer files that
# need PHY (sparse pulse kernels, TX sparse synth, demod SIC AVX-512) live
# in the phy/legacy binaries, so this target links only openuwb_dsp.
# Scope: all/rx full set; tx keeps the two TX-consumed resampler files;
# radar configures no DSP QA (as before).
########################################################################
set(_uwb_dsp_sources
    ${UWB_UNIT_DIR}/dsp/qa_uwb_autocorr_gate.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_fixed_tone_cancel_core.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_rational_resampler_core.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_rational_resampler_core_65_32.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_rational_resampler_m2a.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_resampler_1250.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_resampler_avx512.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_resampler_burst_opt.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_resampler_transposed.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_sc16_quantize.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_tone_canceller.cc)
if(UWB_DEV_SCOPE STREQUAL "tx")
    set(_uwb_dsp_sources
        ${UWB_UNIT_DIR}/dsp/qa_uwb_rational_resampler_m2a.cc
        ${UWB_UNIT_DIR}/dsp/qa_uwb_sc16_quantize.cc)
elseif(UWB_DEV_SCOPE STREQUAL "radar")
    set(_uwb_dsp_sources "")
endif()
if(_uwb_dsp_sources)
    add_executable(openuwb_test_dsp ${_uwb_dsp_sources})
    target_include_directories(openuwb_test_dsp PRIVATE
        ${CMAKE_SOURCE_DIR}/lib/phy/hrp/rx)
    target_link_libraries(openuwb_test_dsp PRIVATE openuwb_dsp)
    openuwb_create_test_binary(openuwb_test_dsp PCH simd)
    foreach(_src IN LISTS _uwb_dsp_sources)
        openuwb_suite_name_for_source(${_src} _suite)
        # COST marks the heavier resampler suites for early scheduling.
        set(_cost "")
        if(_suite MATCHES "resampler|tone_canceller")
            set(_cost 25)
        endif()
        if(_cost)
            openuwb_register_suite(openuwb_test_dsp ${_suite}
                TIER unit DOMAIN dsp COST ${_cost})
        else()
            openuwb_register_suite(openuwb_test_dsp ${_suite}
                TIER unit DOMAIN dsp)
        endif()
    endforeach()
endif()

########################################################################
# openuwb_test_phy -- HRP demod/modulator core.  Also hosts the support
# defaults vocabulary QA and the two PHY-owned sparse-pulse files.
# Scope: all/rx full set; tx keeps {hrp_mod_core, sync_cir_core,
# tx_pulse_events, tx_sparse_synth}; radar configures no PHY QA (as
# before).  sparse_pulse_kernels additionally needs openuwb_sic and is
# dropped when SIC is not configured.
########################################################################
set(_uwb_phy_sources
    ${UWB_UNIT_DIR}/phy/qa_uwb_cfo_derotate.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_cfo_ml.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_demod_core_cir_pipeline.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_demod_core_fec_joint_ml.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_demod_core_heavy_grid.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_demod_core_kernel_grid.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_demod_core_timing_cfo_sfd.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_hrp_mod_core.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_hrp_mod_rx_loopback.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_rx_phase_sfo.cc
    ${UWB_UNIT_DIR}/phy/test_sfd_soft_polarity.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_sync_cir_core.cc
    ${UWB_UNIT_DIR}/phy/test_timing_fastpath.cc
    ${UWB_UNIT_DIR}/phy/qa_uwb_tx_pulse_events.cc
    ${UWB_UNIT_DIR}/support/qa_uwb_defaults.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_sparse_pulse_kernels.cc
    ${UWB_UNIT_DIR}/dsp/qa_uwb_tx_sparse_synth.cc)
if(UWB_DEV_SCOPE STREQUAL "radar")
    set(_uwb_phy_sources "")
elseif(UWB_DEV_SCOPE STREQUAL "tx")
    set(_uwb_phy_sources
        ${UWB_UNIT_DIR}/phy/qa_uwb_hrp_mod_core.cc
        ${UWB_UNIT_DIR}/phy/qa_uwb_sync_cir_core.cc
        ${UWB_UNIT_DIR}/phy/qa_uwb_tx_pulse_events.cc
        ${UWB_UNIT_DIR}/dsp/qa_uwb_tx_sparse_synth.cc)
endif()
if(NOT TARGET openuwb_sic)
    # sparse_pulse_kernels links the SIC matched-filter headers.
    list(REMOVE_ITEM _uwb_phy_sources
        ${UWB_UNIT_DIR}/dsp/qa_uwb_sparse_pulse_kernels.cc)
endif()
if(_uwb_phy_sources)
    add_executable(openuwb_test_phy ${_uwb_phy_sources})
    target_include_directories(openuwb_test_phy PRIVATE
        ${CMAKE_SOURCE_DIR}/lib/phy/hrp/rx)
    target_link_libraries(openuwb_test_phy PRIVATE
        openuwb_phy_hrp openuwb_test_common)
    if(TARGET openuwb_sic)
        target_link_libraries(openuwb_test_phy PRIVATE openuwb_sic)
    endif()
    if(TARGET openuwb_sensing)
        target_link_libraries(openuwb_test_phy PRIVATE openuwb_sensing)
    endif()
    if(UWB_ENABLE_RX)
        target_compile_definitions(openuwb_test_phy PRIVATE
            UWB_TEST_WITH_RX_DEMOD=1)
    endif()
    openuwb_create_test_binary(openuwb_test_phy PCH simd)
    foreach(_src IN LISTS _uwb_phy_sources)
        openuwb_suite_name_for_source(${_src} _suite)
        if(_suite STREQUAL "demod_core_heavy_grid")
            continue() # registered as tier:mc shards below
        endif()
        set(_cost "")
        if(_suite MATCHES "demod_core|cfo_ml|hrp_mod_rx_loopback|sfd_soft_polarity")
            set(_cost 50)
        endif()
        if(_cost)
            openuwb_register_suite(openuwb_test_phy ${_suite}
                TIER unit DOMAIN phy COST ${_cost})
        else()
            openuwb_register_suite(openuwb_test_phy ${_suite}
                TIER unit DOMAIN phy)
        endif()
        if(_suite STREQUAL "sfd_soft_polarity")
            openuwb_register_suite(openuwb_test_phy sfd_soft_polarity_mc
                TIER mc DOMAIN phy COST 100)
        endif()
    endforeach()
    # Low-SNR heavy grid: registered only as five tier:mc shards, exactly
    # the former sharded cases -- the whole-binary run that used to
    # duplicate them is gone.
    set(_heavy_grid_src ${UWB_UNIT_DIR}/phy/qa_uwb_demod_core_heavy_grid.cc)
    if(_heavy_grid_src IN_LIST _uwb_phy_sources)
        foreach(_snr IN ITEMS m10db m12db m14db noise_scalar noise_fast)
            openuwb_register_suite(openuwb_test_phy demod_core_heavy_grid
                TIER mc DOMAIN phy COST 100 NAME_SUFFIX "_${_snr}"
                RUN_TEST "demod_core_heavy_grid/test_demod_core_low_snr_sfd_discrete_grid_${_snr}")
        endforeach()
    endif()
endif()

########################################################################
# openuwb_test_sic -- preamble/fullpacket SIC core (not the historical
# fullpacket diagnostics, which are in openuwb_test_legacy).
########################################################################
if(TARGET openuwb_sic)
    set(_uwb_sic_sources
        ${UWB_UNIT_DIR}/sic/qa_uwb_discrete_cir_estimator.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_discrete_cir_reconstruct.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_fullpacket_sic_core.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_preamble_sic_core_basics.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_preamble_sic_core_heavy.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_preamble_sic_core_model.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_preamble_sic_core_perf.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_sic_unified.cc)
    add_executable(openuwb_test_sic ${_uwb_sic_sources})
    target_link_libraries(openuwb_test_sic PRIVATE openuwb_sic)
    openuwb_create_test_binary(openuwb_test_sic)
    foreach(_src IN LISTS _uwb_sic_sources)
        openuwb_suite_name_for_source(${_src} _suite)
        set(_tier unit)
        set(_cost "")
        if(_suite STREQUAL "preamble_sic_core_heavy")
            set(_tier mc)
            set(_cost 100)
        elseif(_suite MATCHES "preamble_sic_core")
            set(_cost 75)
        elseif(_suite MATCHES "fullpacket_sic_core|sic_unified")
            set(_cost 50)
        elseif(_suite MATCHES "discrete_cir")
            set(_cost 25)
        endif()
        if(_cost)
            openuwb_register_suite(openuwb_test_sic ${_suite}
                TIER ${_tier} DOMAIN sic COST ${_cost})
        else()
            openuwb_register_suite(openuwb_test_sic ${_suite}
                TIER ${_tier} DOMAIN sic)
        endif()
    endforeach()
endif()

########################################################################
# openuwb_test_sensing -- monostatic radar CIR/SFD/timing cores.
########################################################################
if(UWB_ENABLE_RADAR AND TARGET openuwb_sensing)
    set(_uwb_sensing_sources
        ${UWB_UNIT_DIR}/sensing/qa_uwb_radar_cir_core.cc
        ${UWB_UNIT_DIR}/sensing/qa_uwb_radar_cir_estimator.cc
        ${UWB_UNIT_DIR}/sensing/qa_uwb_radar_sfd_core.cc
        ${UWB_UNIT_DIR}/sensing/qa_uwb_radar_timing_core.cc)
    add_executable(openuwb_test_sensing ${_uwb_sensing_sources})
    target_include_directories(openuwb_test_sensing PRIVATE
        ${CMAKE_SOURCE_DIR}/lib/phy/hrp/rx)
    target_link_libraries(openuwb_test_sensing PRIVATE openuwb_sensing)
    openuwb_create_test_binary(openuwb_test_sensing)
    foreach(_src IN LISTS _uwb_sensing_sources)
        openuwb_suite_name_for_source(${_src} _suite)
        if(_suite STREQUAL "radar_timing_core")
            openuwb_register_suite(openuwb_test_sensing ${_suite}
                TIER unit DOMAIN sensing COST 50)
        else()
            openuwb_register_suite(openuwb_test_sensing ${_suite}
                TIER unit DOMAIN sensing)
        endif()
    endforeach()
endif()

########################################################################
# openuwb_test_radio -- pure radio capability contracts (device backend
# contract is the separate tier:device binary below).
########################################################################
if(TARGET openuwb_radio AND NOT UWB_DEV_SCOPE STREQUAL "tx")
    add_executable(openuwb_test_radio
        ${UWB_UNIT_DIR}/radio/qa_uwb_radio_capabilities.cc)
    target_link_libraries(openuwb_test_radio PRIVATE openuwb_radio)
    openuwb_create_test_binary(openuwb_test_radio)
    openuwb_register_suite(openuwb_test_radio radio_capabilities
        TIER unit DOMAIN radio)
endif()

########################################################################
# openuwb_test_runtime -- runtime/tx/radio-source/contract suites.
# Only currently-configured runtime libraries are linked, and sources are
# filtered by scope exactly as the former per-file registration was:
#   all:   everything (incl. tx_rx_loopback and runtime_contract)
#   rx:    runtime+radio-source+fused/refactor contracts minus the
#          TX/sensing-owned pipeline/contract suites
#   tx:    tx frame/cli/realtime + tx_pipeline only
#   radar: runtime+sensing suites minus runtime_contract/tx_pipeline
########################################################################
set(_uwb_runtime_sources "")
if(NOT UWB_DEV_SCOPE STREQUAL "tx")
    list(APPEND _uwb_runtime_sources
        ${UWB_UNIT_DIR}/runtime/qa_uwb_cir_sink.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_live_packet_processor_sic.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_rx_1250.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_preamble_xcorr_acquisition.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_scheduled_dump_io.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_target_lock_core.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_timed_rx_plan.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_uhd_sc16_pipeline.cc
        ${UWB_UNIT_DIR}/phy/qa_uwb_rx_fused_cmf.cc
        ${UWB_UNIT_DIR}/phy/qa_uwb_rx_fused_phr.cc
        ${UWB_UNIT_DIR}/radio/qa_uwb_fixed_tone_cancel_source.cc)
endif()
if(UWB_DEV_SCOPE STREQUAL "all" OR UWB_DEV_SCOPE STREQUAL "radar")
    list(APPEND _uwb_runtime_sources
        ${UWB_UNIT_DIR}/runtime/qa_uwb_monostatic_echo_pipeline.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_radar_control.cc)
endif()
if(UWB_DEV_SCOPE STREQUAL "all")
    list(APPEND _uwb_runtime_sources
        ${UWB_UNIT_DIR}/runtime/qa_uwb_runtime_contract.cc
        ${UWB_UNIT_DIR}/tx/qa_uwb_tx_frame_source.cc
        ${UWB_UNIT_DIR}/tx/qa_uwb_tx_pipeline_realtime.cc
        ${UWB_UNIT_DIR}/tx/qa_uwb_tx_rx_loopback.cc
        ${UWB_UNIT_DIR}/tx/qa_uwb_tx_cli.cc
        ${UWB_UNIT_DIR}/radio/qa_uwb_tx_pipeline.cc
        ${UWB_UNIT_DIR}/phy/test_demod_contracts.cc)
elseif(UWB_DEV_SCOPE STREQUAL "rx")
    list(APPEND _uwb_runtime_sources
        ${UWB_UNIT_DIR}/phy/test_demod_contracts.cc)
elseif(UWB_DEV_SCOPE STREQUAL "tx")
    list(APPEND _uwb_runtime_sources
        ${UWB_UNIT_DIR}/tx/qa_uwb_tx_frame_source.cc
        ${UWB_UNIT_DIR}/tx/qa_uwb_tx_pipeline_realtime.cc
        ${UWB_UNIT_DIR}/tx/qa_uwb_tx_cli.cc
        ${UWB_UNIT_DIR}/radio/qa_uwb_tx_pipeline.cc)
elseif(UWB_DEV_SCOPE STREQUAL "radar")
    # fused CMF/PHR and demod contracts are PHY-scope suites; the radar
    # preset never configured them.
    list(REMOVE_ITEM _uwb_runtime_sources
        ${UWB_UNIT_DIR}/phy/qa_uwb_rx_fused_cmf.cc
        ${UWB_UNIT_DIR}/phy/qa_uwb_rx_fused_phr.cc)
endif()
if(UWB_DEV_SCOPE STREQUAL "all" AND
   NOT (TARGET openuwb_runtime_tx AND TARGET openuwb_sensing))
    list(REMOVE_ITEM _uwb_runtime_sources
        ${UWB_UNIT_DIR}/runtime/qa_uwb_runtime_contract.cc)
endif()
if(_uwb_runtime_sources)
    add_executable(openuwb_test_runtime ${_uwb_runtime_sources})
    target_include_directories(openuwb_test_runtime PRIVATE
        ${CMAKE_SOURCE_DIR}/lib/phy/hrp/rx)
    foreach(_lib IN ITEMS openuwb_runtime_core openuwb_runtime_tx
            openuwb_runtime_rx openuwb_runtime_sensing uwb_tx_cli)
        if(TARGET ${_lib})
            target_link_libraries(openuwb_test_runtime PRIVATE ${_lib})
        endif()
    endforeach()
    openuwb_create_test_binary(openuwb_test_runtime PCH simd)
    foreach(_src IN LISTS _uwb_runtime_sources)
        openuwb_suite_name_for_source(${_src} _suite)
        if(_suite STREQUAL "rx_1250")
            if(TARGET uwb_dw3000_decode AND TARGET openuwb_rx AND Python3_Interpreter_FOUND)
                add_test(NAME runtime.rx_1250
                    COMMAND ${Python3_EXECUTABLE} ${UWB_INTEGRATION_DIR}/qa_rx_1250_replay.py
                        --qa $<TARGET_FILE:openuwb_test_runtime>
                        --offline $<TARGET_FILE:uwb_dw3000_decode>
                        --live $<TARGET_FILE:openuwb_rx>
                        --assets ${CMAKE_SOURCE_DIR}/data/resampler_1250_998p4)
                set_tests_properties(runtime.rx_1250 PROPERTIES
                    # The paced lock feedback must arrive before the next 5 ms slot.
                    RUN_SERIAL TRUE
                    LABELS "tier:integration;domain:runtime" TIMEOUT 60)
            else()
                openuwb_register_suite(openuwb_test_runtime rx_1250
                    TIER integration DOMAIN runtime RUN_TEST rx_1250/decodes_clean_frames)
            endif()
            openuwb_register_suite(openuwb_test_runtime rx_1250
                TIER mc DOMAIN runtime NAME_SUFFIX _mc RUN_TEST rx_1250/low_snr_and_interference
                TIMEOUT 300 RUN_SERIAL)
            continue()
        endif()
        set(_cost "")
        if(_suite STREQUAL "uhd_sc16_pipeline")
            set(_cost 100)
        elseif(_suite MATCHES "live_packet_processor|preamble_xcorr|monostatic_echo|rx_fused|runtime_contract")
            set(_cost 50)
        elseif(_suite STREQUAL "tx_pipeline_realtime")
            set(_cost 25)
        endif()
        if(_cost)
            openuwb_register_suite(openuwb_test_runtime ${_suite}
                TIER unit DOMAIN runtime COST ${_cost})
        else()
            openuwb_register_suite(openuwb_test_runtime ${_suite}
                TIER unit DOMAIN runtime)
        endif()
        if(_suite STREQUAL "preamble_xcorr_acquisition")
            openuwb_register_suite(openuwb_test_runtime
                preamble_xcorr_acquisition_mc
                TIER mc DOMAIN runtime COST 100)
        endif()
    endforeach()
endif()

########################################################################
# openuwb_test_uhd_device -- UHD-gated device contract (no USRP needed;
# skips/short-circuits when one exists).  Only test that disappears in
# the ci-no-uhd preset.
########################################################################
if(UWB_HAVE_UHD AND TARGET openuwb_radio)
    add_executable(openuwb_test_uhd_device
        ${UWB_UNIT_DIR}/radio/qa_uwb_uhd_backend_device.cc)
    target_link_libraries(openuwb_test_uhd_device PRIVATE openuwb_radio)
    openuwb_create_test_binary(openuwb_test_uhd_device)
    openuwb_register_suite(openuwb_test_uhd_device uhd_backend_device
        TIER device DOMAIN radio TIMEOUT 300)
endif()

########################################################################
# openuwb_test_legacy -- historical diagnostic suites, experiments only.
########################################################################
if(UWB_BUILD_EXPERIMENTS AND TARGET openuwb_runtime_rx AND TARGET openuwb_sic)
    set(_uwb_legacy_sources
        ${UWB_UNIT_DIR}/dsp/qa_uwb_demod_sic_avx512.cc
        ${UWB_UNIT_DIR}/runtime/qa_uwb_fullpacket_fast_rx.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_fullpacket_cfo_diag.cc
        ${UWB_UNIT_DIR}/sic/qa_uwb_fullpacket_payload_cache.cc)
    add_executable(openuwb_test_legacy ${_uwb_legacy_sources})
    target_include_directories(openuwb_test_legacy PRIVATE
        ${CMAKE_SOURCE_DIR}/lib/phy/hrp/rx)
    target_link_libraries(openuwb_test_legacy PRIVATE
        openuwb_runtime_rx openuwb_phy_hrp openuwb_sic)
    openuwb_create_test_binary(openuwb_test_legacy PCH simd)
    foreach(_src IN LISTS _uwb_legacy_sources)
        openuwb_suite_name_for_source(${_src} _suite)
        set(_domain sic)
        if(_suite STREQUAL "fullpacket_fast_rx")
            set(_domain runtime)
        endif()
        if(_suite STREQUAL "fullpacket_fast_rx")
            openuwb_register_suite(openuwb_test_legacy ${_suite}
                TIER legacy DOMAIN ${_domain} COST 50)
        else()
            openuwb_register_suite(openuwb_test_legacy ${_suite}
                TIER legacy DOMAIN ${_domain})
        endif()
    endforeach()
endif()

########################################################################
# Integration tests (all registered here -- the single truth source).
########################################################################
set(UWB_NATIVE_INSTALL_PREFIX "" CACHE PATH
    "Installed UWB prefix for the consumer test (empty skips the test)")

if(UNIX AND UWB_DEV_SCOPE STREQUAL "all")
    add_test(NAME infra.native_install_consumer
        COMMAND ${UWB_INTEGRATION_DIR}/install_consumer/run_native_install_consumer.sh
                --prefix "${UWB_NATIVE_INSTALL_PREFIX}"
        WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
    set_tests_properties(infra.native_install_consumer PROPERTIES
        TIMEOUT 300
        SKIP_RETURN_CODE 77
        RUN_SERIAL TRUE
        LABELS "tier:integration;domain:infra")
    message(STATUS "UWB CTest: registered infra.native_install_consumer "
                   "(prefix='${UWB_NATIVE_INSTALL_PREFIX}'; empty => SKIP)")
endif()

if(TARGET openuwb_pipeline_runner)
    add_test(NAME runtime.sc16_pipeline_runner_exit
        COMMAND sh ${UWB_INTEGRATION_DIR}/qa_uwb_uhd_sc16_pipeline_runner_exit.sh
                --runner $<TARGET_FILE:openuwb_pipeline_runner>
                --fixture ${CMAKE_SOURCE_DIR}/testdata/uhd_sc16/sim_preamble_sc16_737m28_rate.bin
        WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
    set_tests_properties(runtime.sc16_pipeline_runner_exit PROPERTIES
        TIMEOUT 120 LABELS "tier:integration;domain:runtime")
endif()

# Installed-receiver console contract (was apps/CMakeLists.txt).
if(TARGET openuwb_rx AND Python3_Interpreter_FOUND)
    add_test(NAME runtime.dw3000_live_console
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/rx/qa_live_dw3000_console.py
                $<TARGET_FILE:openuwb_rx>)
    set_tests_properties(runtime.dw3000_live_console PROPERTIES
        TIMEOUT 90 LABELS "tier:integration;domain:runtime")
endif()

# tools/sic script self-checks (were apps/CMakeLists.txt).
if(UWB_BUILD_EXPERIMENTS AND Python3_Interpreter_FOUND)
    add_test(NAME sic.fullpacket_compare_py
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/sic/qa_fullpacket_compare.py)
    set_tests_properties(sic.fullpacket_compare_py PROPERTIES
        TIMEOUT 60 RUN_SERIAL TRUE LABELS "tier:legacy;domain:sic")

    add_test(NAME sic.discrete_cir_compare_py
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/sic/verify_discrete_cir_compare.py --self-test)
    set_tests_properties(sic.discrete_cir_compare_py PROPERTIES
        TIMEOUT 60 RUN_SERIAL TRUE LABELS "tier:legacy;domain:sic")
endif()

# UHD burst dry-run CLI + contract (executable and tests were in
# lib/CMakeLists.txt; the tool itself opens no device and links no UHD).
if(UWB_ENABLE_RADAR AND TARGET openuwb_radio)
    add_executable(uwb_uhd_burst_dry_run ../tools/uwb_uhd_dry_run.cc)
    target_compile_definitions(uwb_uhd_burst_dry_run PRIVATE UWB_NO_UHD_LINK=1)
    target_link_libraries(uwb_uhd_burst_dry_run PRIVATE openuwb_radio)

    add_test(NAME radio.uhd_burst_dry_run
        COMMAND uwb_uhd_burst_dry_run
            --device-args addr=192.168.10.2
            --rate 737280000
            --tx-channel 0 --rx-channel 1
            --clock-source internal --time-source internal
            --pri-num 3686400 --pri-den 1
            --pre-guard-ticks 1475
            --tx-samples 140982 --rx-samples 55591
            --max-fragment-size 65536
            --t0-ticks 36864000
            --schedule-index 0)
    set_tests_properties(radio.uhd_burst_dry_run PROPERTIES
        LABELS "tier:integration;domain:radio")

    add_test(NAME radio.uhd_burst_dry_run_rejects_invalid_config
        COMMAND uwb_uhd_burst_dry_run --pri-num 0)
    set_tests_properties(radio.uhd_burst_dry_run_rejects_invalid_config
        PROPERTIES WILL_FAIL TRUE LABELS "tier:integration;domain:radio")
endif()

if(Python3_Interpreter_FOUND)
    add_test(NAME infra.layer_boundaries
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/check_layer_boundaries.py
                --root ${CMAKE_SOURCE_DIR})
    set_tests_properties(infra.layer_boundaries PROPERTIES
        LABELS "tier:unit;domain:infra")
endif()

if(Python3_Interpreter_FOUND AND TARGET openuwb_tx AND TARGET openuwb_rx)
    add_test(NAME runtime.tx_rx_loopback_py
        COMMAND ${Python3_EXECUTABLE}
                ${UWB_INTEGRATION_DIR}/tx_rx_loopback/qa_tx_rx_loopback.py
                $<TARGET_FILE:openuwb_tx>
                $<TARGET_FILE:openuwb_rx>)
    set_tests_properties(runtime.tx_rx_loopback_py PROPERTIES
        TIMEOUT 60 LABELS "tier:integration;domain:runtime")
endif()

# Python radar unit tests (were run by hand in ci.yml's python-tests job).
if(Python3_Interpreter_FOUND)
    foreach(_py IN ITEMS test_cir_udp_format test_freq_plan
            test_echo_cir_jam_plan)
        add_test(NAME "sensing.${_py}"
            COMMAND ${Python3_EXECUTABLE}
                    ${CMAKE_SOURCE_DIR}/tools/radar/${_py}.py)
        set_tests_properties("sensing.${_py}" PROPERTIES
            LABELS "tier:unit;domain:sensing")
    endforeach()
endif()

########################################################################
# Benchmarks.  They are measurement rigs, not production binaries: they are
# never installed.  The two with a CTest case keep it (a smoke gate, not a
# timing assertion).
########################################################################

# HRP TX modulator timing (P3: 64-SYNC PSDU<=127 B >= 1000 pkt/s)
if(UWB_ENABLE_BENCHMARKS OR UWB_DEV_SCOPE STREQUAL "tx")
add_executable(benchmark_hrp_mod ${UWB_BENCH_DIR}/benchmark_hrp_mod.cc)
target_link_libraries(benchmark_hrp_mod
    openuwb_phy_hrp
)
add_test(NAME infra.benchmark_hrp_mod
    COMMAND benchmark_hrp_mod 4 32)
set_tests_properties(infra.benchmark_hrp_mod PROPERTIES
    TIMEOUT 120 LABELS "tier:integration;domain:infra")
endif()

if(UWB_ENABLE_BENCHMARKS)
add_executable(benchmark_energy_gate_formats
    ${UWB_BENCH_DIR}/benchmark_energy_gate_formats.cc
    ${UWB_APPS_DIR}/tools/energy_preamble_detector.cc)
target_include_directories(benchmark_energy_gate_formats
    PRIVATE ${UWB_APPS_DIR}/tools)
target_link_libraries(benchmark_energy_gate_formats
    openuwb_phy_hrp
)

# 2026-11-11 round 2: pure-core resampler benchmark.
add_executable(benchmark_sc16_burst_core
    ${UWB_BENCH_DIR}/benchmark_sc16_burst_core.cc)
target_link_libraries(benchmark_sc16_burst_core openuwb_runtime_rx Threads::Threads)
uwb_simd_apply(benchmark_sc16_burst_core)
target_compile_definitions(benchmark_sc16_burst_core PRIVATE
    "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\"")

# 2026-11-15: fixed-frequency CW cancellation.  The benchmark measures the
# production core (two-pass vs fused, ABBA); the replay driver
# (fixed_tone_cancel_replay) stays in apps/ as an operator tool.
add_executable(benchmark_fixed_tone_cancel
    ${UWB_BENCH_DIR}/benchmark_fixed_tone_cancel.cc)
target_link_libraries(benchmark_fixed_tone_cancel openuwb_runtime_rx Threads::Threads)
uwb_simd_apply(benchmark_fixed_tone_cancel)

# 2026-11-11 round 2: steady-state pipeline benchmark driver.  It includes
# pipeline_bench_setup.h / pipeline_result_json.h from apps/tools/, where they
# live because uwb_uhd_sc16_pipeline_runner.cc uses them too.
add_executable(benchmark_sc16_pipeline_steady
    ${UWB_BENCH_DIR}/benchmark_sc16_pipeline_steady.cc)
target_link_libraries(benchmark_sc16_pipeline_steady openuwb_runtime_rx Threads::Threads)
target_include_directories(benchmark_sc16_pipeline_steady PRIVATE ${UWB_APPS_DIR}/tools)
uwb_simd_apply(benchmark_sc16_pipeline_steady)
target_compile_definitions(benchmark_sc16_pipeline_steady PRIVATE
    "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\"")
if(UWB_HAVE_UHD)
    target_link_libraries(benchmark_sc16_pipeline_steady UHD::UHD)
endif()
endif() # UWB_ENABLE_BENCHMARKS

########################################################################
# Historical benchmark / diagnostic EXPERIMENT rigs (UWB_BUILD_EXPERIMENTS).
########################################################################
if(UWB_BUILD_EXPERIMENTS AND UWB_ENABLE_BENCHMARKS)
    add_executable(benchmark_fullpacket_compare
        ${UWB_BENCH_DIR}/benchmark_fullpacket_compare.cc)
    target_link_libraries(benchmark_fullpacket_compare openuwb_runtime_rx)
    # fullpacket_rx_pipeline.h stays in apps/ (shared with production).
    target_include_directories(benchmark_fullpacket_compare PRIVATE ${UWB_APPS_DIR})

    # Mature RX uses the existing AVX2/FMA FIR and compiler vectorization.
    # Keep the portable executable for same-source, same-library paired
    # measurement.
    add_executable(benchmark_fullpacket_compare_fast_rx
        ${UWB_BENCH_DIR}/benchmark_fullpacket_compare.cc)
    target_link_libraries(benchmark_fullpacket_compare_fast_rx openuwb_runtime_rx)
    target_include_directories(benchmark_fullpacket_compare_fast_rx PRIVATE
        ${UWB_APPS_DIR})
    uwb_simd_apply(benchmark_fullpacket_compare_fast_rx)

    # Isolated generic-ISA CFO replay: diagnostic only, production kernel
    # unchanged.
    add_executable(benchmark_fullpacket_cfo_diag
        ${UWB_BENCH_DIR}/benchmark_fullpacket_cfo_diag.cc)
    target_link_libraries(benchmark_fullpacket_cfo_diag openuwb_runtime_rx)
    target_compile_options(benchmark_fullpacket_cfo_diag PRIVATE -fPIC)

    # Offline-only copy of reconstruction, split by waveform fields for timing.
    add_executable(benchmark_fullpacket_segment_diag
        ${UWB_BENCH_DIR}/benchmark_fullpacket_segment_diag.cc
        ${UWB_BENCH_DIR}/fullpacket_segment_diagnostics.cc)
    target_link_libraries(benchmark_fullpacket_segment_diag openuwb_runtime_rx)
    target_compile_options(benchmark_fullpacket_segment_diag PRIVATE -fPIC)
    add_test(NAME sic.fullpacket_segment_diag
        COMMAND benchmark_fullpacket_segment_diag --self-test)
    set_tests_properties(sic.fullpacket_segment_diag PROPERTIES
        TIMEOUT 60 RUN_SERIAL TRUE LABELS "tier:legacy;domain:sic")

    # Controlled tap-count sweep using the unchanged production discrete
    # backend.
    add_executable(benchmark_discrete_cir_taps
        ${UWB_BENCH_DIR}/benchmark_discrete_cir_taps.cc)
    target_link_libraries(benchmark_discrete_cir_taps openuwb_runtime_rx)
    target_compile_options(benchmark_discrete_cir_taps PRIVATE -fPIC)

    # Unified SIC timing benchmark.
    add_executable(bench_unified_timing
        ${UWB_BENCH_DIR}/bench_unified_timing.cc)
    target_link_libraries(bench_unified_timing openuwb_runtime_rx)
    uwb_simd_apply(bench_unified_timing)

    # Phase-2 operator-level benchmark: one demod/SIC kernel at a time, with a
    # bit-identity gate against the AVX2 reference for every AVX-512 candidate.
    add_executable(bench_demod_sic_kernels
        ${UWB_BENCH_DIR}/bench_demod_sic_kernels.cc)
    target_include_directories(bench_demod_sic_kernels PRIVATE
        ${CMAKE_SOURCE_DIR}/lib/phy/hrp/rx)
    target_link_libraries(bench_demod_sic_kernels openuwb_runtime_rx)
    uwb_simd_apply(bench_demod_sic_kernels)
endif()

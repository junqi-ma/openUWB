# Copyright 2011-2020 Free Software Foundation, Inc.
# SPDX-License-Identifier: GPL-3.0-or-later

########################################################################
# Phase 2+: one static library per domain, with a strictly one-way DAG.
#
#   openuwb_support         Threads, Volk         (baseline ISA, no UHD)
#   openuwb_dsp          -> support
#   openuwb_phy_hrp      -> dsp
#   openuwb_sic          -> phy_hrp
#   openuwb_sensing      -> phy_hrp               (INTERFACE, header-only)
#   openuwb_twr_core     -> support               (protocol & ToF math)
#   openuwb_twr_fake_link -> twr_core             (QA transport, not installed)
#   openuwb_twr_phy      -> twr_core, phy_hrp, dsp
#   openuwb_radio        -> support               (+ PRIVATE UHD when available)
#   openuwb_runtime_core -> radio, support
#   openuwb_runtime_tx   -> runtime_core, phy_hrp, dsp
#   openuwb_runtime_rx   -> runtime_core, phy_hrp, sic, sensing
#   openuwb_runtime_sensing -> runtime_rx, sensing
#
# Nothing outside openuwb_radio may include or link UHD.
########################################################################

add_subdirectory(support)
add_subdirectory(dsp)
add_subdirectory(phy/hrp)
if(UWB_ENABLE_SIC)
    add_subdirectory(sic)
endif()
# sensing is header-only (INTERFACE) and is also referenced by the HRP
# modulator QA, so configure it in every scope at no compile cost.
add_subdirectory(sensing)
if(UWB_ENABLE_TWR)
    add_subdirectory(twr)
endif()
if(UWB_ENABLE_RADIO)
    add_subdirectory(radio)
endif()
if(UWB_ENABLE_RUNTIME OR UWB_ENABLE_TX OR UWB_ENABLE_RADAR)
    add_subdirectory(runtime)
endif()

# Stage 2+: shared lightweight STL PCH prototype for all PIC+SIMD libraries
# (openuwb_support uses baseline ISA without uwb_simd_apply and has only two tiny
# TUs).
if(UWB_ENABLE_PCH)
    set(OPENUWB_LIB_PCH_TU ${CMAKE_CURRENT_BINARY_DIR}/openuwb_lib_pch_proto.cc)
    file(WRITE ${OPENUWB_LIB_PCH_TU}
        "// Shared prototype TU for lib/ STL precompiled headers.\n"
        "static_assert(true, \"lib pch proto carries no code\");\n")
    add_library(uwb_lib_pch_simd STATIC ${OPENUWB_LIB_PCH_TU})
    set_target_properties(uwb_lib_pch_simd PROPERTIES POSITION_INDEPENDENT_CODE ON)
    uwb_simd_apply(uwb_lib_pch_simd)
    target_precompile_headers(uwb_lib_pch_simd PUBLIC ${UWB_STL_PCH_HEADERS})
endif()

foreach(_lib IN ITEMS openuwb_dsp openuwb_phy_hrp
        openuwb_sic openuwb_twr_core openuwb_twr_phy
        openuwb_runtime_tx openuwb_runtime_rx openuwb_runtime_sensing)
    uwb_apply_stl_pch(${_lib})
endforeach()

########################################################################
# Install and export the native libraries.
#
# The exported names drop the `openuwb_` target prefix, so consumers write
# openuwb::support, openuwb::dsp, openuwb::phy_hrp, openuwb::sic,
# openuwb::twr_core, openuwb::twr_phy, openuwb::radio, openuwb::runtime.
#
# A scoped development build (UWB_DEV_SCOPE != all) sets
# CMAKE_SKIP_INSTALL_RULES, so only the export-name bookkeeping below runs.
########################################################################
set_target_properties(openuwb_support PROPERTIES EXPORT_NAME support)
set_target_properties(openuwb_dsp PROPERTIES EXPORT_NAME dsp)
set_target_properties(openuwb_phy_hrp PROPERTIES EXPORT_NAME phy_hrp)
if(TARGET openuwb_sic)
    set_target_properties(openuwb_sic PROPERTIES EXPORT_NAME sic)
endif()
if(TARGET openuwb_sensing)
    set_target_properties(openuwb_sensing PROPERTIES EXPORT_NAME sensing)
endif()
if(TARGET openuwb_twr_core)
    set_target_properties(openuwb_twr_core PROPERTIES EXPORT_NAME twr_core)
endif()
if(TARGET openuwb_twr_phy)
    set_target_properties(openuwb_twr_phy PROPERTIES EXPORT_NAME twr_phy)
endif()
if(TARGET openuwb_radio)
    set_target_properties(openuwb_radio PROPERTIES EXPORT_NAME radio)
endif()
if(TARGET openuwb_runtime_core)
    set_target_properties(openuwb_runtime_core PROPERTIES EXPORT_NAME runtime_core)
endif()
if(TARGET openuwb_runtime_tx)
    set_target_properties(openuwb_runtime_tx PROPERTIES EXPORT_NAME runtime_tx)
endif()
if(TARGET openuwb_runtime_rx)
    set_target_properties(openuwb_runtime_rx PROPERTIES EXPORT_NAME runtime_rx)
endif()
if(TARGET openuwb_runtime_sensing)
    set_target_properties(openuwb_runtime_sensing PROPERTIES EXPORT_NAME runtime_sensing)
endif()

set(_uwb_install_libs
    openuwb_support openuwb_dsp openuwb_phy_hrp)
foreach(_optional_lib IN ITEMS
        openuwb_sic openuwb_twr_core openuwb_twr_phy openuwb_radio
        openuwb_runtime_core openuwb_runtime_tx openuwb_runtime_rx openuwb_runtime_sensing)
    if(TARGET ${_optional_lib})
        list(APPEND _uwb_install_libs ${_optional_lib})
    endif()
endforeach()
install(TARGETS ${_uwb_install_libs}
    EXPORT uwb-export
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
# INTERFACE libraries take no destination.
if(TARGET openuwb_sensing)
    install(TARGETS openuwb_sensing EXPORT uwb-export)
endif()
install(EXPORT uwb-export FILE OpenUWBTargets.cmake NAMESPACE openuwb::
    DESTINATION ${OPENUWB_CMAKE_DIR})

########################################################################
# UHD backend dry-run CLI (Radar Step 11)
#
# Pure-contract printer: includes no UHD header and opens no device. Registered
# in CTest in both build configurations (UHD ON and OFF) when the radar scope
# is configured.
########################################################################
if(UWB_ENABLE_RADAR)
add_executable(uwb_uhd_burst_dry_run radio/uwb_uhd_dry_run.cc)
target_compile_definitions(uwb_uhd_burst_dry_run PRIVATE UWB_NO_UHD_LINK=1)
target_link_libraries(uwb_uhd_burst_dry_run PRIVATE openuwb_support)

add_test(NAME uwb_uhd_burst_dry_run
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
set_tests_properties(uwb_uhd_burst_dry_run PROPERTIES LABELS "radio_tx")

add_test(NAME uwb_uhd_burst_dry_run_rejects_invalid_config
    COMMAND uwb_uhd_burst_dry_run --pri-num 0)
set_tests_properties(uwb_uhd_burst_dry_run_rejects_invalid_config
    PROPERTIES WILL_FAIL TRUE LABELS "radio_tx")
endif()

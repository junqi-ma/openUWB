# runtime: symmetric task-oriented runtime layers over openuwb_runtime_core.
#
#   openuwb_runtime_core    -> openuwb_radio, openuwb_support
#   openuwb_runtime_tx      -> openuwb_runtime_core, openuwb_phy_hrp, openuwb_dsp
#   openuwb_runtime_rx      -> openuwb_runtime_core, openuwb_phy_hrp, openuwb_sic, openuwb_sensing
#   openuwb_runtime_sensing -> openuwb_runtime_rx, openuwb_sensing

add_library(openuwb_runtime_core ${UWB_LIBRARY_TYPE}
    core/uwb_timed_rx_plan.cc
    core/resource_locator.cc
    core/worker_affinity.cc)
target_link_libraries(openuwb_runtime_core PUBLIC
    openuwb_radio openuwb_support)
set_target_properties(openuwb_runtime_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_definitions(openuwb_runtime_core PRIVATE
    "UWB_SOURCE_DATA_DIR=\"${CMAKE_SOURCE_DIR}/data\""
    "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\""
    "UWB_INSTALL_RESOURCE_DIR=\"${CMAKE_INSTALL_PREFIX}/${UWB_DATA_DIR}\"")

if(UWB_ENABLE_TX OR UWB_ENABLE_RADAR)
    add_library(openuwb_runtime_tx ${UWB_LIBRARY_TYPE}
        tx/uwb_tx_frame_source.cc
        tx/uwb_tx_waveform_builder.cc
        tx/uwb_tx_pipeline.cc)
    target_link_libraries(openuwb_runtime_tx PUBLIC
        openuwb_runtime_core openuwb_phy_hrp openuwb_dsp)
    set_target_properties(openuwb_runtime_tx PROPERTIES POSITION_INDEPENDENT_CODE ON)
    uwb_simd_apply(openuwb_runtime_tx)
endif()

if(UWB_ENABLE_RUNTIME)
    set(_uwb_runtime_rx_sources
        rx/uwb_fixed_tone_cancel_source.cc
        rx/scheduled_pipeline.cc
        rx/uwb_cir_sink.cc
        rx/uwb_live_packet_processor.cc
        rx/uwb_preamble_xcorr_acquisition.cc
        rx/uwb_target_lock_core.cc)
    add_library(openuwb_runtime_rx ${UWB_LIBRARY_TYPE} ${_uwb_runtime_rx_sources})
    target_link_libraries(openuwb_runtime_rx PUBLIC
        openuwb_runtime_core openuwb_phy_hrp openuwb_sic openuwb_sensing)
    set_target_properties(openuwb_runtime_rx PROPERTIES POSITION_INDEPENDENT_CODE ON)
    uwb_simd_apply(openuwb_runtime_rx)
    target_compile_definitions(openuwb_runtime_rx PRIVATE
        "UWB_SOURCE_DATA_DIR=\"${CMAKE_SOURCE_DIR}/data\""
        "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\""
        "UWB_INSTALL_RESOURCE_DIR=\"${CMAKE_INSTALL_PREFIX}/${UWB_DATA_DIR}\"")
endif()

if(UWB_ENABLE_RADAR)
    add_library(openuwb_runtime_sensing ${UWB_LIBRARY_TYPE}
        sensing/uwb_bistatic_rx_pipeline.cc
        sensing/uwb_monostatic_echo_pipeline.cc
        sensing/uwb_radar_control.cc)
    target_link_libraries(openuwb_runtime_sensing PUBLIC
        openuwb_runtime_rx openuwb_sensing)
    set_target_properties(openuwb_runtime_sensing PROPERTIES POSITION_INDEPENDENT_CODE ON)
    uwb_simd_apply(openuwb_runtime_sensing)
endif()

# runtime: symmetric task-oriented runtime layers over openuwb_runtime_core.
#
#   openuwb_runtime_core    -> openuwb_radio, openuwb_support
#   openuwb_runtime_tx      -> openuwb_runtime_core, openuwb_phy_hrp, openuwb_dsp
#   openuwb_runtime_rx      -> openuwb_runtime_core, openuwb_phy_hrp, openuwb_sic, openuwb_sensing
#   openuwb_runtime_sensing -> openuwb_runtime_rx, openuwb_sensing

add_library(openuwb_runtime_core ${UWB_LIBRARY_TYPE}
    core/timed_rx_plan.cc
    core/resource_locator.cc
    core/stop_token.cc
    core/worker_affinity.cc)
target_link_libraries(openuwb_runtime_core PUBLIC
    openuwb_radio openuwb_support)
if(NOT TARGET openuwb::runtime_core)
    add_library(openuwb::runtime_core ALIAS openuwb_runtime_core)
endif()
set_target_properties(openuwb_runtime_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_definitions(openuwb_runtime_core PRIVATE
    "UWB_SOURCE_DATA_DIR=\"${CMAKE_SOURCE_DIR}/data\""
    "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\""
    "UWB_INSTALL_RESOURCE_DIR=\"${CMAKE_INSTALL_PREFIX}/${UWB_DATA_DIR}\"")

if(UWB_ENABLE_TX)
    add_library(openuwb_runtime_tx ${UWB_LIBRARY_TYPE}
        tx/frame_source_static.cc
        tx/frame_source_stream.cc
        tx/frame_source_factory.cc
        tx/tx_engine.cc)
    target_link_libraries(openuwb_runtime_tx PUBLIC
        openuwb_runtime_core openuwb_phy_hrp openuwb_dsp)
    if(NOT TARGET openuwb::runtime_tx)
        add_library(openuwb::runtime_tx ALIAS openuwb_runtime_tx)
    endif()
    set_target_properties(openuwb_runtime_tx PROPERTIES POSITION_INDEPENDENT_CODE ON)
    uwb_simd_apply(openuwb_runtime_tx)
endif()

if(UWB_ENABLE_RUNTIME)
    set(_uwb_runtime_rx_sources
        rx/tone_cancel_source.cc
        rx/scheduled_rx_engine.cc
        rx/scheduled_rx_producer.cc
        rx/scheduled_rx_dsp_worker.cc
        rx/scheduled_rx_commit.cc
        rx/window_ring_pool.cc
        rx/replay_rx_stream_source.cc
        rx/cir_sink.cc
        rx/rx_stream_assembly.cc
        rx/rx_worker_pool.cc
        rx/reorder_commit_buffer.cc
        rx/rx_burst_processor.cc
        rx/rx_trace.cc
        rx/timed_uhd_rx_source.cc
        rx/continuous_rx_engine.cc)
    add_library(openuwb_runtime_rx ${UWB_LIBRARY_TYPE} ${_uwb_runtime_rx_sources})
    target_link_libraries(openuwb_runtime_rx PUBLIC
        openuwb_runtime_core openuwb_phy_hrp openuwb_sic openuwb_sensing)
    if(NOT TARGET openuwb::runtime_rx)
        add_library(openuwb::runtime_rx ALIAS openuwb_runtime_rx)
    endif()
    set_target_properties(openuwb_runtime_rx PROPERTIES POSITION_INDEPENDENT_CODE ON)
    uwb_simd_apply(openuwb_runtime_rx)
    target_compile_definitions(openuwb_runtime_rx PRIVATE
        "UWB_SOURCE_DATA_DIR=\"${CMAKE_SOURCE_DIR}/data\""
        "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\""
        "UWB_INSTALL_RESOURCE_DIR=\"${CMAKE_INSTALL_PREFIX}/${UWB_DATA_DIR}\"")
endif()

if(UWB_ENABLE_RADAR)
    add_library(openuwb_runtime_sensing ${UWB_LIBRARY_TYPE}
        sensing/bistatic_radar_engine.cc
        sensing/monostatic_radar_engine.cc
        sensing/monostatic_radar_session.cc
        sensing/radar_control.cc)
    target_link_libraries(openuwb_runtime_sensing PUBLIC
        openuwb_runtime_rx openuwb_sensing)
    if(NOT TARGET openuwb::runtime_sensing)
        add_library(openuwb::runtime_sensing ALIAS openuwb_runtime_sensing)
    endif()
    set_target_properties(openuwb_runtime_sensing PROPERTIES POSITION_INDEPENDENT_CODE ON)
    uwb_simd_apply(openuwb_runtime_sensing)
endif()

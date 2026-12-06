# tx: pure TX waveform builder & burst scheduler (no openuwb_sic / RX runtime).
add_library(openuwb_tx_runtime ${UWB_LIBRARY_TYPE}
    uwb_tx_frame_source.cc
    uwb_tx_waveform_builder.cc
    uwb_tx_pipeline.cc)
target_link_libraries(openuwb_tx_runtime PUBLIC
    openuwb_phy_hrp openuwb_dsp openuwb_radio)
set_target_properties(openuwb_tx_runtime PROPERTIES POSITION_INDEPENDENT_CODE ON)
uwb_simd_apply(openuwb_tx_runtime)
target_compile_definitions(openuwb_tx_runtime PRIVATE
    "UWB_SOURCE_DATA_DIR=\"${CMAKE_SOURCE_DIR}/data\""
    "UWB_TESTDATA_DIR=\"${CMAKE_SOURCE_DIR}/testdata\""
    "UWB_INSTALL_RESOURCE_DIR=\"${CMAKE_INSTALL_PREFIX}/${UWB_DATA_DIR}\"")

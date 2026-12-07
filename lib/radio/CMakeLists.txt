# radio: stream sources and device backends.
set(sources uhd_rx_stream_source.cc file_tx_burst_sink.cc)
if(UWB_HAVE_UHD)
    list(APPEND sources uhd_trx_echo_backend.cc uhd_tx_burst_sink.cc)
endif()
add_library(openuwb_radio ${UWB_LIBRARY_TYPE} ${sources})
target_link_libraries(openuwb_radio PUBLIC openuwb_support)
set_target_properties(openuwb_radio PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(UWB_HAVE_UHD)
    target_link_libraries(openuwb_radio PRIVATE UHD::UHD)
    # Public so consumers including uhd_trx_echo_backend.h / uhd_tx_burst_sink.h see the guard.
    target_compile_definitions(openuwb_radio PUBLIC UWB_HAVE_UHD=1)
endif()

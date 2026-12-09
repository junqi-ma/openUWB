# radio: stream sources and device backends.
# Fake backends are implementation-only QA instruments (their headers stay
# out of the install tree) but their bodies live in openuwb_radio so every QA
# TU that includes the declarations does not recompile the full implementation.
set(sources uhd_rx_stream_source.cc file_tx_burst_sink.cc
            fake_trx_echo_backend.cc fake_tx_burst_sink.cc
            echo_multitx.cc uhd_config.cc)
if(UWB_HAVE_UHD)
    list(APPEND sources uhd_trx_echo_backend.cc uhd_tx_burst_sink.cc
         uhd/uhd_device_session.cc uhd/uhd_tx_async_monitor.cc)
endif()
add_library(openuwb_radio ${UWB_LIBRARY_TYPE} ${sources})
if(NOT TARGET openuwb::radio)
    add_library(openuwb::radio ALIAS openuwb_radio)
endif()
target_link_libraries(openuwb_radio PUBLIC openuwb_support)
set_target_properties(openuwb_radio PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(UWB_HAVE_UHD)
    target_link_libraries(openuwb_radio PRIVATE UHD::UHD)
    # Public so consumers including uhd_trx_echo_backend.h / uhd_tx_burst_sink.h see the guard.
    target_compile_definitions(openuwb_radio PUBLIC UWB_HAVE_UHD=1)
endif()

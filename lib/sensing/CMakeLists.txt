# sensing: monostatic radar CIR / SFD / timing cores.
#
# Regular compiled library (was an INTERFACE header-only package).  Heavy
# implementation bodies live in the .cc units below; internal/ holds the
# private sliding-correlation kernel shared by the SFD and timing scans and is
# never installed.
set(sources
    radar_sfd_core.cc
    radar_timing_core.cc
    radar_cir_estimator.cc
    radar_cir_core.cc)

add_library(openuwb_sensing ${UWB_LIBRARY_TYPE} ${sources})
if(NOT TARGET openuwb::sensing)
    add_library(openuwb::sensing ALIAS openuwb_sensing)
endif()
target_link_libraries(openuwb_sensing PUBLIC openuwb_phy_hrp)
set_target_properties(openuwb_sensing PROPERTIES POSITION_INDEPENDENT_CODE ON)
uwb_simd_apply(openuwb_sensing)

# sic: preamble / discrete-CIR / full-packet SIC cores.
#
# The former 6 flat uwb_*.cc translation units are split by sub-domain.
# Private implementation headers live next to the sources (and under
# internal/); lib/sic is on the private include path so sub-directory TUs can
# write "internal/..." and "common/...".  None of these headers are installed.
set(sources
    common/simd_kernels.cc
    common/linear_algebra.cc
    common/sparse_complex_kernels.cc
    discrete/estimator_shared.cc
    discrete/estimator_ipatov.cc
    discrete/estimator_ridge.cc
    discrete/reconstruct_fir.cc
    discrete/reconstruct_sparse.cc
    parametric/polyphase_delay.cc
    parametric/preamble_estimate.cc
    parametric/preamble_apply.cc
    parametric/fullpacket_apply.cc
    unified/config_and_templates.cc
    unified/empirical_l1.cc
    unified/pipeline.cc)
add_library(openuwb_sic ${UWB_LIBRARY_TYPE} ${sources})
if(NOT TARGET openuwb::sic)
    add_library(openuwb::sic ALIAS openuwb_sic)
endif()
target_link_libraries(openuwb_sic PUBLIC openuwb_phy_hrp)
target_include_directories(openuwb_sic PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(openuwb_sic PROPERTIES POSITION_INDEPENDENT_CODE ON)
uwb_simd_apply(openuwb_sic)

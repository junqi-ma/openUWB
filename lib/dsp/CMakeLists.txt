# dsp: resampler kernels (rational resampler core + transposed kernel) and
# the tone-cancel core.
set(sources
    sliding_energy.cc
    near_unity_resampler.cc
    resampler_1250_998p4.cc
    uwb_cfo_rotator.cc
    uwb_fixed_tone_cancel_core.cc
    resampler_polyphase_common.cc
    resampler_rx_65_48.cc
    resampler_rx_65_32.cc
    resampler_tx_down.cc
    uwb_resampler_transposed.cc
    uwb_sc16_quantize.cc
    vec_ops.cc)
# The AVX-512 kernels live in their own translation units and are built only
# when CMake selected the AVX-512 backend; the rest stays on AVX2/FMA.
if(UWB_SIMD_HAVE_AVX512)
    list(APPEND sources
        uwb_rational_resampler_avx512.cc
        uwb_resampler_transposed_avx512.cc
        simd_kernels_avx512.cc)
endif()
add_library(openuwb_dsp ${UWB_LIBRARY_TYPE} ${sources})
if(NOT TARGET openuwb::dsp)
    add_library(openuwb::dsp ALIAS openuwb_dsp)
endif()
target_link_libraries(openuwb_dsp PUBLIC openuwb_support)
set_target_properties(openuwb_dsp PROPERTIES POSITION_INDEPENDENT_CODE ON)
uwb_simd_apply(openuwb_dsp)

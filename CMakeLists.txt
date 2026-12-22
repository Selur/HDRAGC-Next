cmake_minimum_required(VERSION 3.16)
project(HDRAGC-Next LANGUAGES CXX)

if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT AVISYNTH_INCLUDE_DIR)
    message(FATAL_ERROR "Set -DAVISYNTH_INCLUDE_DIR=<path to AviSynthPlus headers>")
endif()

# Shared algorithm core (API-agnostic)
add_library(hdragc_core STATIC src/core.cpp src/simd/cpu.cpp)
target_include_directories(hdragc_core PUBLIC src)
set_target_properties(hdragc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# SIMD kernels: one source (src/simd/kernels_impl.hpp) compiled once per instruction set, chosen at run time
# (src/simd/cpu.cpp). No FMA contraction: every tier gives the same output as the C kernels.
# The compiler vectorises the loops: use Clang or GCC. On Windows build with -T ClangCL; MSVC works, but does not
# vectorise them.
if(MSVC AND CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    set(CLANG_CL TRUE)
endif()
function(add_kernels tier)
    add_library(kernels_${tier} STATIC src/simd/kernels_${tier}.cpp)
    target_include_directories(kernels_${tier} PRIVATE src)
    set_target_properties(kernels_${tier} PROPERTIES POSITION_INDEPENDENT_CODE ON)
    if(CLANG_CL)
        target_compile_options(kernels_${tier} PRIVATE /clang:-O3 /clang:-ffp-contract=off
            /clang:-fno-math-errno /clang:-fno-trapping-math ${ARGN})
    elseif(NOT MSVC)
        target_compile_options(kernels_${tier} PRIVATE -O3 -ffp-contract=off -fno-math-errno
            -fno-trapping-math -fvisibility=hidden ${ARGN})
    endif()
    target_link_libraries(hdragc_core PUBLIC kernels_${tier})
endfunction()

if(MSVC AND NOT CLANG_CL)
    add_kernels(c)
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_kernels(c -fno-tree-vectorize)
elseif(CLANG_CL)
    add_kernels(c /clang:-fno-vectorize /clang:-fno-slp-vectorize)
else()
    add_kernels(c -fno-vectorize -fno-slp-vectorize)
endif()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
    add_kernels(sse2)
    if(MSVC AND NOT CLANG_CL)
        add_kernels(sse41)
        add_kernels(avx)
        add_kernels(avx2)
        target_compile_options(kernels_avx PRIVATE /arch:AVX)
        target_compile_options(kernels_avx2 PRIVATE /arch:AVX2)
    else()
        add_kernels(sse41 -msse4.1)
        add_kernels(avx -mavx)
        add_kernels(avx2 -mavx2)
    endif()
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    add_kernels(neon)
endif()

# Every tier of this CPU against the C kernels on random data (ctest)
enable_testing()
add_executable(kernel_test test/kernel_test.cpp)
target_link_libraries(kernel_test PRIVATE hdragc_core)
add_test(NAME kernels COMMAND kernel_test)

# ONE dual-interface plugin: hdragc_next.dll / hdragc_next.so
# exports AvisynthPluginInit2/3 AND VapourSynthPluginInit2
add_library(hdragc_dual SHARED
    src/avisynth.cpp
    src/vs.cpp)
target_include_directories(hdragc_dual PRIVATE ${AVISYNTH_INCLUDE_DIR} include/vs)
target_link_libraries(hdragc_dual PRIVATE hdragc_core)
set_target_properties(hdragc_dual PROPERTIES PREFIX "" OUTPUT_NAME "hdragc_next")

# Test input plugin (raw YV12 reader; test-only, not distributed)
add_library(rawsrc SHARED src/rawsrc.cpp)
target_include_directories(rawsrc PRIVATE ${AVISYNTH_INCLUDE_DIR})
set_target_properties(rawsrc PROPERTIES PREFIX "")

# Static C/C++ runtime on MSVC: no vcruntime140.dll / msvcp140.dll dependency.
if(MSVC)
    set_target_properties(hdragc_dual rawsrc PROPERTIES
        MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

# Optimization (GCC/Clang only; MSVC uses its own Release flags). No instruction set here: the kernels bring theirs,
# so the plugin also runs on CPUs without AVX2.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND NOT MSVC)
    foreach(tgt hdragc_core hdragc_dual rawsrc)
        target_compile_options(${tgt} PRIVATE -O3 -ffp-contract=off)
    endforeach()
elseif(CLANG_CL)
    target_compile_options(hdragc_core PRIVATE /clang:-ffp-contract=off)
endif()

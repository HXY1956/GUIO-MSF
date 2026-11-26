cmake_minimum_required(VERSION 3.10)
project(GVIO LANGUAGES CXX)

if(MSVC)
    set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "/O2 /Ob2 /Oi /Ot /fp:fast /arch:AVX2 /DNDEBUG /Zi")
endif()

option(USE_AVX2 "Use AVX2 instruction set" ON)

if(USE_AVX2)
    if(MSVC)
        add_compile_options(
            $<$<COMPILE_LANGUAGE:CXX>:/arch:AVX2>
        )
        add_compile_options(
            $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=/arch:AVX2>
        )
        add_compile_definitions(__AVX2__)
        
    elseif(CMAKE_COMPILER_IS_GNUCC OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        add_compile_options(
            $<$<COMPILE_LANGUAGE:CXX>:-mavx2 -mfma>
        )
        add_compile_options(
            $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-mavx2,-mfma>
        )
        add_compile_definitions(__AVX2__)
    endif()
endif()

if(MSVC)
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:/MP>)
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:/bigobj>)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# set(Third_Eigen_ROOT "D:/TeamCode/third-party/eigen-3.4.0")
set(Third_Ceres_ROOT "D:/TeamCode/third-party/ceres")
set(Third_Zlib_ROOT "D:/TeamCode/third-party/zlib/zlib-1.2.11/vs19")
set(PCL_DIR "D:/TeamCode/third-party/PCL2022/cmake")

find_package(PCL REQUIRED)
find_package(OpenBLAS64 REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread filesystem)
find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(glfw3 REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)
find_package(OpenVINO REQUIRED)

option(VIS_WITH_CUDA "Build the CUDA (cv::cuda) vision front-end" OFF)

if(VIS_WITH_CUDA)
    if(TARGET opencv_cudaimgproc AND TARGET opencv_cudaoptflow AND
       TARGET opencv_cudafeatures2d AND TARGET opencv_cudaarithm)
        enable_language(CUDA)
        find_package(CUDAToolkit REQUIRED)
        message(STATUS "VIS: CUDA front-end enabled (OpenCV CUDA modules found)")
    else()
        message(STATUS "VIS: OpenCV has no CUDA modules -> CUDA front-end disabled")
        set(VIS_WITH_CUDA OFF)
    endif()
endif()

add_definitions(-DEIGEN_USE_BLAS)
add_definitions(-DEIGEN_NO_DEBUG)

pkg_check_modules(GSTREAMER REQUIRED gstreamer-1.0)
pkg_check_modules(GSTREAMER_APP REQUIRED gstreamer-app-1.0)
pkg_check_modules(GSTREAMER_VIDEO REQUIRED gstreamer-video-1.0)

set(SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src)
add_subdirectory(${SRC_DIR}/LibBASE)
add_subdirectory(${SRC_DIR}/LibIMU)
add_subdirectory(${SRC_DIR}/LibPG)
add_subdirectory(${SRC_DIR}/LibVIS)
add_subdirectory(${SRC_DIR}/LibGNSS)
add_subdirectory(${SRC_DIR}/LibUWB)
add_subdirectory(${SRC_DIR}/LibLIDAR)
add_subdirectory(${SRC_DIR}/LibQT)
add_subdirectory(${SRC_DIR}/LibMSF)
add_subdirectory(${SRC_DIR}/LibFGO)
add_subdirectory(${SRC_DIR}/LibPICK)

# --- MSVC precompiled-header memory limit ------------------------------------
# The PCHs of the vision-related projects are large (LibVIS ~354 MB,
# LibQT ~265 MB, LibFGO ~206 MB, LibMSF ~161 MB).  MSVC's default internal
# memory limit can be exceeded while creating or using them, which surfaces as
#   C1076: compiler limit: internal heap limit reached
#   C3859: failed to create virtual memory for PCH
# /Zm raises that limit (the default is machine dependent) and is the fix MSVC
# documents for both errors.  The same value has to be used by the PCH creation
# and by every compilation that uses it, hence it is set per target.
# The five targets below are the ones whose PCH is invalidated whenever
# VIS_WITH_CUDA is toggled: LibVIS defines the switch and the other four
# inherit it through their PUBLIC link to LibVIS.  Raise the value (e.g.
# /Zm2000) or extend the list if the same error shows up elsewhere.
if(MSVC)
    foreach(_vis_pch_target LibVIS LibQT LibFGO LibMSF LibPICK)
        if(TARGET ${_vis_pch_target})
            target_compile_options(${_vis_pch_target} PRIVATE
                $<$<COMPILE_LANGUAGE:CXX>:/Zm1000>)
        endif()
    endforeach()
endif()

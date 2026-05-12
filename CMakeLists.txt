cmake_minimum_required(VERSION 3.16)

# Project name
project(AET_EMERGENCY_REVERSE VERSION 1.0.0 LANGUAGES C CXX)

# Set C++ standard
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

# Platform selection (NVIDIA_ORIN, HORIZON_J5, QUALCOMM_SA8775P)
if(NOT DEFINED PLATFORM)
    set(PLATFORM NVIDIA_ORIN CACHE STRING "Target platform")
endif()

message(STATUS "Building AET for platform: ${PLATFORM}")

# Platform-specific configurations
if(PLATFORM STREQUAL "NVIDIA_ORIN")
    add_compile_definitions(PLATFORM_NVIDIA_ORIN)
    set(CMAKE_SYSTEM_PROCESSOR aarch64)
    # NVIDIA-specific flags
    add_compile_options(-march=armv8-a+crc+fp+simd)
    # CUDA support
    find_package(CUDA REQUIRED)
    if(CUDA_FOUND)
        message(STATUS "CUDA found: ${CUDA_VERSION}")
        enable_language(CUDA)
    endif()
    
elseif(PLATFORM STREQUAL "HORIZON_J5")
    add_compile_definitions(PLATFORM_HORIZON_J5)
    set(CMAKE_SYSTEM_PROCESSOR aarch64)
    # Horizon-specific flags
    add_compile_options(-march=armv8-a)
    # BPU support
    set(HORIZON_BPU_SDK_PATH "/opt/horizon/bpu" CACHE PATH "Horizon BPU SDK path")
    
elseif(PLATFORM STREQUAL "QUALCOMM_SA8775P")
    add_compile_definitions(PLATFORM_QUALCOMM_SA8775P)
    set(CMAKE_SYSTEM_PROCESSOR aarch64)
    # Qualcomm-specific flags
    add_compile_options(-march=armv8-a)
    # Hexagon DSP support
    set(QUALCOMM_HEXAGON_SDK_PATH "/opt/qualcomm/hexagon" CACHE PATH "Qualcomm Hexagon SDK path")
    
else()
    message(FATAL_ERROR "Unsupported platform: ${PLATFORM}")
endif()

# Compiler warnings
add_compile_options(-Wall -Wextra -Wpedantic)
add_compile_options(-Wno-unused-parameter)

# Optimization flags
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    add_compile_options(-O3 -DNDEBUG)
    add_compile_options(-ffast-math)
elseif(CMAKE_BUILD_TYPE STREQUAL "Debug")
    add_compile_options(-O0 -g3)
    add_compile_options(-fsanitize=address -fsanitize=undefined)
endif()

# Include directories
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/aet_core
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
)

# Source files - Core algorithms (platform-independent)
set(AET_CORE_SOURCES
    aet_core/aet_core.c
    # TODO: Add perception sources
    # aet_core/perception/bev_fusion.c
    # aet_core/perception/kalman_filter.c
    # TODO: Add planning sources
    # aet_core/planning/mpc_planner.c
    # aet_core/planning/quintic_poly.c
    # TODO: Add decision sources
    # aet_core/decision/aet_controller.c
    # aet_core/decision/risk_assessment.c
    # TODO: Add control sources
    # aet_core/control/longitudinal.c
    # aet_core/control/lateral.c
)

# Platform-specific HAL sources
if(PLATFORM STREQUAL "NVIDIA_ORIN")
    set(HAL_SOURCES
        hal/nvidia_orin/hal_nvidia.c
        # TODO: Add CUDA kernels
        # hal/nvidia_orin/cuda_kernels/perception.cu
        # hal/nvidia_orin/cuda_kernels/planning.cu
    )
    
elseif(PLATFORM STREQUAL "HORIZON_J5")
    set(HAL_SOURCES
        hal/horizon_j5/hal_horizon.c
        # TODO: Add BPU model loading
        # hal/horizon_j5/bpu_models/model_loader.c
    )
    
elseif(PLATFORM STREQUAL "QUALCOMM_SA8775P")
    set(HAL_SOURCES
        hal/qualcomm_sa8775p/hal_qualcomm.c
        # TODO: Add Hexagon DSP code
        # hal/qualcomm_sa8775p/hexagon_dsp/control.c
    )
endif()

# Create shared library
add_library(aet_core SHARED ${AET_CORE_SOURCES} ${HAL_SOURCES})

# Link libraries
if(PLATFORM STREQUAL "NVIDIA_ORIN")
    target_link_libraries(aet_core
        ${CUDA_LIBRARIES}
        nvinfer
        nvinfer_plugin
        nvonnxparser
    )
    
elseif(PLATFORM STREQUAL "HORIZON_J5")
    target_link_libraries(aet_core
        # Horizon BPU runtime
        hbdk
        hbrt
    )
    
elseif(PLATFORM STREQUAL "QUALCOMM_SA8775P")
    target_link_libraries(aet_core
        # Qualcomm SNPE
        SNPE
        hexagonnn
    )
endif()

# Install targets
install(TARGETS aet_core
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
)

# Install headers
install(DIRECTORY aet_core/ hal/
    DESTINATION include/aet
    FILES_MATCHING PATTERN "*.h"
)

message(STATUS "AET Emergency Reverse System configured for ${PLATFORM}")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "Install prefix: ${CMAKE_INSTALL_PREFIX}")

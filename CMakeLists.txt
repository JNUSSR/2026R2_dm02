cmake_minimum_required(VERSION 3.22)

set(ROBOT_COMM_PROTOCOL "IBUS" CACHE STRING "UART7 protocol: IBUS or MAVLINK")
set_property(CACHE ROBOT_COMM_PROTOCOL PROPERTY STRINGS IBUS MAVLINK)
if(NOT ROBOT_COMM_PROTOCOL MATCHES "^(IBUS|MAVLINK)$")
    message(FATAL_ERROR "ROBOT_COMM_PROTOCOL must be IBUS or MAVLINK")
endif()

set(MATLAB_ROOT "" CACHE PATH "MATLAB installation root for the XCP External Mode runtime")
set(EXT_IMU_GENERATED_DIR "" CACHE PATH "Directory containing EXT_IMU_Test generated C++ files")

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME dm02_test)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C and C++ languages
enable_language(C CXX ASM)

# Collect User layer sources and include directories automatically
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/User_File/*.c
    ${CMAKE_SOURCE_DIR}/User_File/*.cpp
)

if((MATLAB_ROOT AND NOT EXT_IMU_GENERATED_DIR) OR
   (EXT_IMU_GENERATED_DIR AND NOT MATLAB_ROOT))
    message(FATAL_ERROR "Set both MATLAB_ROOT and EXT_IMU_GENERATED_DIR to enable XCP External Mode")
endif()

if(MATLAB_ROOT AND EXT_IMU_GENERATED_DIR)
    set(XCP_ROOT "${MATLAB_ROOT}/toolbox/coder/xcp/src/target")
    set(XCP_INCLUDE_DIRS
        "${MATLAB_ROOT}/extern/include"
        "${MATLAB_ROOT}/simulink/include"
        "${MATLAB_ROOT}/rtw/c/src"
        "${MATLAB_ROOT}/rtw/c/src/ext_mode/common"
        "${MATLAB_ROOT}/rtw/c/ert"
        "${XCP_ROOT}/server/include"
        "${XCP_ROOT}/server/common"
        "${XCP_ROOT}/server/protocol/src"
        "${XCP_ROOT}/server/protocol/include"
        "${XCP_ROOT}/server/transport/include"
        "${XCP_ROOT}/server/transport/src"
        "${XCP_ROOT}/server/platform/include"
        "${XCP_ROOT}/server/platform/default"
        "${XCP_ROOT}/ext_mode/include"
        "${XCP_ROOT}/ext_mode/src"
        "${MATLAB_ROOT}/toolbox/coder/rtiostream/src"
    )
    set(XCP_SOURCES
        "${XCP_ROOT}/ext_mode/src/xcp_ext_mode.c"
        "${XCP_ROOT}/ext_mode/src/xcp_ext_common.c"
        "${XCP_ROOT}/ext_mode/src/xcp_ext_classic_trigger.c"
        "${XCP_ROOT}/server/protocol/src/xcp.c"
        "${XCP_ROOT}/server/protocol/src/xcp_standard.c"
        "${XCP_ROOT}/server/protocol/src/xcp_daq.c"
        "${XCP_ROOT}/server/protocol/src/xcp_calibration.c"
        "${XCP_ROOT}/server/transport/src/xcp_fifo.c"
        "${XCP_ROOT}/server/transport/src/xcp_transport.c"
        "${XCP_ROOT}/server/platform/default/xcp_mem_default.c"
        "${XCP_ROOT}/server/platform/default/xcp_drv_rtiostream.c"
        "${XCP_ROOT}/server/common/xcp_utils.c"
        "${XCP_ROOT}/server/transport/src/xcp_frame_serial.c"
        "${XCP_ROOT}/ext_mode/src/xcp_ext_param_default_serial.c"
    )
    foreach(XCP_SOURCE IN LISTS XCP_SOURCES)
        if(NOT EXISTS "${XCP_SOURCE}")
            message(FATAL_ERROR "Missing MATLAB XCP runtime source: ${XCP_SOURCE}")
        endif()
    endforeach()
    foreach(MODEL_FILE EXT_IMU_Test.cpp EXT_IMU_Test.h EXT_IMU_Test_private.h
                       EXT_IMU_Test_types.h rtwtypes.h ext_mode_types.h
                       multiword_types.h)
        if(NOT EXISTS "${EXT_IMU_GENERATED_DIR}/${MODEL_FILE}")
            message(FATAL_ERROR "Missing generated model file: ${EXT_IMU_GENERATED_DIR}/${MODEL_FILE}")
        endif()
    endforeach()
    file(GLOB EXT_IMU_MODEL_SOURCES CONFIGURE_DEPENDS
        "${EXT_IMU_GENERATED_DIR}/*.c"
        "${EXT_IMU_GENERATED_DIR}/*.cpp"
    )
    list(FILTER EXT_IMU_MODEL_SOURCES EXCLUDE REGEX "/ert_main\\.(c|cpp)$")
    list(APPEND USER_SOURCES
        ${EXT_IMU_MODEL_SOURCES}
        "${CMAKE_SOURCE_DIR}/User_File/4_Task/ExternalMode/external_mode_task.cpp"
        "${CMAKE_SOURCE_DIR}/User_File/4_Task/ExternalMode/xcp_platform_custom.cpp"
        "${CMAKE_SOURCE_DIR}/User_File/4_Task/ExternalMode/xcp_rtiostream_uart10.cpp"
        ${XCP_SOURCES}
    )
else()
    list(REMOVE_ITEM USER_SOURCES
        "${CMAKE_SOURCE_DIR}/User_File/4_Task/ExternalMode/external_mode_task.cpp"
        "${CMAKE_SOURCE_DIR}/User_File/4_Task/ExternalMode/xcp_platform_custom.cpp"
        "${CMAKE_SOURCE_DIR}/User_File/4_Task/ExternalMode/xcp_rtiostream_uart10.cpp"
    )
endif()

file(GLOB_RECURSE USER_HEADERS CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/User_File/*.h
    ${CMAKE_SOURCE_DIR}/User_File/*.hpp
) 

set(USER_INCLUDE_DIRS)
foreach(USER_HEADER ${USER_HEADERS})
    get_filename_component(USER_INCLUDE_DIR ${USER_HEADER} DIRECTORY)
    list(APPEND USER_INCLUDE_DIRS ${USER_INCLUDE_DIR})
endforeach()

# Project headers commonly use paths relative to User_File (e.g. 1_Middleware/...)
list(APPEND USER_INCLUDE_DIRS ${CMAKE_SOURCE_DIR}/User_File)
if(MATLAB_ROOT AND EXT_IMU_GENERATED_DIR)
    list(APPEND USER_INCLUDE_DIRS ${EXT_IMU_GENERATED_DIR} ${XCP_INCLUDE_DIRS})
endif()

list(REMOVE_DUPLICATES USER_INCLUDE_DIRS)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Keep custom include path outside generated files so CubeMX regeneration is safe.
target_include_directories(stm32cubemx INTERFACE
    ${CMAKE_SOURCE_DIR}/User_File
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${USER_SOURCES}
)

# Force FreeRTOS & main C file to be compiled as C++
set_source_files_properties(
    ${CMAKE_SOURCE_DIR}/Core/Src/freertos.c
    ${CMAKE_SOURCE_DIR}/Core/Src/main.c
    PROPERTIES LANGUAGE CXX
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${USER_INCLUDE_DIRS}
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ROBOT_COMM_PROTOCOL_${ROBOT_COMM_PROTOCOL}=1
    XCP_CUSTOM_PLATFORM=1
)
if(MATLAB_ROOT AND EXT_IMU_GENERATED_DIR)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        EXT_IMU_TEST_MODEL_ENABLED=1
        MODEL=EXT_IMU_Test NUMST=1 NCSTATES=0 HAVESTDIO
        CLASSIC_INTERFACE=0 ALLOCATIONFCN=0 TERMFCN=1 ONESTEPFCN=1
        MAT_FILE=0 MULTI_INSTANCE_CODE=1 EXT_MODE=1 INTEGER_CODE=0 MT=0
        XCP_DAQ_SUPPORT XCP_CALIBRATION_SUPPORT XCP_TIMESTAMP_SUPPORT
        XCP_TIMESTAMP_BASED_ON_SIMULATION_TIME XCP_SET_MTA_SUPPORT
        EXTMODE_XCP_TRIGGER_SUPPORT
        INTERNAL_XCP_MEM_BLOCK_1_SIZE=128 INTERNAL_XCP_MEM_BLOCK_1_NUMBER=1
        INTERNAL_XCP_MEM_BLOCK_2_SIZE=168 INTERNAL_XCP_MEM_BLOCK_2_NUMBER=4
        INTERNAL_XCP_MEM_BLOCK_3_SIZE=24 INTERNAL_XCP_MEM_BLOCK_3_NUMBER=4
        INTERNAL_XCP_MEM_RESERVED_POOLS_TOTAL_SIZE=1270
        INTERNAL_XCP_MEM_RESERVED_POOLS_NUMBER=5
        XCP_MEM_DAQ_RESERVED_POOL_BLOCKS_NUMBER=3
        XCP_MEM_DAQ_RESERVED_POOLS_NUMBER=1 XCP_MIN_EVENT_NO_RESERVED_POOL=1
        XCP_MAX_CTO_SIZE=255 XCP_MAX_DTO_SIZE=65532 XCP_MAX_ODT_ENTRY_SIZE=255
        EXTMODE_STATIC EXTMODE_STATIC_SIZE=1000000 ON_TARGET_WAIT_FOR_START=0
        TID01EQ=0
    )
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Enable floating-point formatting for printf with newlib-nano.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

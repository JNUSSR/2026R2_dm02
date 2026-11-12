cmake_minimum_required(VERSION 3.22)
project(communication_tests LANGUAGES CXX)
enable_testing()
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
add_executable(communication_tests
    communication_tests.cpp
    ${REPO_ROOT}/User_File/5_Protocol/IBus/ibus.cpp
    ${REPO_ROOT}/User_File/2_Device/Remote/IBus/ibus_uart.cpp
    ${REPO_ROOT}/User_File/1_Middleware/Driver/UART/drv_uart.cpp
)
target_include_directories(communication_tests PRIVATE
    stubs ${REPO_ROOT}/User_File)
target_compile_definitions(communication_tests PRIVATE ROBOT_COMM_PROTOCOL_IBUS=1)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(communication_tests PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
endif()
if(MINGW)
    # Avoid picking incompatible MinGW runtime DLLs from another tool's PATH.
    target_link_options(communication_tests PRIVATE -static)
endif()
add_test(NAME communication_tests COMMAND communication_tests)
set_tests_properties(communication_tests PROPERTIES TIMEOUT 15)

add_executable(chassis_tests
    chassis_tests.cpp
    ${REPO_ROOT}/User_File/3_Module/Chassis/ibus_chassis_control.cpp
    ${REPO_ROOT}/User_File/3_Module/Chassis/swerve_runtime.cpp
    ${REPO_ROOT}/User_File/3_Module/Chassis/swerve_codegen/SwerveControlCodeGen_steer_corrected.cpp
    ${REPO_ROOT}/User_File/3_Module/Chassis/swerve_codegen/SwerveControlCodeGen_steer_corrected_data.cpp
    ${REPO_ROOT}/User_File/3_Module/Chassis/swerve_codegen/rt_nonfinite.cpp
    ${REPO_ROOT}/User_File/3_Module/Chassis/swerve_codegen/rtGetInf.cpp
    ${REPO_ROOT}/User_File/3_Module/Chassis/swerve_codegen/rtGetNaN.cpp
)
target_include_directories(chassis_tests PRIVATE ${REPO_ROOT}/User_File)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(chassis_tests PRIVATE -Wall -Wextra)
endif()
if(MINGW)
    target_link_options(chassis_tests PRIVATE -static)
endif()
add_test(NAME chassis_tests COMMAND chassis_tests)
set_tests_properties(chassis_tests PROPERTIES TIMEOUT 15)

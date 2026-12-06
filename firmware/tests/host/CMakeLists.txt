# Host unit tests for the firmware's portable C code (protocol and kinematics).
# Runs on Linux, macOS and Windows with any C99 compiler:
#   cmake -S firmware/tests/host -B build/host-tests
#   cmake --build build/host-tests
#   ctest --test-dir build/host-tests --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(amazing_hand_fw_host_tests C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(FW_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../../src)

add_executable(fw_host_tests
	test_main.c
	${FW_SRC}/feetech.c
	${FW_SRC}/hand_core.c
)
target_include_directories(fw_host_tests PRIVATE ${FW_SRC})
if(MSVC)
	target_compile_options(fw_host_tests PRIVATE /W3 /WX)
	target_compile_definitions(fw_host_tests PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
	target_compile_options(fw_host_tests PRIVATE -Wall -Wextra -Werror -Wshadow)
	target_link_libraries(fw_host_tests PRIVATE m)
endif()

enable_testing()
add_test(NAME fw_host_tests COMMAND fw_host_tests)

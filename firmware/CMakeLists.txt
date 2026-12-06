# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(amazing_hand_fw C)

target_sources(app PRIVATE
	src/main.c
	src/feetech.c
	src/hand_core.c
	src/hand.c
	src/servo_bus.c
	src/shell_cmds.c
)

# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(bsim_test_conn_establish)

target_sources(app PRIVATE
  src/main.c
  src/gatt_sink.c
  src/split.c
  src/dut.c
  src/host.c
)

zephyr_include_directories(
  ${BSIM_COMPONENTS_PATH}/libUtilv1/src/
  ${BSIM_COMPONENTS_PATH}/libPhyComv1/src/
)

# Lets the host override its CONNECT_IND transmit window (shared/lll/lll_common.c).
zephyr_compile_definitions(LLL_TEST_CONN_IND_HOOKS)

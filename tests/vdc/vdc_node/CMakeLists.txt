# SPDX-License-Identifier: Apache-2.0
#
# ztest suite of the VDC application core (src/vdc/vdc_node.cpp): readiness,
# wheel command and drive status against a second Cyphal node on an
# in-memory CAN bus; the e-bike with the simulated rider and display.
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(unimoc_test_vdc_node)

# The UNIMOC module (CONFIG_UNIMOC) declares the library targets.
set(UNIMOC_ROOT ${ZEPHYR_UNIMOC_MODULE_DIR})

target_sources(app PRIVATE
  src/main.cpp
  ${UNIMOC_ROOT}/src/vdc/vdc_node.cpp
  ${UNIMOC_ROOT}/src/vdc/ebike_registers.cpp
  ${UNIMOC_ROOT}/src/ebike/ebike_control.cpp
  ${UNIMOC_ROOT}/hardware/zephyr_sim/ebike_io.cpp)
target_include_directories(app PRIVATE
  ${UNIMOC_ROOT}/src/vdc
  ${UNIMOC_ROOT}/src/ebike
  ${UNIMOC_ROOT}/hardware/zephyr_sim
  ${UNIMOC_ROOT}/tests/common)
target_link_libraries(app PRIVATE unimoc_lib)

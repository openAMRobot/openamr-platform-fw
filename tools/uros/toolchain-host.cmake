# SPDX-License-Identifier: MIT
# Host (Linux) build of libmicroros for the SIL node: same colcon.meta and
# pins as the board, native compiler, custom transport.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_C_COMPILER cc)
set(CMAKE_CXX_COMPILER c++)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_C_FLAGS_INIT "-O2 -g")
set(CMAKE_CXX_FLAGS_INIT "-O2 -g")

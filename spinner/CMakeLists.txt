#-------------------------------------------------------------------------------
# Spinner
#
# Copyright (c) 2021 Teslabs Engineering S.L.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.13.1)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(spinner LANGUAGES C VERSION 1.0.0)

if(BOARD STREQUAL "b_g431b_esc1")
  message(FATAL_ERROR
    "Spinner motor control is not supported on b_g431b_esc1: current sensing and PWM safety need board-specific support.")
endif()

#-------------------------------------------------------------------------------
# Options

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#-------------------------------------------------------------------------------
# Application

target_sources(app PRIVATE main.c)

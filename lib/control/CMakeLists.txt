# Copyright (c) 2021 Teslabs Engineering S.L.
# SPDX-License-Identifier: Apache-2.0

if(CONFIG_SPINNER_CLOOP)
  zephyr_library()
  zephyr_library_sources(cloop.c)
  zephyr_library_sources_ifdef(CONFIG_SPINNER_CLOOP_SHELL cloop_shell.c)
  if(CONFIG_SPINNER_CLOOP_TURN_PULSE)
    zephyr_library_sources(turn_pulse.c)
    zephyr_library_sources_ifdef(CONFIG_SPINNER_CLOOP_SHELL turn_pulse_shell.c)
  endif()
endif()


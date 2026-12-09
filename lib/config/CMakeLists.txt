# SPDX-License-Identifier: Apache-2.0

if(CONFIG_SPINNER_CONFIG)
  zephyr_library()
  zephyr_library_sources(config.c)
  zephyr_library_sources_ifdef(CONFIG_SPINNER_CONFIG_SHELL config_shell.c)
endif()

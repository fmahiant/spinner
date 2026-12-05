# Copyright (c) 2021 Teslabs Engineering S.L.
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources_ifdef(CONFIG_SPINNER_FEEDBACK_HALLS_STM32 halls_stm32.c)

zephyr_library_sources_ifdef(CONFIG_SPINNER_FEEDBACK_FLUX_OBSERVER flux_observer.c)
zephyr_library_sources_ifdef(CONFIG_SPINNER_FEEDBACK_AS5600 as5600_feedback.c)
zephyr_library_sources_ifdef(CONFIG_SPINNER_FEEDBACK_ANALOG_ENCODER analog_encoder_feedback.c)

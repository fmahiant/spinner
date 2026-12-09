/**
 * @file
 *
 * STM32 Timer Utilities.
 *
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _SPINNER_LIB_UTILS_STM32_TIM_H_
#define _SPINNER_LIB_UTILS_STM32_TIM_H_

#include <stdbool.h>

#include <zephyr/drivers/clock_control/stm32_clock_control.h>

/**
 * @defgroup spinner_utils_stm32_tim STM32 Timer Utilities
 * @ingroup spinner_lib_utils
 * @{
 */

/**
 * Obtain timer clock speed.
 *
 * @param[in] pclken Timer clock control subsystem.
 * @param[out] tim_clk Where computed timer clock will be stored.
 *
 * @return 0 on success, error code otherwise.
 */
int stm32_tim_clk_get(const struct stm32_pclken *pclken, uint32_t *tim_clk);

/**
 * @brief Take ownership of a timer shared by several drivers.
 *
 * Several feedback drivers may use the same timer (e.g. Halls or an encoder
 * on the same connector), one at a time. A driver claims the timer before
 * using it: if another driver (or nobody) used it last, the driver must
 * configure it again.
 *
 * @param timer Timer base address.
 * @param owner Claiming driver instance.
 *
 * @retval true @p owner already owned the timer (configuration kept).
 * @retval false Ownership changed: the timer must be configured.
 */
bool stm32_tim_claim(const void *timer, const void *owner);

/** @} */

#endif /* _SPINNER_LIB_UTILS_STM32_TIM_H_ */

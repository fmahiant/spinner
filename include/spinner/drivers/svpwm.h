/**
 * @file
 *
 * SV-PWM API.
 *
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _SPINNER_DRIVERS_SVPWM_H_
#define _SPINNER_DRIVERS_SVPWM_H_

#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zephyr/types.h>

/**
 * @defgroup spinner_drivers_svpwm SV-PWM API
 * @ingroup spinner_drivers
 * @{
 */

/**
 * @name Fault flags (svpwm_get_faults())
 * @{
 */
/** Outputs disabled by hardware (break), until the next svpwm_start(). */
#define SVPWM_FAULT_OUTPUTS_OFF BIT(0)
/** Break input 1 was active. */
#define SVPWM_FAULT_BREAK BIT(1)
/** Break input 2 was active. */
#define SVPWM_FAULT_BREAK2 BIT(2)
/** @} */

/** @cond INTERNAL_HIDDEN */

struct svpwm_driver_api {
	void (*start)(const struct device *dev);
	void (*stop)(const struct device *dev);
	void (*set_phase_voltages)(const struct device *dev, float v_alpha,
				   float v_beta);
	uint32_t (*get_faults)(const struct device *dev);
};

/** @endcond */

/**
 * @brief Start the SV-PWM controller.
 *
 * @note Current sampling device must be started prior to SV-PWM, since SV-PWM
 * is the responsible to trigger current sampling measurements.
 *
 * @param[in] dev SV-PWM device.
 */
static inline void svpwm_start(const struct device *dev)
{
	const struct svpwm_driver_api *api = dev->api;

	api->start(dev);
}

/**
 * @brief Stop the SV-PWM controller.
 *
 * @param[in] dev SV-PWM device.
 */
static inline void svpwm_stop(const struct device *dev)
{
	const struct svpwm_driver_api *api = dev->api;

	api->stop(dev);
}

/**
 * @brief Set phase voltages.
 *
 * @param[in] dev SV-PWM device.
 * @param[in] v_alpha Alpha voltage.
 * @param[in] v_beta Beta voltage.
 */
static inline void svpwm_set_phase_voltages(const struct device *dev,
					    float v_alpha, float v_beta)
{
	const struct svpwm_driver_api *api = dev->api;

	api->set_phase_voltages(dev, v_alpha, v_beta);
}

/**
 * @brief Get hardware faults since svpwm_start().
 *
 * A power stage protection (over-current, under-voltage, thermal...) wired
 * to a break input turns the outputs off by hardware: the motor gets no
 * voltage, whatever is commanded, until the next svpwm_start().
 *
 * @note Cheap enough to call on every regulation cycle.
 *
 * @param[in] dev SV-PWM device.
 *
 * @return 0 while the outputs are enabled, else SVPWM_FAULT_* flags
 * (SVPWM_FAULT_OUTPUTS_OFF and the break input(s) that were active).
 */
static inline uint32_t svpwm_get_faults(const struct device *dev)
{
	const struct svpwm_driver_api *api = dev->api;

	if (api->get_faults == NULL) {
		return 0U;
	}

	return api->get_faults(dev);
}

/** @} */

#endif /* _SPINNER_DRIVERS_SVPWM_H_ */

/**
 * @file
 *
 * Feedback API.
 *
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _SPINNER_DRIVERS_FEEDBACK_H_
#define _SPINNER_DRIVERS_FEEDBACK_H_

#include <errno.h>
#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/types.h>

/**
 * @defgroup spinner_drivers_feedback Feedback API
 * @ingroup spinner_drivers
 * @{
 */

/**
 * @brief Feedback inputs, provided on every regulation cycle.
 *
 * All values use the normalized units of the current loop: currents are
 * fractions of the current sampling full scale, voltages are fractions of the
 * DC bus voltage as given to svpwm_set_phase_voltages().
 */
struct feedback_input {
	/** Measured alpha current. */
	float i_alpha;
	/** Measured beta current. */
	float i_beta;
	/** Alpha voltage applied during the period the currents were measured. */
	float v_alpha;
	/** Beta voltage applied during the period the currents were measured. */
	float v_beta;
	/** Filtered DC bus voltage (V), 0 if not measured. */
	float v_bus;
};

/** @brief Run time tunable feedback parameters (optional). */
enum feedback_param {
	/** Tracking/estimator PLL natural frequency (rad/s). */
	FEEDBACK_PARAM_PLL_BW,
	/** Sensor delay compensated by extrapolation (us). */
	FEEDBACK_PARAM_LATENCY_US,
};

/** @cond INTERNAL_HIDDEN */

struct feedback_driver_api {
	int (*get_param)(const struct device *dev, enum feedback_param param,
			 float *val);
	int (*set_param)(const struct device *dev, enum feedback_param param,
			 float val);
	float (*get_eangle)(const struct device *dev);
	float (*get_speed)(const struct device *dev);
	void (*update)(const struct device *dev,
		       const struct feedback_input *in);
	int (*reset)(const struct device *dev);
	const char *(*get_state_name)(const struct device *dev);
	bool (*is_valid)(const struct device *dev);
	float (*get_measured_angle)(const struct device *dev);
	void (*set_reference)(const struct device *dev, float eangle,
			      float speed, bool valid);
};

/** @endcond */

/**
 * @brief Get electrical angle.
 *
 * @param dev Feedback instance.
 * @return Electrical angle.
 */
static inline float feedback_get_eangle(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	return api->get_eangle(dev);
}

/**
 * @brief Get speed.
 *
 * @param dev Feedback instance.
 * @return Speed.
 */
static inline float feedback_get_speed(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	return api->get_speed(dev);
}

/**
 * @brief Update feedback with the latest currents and applied voltages.
 *
 * Sensorless implementations estimate the rotor position from these. Sensor
 * based implementations may ignore them (no-op).
 *
 * @warning Called from the regulation IRQ, before feedback_get_eangle().
 *
 * @param dev Feedback instance.
 * @param in Feedback inputs.
 */
static inline void feedback_update(const struct device *dev,
				   const struct feedback_input *in)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->update != NULL) {
		api->update(dev, in);
	}
}

/**
 * @brief Reset feedback state before a start (e.g. restart the sensorless
 * startup sequence).
 *
 * Implementations read their settings from the motor configuration
 * (spinner_cfg) here, and (re)configure shared hardware (e.g. a timer used
 * either for Halls or for an encoder).
 *
 * @note Must be called while regulation is stopped.
 *
 * @param dev Feedback instance.
 *
 * @retval 0 Success.
 * @retval -EINVAL Configuration incomplete or invalid (see log).
 * @retval <0 Other error.
 */
static inline int feedback_reset(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->reset == NULL) {
		return 0;
	}

	return api->reset(dev);
}

/**
 * @brief Get a human readable name of the feedback internal state.
 *
 * Intended for diagnostics, e.g. the sensorless startup phase.
 *
 * @param dev Feedback instance.
 * @return State name, NULL if not supported.
 */
static inline const char *feedback_get_state_name(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->get_state_name == NULL) {
		return NULL;
	}

	return api->get_state_name(dev);
}

/**
 * @brief Check whether the speed is measured/estimated.
 *
 * Sensorless implementations return false while they force the angle
 * (startup), so that outer loops (e.g. speed) do not act on a forced speed.
 * Once true, the speed reflects the rotor; the angle may still be converging
 * (e.g. blending from forced to estimated).
 *
 * @param dev Feedback instance.
 * @return true if speed reflects the rotor, false otherwise.
 */
static inline bool feedback_is_valid(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->is_valid == NULL) {
		return true;
	}

	return api->is_valid(dev);
}

/**
 * @brief Check whether the feedback provides a measured (raw sensor) angle.
 *
 * @param dev Feedback instance.
 * @return true if feedback_get_measured_angle() is supported.
 */
static inline bool feedback_has_measured_angle(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	return api->get_measured_angle != NULL;
}

/**
 * @brief Get the last measured angle, as read from the position sensor.
 *
 * Unlike feedback_get_eangle(), which is the estimate used for commutation
 * (filtered, extrapolated, offset and pole pairs applied), this is the raw
 * mechanical angle of the last sensor sample. Intended for diagnostics.
 *
 * @param dev Feedback instance.
 * @return Mechanical angle (deg, 0..360), 0 if not supported.
 */
static inline float feedback_get_measured_angle(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->get_measured_angle == NULL) {
		return 0.0f;
	}

	return api->get_measured_angle(dev);
}

/**
 * @brief Check whether the feedback can track a reference feedback
 * (feedback_set_reference()), i.e. be used as high speed feedback next to a
 * sensor.
 *
 * @param dev Feedback instance.
 * @return true if supported.
 */
static inline bool feedback_has_reference(const struct device *dev)
{
	const struct feedback_driver_api *api = dev->api;

	return api->set_reference != NULL;
}

/**
 * @brief Give the angle and speed of another feedback (hybrid operation).
 *
 * A high speed feedback (e.g. sensorless) running next to a sensor uses it
 * instead of its own startup: it starts from the reference, and reports
 * valid (feedback_is_valid()) once it has agreed with it long enough. Its
 * reset() selects this mode from the configuration (fb/hs_type).
 *
 * @warning Called from the regulation IRQ, before feedback_update().
 *
 * @param dev Feedback instance.
 * @param eangle Reference electrical angle (deg).
 * @param speed Reference speed (Hz el.).
 * @param valid Reference is valid (feedback_is_valid() of the sensor).
 */
static inline void feedback_set_reference(const struct device *dev,
					  float eangle, float speed, bool valid)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->set_reference != NULL) {
		api->set_reference(dev, eangle, speed, valid);
	}
}

/**
 * @brief Read a tunable parameter.
 *
 * @retval 0 Success.
 * @retval -ENOTSUP Not supported by this feedback.
 */
static inline int feedback_get_param(const struct device *dev,
				     enum feedback_param param, float *val)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->get_param == NULL) {
		return -ENOTSUP;
	}

	return api->get_param(dev, param, val);
}

/**
 * @brief Change a tunable parameter at run time.
 *
 * @warning The regulation IRQ uses these parameters: call with it paused
 * (see cloop), so that it never sees a half updated set.
 *
 * @retval 0 Success.
 * @retval -ENOTSUP Not supported by this feedback.
 * @retval -EINVAL Value out of range.
 */
static inline int feedback_set_param(const struct device *dev,
				     enum feedback_param param, float val)
{
	const struct feedback_driver_api *api = dev->api;

	if (api->set_param == NULL) {
		return -ENOTSUP;
	}

	return api->set_param(dev, param, val);
}

/** @} */

#endif /* _SPINNER_DRIVERS_FEEDBACK_H_ */

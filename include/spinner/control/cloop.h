/**
 * @file
 *
 * Current loop API.
 *
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _SPINNER_LIB_CONTROL_CLOOP_H_
#define _SPINNER_LIB_CONTROL_CLOOP_H_

#include <stdbool.h>

/**
 * @defgroup spinner_lib_control_cloop Current Loop API
 * @ingroup spinner_lib_control
 * @{
 */

/**
 * @brief Start current loop.
 */
void cloop_start(void);

/**
 * @brief Stop current loop.
 */
void cloop_stop(void);

/**
 * @brief Set current loop working point.
 *
 * @param[in] i_d i_d current value.
 * @param[in] i_q i_q current value.
 */
void cloop_set_ref(float i_d, float i_q);

/**
 * @brief Set speed reference (speed mode).
 *
 * Switches the loop to speed mode: the i_q reference is computed by a speed
 * PI controller (limited to CONFIG_SPINNER_CLOOP_SPEED_IQ_MAX). While the
 * feedback is not valid (sensorless startup), CONFIG_SPINNER_CLOOP_SPEED_IQ_START
 * is applied instead. Calling cloop_set_ref() returns to torque mode.
 *
 * @note With sensorless feedback, references below the observer hand-over
 * speed are not reachable: the observer loses lock and restarts.
 *
 * @param[in] speed Speed reference, in feedback speed units (electrical Hz).
 */
void cloop_set_speed(float speed);

/**
 * @brief Get filtered DC bus voltage.
 *
 * @note Bus voltage is sampled with the phase currents, so it is only updated
 * while the current loop is running.
 *
 * @return Bus voltage (V), 0 if not available.
 */
float cloop_get_vbus(void);

/** @brief Current loop status snapshot (diagnostics). */
struct cloop_status {
	/** Whether the loop is running. */
	bool running;
	/** Measured d/q currents (normalized to current full scale). */
	float i_d;
	float i_q;
	/** Current references (normalized). */
	float i_d_ref;
	float i_q_ref;
	/** Commanded d/q voltages (normalized to Vbus, before limit). */
	float v_d;
	float v_q;
	/** Feedback electrical angle (deg) and speed (feedback units). */
	float eangle;
	float speed;
	/** Filtered bus voltage (V), 0 if not available. */
	float v_bus;
	/** Feedback provides a measured (raw sensor) angle. */
	bool has_meas_angle;
	/** Last measured mechanical angle (deg, 0..360), raw sensor. */
	float meas_angle;
	/** Current PI gains computed from the motor model (else Kconfig). */
	bool gains_from_motor;
	/** Current PI gains, normalized (fraction of Vbus per full scale
	 * current error), at the present bus voltage. Ki is per regulation cycle.
	 */
	float i_kp;
	float i_ki;
	/** Feedback state name, NULL if not supported. */
	const char *fb_state;
	/** Speed mode enabled (cloop_set_speed()). */
	bool speed_mode;
	/** Speed controller active (feedback valid). */
	bool speed_active;
	/** Speed target and slew-limited reference (feedback units). */
	float speed_ref;
	float speed_ref_ramp;
};

/**
 * @brief Get current loop status.
 *
 * @note Values are written by the regulation IRQ: each field is consistent,
 * but fields may come from consecutive regulation cycles.
 *
 * @param[out] status Status snapshot.
 */
void cloop_get_status(struct cloop_status *status);

/** @brief Description of a tunable parameter. */
struct cloop_param_info {
	/** Short name (shell). */
	const char *name;
	/** Unit. */
	const char *unit;
	/** One line description. */
	const char *help;
};

/** @brief Number of tunable parameters. */
unsigned int cloop_param_count(void);

/**
 * @brief Get a tunable parameter description.
 *
 * @param idx Index (< cloop_param_count()).
 * @return Description, NULL if @p idx is out of range.
 */
const struct cloop_param_info *cloop_param_info(unsigned int idx);

/**
 * @brief Find a tunable parameter by name.
 *
 * @return Index, or -ENOENT.
 */
int cloop_param_find(const char *name);

/**
 * @brief Read a tunable parameter (live value).
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid index.
 */
int cloop_param_get(unsigned int idx, float *val);

/**
 * @brief Change a tunable parameter at run time (also while running).
 *
 * Defaults come from Kconfig/devicetree at boot; changes are not stored.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid index or value out of range.
 * @retval -ENOTSUP Parameter not supported (e.g. by the feedback in use).
 */
int cloop_param_set(unsigned int idx, float val);

#if defined(CONFIG_SPINNER_CLOOP_CAPTURE) || defined(__DOXYGEN__)
#include <stdint.h>

/** @brief Capture state. */
enum cloop_capture_state {
	/** Not armed (no data or data cancelled). */
	CLOOP_CAPTURE_IDLE,
	/** Recording pre-trigger history, waiting for an event. */
	CLOOP_CAPTURE_ARMED,
	/** Triggered, recording the remaining samples. */
	CLOOP_CAPTURE_TRIGGERED,
	/** Buffer complete, ready to be read. */
	CLOOP_CAPTURE_DONE,
};

/** @brief Captured sample (converted back from the int16 storage). */
struct cloop_capture_sample {
	/** Measured d/q currents, i_q reference (normalized). */
	float i_d;
	float i_q;
	float i_q_ref;
	/** Commanded d/q voltages (normalized to Vbus, before limit). */
	float v_d;
	float v_q;
	/** Feedback electrical angle (deg, -180..180). */
	float eangle;
	/** Feedback speed (feedback units, el. Hz). */
	float speed;
	/** Filtered bus voltage (V). */
	float v_bus;
	/** Measured mechanical angle (deg, 0..360), 0 if not supported. */
	float meas_angle;
};

/** @brief Capture information. */
struct cloop_capture_info {
	enum cloop_capture_state state;
	/** Buffer size (samples). */
	uint32_t samples;
	/** Samples before the trigger (valid when done). */
	uint32_t pretrigger;
	/** Decimation: one sample every N regulation cycles. */
	uint32_t decim;
	/** Sample period (s). */
	float period;
	/** Feedback provides a measured angle (meas_angle is meaningful). */
	bool has_meas_angle;
};

/**
 * @brief Arm the capture.
 *
 * @param decim Record one sample every @p decim regulation cycles (>= 1).
 * @param now Trigger immediately; otherwise trigger on the next
 * cloop_start(), cloop_set_ref() or cloop_set_speed(), keeping
 * CONFIG_SPINNER_CLOOP_CAPTURE_PRETRIGGER percent of history.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid decimation.
 */
int cloop_capture_arm(uint32_t decim, bool now);

/** @brief Cancel capture (state becomes idle). */
void cloop_capture_cancel(void);

/** @brief Get capture information. */
void cloop_capture_get_info(struct cloop_capture_info *info);

/**
 * @brief Read a captured sample.
 *
 * @param idx Sample index, 0 is the oldest (trigger at info.pretrigger).
 * @param[out] sample Sample.
 *
 * @retval 0 Success.
 * @retval -EBUSY Capture not done.
 * @retval -EINVAL Index out of range.
 */
int cloop_capture_get(uint32_t idx, struct cloop_capture_sample *sample);
#endif /* CONFIG_SPINNER_CLOOP_CAPTURE */

/** @} */

#endif /* _SPINNER_LIB_CONTROL_CLOOP_H_ */

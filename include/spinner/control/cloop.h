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

#include <zephyr/device.h>

#include <spinner/config.h>

/**
 * @defgroup spinner_lib_control_cloop Current Loop API
 * @ingroup spinner_lib_control
 * @{
 */

/**
 * @brief Start current loop.
 *
 * The feedback selected by the configuration ("fb/type") is reset with the
 * configuration values (motor, feedback settings), as well as the current
 * and speed loop gains. With a high speed feedback ("fb/hs_type"), it is
 * reset too and takes over from the first above "fb/hs_rpm".
 *
 * @retval 0 Success.
 * @retval -EALREADY Already running.
 * @retval -ENODEV No feedback selected, or not available on this board.
 * @retval -EINVAL Configuration incomplete for this feedback (see log).
 *
 * On error, cloop_start_failed_fb() tells which feedback failed.
 */
int cloop_start(void);

/**
 * @brief Feedback device in use (running), else the one selected by the
 * configuration; NULL if none or not available on this board.
 */
const struct device *cloop_get_feedback(void);

/** @brief Feedback type that made the last cloop_start() fail. */
enum spinner_fb_type cloop_start_failed_fb(void);

/** @brief Whether the loop is running. */
bool cloop_is_running(void);

/**
 * @brief Whether the board provides a feedback type (devicetree).
 */
bool cloop_feedback_available(enum spinner_fb_type type);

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
 * PI controller (limited to cloop/iq_max). While the feedback is not valid
 * (sensorless startup, encoder alignment), cloop/iq_start is applied
 * instead. Calling cloop_set_ref() returns to torque mode.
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
	/**
	 * Power stage fault that stopped the loop (SVPWM_FAULT_* flags, see
	 * svpwm_get_faults()), 0 if none. Cleared by the next cloop_start().
	 */
	uint32_t fault;
	/** Measured d/q currents (normalized to current full scale). */
	float i_d;
	float i_q;
	/** Current references (normalized). */
	float i_d_ref;
	float i_q_ref;
	/** Commanded d/q voltages (normalized to Vbus, before limit). */
	float v_d;
	float v_q;
	/** Feedback type selected by the configuration. */
	enum spinner_fb_type fb_type;
	/** The board provides it (else angle/speed/state are not meaningful). */
	bool fb_present;
	/** Feedback electrical angle (deg) and speed (feedback units). */
	float eangle;
	float speed;
	/** Filtered bus voltage (V), 0 if not available. */
	float v_bus;
	/** Feedback provides a measured (raw sensor) angle. */
	bool has_meas_angle;
	/** Last measured mechanical angle (deg, 0..360), raw sensor. */
	float meas_angle;
	/** Current PI gains computed from the motor model (else cur_kp/ki). */
	bool gains_from_motor;
	/** Current PI gains, normalized (fraction of Vbus per full scale
	 * current error), at the present bus voltage. Ki is per regulation cycle.
	 */
	float i_kp;
	float i_ki;
	/** Feedback state name, NULL if not supported. */
	const char *fb_state;
	/** High speed feedback type (SPINNER_FB_NONE: not hybrid). */
	enum spinner_fb_type hs_type;
	/** The board provides it. */
	bool hs_present;
	/** High speed feedback state name, NULL if not supported/absent. */
	const char *hs_state;
	/** Weight of the high speed feedback in the angle/speed (0..1). */
	float hs_weight;
	/** High speed feedback own angle (deg el.) and speed (Hz el.). */
	float hs_eangle;
	float hs_speed;
	/** Speed mode enabled (cloop_set_speed()). */
	bool speed_mode;
	/** Speed controller active (feedback valid). */
	bool speed_active;
	/** Speed target and slew-limited reference (feedback units). */
	float speed_ref;
	float speed_ref_ramp;
	/** Speed mode: voltage limited (speed reference not reachable). */
	bool v_limited;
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
	/** High speed feedback own angle (deg el., -180..180), weight (0..1). */
	float hs_eangle;
	float hs_weight;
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
	/** Hybrid run (hs_eangle, hs_weight are meaningful). */
	bool has_hs;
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

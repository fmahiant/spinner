/**
 * @file
 *
 * Once per turn pulse output and home (0 deg) input ("spinner,turn-pulse").
 *
 * The rotor mechanical position is followed by the regulation IRQ:
 * - feedback with a measured angle (encoder, analog, AS5600): the sensor
 *   angle, so the position also follows the shaft while the loop is
 *   stopped;
 * - otherwise (Halls, sensorless): the electrical angle divided by the pole
 *   pairs, integrated while the loop runs only.
 *
 * The position is counted from the home position (configuration
 * "pulse/home", raw position of 0 deg), in the sensor counting direction
 * (measured angle) or the electrical rotation direction (otherwise). The
 * output pulses each time the position passes "pulse/offset", in either
 * direction (with hysteresis), with a jitter of one regulation period.
 *
 * Home is found by a homing move (turn_pulse_home_start()): the motor runs
 * in speed mode at "pulse/home_rpm" until the home input (a dedicated pin,
 * e.g. a switch or a once per turn sensor) gives its active edge
 * ("pulse/home_edge"), then stops. It can also be set by hand
 * (turn_pulse_home_set()).
 *
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _SPINNER_LIB_CONTROL_TURN_PULSE_H_
#define _SPINNER_LIB_CONTROL_TURN_PULSE_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>

#include <spinner/config.h>

/**
 * @defgroup spinner_lib_control_turn_pulse Turn Pulse API
 * @ingroup spinner_lib_control
 * @{
 */

/** @brief Home input modes (value of "pulse/home_mode"). */
enum turn_pulse_home_mode {
	/** Home input ignored (no homing move). */
	TURN_PULSE_HOME_OFF,
	/** Home set by the edge during a homing move only. */
	TURN_PULSE_HOME_CMD,
	/**
	 * Every edge sets home, also outside a homing move (re-zeroes slip,
	 * e.g. sensorless). Ignored while the position is not followed.
	 */
	TURN_PULSE_HOME_EVERY,
};

/** @brief End of a homing move (value of "pulse/home_end"). */
enum turn_pulse_home_end {
	/** Decelerate to standstill (speed loop), then stop the loop. */
	TURN_PULSE_END_STOP,
	/**
	 * Keep running at the homing speed (sensorless: the position is lost
	 * when the loop stops).
	 */
	TURN_PULSE_END_RUN,
};

/** @brief Homing move state. */
enum turn_pulse_homing {
	TURN_PULSE_HOMING_IDLE,
	/** Running, waiting for the home input edge. */
	TURN_PULSE_HOMING_SEEK,
	/** Home found (or timeout), decelerating before the stop. */
	TURN_PULSE_HOMING_STOPPING,
};

/** @brief Status snapshot. */
struct turn_pulse_status {
	/** Position is followed (measured angle, or loop running). */
	bool tracking;
	/** Position comes from a measured (sensor) angle. */
	bool absolute;
	/** Raw position (deg, 0..360) and position from home (deg). */
	float raw;
	float pos;
	/** Home set since boot (homing move, edge or by hand). */
	bool homed;
	/** Homing move state. */
	enum turn_pulse_homing homing;
	/** Board has a home input. */
	bool has_home;
	/** Home input level (active = 1), -1 if not available. */
	int home_level;
	/** Home input edges seen, pulses output since boot. */
	uint32_t home_edges;
	uint32_t pulses;
	/**
	 * Pulses output when the control loop saw the crossing, instead of
	 * at its predicted time (low speed, speed change, no edge timer).
	 */
	uint32_t late;
	/** Edges timed by the edge timer (else by the control loop). */
	bool timed;
};

/**
 * @brief Homing move completion callback (system work queue).
 *
 * @param result 0: home found (motor stopped or running, see
 *        "pulse/home_end"), -ETIMEDOUT: no edge within "pulse/home_ms"
 *        (motor stopped), -ECANCELED: cancelled, or loop stopped by
 *        something else (command, fault).
 */
typedef void (*turn_pulse_home_cb_t)(int result);

/** @cond INTERNAL_HIDDEN */

/* Called by the control loop. */
void turn_pulse_init(void);
void turn_pulse_start(void);
void turn_pulse_stop(void);
void turn_pulse_cfg_applied(const struct spinner_cfg_entry *e);

/** @warning Regulation IRQ. */
void turn_pulse_update(const struct device *fb, float eangle, float speed);

/** @endcond */

/**
 * @brief Start a homing move.
 *
 * Sets the speed reference to "pulse/home_rpm" (starts the loop if it is
 * stopped) and waits for the home input edge, once the feedback is valid.
 * Returns at once; @p cb is called at the end.
 *
 * @retval -ENOTSUP No home input on this board, or no speed loop.
 * @retval -EINVAL "pulse/home_mode" is off, or motor/pole_pairs unknown.
 * @retval -EALREADY A homing move is in progress.
 * @retval <0 Loop start error (see cloop_start()).
 */
int turn_pulse_home_start(turn_pulse_home_cb_t cb);

/** @brief Cancel a homing move (the motor stops). */
void turn_pulse_home_cancel(void);

/**
 * @brief Set the current position to @p angle (deg).
 *
 * @retval -EAGAIN Position not followed now (Halls/sensorless, loop
 * stopped and never run).
 */
int turn_pulse_home_set(float angle);

/** @brief Get status. */
void turn_pulse_get_status(struct turn_pulse_status *st);

/** @} */

#endif /* _SPINNER_LIB_CONTROL_TURN_PULSE_H_ */

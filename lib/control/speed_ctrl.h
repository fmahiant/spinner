/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Speed PI controller (internal to the control library).
 *
 * Kept free of Zephyr dependencies so it can be tested on the host.
 */

#ifndef _SPINNER_LIB_CONTROL_SPEED_CTRL_H_
#define _SPINNER_LIB_CONTROL_SPEED_CTRL_H_

/** Speed PI controller: speed (feedback units) -> i_q reference. */
struct speed_ctrl {
	/** Proportional gain (output per speed unit). */
	float kp;
	/** Integral gain (output per speed unit and second). */
	float ki;
	/** Controller period (s). */
	float dt;
	/** Output (i_q) limit, symmetric. */
	float out_max;
	/** Reference slew rate (speed units per second). */
	float acc;
	/** Target reference. */
	float ref;
	/** Slew-limited reference actually tracked. */
	float ref_ramp;
	/** Integrator state. */
	float integ;
};

static inline float speed_ctrl_clamp(float x, float lim)
{
	return x > lim ? lim : (x < -lim ? -lim : x);
}

/**
 * @brief Bumpless (re)start of the controller.
 *
 * @param c Controller.
 * @param speed Current speed: the ramped reference starts from here.
 * @param out Current output (e.g. startup i_q): the integrator starts here.
 */
static inline void speed_ctrl_reset(struct speed_ctrl *c, float speed,
				    float out)
{
	c->ref_ramp = speed;
	c->integ = speed_ctrl_clamp(out, c->out_max);
}

/**
 * @brief Run one controller step.
 *
 * Anti-windup by conditional integration: the integrator is frozen while the
 * output saturates in the direction of the error.
 *
 * @param c Controller.
 * @param speed Measured speed.
 * @return New output (i_q reference).
 */
static inline float speed_ctrl_step(struct speed_ctrl *c, float speed)
{
	float step = c->acc * c->dt;
	float err, integ, out;

	if (c->ref_ramp < c->ref - step) {
		c->ref_ramp += step;
	} else if (c->ref_ramp > c->ref + step) {
		c->ref_ramp -= step;
	} else {
		c->ref_ramp = c->ref;
	}

	err = c->ref_ramp - speed;
	integ = c->integ + c->ki * err * c->dt;
	out = c->kp * err + integ;

	if (out > c->out_max) {
		out = c->out_max;
		if (err > 0.0f) {
			integ = c->integ;
		}
	} else if (out < -c->out_max) {
		out = -c->out_max;
		if (err < 0.0f) {
			integ = c->integ;
		}
	}

	c->integ = speed_ctrl_clamp(integ, c->out_max);

	return out;
}

#endif /* _SPINNER_LIB_CONTROL_SPEED_CTRL_H_ */

/*
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/sys/util.h>

#include <arm_math.h>

#include <spinner/control/cloop.h>
#include <spinner/drivers/currsmp.h>
#include <spinner/drivers/feedback.h>
#include <spinner/drivers/svpwm.h>

#ifdef CONFIG_SPINNER_CLOOP_SPEED
#include "speed_ctrl.h"
#endif

#define MOTOR_NODE DT_NODELABEL(motor)
#define CURRSMP_NODE DT_NODELABEL(currsmp)

/*
 * Current PI gains from the motor model: needs R and L (motor node) and the
 * current full scale (currsmp node). The PI output is then in volts.
 */
#if defined(CONFIG_SPINNER_CLOOP_GAINS_FROM_MOTOR) &&                         \
	DT_NODE_HAS_STATUS_OKAY(MOTOR_NODE) &&                                \
	DT_NODE_HAS_PROP(MOTOR_NODE, phase_resistance_mohm) &&                \
	DT_NODE_HAS_PROP(MOTOR_NODE, phase_inductance_uh) &&                  \
	DT_NODE_HAS_PROP(CURRSMP_NODE, full_scale_current_ma)
#define GAINS_FROM_MOTOR 1
#define MOTOR_R (DT_PROP(MOTOR_NODE, phase_resistance_mohm) * 1e-3f)
#define MOTOR_L (DT_PROP(MOTOR_NODE, phase_inductance_uh) * 1e-6f)
#define I_SCALE (DT_PROP(CURRSMP_NODE, full_scale_current_ma) * 1e-3f)
#define CURRENT_WC (2.0f * 3.14159265358979f * CONFIG_SPINNER_CLOOP_CURRENT_BW)
#define T_REG (1.0f / (float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)
#define VBUS_NOMINAL (CONFIG_SPINNER_CLOOP_VBUS_NOMINAL_MV * 1e-3f)
#else
#define GAINS_FROM_MOTOR 0
#endif

struct cloop {
	const struct device *currsmp;
	const struct device *feedback;
	const struct device *svpwm;
	arm_pid_instance_f32 pid_i_q;
	arm_pid_instance_f32 pid_i_d;
	float i_q_ref;
	float i_d_ref;
	/* voltages applied in the previous period (normalized, after limit) */
	float v_alpha_prev;
	float v_beta_prev;
	/* filtered DC bus voltage (V), 0 if not available */
	float v_bus;
	/* PI output -> normalized voltage (1 if gains are normalized) */
	float v_scale;
	/* diagnostics (last regulation cycle) */
	bool running;
	float i_d;
	float i_q;
	float v_d;
	float v_q;
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	/* speed mode: i_q reference is set by the speed controller */
	bool speed_mode;
	/* speed controller is active (feedback valid), else startup i_q */
	bool speed_active;
	/* startup i_q was applied since the speed controller was last active */
	bool speed_from_startup;
	uint32_t speed_div;
	struct speed_ctrl speed;
#endif
};

/** SVM linear range limit (same as svm_set()). */
#define V_MAX 0.8660254037844386f

/** Bus voltage low-pass filter coefficient (tau ~1 ms at 30 kHz). */
#define V_BUS_ALPHA 0.03f

static struct cloop cloop;

#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
#define CAPTURE_N CONFIG_SPINNER_CLOOP_CAPTURE_SAMPLES
#define CAPTURE_PRE 	(CAPTURE_N * CONFIG_SPINNER_CLOOP_CAPTURE_PRETRIGGER / 100)

/* int16 storage scales (value = raw / scale) */
#define CAP_K_NORM 8192.0f /* currents, voltages: +-4 */
#define CAP_K_ANGLE 100.0f /* deg: +-180 */
#define CAP_K_SPEED 10.0f  /* el. Hz: +-3276 */
#define CAP_K_VBUS 500.0f  /* V: +-65 */
#define CAP_K_MANGLE 50.0f /* deg: 0..360 (< 655) */

enum {
	CAP_I_D,
	CAP_I_Q,
	CAP_I_Q_REF,
	CAP_V_D,
	CAP_V_Q,
	CAP_ANGLE,
	CAP_SPEED,
	CAP_V_BUS,
	CAP_MEAS_ANGLE,
	CAP_CH,
};

struct capture {
	volatile enum cloop_capture_state state;
	uint32_t decim;
	uint32_t div;
	/* next write index; once done, index of the oldest sample */
	uint32_t wr;
	/* valid samples in the buffer (saturates at CAPTURE_N) */
	uint32_t count;
	/* samples left to record after the trigger */
	uint32_t post;
	/* samples recorded before the trigger */
	uint32_t pre;
	int16_t buf[CAPTURE_N][CAP_CH];
};

static struct capture capture;

static inline int16_t cap_q(float x, float k)
{
	float v = x * k + (x < 0.0f ? -0.5f : 0.5f);

	if (v > 32767.0f) {
		return INT16_MAX;
	} else if (v < -32768.0f) {
		return INT16_MIN;
	}

	return (int16_t)v;
}

/** Trigger an armed capture (IRQ paused/not running, or from the IRQ). */
static void capture_trigger(void)
{
	if (capture.state != CLOOP_CAPTURE_ARMED) {
		return;
	}

	capture.pre = MIN(capture.count, (uint32_t)CAPTURE_PRE);
	capture.post = CAPTURE_N - capture.pre;
	capture.state = CLOOP_CAPTURE_TRIGGERED;
}

/** Record a sample (regulation IRQ). */
static void capture_record(float i_d, float i_q, float v_d, float v_q,
			   float eangle)
{
	enum cloop_capture_state state = capture.state;
	int16_t *s;

	if ((state != CLOOP_CAPTURE_ARMED) &&
	    (state != CLOOP_CAPTURE_TRIGGERED)) {
		return;
	}

	if (++capture.div < capture.decim) {
		return;
	}

	capture.div = 0U;

	if (eangle >= 180.0f) {
		eangle -= 360.0f;
	} else if (eangle < -180.0f) {
		eangle += 360.0f;
	}

	s = capture.buf[capture.wr];
	s[CAP_I_D] = cap_q(i_d, CAP_K_NORM);
	s[CAP_I_Q] = cap_q(i_q, CAP_K_NORM);
	s[CAP_I_Q_REF] = cap_q(cloop.i_q_ref, CAP_K_NORM);
	s[CAP_V_D] = cap_q(v_d, CAP_K_NORM);
	s[CAP_V_Q] = cap_q(v_q, CAP_K_NORM);
	s[CAP_ANGLE] = cap_q(eangle, CAP_K_ANGLE);
	s[CAP_SPEED] = cap_q(feedback_get_speed(cloop.feedback), CAP_K_SPEED);
	s[CAP_V_BUS] = cap_q(cloop.v_bus, CAP_K_VBUS);
	s[CAP_MEAS_ANGLE] =
		cap_q(feedback_get_measured_angle(cloop.feedback), CAP_K_MANGLE);

	if (++capture.wr == CAPTURE_N) {
		capture.wr = 0U;
	}

	if (capture.count < CAPTURE_N) {
		capture.count++;
	}

	if ((state == CLOOP_CAPTURE_TRIGGERED) && (--capture.post == 0U)) {
		capture.state = CLOOP_CAPTURE_DONE;
	}
}
#endif /* CONFIG_SPINNER_CLOOP_CAPTURE */

#ifdef CONFIG_SPINNER_CLOOP_SPEED
/** Startup i_q used in speed mode until the feedback is valid. */
#define SPEED_I_Q_START (CONFIG_SPINNER_CLOOP_SPEED_IQ_START / 1000.0f)

/**
 * @brief Speed loop, run every CONFIG_SPINNER_CLOOP_SPEED_DIV regulations.
 *
 * While the feedback is not valid (e.g. sensorless startup forcing the angle),
 * the startup current is applied instead. Once valid, the controller takes
 * over from the current speed. Its integrator starts from 0 when coming out
 * of the startup (the startup current is not a load torque estimate: keeping
 * it would accelerate a light rotor well past the reference), or from the
 * current i_q reference when switching from torque mode.
 */
static void speed_regulate(void)
{
	float speed;

	if (!cloop.speed_mode) {
		return;
	}

	if (++cloop.speed_div < CONFIG_SPINNER_CLOOP_SPEED_DIV) {
		return;
	}

	cloop.speed_div = 0U;

	if (!feedback_is_valid(cloop.feedback)) {
		cloop.speed_active = false;
		cloop.speed_from_startup = true;
		cloop.i_q_ref = SPEED_I_Q_START;
		return;
	}

	speed = feedback_get_speed(cloop.feedback);

	if (!cloop.speed_active) {
		speed_ctrl_reset(&cloop.speed, speed,
				 cloop.speed_from_startup ? 0.0f
							  : cloop.i_q_ref);
		cloop.speed_active = true;
		cloop.speed_from_startup = false;
	}

	cloop.i_q_ref = speed_ctrl_step(&cloop.speed, speed);
}
#endif /* CONFIG_SPINNER_CLOOP_SPEED */

/**
 * @brief PI step with output limit and anti-windup.
 *
 * arm_pid_f32() is incremental (y[n] = y[n-1] + ...): its state[2] holds the
 * previous output, i.e. the integrator. Clamping it with the output stops
 * the integrator from winding up while the voltage is saturated (e.g. a
 * current reference too high for the winding resistance), which would
 * otherwise delay any later correction by as long as it was saturated.
 *
 * @param[in] pid PI instance.
 * @param[in] err Error (reference - measure).
 * @param[in] limit Output limit (absolute value).
 *
 * @return Limited output.
 */
static inline float pi_step_limited(arm_pid_instance_f32 *pid, float err,
				    float limit)
{
	float out = arm_pid_f32(pid, err);

	if (out > limit) {
		out = limit;
		pid->state[2] = out;
	} else if (out < -limit) {
		out = -limit;
		pid->state[2] = out;
	}

	return out;
}

/**
 * @brief Current regulation callback.
 *
 * This function is called after current sampling is completed.
 *
 * @warning It is called from the highest priority IRQ.
 */
static void regulate(void *ctx)
{
	struct currsmp_curr curr;
	struct feedback_input fb_in;
	float eangle, sin_eangle, cos_eangle;
	float i_alpha, i_beta;
	float i_q, i_d;
	float v_q, v_d;
	float v_alpha, v_beta, v_mod;
	float v_bus;

	ARG_UNUSED(ctx);

	currsmp_get_currents(cloop.currsmp, &curr);

	/* bus voltage (first sample seeds the filter) */
	v_bus = currsmp_get_vbus(cloop.currsmp);
	if (cloop.v_bus <= 0.0f) {
		cloop.v_bus = v_bus;
	} else {
		cloop.v_bus += V_BUS_ALPHA * (v_bus - cloop.v_bus);
	}

	/* i_a, i_b -> i_alpha, i_beta */
	arm_clarke_f32(curr.i_a, curr.i_b, &i_alpha, &i_beta);

	/* feed sensorless estimators (no-op for sensor based feedback) */
	fb_in.i_alpha = i_alpha;
	fb_in.i_beta = i_beta;
	fb_in.v_alpha = cloop.v_alpha_prev;
	fb_in.v_beta = cloop.v_beta_prev;
	fb_in.v_bus = cloop.v_bus;

#if GAINS_FROM_MOTOR
	/* PI output in volts (phase) -> fraction of Vbus, see svm_set() */
	cloop.v_scale = 1.5f / (cloop.v_bus > 0.0f ? cloop.v_bus : VBUS_NOMINAL);
#endif
	feedback_update(cloop.feedback, &fb_in);

#ifdef CONFIG_SPINNER_CLOOP_SPEED
	speed_regulate();
#endif

	eangle = feedback_get_eangle(cloop.feedback);
	arm_sin_cos_f32(eangle, &sin_eangle, &cos_eangle);

	/* i_alpha, i_beta -> i_q, i_d */
	arm_park_f32(i_alpha, i_beta, &i_d, &i_q, sin_eangle, cos_eangle);

	/* PI (i_q, i_d -> v_q, v_d), output limited to the reachable voltage */
	v_q = pi_step_limited(&cloop.pid_i_q, cloop.i_q_ref - i_q,
			      V_MAX / cloop.v_scale) * cloop.v_scale;
	v_d = pi_step_limited(&cloop.pid_i_d, cloop.i_d_ref - i_d,
			      V_MAX / cloop.v_scale) * cloop.v_scale;

	/* v_q, v_d -> v_alpha, v_beta */
	arm_inv_park_f32(v_d, v_q, &v_alpha, &v_beta, sin_eangle, cos_eangle);

	/* limit here so that estimators see the voltage really applied */
	(void)arm_sqrt_f32(v_alpha * v_alpha + v_beta * v_beta, &v_mod);
	if (v_mod > V_MAX) {
		v_alpha = v_alpha / v_mod * V_MAX;
		v_beta = v_beta / v_mod * V_MAX;
	}

	svpwm_set_phase_voltages(cloop.svpwm, v_alpha, v_beta);

	cloop.v_alpha_prev = v_alpha;
	cloop.v_beta_prev = v_beta;

	cloop.i_d = i_d;
	cloop.i_q = i_q;
	cloop.v_d = v_d;
	cloop.v_q = v_q;

#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
	capture_record(i_d, i_q, v_d, v_q, eangle);
#endif
}

static int cloop_init(void)
{
	cloop.currsmp = DEVICE_DT_GET(DT_NODELABEL(currsmp));
	cloop.svpwm = DEVICE_DT_GET(DT_NODELABEL(svpwm));
	cloop.feedback = DEVICE_DT_GET(DT_NODELABEL(feedback));

	cloop.i_q_ref = 0.0f;
	cloop.i_d_ref = 0.0f;

#if GAINS_FROM_MOTOR
	/*
	 * Pole/zero cancellation: Kp = L wc, Ki = R wc (per sample: * Ts),
	 * error in normalized current (* I_SCALE -> A), output in volts.
	 */
	cloop.pid_i_q.Kp = MOTOR_L * CURRENT_WC * I_SCALE;
	cloop.pid_i_q.Ki = MOTOR_R * CURRENT_WC * T_REG * I_SCALE;
	cloop.pid_i_d.Kp = cloop.pid_i_q.Kp;
	cloop.pid_i_d.Ki = cloop.pid_i_q.Ki;
	cloop.v_scale = 1.5f / VBUS_NOMINAL;
#else
	cloop.pid_i_q.Kp = CONFIG_SPINNER_CLOOP_T_KP / 1000.0f;
	cloop.pid_i_q.Ki = CONFIG_SPINNER_CLOOP_T_KI / 1000.0f;
	cloop.pid_i_d.Kp = CONFIG_SPINNER_CLOOP_F_KP / 1000.0f;
	cloop.pid_i_d.Ki = CONFIG_SPINNER_CLOOP_F_KI / 1000.0f;
	cloop.v_scale = 1.0f;
#endif
	cloop.pid_i_q.Kd = 0.0f;
	arm_pid_init_f32(&cloop.pid_i_q, 1);
	cloop.pid_i_d.Kd = 0.0f;
	arm_pid_init_f32(&cloop.pid_i_d, 1);

#ifdef CONFIG_SPINNER_CLOOP_SPEED
	cloop.speed.kp = CONFIG_SPINNER_CLOOP_SPEED_KP / 1.0e6f;
	cloop.speed.ki = CONFIG_SPINNER_CLOOP_SPEED_KI / 1.0e6f;
	cloop.speed.dt = (float)CONFIG_SPINNER_CLOOP_SPEED_DIV /
			 (float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ;
	cloop.speed.out_max = CONFIG_SPINNER_CLOOP_SPEED_IQ_MAX / 1000.0f;
	cloop.speed.acc = (float)CONFIG_SPINNER_CLOOP_SPEED_ACC;
#endif

	currsmp_configure(cloop.currsmp, regulate, NULL);

	return 0;
}

SYS_INIT(cloop_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

/*******************************************************************************
 * Public
 ******************************************************************************/

void cloop_start(void)
{
	arm_pid_reset_f32(&cloop.pid_i_q);
	arm_pid_reset_f32(&cloop.pid_i_d);

	cloop.v_alpha_prev = 0.0f;
	cloop.v_beta_prev = 0.0f;
	cloop.v_bus = 0.0f;
	cloop.i_d = 0.0f;
	cloop.i_q = 0.0f;
	cloop.v_d = 0.0f;
	cloop.v_q = 0.0f;
	feedback_reset(cloop.feedback);

#ifdef CONFIG_SPINNER_CLOOP_SPEED
	if (cloop.speed_mode) {
		cloop.speed_active = false;
		cloop.speed_from_startup = true;
		cloop.speed_div = 0U;
		cloop.i_q_ref = SPEED_I_Q_START;
	}
#endif

#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
	/* history from a previous run is not contiguous in time: drop it */
	if (capture.state == CLOOP_CAPTURE_ARMED) {
		capture.count = 0U;
		capture.div = 0U;
		capture_trigger();
	}
#endif

	currsmp_start(cloop.currsmp);
	svpwm_start(cloop.svpwm);
	cloop.running = true;
}

void cloop_stop(void)
{
	svpwm_stop(cloop.svpwm);
	currsmp_stop(cloop.currsmp);
	cloop.running = false;
}

void cloop_set_ref(float i_d, float i_q)
{
	currsmp_pause(cloop.currsmp);
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	cloop.speed_mode = false;
#endif
	cloop.i_d_ref = i_d;
	cloop.i_q_ref = i_q;
#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
	capture_trigger();
#endif
	currsmp_resume(cloop.currsmp);
}

#ifdef CONFIG_SPINNER_CLOOP_SPEED
void cloop_set_speed(float speed)
{
	currsmp_pause(cloop.currsmp);
	if (!cloop.speed_mode) {
		cloop.speed_mode = true;
		cloop.speed_active = false;
		cloop.speed_from_startup = false;
		cloop.speed_div = 0U;
		cloop.i_d_ref = 0.0f;
		if (!feedback_is_valid(cloop.feedback)) {
			cloop.speed_from_startup = true;
			cloop.i_q_ref = SPEED_I_Q_START;
		}
	}
	cloop.speed.ref = speed;
#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
	capture_trigger();
#endif
	currsmp_resume(cloop.currsmp);
}
#endif

float cloop_get_vbus(void)
{
	return cloop.v_bus;
}

void cloop_get_status(struct cloop_status *status)
{
	status->running = cloop.running;
	status->i_d = cloop.i_d;
	status->i_q = cloop.i_q;
	status->i_d_ref = cloop.i_d_ref;
	status->i_q_ref = cloop.i_q_ref;
	status->v_d = cloop.v_d;
	status->v_q = cloop.v_q;
	status->eangle = feedback_get_eangle(cloop.feedback);
	status->speed = feedback_get_speed(cloop.feedback);
	status->v_bus = cloop.v_bus;
	status->has_meas_angle = feedback_has_measured_angle(cloop.feedback);
	status->meas_angle = feedback_get_measured_angle(cloop.feedback);
	status->gains_from_motor = GAINS_FROM_MOTOR;
	/* normalized gains at the present bus voltage */
	status->i_kp = cloop.pid_i_q.Kp * cloop.v_scale;
	status->i_ki = cloop.pid_i_q.Ki * cloop.v_scale;
	status->fb_state = feedback_get_state_name(cloop.feedback);
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	status->speed_mode = cloop.speed_mode;
	status->speed_active = cloop.speed_active;
	status->speed_ref = cloop.speed.ref;
	status->speed_ref_ramp = cloop.speed.ref_ramp;
#else
	status->speed_mode = false;
	status->speed_active = false;
	status->speed_ref = 0.0f;
	status->speed_ref_ramp = 0.0f;
#endif
}

/*******************************************************************************
 * Tunable parameters
 ******************************************************************************/

enum {
	PARAM_CUR_KP,
	PARAM_CUR_KI,
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	PARAM_SPEED_KP,
	PARAM_SPEED_KI,
	PARAM_SPEED_IQ_MAX,
	PARAM_SPEED_ACC,
#endif
	PARAM_FB_PLL_BW,
	PARAM_FB_LATENCY_US,
	PARAM_COUNT,
};

static const struct cloop_param_info params[PARAM_COUNT] = {
	[PARAM_CUR_KP] = {"cur_kp", "Vbus/fs",
			  "current PI proportional (d and q), at present Vbus"},
	[PARAM_CUR_KI] = {"cur_ki", "Vbus/fs/cycle",
			  "current PI integral (d and q), at present Vbus"},
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	[PARAM_SPEED_KP] = {"speed_kp", "fs/Hz_el",
			    "speed PI proportional (Kconfig value / 1e6)"},
	[PARAM_SPEED_KI] = {"speed_ki", "fs/Hz_el/s",
			    "speed PI integral (Kconfig value / 1e6)"},
	[PARAM_SPEED_IQ_MAX] = {"speed_iq_max", "fs",
				"speed loop i_q limit (Kconfig value / 1000)"},
	[PARAM_SPEED_ACC] = {"speed_acc", "Hz_el/s",
			     "speed reference slew rate"},
#endif
	[PARAM_FB_PLL_BW] = {"fb_pll_bw", "rad/s",
			     "feedback tracking PLL natural frequency"},
	[PARAM_FB_LATENCY_US] = {"fb_latency_us", "us",
				 "feedback sensor delay compensation"},
};

unsigned int cloop_param_count(void)
{
	return PARAM_COUNT;
}

const struct cloop_param_info *cloop_param_info(unsigned int idx)
{
	return idx < PARAM_COUNT ? &params[idx] : NULL;
}

int cloop_param_find(const char *name)
{
	for (unsigned int i = 0U; i < PARAM_COUNT; i++) {
		if (strcmp(params[i].name, name) == 0) {
			return (int)i;
		}
	}

	return -ENOENT;
}

int cloop_param_get(unsigned int idx, float *val)
{
	switch (idx) {
	case PARAM_CUR_KP:
		*val = cloop.pid_i_q.Kp * cloop.v_scale;
		break;
	case PARAM_CUR_KI:
		*val = cloop.pid_i_q.Ki * cloop.v_scale;
		break;
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	case PARAM_SPEED_KP:
		*val = cloop.speed.kp;
		break;
	case PARAM_SPEED_KI:
		*val = cloop.speed.ki;
		break;
	case PARAM_SPEED_IQ_MAX:
		*val = cloop.speed.out_max;
		break;
	case PARAM_SPEED_ACC:
		*val = cloop.speed.acc;
		break;
#endif
	case PARAM_FB_PLL_BW:
		return feedback_get_param(cloop.feedback, FEEDBACK_PARAM_PLL_BW,
					  val);
	case PARAM_FB_LATENCY_US:
		return feedback_get_param(cloop.feedback,
					  FEEDBACK_PARAM_LATENCY_US, val);
	default:
		return -EINVAL;
	}

	return 0;
}

/**
 * Change the gains of an arm_pid instance, keeping its state (the
 * incremental form stores the previous output, i.e. the integrator).
 */
static void pid_set_gains(arm_pid_instance_f32 *pid, float kp, float ki)
{
	pid->Kp = kp;
	pid->Ki = ki;
	arm_pid_init_f32(pid, 0);
}

int cloop_param_set(unsigned int idx, float val)
{
	int ret = 0;

	if (!(val >= 0.0f)) { /* also rejects NaN */
		return -EINVAL;
	}

	currsmp_pause(cloop.currsmp);

	switch (idx) {
	case PARAM_CUR_KP:
		if (val > 100.0f) {
			ret = -EINVAL;
			break;
		}
		pid_set_gains(&cloop.pid_i_q, val / cloop.v_scale, cloop.pid_i_q.Ki);
		pid_set_gains(&cloop.pid_i_d, val / cloop.v_scale, cloop.pid_i_d.Ki);
		break;
	case PARAM_CUR_KI:
		if (val > 10.0f) {
			ret = -EINVAL;
			break;
		}
		pid_set_gains(&cloop.pid_i_q, cloop.pid_i_q.Kp, val / cloop.v_scale);
		pid_set_gains(&cloop.pid_i_d, cloop.pid_i_d.Kp, val / cloop.v_scale);
		break;
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	case PARAM_SPEED_KP:
		if (val > 10.0f) {
			ret = -EINVAL;
			break;
		}
		cloop.speed.kp = val;
		break;
	case PARAM_SPEED_KI:
		if (val > 1000.0f) {
			ret = -EINVAL;
			break;
		}
		cloop.speed.ki = val;
		break;
	case PARAM_SPEED_IQ_MAX:
		if (val > 1.0f) {
			ret = -EINVAL;
			break;
		}
		cloop.speed.out_max = val;
		cloop.speed.integ = speed_ctrl_clamp(cloop.speed.integ, val);
		break;
	case PARAM_SPEED_ACC:
		if ((val <= 0.0f) || (val > 100000.0f)) {
			ret = -EINVAL;
			break;
		}
		cloop.speed.acc = val;
		break;
#endif
	case PARAM_FB_PLL_BW:
		ret = feedback_set_param(cloop.feedback, FEEDBACK_PARAM_PLL_BW,
					 val);
		break;
	case PARAM_FB_LATENCY_US:
		ret = feedback_set_param(cloop.feedback,
					 FEEDBACK_PARAM_LATENCY_US, val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	currsmp_resume(cloop.currsmp);

	return ret;
}

#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
int cloop_capture_arm(uint32_t decim, bool now)
{
	if (decim == 0U) {
		return -EINVAL;
	}

	currsmp_pause(cloop.currsmp);
	capture.decim = decim;
	capture.div = 0U;
	capture.wr = 0U;
	capture.count = 0U;
	capture.pre = 0U;
	capture.state = CLOOP_CAPTURE_ARMED;
	if (now) {
		capture_trigger();
	}
	currsmp_resume(cloop.currsmp);

	return 0;
}

void cloop_capture_cancel(void)
{
	currsmp_pause(cloop.currsmp);
	capture.state = CLOOP_CAPTURE_IDLE;
	currsmp_resume(cloop.currsmp);
}

void cloop_capture_get_info(struct cloop_capture_info *info)
{
	info->state = capture.state;
	info->samples = CAPTURE_N;
	info->pretrigger = capture.pre;
	info->decim = capture.decim;
	info->period = (float)capture.decim /
		       (float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ;
	info->has_meas_angle = feedback_has_measured_angle(cloop.feedback);
}

int cloop_capture_get(uint32_t idx, struct cloop_capture_sample *sample)
{
	const int16_t *s;

	if (capture.state != CLOOP_CAPTURE_DONE) {
		return -EBUSY;
	}

	if (idx >= CAPTURE_N) {
		return -EINVAL;
	}

	s = capture.buf[(capture.wr + idx) % CAPTURE_N];
	sample->i_d = s[CAP_I_D] / CAP_K_NORM;
	sample->i_q = s[CAP_I_Q] / CAP_K_NORM;
	sample->i_q_ref = s[CAP_I_Q_REF] / CAP_K_NORM;
	sample->v_d = s[CAP_V_D] / CAP_K_NORM;
	sample->v_q = s[CAP_V_Q] / CAP_K_NORM;
	sample->eangle = s[CAP_ANGLE] / CAP_K_ANGLE;
	sample->speed = s[CAP_SPEED] / CAP_K_SPEED;
	sample->v_bus = s[CAP_V_BUS] / CAP_K_VBUS;
	sample->meas_angle = s[CAP_MEAS_ANGLE] / CAP_K_MANGLE;

	return 0;
}
#endif /* CONFIG_SPINNER_CLOOP_CAPTURE */

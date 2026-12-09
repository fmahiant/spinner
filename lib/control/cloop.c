/*
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <arm_math.h>

#include <spinner/config.h>
#include <spinner/control/cloop.h>
#include <spinner/drivers/currsmp.h>
#include <spinner/drivers/feedback.h>
#include <spinner/drivers/svpwm.h>

#ifdef CONFIG_SPINNER_CLOOP_SPEED
#include "speed_ctrl.h"
#endif

#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
#include <spinner/control/turn_pulse.h>
#endif

LOG_MODULE_REGISTER(cloop, CONFIG_SPINNER_CLOOP_LOG_LEVEL);

#define CURRSMP_NODE DT_NODELABEL(currsmp)

/** Current full scale (A), 0 if unknown: needed for gains from the model. */
#define I_SCALE (DT_PROP_OR(CURRSMP_NODE, full_scale_current_ma, 0) * 1e-3f)
/** Regulation period: one regulation per PWM period. */
#define T_REG (1.0f / (float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)

#define PI_F 3.14159265358979f

/*
 * Feedback devices the board provides (devicetree), selected at run time by
 * the "fb/type" configuration value.
 */
#define FB_DEV(compat) DEVICE_DT_GET_OR_NULL(DT_COMPAT_GET_ANY_STATUS_OKAY(compat))

static const struct device *const fb_devs[SPINNER_FB_COUNT] = {
	[SPINNER_FB_NONE] = NULL,
	[SPINNER_FB_SENSORLESS] = FB_DEV(spinner_flux_observer),
	[SPINNER_FB_HALLS] = FB_DEV(st_stm32_halls),
	[SPINNER_FB_ENCODER] = FB_DEV(st_stm32_encoder),
	[SPINNER_FB_ANALOG] = FB_DEV(spinner_analog_encoder_feedback),
	[SPINNER_FB_AS5600] = FB_DEV(spinner_as5600_feedback),
};

static const struct device *fb_dev_of(enum spinner_fb_type type)
{
	return ((unsigned int)type < SPINNER_FB_COUNT) ? fb_devs[type] : NULL;
}

struct cloop {
	const struct device *currsmp;
	const struct device *feedback;
	/* high speed feedback (hybrid), NULL if not used */
	const struct device *fb_hs;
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
	/* current PI gains from the motor model (PI output in volts) */
	bool gains_from_motor;
	/* feedback in use this cycle (blended when hybrid) */
	float fb_eangle;
	float fb_speed;
	bool fb_valid;
	/* hybrid: weight of fb_hs (0..1), band start and slope (el. Hz),
	 * weight change per cycle
	 */
	float hs_w;
	float hs_lo;
	float hs_k;
	float hs_dw;
	/* feedback type that failed the last start */
	enum spinner_fb_type start_err_fb;
	/* SV-PWM faults (SVPWM_FAULT_*) that stopped the loop, 0: none */
	uint32_t fault;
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
	/* over the current speed period: voltage limited cycles, i_q sum */
	uint32_t sat_n;
	float iq_sum;
	/* voltage limited during the last speed period */
	bool v_limited;
#endif
};

/** SVM linear range limit (same as svm_set()). */
#define V_MAX 0.8660254037844386f

/** Bus voltage low-pass filter coefficient (tau ~1 ms at 30 kHz). */
#define V_BUS_ALPHA 0.03f

static struct cloop cloop;

static void fault_stop_handler(struct k_work *work);
static K_WORK_DEFINE(fault_stop_work, fault_stop_handler);

#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
#define CAPTURE_N CONFIG_SPINNER_CLOOP_CAPTURE_SAMPLES
#define CAPTURE_PRE 	(CAPTURE_N * CONFIG_SPINNER_CLOOP_CAPTURE_PRETRIGGER / 100)

/* int16 storage scales (value = raw / scale) */
#define CAP_K_NORM 8192.0f /* currents, voltages: +-4 */
#define CAP_K_ANGLE 100.0f /* deg: +-180 */
#define CAP_K_SPEED 10.0f  /* el. Hz: +-3276 */
#define CAP_K_VBUS 500.0f  /* V: +-65 */
#define CAP_K_MANGLE 50.0f /* deg: 0..360 (< 655) */
#define CAP_K_W 10000.0f   /* weight: 0..1 */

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
	CAP_HS_ANGLE,
	CAP_HS_W,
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
	float hs_eangle = 0.0f;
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

	if (cloop.fb_hs != NULL) {
		hs_eangle = feedback_get_eangle(cloop.fb_hs);
		if (hs_eangle >= 180.0f) {
			hs_eangle -= 360.0f;
		}
	}

	s = capture.buf[capture.wr];
	s[CAP_I_D] = cap_q(i_d, CAP_K_NORM);
	s[CAP_I_Q] = cap_q(i_q, CAP_K_NORM);
	s[CAP_I_Q_REF] = cap_q(cloop.i_q_ref, CAP_K_NORM);
	s[CAP_V_D] = cap_q(v_d, CAP_K_NORM);
	s[CAP_V_Q] = cap_q(v_q, CAP_K_NORM);
	s[CAP_ANGLE] = cap_q(eangle, CAP_K_ANGLE);
	s[CAP_SPEED] = cap_q(cloop.fb_speed, CAP_K_SPEED);
	s[CAP_V_BUS] = cap_q(cloop.v_bus, CAP_K_VBUS);
	s[CAP_MEAS_ANGLE] =
		cap_q(feedback_get_measured_angle(cloop.feedback), CAP_K_MANGLE);
	s[CAP_HS_ANGLE] = cap_q(hs_eangle, CAP_K_ANGLE);
	s[CAP_HS_W] = cap_q(cloop.hs_w, CAP_K_W);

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
#define SPEED_I_Q_START (spinner_cfg.cloop.iq_start)

/**
 * Margin (fraction of cloop/iq_max) above the measured i_q allowed to the
 * speed loop while the voltage is limited: the voltage stays saturated (full
 * speed), but the integrator cannot store a current that does not flow.
 */
#define SPEED_SAT_MARGIN 0.1f

/**
 * @brief Speed loop output range from the last speed period.
 *
 * When the current loop was voltage limited most of the period (speed
 * reference above what the bus voltage allows), the measured i_q is all
 * the current it can drive: the reachable output is limited to it (plus a
 * margin), in the direction it saturates. Without this, the integrator
 * winds up to cloop/iq_max, and a later speed decrease first has to unwind
 * it, then overshoots into braking (regeneration: bus voltage rise).
 */
static void speed_range_update(void)
{
	const float n = (float)CONFIG_SPINNER_CLOOP_SPEED_DIV;
	const float margin = SPEED_SAT_MARGIN * cloop.speed.out_max;
	const float iq = cloop.iq_sum / n;

	cloop.v_limited = (2U * cloop.sat_n) > CONFIG_SPINNER_CLOOP_SPEED_DIV;
	cloop.sat_n = 0U;
	cloop.iq_sum = 0.0f;

	cloop.speed.out_hi = cloop.speed.out_max;
	cloop.speed.out_lo = -cloop.speed.out_max;

	if (cloop.v_limited) {
		if (iq >= 0.0f) {
			cloop.speed.out_hi = iq + margin;
		} else {
			cloop.speed.out_lo = iq - margin;
		}
	}
}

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
	speed_range_update();

	if (!cloop.fb_valid) {
		cloop.speed_active = false;
		cloop.speed_from_startup = true;
		cloop.i_q_ref = SPEED_I_Q_START;
		return;
	}

	speed = cloop.fb_speed;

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
 * @brief Hybrid feedback: blend from the sensor to the high speed feedback.
 *
 * The high speed feedback (sensorless) tracks the sensor, which gives it a
 * starting point, and is valid once they agree. Its weight then follows the
 * sensor speed over the band below fb/hs_rpm, slew limited (obs/blend_ms for
 * a full hand-over) so that the angle never steps; it returns to 0 (sensor)
 * when the high speed feedback loses lock or the speed drops.
 *
 * @warning Regulation IRQ, after the sensor update.
 */
static void hybrid_step(const struct feedback_input *in)
{
	const struct device *hs = cloop.fb_hs;
	float target = 0.0f;
	float d;

	feedback_set_reference(hs, cloop.fb_eangle, cloop.fb_speed,
			       cloop.fb_valid);
	feedback_update(hs, in);

	if (cloop.fb_valid && feedback_is_valid(hs)) {
		target = (fabsf(cloop.fb_speed) - cloop.hs_lo) * cloop.hs_k;
		target = CLAMP(target, 0.0f, 1.0f);
	}

	if (cloop.hs_w < target) {
		cloop.hs_w = MIN(cloop.hs_w + cloop.hs_dw, target);
	} else if (cloop.hs_w > target) {
		cloop.hs_w = MAX(cloop.hs_w - cloop.hs_dw, target);
	}

	if (cloop.hs_w <= 0.0f) {
		return;
	}

	d = feedback_get_eangle(hs) - cloop.fb_eangle;
	if (d >= 180.0f) {
		d -= 360.0f;
	} else if (d < -180.0f) {
		d += 360.0f;
	}

	cloop.fb_eangle += cloop.hs_w * d;
	if (cloop.fb_eangle >= 360.0f) {
		cloop.fb_eangle -= 360.0f;
	} else if (cloop.fb_eangle < 0.0f) {
		cloop.fb_eangle += 360.0f;
	}

	cloop.fb_speed += cloop.hs_w * (feedback_get_speed(hs) - cloop.fb_speed);
}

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

	/*
	 * Power stage trip (break input): the outputs are off by hardware
	 * until the next start, so regulating would only wind up the PI
	 * controllers. Stop the loop (from a thread) and report the fault.
	 */
	if (cloop.fault != 0U) {
		return;
	}

	cloop.fault = svpwm_get_faults(cloop.svpwm);
	if (cloop.fault != 0U) {
		cloop.i_d = 0.0f;
		cloop.i_q = 0.0f;
		cloop.v_d = 0.0f;
		cloop.v_q = 0.0f;
		(void)k_work_submit(&fault_stop_work);
		return;
	}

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

	if (cloop.gains_from_motor) {
		/* PI output in volts (phase) -> fraction of Vbus, see svm_set() */
		cloop.v_scale = 1.5f / (cloop.v_bus > 0.0f ? cloop.v_bus
							  : spinner_cfg.cloop.vbus);
	}
	feedback_update(cloop.feedback, &fb_in);
	cloop.fb_eangle = feedback_get_eangle(cloop.feedback);
	cloop.fb_speed = feedback_get_speed(cloop.feedback);
	cloop.fb_valid = feedback_is_valid(cloop.feedback);

	if (cloop.fb_hs != NULL) {
		hybrid_step(&fb_in);
	}

#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
	turn_pulse_update(cloop.feedback, cloop.fb_eangle, cloop.fb_speed);
#endif

#ifdef CONFIG_SPINNER_CLOOP_SPEED
	speed_regulate();
#endif

	eangle = cloop.fb_eangle;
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

#ifdef CONFIG_SPINNER_CLOOP_SPEED
	/* speed loop anti-windup: voltage limit and achieved i_q */
	if (v_mod > 0.99f * V_MAX) {
		cloop.sat_n++;
	}
	cloop.iq_sum += i_q;
#endif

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

/**
 * @brief Current PI gains from the configuration.
 *
 * From the motor model when its R and L, the current full scale and a
 * bandwidth are known (pole/zero cancellation: Kp = L wc, Ki = R wc, per
 * sample: * Ts; error in normalized current (* I_SCALE -> A), output in
 * volts, divided by the bus voltage on every cycle). Otherwise the
 * normalized cloop/cur_kp, cloop/cur_ki.
 *
 * Call with the regulation paused or stopped.
 */
static void current_gains_apply(void)
{
	const float r = spinner_cfg.motor.rs;
	const float l = spinner_cfg.motor.ls * 1e-3f;
	const float wc = 2.0f * PI_F * spinner_cfg.cloop.cur_bw;
	float old_scale = cloop.v_scale;
	float kp, ki;

	cloop.gains_from_motor = (wc > 0.0f) && (r > 0.0f) && (l > 0.0f) &&
				 (I_SCALE > 0.0f);

	if (cloop.gains_from_motor) {
		kp = l * wc * I_SCALE;
		ki = r * wc * T_REG * I_SCALE;
		cloop.v_scale = 1.5f / (cloop.v_bus > 0.0f ? cloop.v_bus
							   : spinner_cfg.cloop.vbus);
	} else {
		kp = spinner_cfg.cloop.cur_kp;
		ki = spinner_cfg.cloop.cur_ki;
		cloop.v_scale = 1.0f;
	}

	/* the integrator (previous output) keeps its normalized value */
	if (old_scale > 0.0f) {
		cloop.pid_i_q.state[2] *= old_scale / cloop.v_scale;
		cloop.pid_i_d.state[2] *= old_scale / cloop.v_scale;
	}

	pid_set_gains(&cloop.pid_i_q, kp, ki);
	pid_set_gains(&cloop.pid_i_d, kp, ki);
}

#ifdef CONFIG_SPINNER_CLOOP_SPEED
/** Speed PI settings from the configuration (regulation paused/stopped). */
static void speed_params_apply(void)
{
	cloop.speed.kp = spinner_cfg.cloop.speed_kp;
	cloop.speed.ki = spinner_cfg.cloop.speed_ki;
	cloop.speed.out_max = spinner_cfg.cloop.iq_max;
	cloop.speed.integ = speed_ctrl_clamp(cloop.speed.integ,
					     cloop.speed.out_max);
	cloop.speed.acc = spinner_cfg.cloop.speed_acc;
}
#endif

/** Hybrid hand-over band from the configuration (regulation paused). */
static void hybrid_params_apply(void)
{
	const float hi = spinner_cfg.fb.hs_rpm * spinner_cfg.motor.pole_pairs /
			 60.0f;
	const float lo = hi * (1.0f - spinner_cfg.fb.hs_band * 0.01f);
	const float blend_ticks = spinner_cfg.obs.blend_ms * 1e-3f /
				  T_REG;

	cloop.hs_lo = lo;
	cloop.hs_k = (hi > lo) ? 1.0f / (hi - lo) : 0.0f;
	cloop.hs_dw = (blend_ticks > 1.0f) ? 1.0f / blend_ticks : 1.0f;
}

/** Feedback device selected by the configuration (NULL: none/absent). */
static const struct device *fb_selected(void)
{
	return fb_dev_of(spinner_cfg_fb_type());
}

/** Feedback parameter matching a configuration entry, -1 if none. */
static int fb_param_of(const struct spinner_cfg_entry *e)
{
	if (e->val == &spinner_cfg.fb.pll_bw) {
		return FEEDBACK_PARAM_PLL_BW;
	} else if (e->val == &spinner_cfg.fb.latency_us) {
		return FEEDBACK_PARAM_LATENCY_US;
	}

	return -1;
}

/** Write a live value and apply it (regulation paused or stopped). */
static int live_apply(const struct spinner_cfg_entry *e, float val)
{
	const struct device *fb = fb_selected();
	int param = fb_param_of(e);
	int ret;

	if (param >= 0) {
		/* the driver may have a narrower range: check before writing */
		if (fb != NULL) {
			ret = feedback_set_param(fb, (enum feedback_param)param,
						 val);
			if ((ret < 0) && (ret != -ENOTSUP)) {
				return ret;
			}
		}
		/* hybrid: the high speed feedback shares the PLL settings */
		if (cloop.running && (cloop.fb_hs != NULL)) {
			(void)feedback_set_param(cloop.fb_hs,
						 (enum feedback_param)param, val);
		}
		spinner_cfg_write(e, val);
		return 0;
	}

	spinner_cfg_write(e, val);
	current_gains_apply();
	hybrid_params_apply();
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	speed_params_apply();
#endif

	return 0;
}

static int cfg_apply_do(const struct spinner_cfg_entry *e, float val)
{
	int ret;

	if (((e->val == &spinner_cfg.fb.type) ||
	     (e->val == &spinner_cfg.fb.hs_type)) &&
	    ((enum spinner_fb_type)(int)val != SPINNER_FB_NONE) &&
	    (fb_dev_of((enum spinner_fb_type)(int)val) == NULL)) {
		return -ENODEV;
	}

	if (!cloop.running) {
		if ((e->flags & SPINNER_CFG_LIVE) != 0U) {
			return live_apply(e, val);
		}
		spinner_cfg_write(e, val);
		return 0;
	}

	if ((e->flags & SPINNER_CFG_LIVE) == 0U) {
		return -EBUSY;
	}

	currsmp_pause(cloop.currsmp);
	ret = live_apply(e, val);
	currsmp_resume(cloop.currsmp);

	return ret;
}

static int cfg_apply(const struct spinner_cfg_entry *e, float val)
{
	int ret = cfg_apply_do(e, val);

#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
	if (ret == 0) {
		turn_pulse_cfg_applied(e);
	}
#endif

	return ret;
}

static bool cfg_is_idle(void)
{
	return !cloop.running;
}

static const struct spinner_cfg_hooks cfg_hooks = {
	.apply = cfg_apply,
	.is_idle = cfg_is_idle,
};

static int cloop_init(void)
{
	cloop.currsmp = DEVICE_DT_GET(DT_NODELABEL(currsmp));
	cloop.svpwm = DEVICE_DT_GET(DT_NODELABEL(svpwm));

	cloop.i_q_ref = 0.0f;
	cloop.i_d_ref = 0.0f;

	cloop.pid_i_q.Kd = 0.0f;
	arm_pid_init_f32(&cloop.pid_i_q, 1);
	cloop.pid_i_d.Kd = 0.0f;
	arm_pid_init_f32(&cloop.pid_i_d, 1);
	current_gains_apply();

#ifdef CONFIG_SPINNER_CLOOP_SPEED
	cloop.speed.dt = (float)CONFIG_SPINNER_CLOOP_SPEED_DIV * T_REG;
	speed_params_apply();
#endif

	spinner_cfg_set_hooks(&cfg_hooks);

	currsmp_configure(cloop.currsmp, regulate, NULL);

#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
	turn_pulse_init();
#endif

	return 0;
}

SYS_INIT(cloop_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

static void fault_stop_handler(struct k_work *work)
{
	uint32_t fault = cloop.fault;

	ARG_UNUSED(work);

	if (!cloop.running) {
		return;
	}

	cloop_stop();

	LOG_ERR("Power stage trip (break%s%s): outputs off, loop stopped",
		(fault & SVPWM_FAULT_BREAK) != 0U ? " BKIN" : "",
		(fault & SVPWM_FAULT_BREAK2) != 0U ? " BKIN2" : "");
}

/*******************************************************************************
 * Public
 ******************************************************************************/

int cloop_start(void)
{
	const enum spinner_fb_type hs_type = spinner_cfg_fb_hs_type();
	const struct device *fb;
	const struct device *hs = NULL;
	int ret;

	if (cloop.running) {
		return -EALREADY;
	}

	cloop.start_err_fb = spinner_cfg_fb_type();

	fb = fb_selected();
	if (fb == NULL) {
		return -ENODEV;
	}

	ret = feedback_reset(fb);
	if (ret < 0) {
		return ret;
	}

	if (hs_type != SPINNER_FB_NONE) {
		cloop.start_err_fb = hs_type;
		hs = fb_dev_of(hs_type);
		if (hs == NULL) {
			return -ENODEV;
		}
		/* tracks the sensor: not the sensor itself, rpm band */
		if ((hs == fb) || !feedback_has_reference(hs) ||
		    (spinner_cfg.motor.pole_pairs <= 0.0f)) {
			return -EINVAL;
		}
		ret = feedback_reset(hs);
		if (ret < 0) {
			return ret;
		}
	}

	cloop.feedback = fb;
	cloop.fb_hs = hs;
	cloop.fault = 0U;
	cloop.hs_w = 0.0f;
	cloop.fb_eangle = 0.0f;
	cloop.fb_speed = 0.0f;
	cloop.fb_valid = false;
	hybrid_params_apply();

	arm_pid_reset_f32(&cloop.pid_i_q);
	arm_pid_reset_f32(&cloop.pid_i_d);

	cloop.v_alpha_prev = 0.0f;
	cloop.v_beta_prev = 0.0f;
	cloop.v_bus = 0.0f;
	cloop.i_d = 0.0f;
	cloop.i_q = 0.0f;
	cloop.v_d = 0.0f;
	cloop.v_q = 0.0f;
	current_gains_apply();
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	speed_params_apply();
#endif

#ifdef CONFIG_SPINNER_CLOOP_SPEED
	cloop.sat_n = 0U;
	cloop.iq_sum = 0.0f;
	cloop.v_limited = false;
	cloop.speed.out_hi = cloop.speed.out_max;
	cloop.speed.out_lo = -cloop.speed.out_max;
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

#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
	turn_pulse_start();
#endif

	currsmp_start(cloop.currsmp);
	svpwm_start(cloop.svpwm);
	cloop.running = true;

	return 0;
}

void cloop_stop(void)
{
	svpwm_stop(cloop.svpwm);
	currsmp_stop(cloop.currsmp);
	cloop.running = false;
#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
	turn_pulse_stop();
#endif
}

const struct device *cloop_get_feedback(void)
{
	return cloop.running ? cloop.feedback : fb_selected();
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
		cloop.sat_n = 0U;
		cloop.iq_sum = 0.0f;
		cloop.i_d_ref = 0.0f;
		if ((cloop.feedback == NULL) ||
		    !feedback_is_valid(cloop.feedback)) {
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

bool cloop_is_running(void)
{
	return cloop.running;
}

bool cloop_feedback_available(enum spinner_fb_type type)
{
	return fb_dev_of(type) != NULL;
}

enum spinner_fb_type cloop_start_failed_fb(void)
{
	return cloop.start_err_fb;
}

void cloop_get_status(struct cloop_status *status)
{
	/* the device in use while running, else the one selected */
	const struct device *fb = cloop.running ? cloop.feedback : fb_selected();
	const struct device *hs;

	status->running = cloop.running;
	status->fault = cloop.fault;
	status->i_d = cloop.i_d;
	status->i_q = cloop.i_q;
	status->i_d_ref = cloop.i_d_ref;
	status->i_q_ref = cloop.i_q_ref;
	status->v_d = cloop.v_d;
	status->v_q = cloop.v_q;
	status->v_bus = cloop.v_bus;
	status->fb_type = spinner_cfg_fb_type();
	status->fb_present = (fb != NULL);
	if (cloop.running) {
		/* as used by the loop (blended when hybrid) */
		status->eangle = cloop.fb_eangle;
		status->speed = cloop.fb_speed;
	} else {
		status->eangle = (fb != NULL) ? feedback_get_eangle(fb) : 0.0f;
		status->speed = (fb != NULL) ? feedback_get_speed(fb) : 0.0f;
	}
	status->has_meas_angle = (fb != NULL) && feedback_has_measured_angle(fb);
	status->meas_angle = (fb != NULL) ? feedback_get_measured_angle(fb) : 0.0f;
	status->fb_state = (fb != NULL) ? feedback_get_state_name(fb) : NULL;
	status->hs_type = spinner_cfg_fb_hs_type();
	hs = cloop.running ? cloop.fb_hs : fb_dev_of(status->hs_type);
	status->hs_present = (hs != NULL);
	status->hs_state = (hs != NULL) ? feedback_get_state_name(hs) : NULL;
	status->hs_weight = cloop.running ? cloop.hs_w : 0.0f;
	status->hs_eangle = (hs != NULL) ? feedback_get_eangle(hs) : 0.0f;
	status->hs_speed = (hs != NULL) ? feedback_get_speed(hs) : 0.0f;
	status->gains_from_motor = cloop.gains_from_motor;
	/* normalized gains at the present bus voltage */
	status->i_kp = cloop.pid_i_q.Kp * cloop.v_scale;
	status->i_ki = cloop.pid_i_q.Ki * cloop.v_scale;
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	status->speed_mode = cloop.speed_mode;
	status->speed_active = cloop.speed_active;
	status->speed_ref = cloop.speed.ref;
	status->speed_ref_ramp = cloop.speed.ref_ramp;
	status->v_limited = cloop.running && cloop.v_limited;
#else
	status->v_limited = false;
	status->speed_mode = false;
	status->speed_active = false;
	status->speed_ref = 0.0f;
	status->speed_ref_ramp = 0.0f;
#endif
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
	info->has_meas_angle = (cloop.feedback != NULL) &&
			       feedback_has_measured_angle(cloop.feedback);
	info->has_hs = (cloop.fb_hs != NULL);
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
	sample->hs_eangle = s[CAP_HS_ANGLE] / CAP_K_ANGLE;
	sample->hs_weight = s[CAP_HS_W] / CAP_K_W;

	return 0;
}
#endif /* CONFIG_SPINNER_CLOOP_CAPTURE */

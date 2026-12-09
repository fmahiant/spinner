/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Sensorless feedback: non-linear flux observer + PLL + startup sequencer.
 *
 * Hybrid operation (fb/hs_type sensorless, with a sensor as fb/type): the
 * startup sequence is replaced by tracking. The control loop gives the
 * sensor angle and speed on every cycle (feedback_set_reference()); the
 * observer starts from them, runs on its own, and is valid once it agrees
 * with the sensor during obs/lock_ms. The loop then blends from the sensor
 * to the observer above a speed.
 *
 * References:
 * - R. Ortega, L. Praly, A. Astolfi, J. Lee, K. Nam, "Estimation of rotor
 *   position and speed of permanent magnet synchronous motors with
 *   guaranteed stability", IEEE TCST, 2011.
 * - J. Lee, J. Hong, K. Nam, R. Ortega, L. Praly, A. Astolfi, "Sensorless
 *   control of surface-mount permanent-magnet synchronous motors based on a
 *   nonlinear observer", IEEE TPEL, 2010.
 */

#define DT_DRV_COMPAT spinner_flux_observer

#include <math.h>

#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <arm_math.h>

#include <spinner/config.h>
#include <spinner/drivers/feedback.h>

LOG_MODULE_REGISTER(flux_observer, CONFIG_SPINNER_FEEDBACK_LOG_LEVEL);

/*******************************************************************************
 * Private
 ******************************************************************************/

#define PI_F 3.14159265358979f
#define TWO_PI_F (2.0f * PI_F)
#define RAD_TO_DEG (180.0f / PI_F)
#define DEG_TO_RAD (PI_F / 180.0f)

/** Regulation (observer) rate: one regulation per PWM period. */
#define F_REG ((float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)
#define T_REG (1.0f / F_REG)

/** PLL damping factor. */
#define PLL_ZETA 0.707f

/** Lost lock: PLL speed below this fraction of ramp speed during lock-ms. */
#define LOST_LOCK_RATIO 0.3f

/** Tracking: filtered angle agreement with the reference for lock (rad). */
#define TRACK_ANGLE_TOL (30.0f * DEG_TO_RAD)
/** Tracking: restart from the reference beyond this filtered error (rad). */
#define TRACK_RESEED (60.0f * DEG_TO_RAD)

enum flux_observer_state {
	/** Fixed angle, rotor is pulled to the forced angle. */
	STATE_ALIGN,
	/** Forced angle, speed ramp (I/f). */
	STATE_RAMP,
	/** Forced angle, constant speed, waiting for observer lock. */
	STATE_WAIT_LOCK,
	/** Forced -> observer angle blending. */
	STATE_BLEND,
	/** Observer angle. */
	STATE_CLOSED,
	/** Hybrid: observer runs next to the sensor, not (yet) in agreement. */
	STATE_TRACK,
	/** Hybrid: observer agrees with the sensor (valid). */
	STATE_TRACK_LOCKED,
};

/** Settings, computed from the configuration at each start. */
struct flux_observer_params {
	/* motor (SI units) */
	float r;
	float l;
	float lambda;
	/* scaling of normalized loop quantities */
	float i_scale;
	/* bus voltage used when not measured (V) */
	float v_bus_fallback;
	/* observer gain (gamma / 2) */
	float gamma_half;
	/* PLL gains */
	float pll_kp;
	float pll_ki;
	/* startup */
	uint32_t align_ticks;
	uint32_t lock_ticks;
	uint32_t blend_ticks;
	float ramp_omega;
	float ramp_acc;
	float lock_tol;
	/* hybrid: agreement filter coefficient (per cycle) */
	float track_k;
};

struct flux_observer_config {
	/* current full scale (A), 0 if unknown */
	float i_scale;
};

struct flux_observer_data {
	struct flux_observer_params p;
	float pll_wn;
	enum flux_observer_state state;
	uint32_t ticks;
	/* observer state (flux, Wb) */
	float x_alpha;
	float x_beta;
	/* observer raw angle (rad) */
	float theta_obs;
	/* PLL */
	float theta_pll;
	float omega_pll;
	/* forced (open-loop) current angle and speed */
	float theta_f;
	float omega_f;
	/* blending factor 0..1 */
	float blend;
	/* output angle (rad, 0..2pi) */
	float theta;
	/* hybrid: tracking a sensor instead of the startup sequence */
	bool track;
	bool seeded;
	bool ref_valid;
	float ref_theta;
	float ref_omega;
	/* filtered angle (rad) and speed (rad/s) errors to the reference */
	float e_angle;
	float e_speed;
};

/** Wrap angle to [-pi, pi). */
static inline float wrap_pi(float a)
{
	while (a >= PI_F) {
		a -= TWO_PI_F;
	}
	while (a < -PI_F) {
		a += TWO_PI_F;
	}

	return a;
}

/** Wrap angle to [0, 2pi). */
static inline float wrap_2pi(float a)
{
	while (a >= TWO_PI_F) {
		a -= TWO_PI_F;
	}
	while (a < 0.0f) {
		a += TWO_PI_F;
	}

	return a;
}

static void observer_step(const struct flux_observer_params *config,
			  struct flux_observer_data *data,
			  const struct feedback_input *in)
{
	float i_a, i_b, v_a, v_b, v_scale;
	float eta_a, eta_b, err;

	/* normalized v (fraction of Vbus) -> phase volts, see svm_set() */
	v_scale = (in->v_bus > 0.0f ? in->v_bus : config->v_bus_fallback) *
		  (2.0f / 3.0f);

	i_a = in->i_alpha * config->i_scale;
	i_b = in->i_beta * config->i_scale;
	v_a = in->v_alpha * v_scale;
	v_b = in->v_beta * v_scale;

	/* rotor flux estimate and its magnitude error */
	eta_a = data->x_alpha - config->l * i_a;
	eta_b = data->x_beta - config->l * i_b;
	err = config->lambda * config->lambda - (eta_a * eta_a + eta_b * eta_b);

	/* integrate (forward Euler) */
	data->x_alpha += T_REG * (v_a - config->r * i_a +
				  config->gamma_half * eta_a * err);
	data->x_beta += T_REG * (v_b - config->r * i_b +
				 config->gamma_half * eta_b * err);

	eta_a = data->x_alpha - config->l * i_a;
	eta_b = data->x_beta - config->l * i_b;

	data->theta_obs = atan2f(eta_b, eta_a);
}

static void pll_step(const struct flux_observer_params *config,
		     struct flux_observer_data *data)
{
	float e;

	e = wrap_pi(data->theta_obs - data->theta_pll);

	data->omega_pll += config->pll_ki * e * T_REG;
	data->theta_pll = wrap_2pi(
		data->theta_pll + (data->omega_pll + config->pll_kp * e) * T_REG);
}

static void observer_reset(const struct flux_observer_params *config,
			   struct flux_observer_data *data)
{
	/* start from rotor aligned at 0 (avoids observer singularity at 0) */
	data->x_alpha = config->lambda;
	data->x_beta = 0.0f;
	data->theta_obs = 0.0f;
	data->theta_pll = 0.0f;
	data->omega_pll = 0.0f;
}

static void startup_reset(struct flux_observer_data *data)
{
	data->state = STATE_ALIGN;
	data->ticks = 0U;
	data->theta_f = 0.0f;
	data->omega_f = 0.0f;
	data->blend = 0.0f;
}

/*
 * The current loop applies the reference current along q, i.e. at
 * angle + 90 deg. In open loop we want the current vector at theta_f, so the
 * reported angle is theta_f - 90 deg. At the end of the alignment the rotor
 * d axis sits at theta_f = 0, consistent with observer_reset().
 */
static inline float forced_eangle(const struct flux_observer_data *data)
{
	return data->theta_f - PI_F / 2.0f;
}

static void startup_step(const struct flux_observer_params *config,
			 struct flux_observer_data *data)
{
	float theta_ol;

	data->ticks++;

	/* forced angle generator */
	if (data->state == STATE_RAMP) {
		data->omega_f += config->ramp_acc * T_REG;
		if (data->omega_f >= config->ramp_omega) {
			data->omega_f = config->ramp_omega;
			data->state = STATE_WAIT_LOCK;
			data->ticks = 0U;
		}
	}

	data->theta_f = wrap_2pi(data->theta_f + data->omega_f * T_REG);
	theta_ol = forced_eangle(data);

	switch (data->state) {
	case STATE_ALIGN:
		data->theta = wrap_2pi(theta_ol);
		if (data->ticks >= config->align_ticks) {
			observer_reset(config, data);
			data->state = STATE_RAMP;
			data->ticks = 0U;
		}
		break;

	case STATE_RAMP:
		data->theta = wrap_2pi(theta_ol);
		break;

	case STATE_WAIT_LOCK:
		data->theta = wrap_2pi(theta_ol);
		if (fabsf(data->omega_pll - data->omega_f) >
		    config->lock_tol * data->omega_f) {
			data->ticks = 0U;
		} else if (data->ticks >= config->lock_ticks) {
			data->state = STATE_BLEND;
			data->ticks = 0U;
			data->blend = 0.0f;
		}
		break;

	case STATE_BLEND:
		data->blend += 1.0f / (float)config->blend_ticks;
		if (data->blend >= 1.0f) {
			data->blend = 1.0f;
			data->state = STATE_CLOSED;
			data->ticks = 0U;
		}
		data->theta = wrap_2pi(
			theta_ol +
			data->blend * wrap_pi(data->theta_pll - theta_ol));
		break;

	case STATE_CLOSED:
		data->theta = data->theta_pll;
		if (fabsf(data->omega_pll) >
		    LOST_LOCK_RATIO * config->ramp_omega) {
			data->ticks = 0U;
		} else if (data->ticks >= config->lock_ticks) {
			/* observer no longer reliable: restart sequence */
			startup_reset(data);
			observer_reset(config, data);
		}
		break;

	default:
		break;
	}
}

/** Hybrid: restart the observer and PLL from the reference. */
static void track_seed(const struct flux_observer_params *config,
		       struct flux_observer_data *data,
		       const struct feedback_input *in)
{
	float s, c;

	arm_sin_cos_f32(data->ref_theta * RAD_TO_DEG, &s, &c);

	/* x = L i + lambda (cos, sin): rotor flux along the reference */
	data->x_alpha = config->l * in->i_alpha * config->i_scale +
			config->lambda * c;
	data->x_beta = config->l * in->i_beta * config->i_scale +
		       config->lambda * s;
	data->theta_obs = data->ref_theta;
	data->theta_pll = data->ref_theta;
	data->omega_pll = data->ref_omega;
	data->seeded = true;
	data->state = STATE_TRACK;
	data->ticks = 0U;
	data->e_angle = 0.0f;
	data->e_speed = 0.0f;
}

/** Hybrid: run the observer next to the sensor and check agreement. */
static void track_step(const struct flux_observer_params *config,
		       struct flux_observer_data *data,
		       const struct feedback_input *in)
{
	float e_angle, e_speed;

	if (!data->ref_valid) {
		/* sensor aligning/calibrating: nothing to start from */
		data->seeded = false;
		data->state = STATE_TRACK;
		data->ticks = 0U;
		data->theta = data->ref_theta;
		return;
	}

	if (!data->seeded) {
		track_seed(config, data, in);
	}

	observer_step(config, data, in);
	pll_step(config, data);
	data->theta = data->theta_pll;

	/*
	 * Errors are low-pass filtered (~lock_ms / 4): the sensor may have
	 * errors that vary over a turn (e.g. analog output nonlinearity, times
	 * the pole pairs), which the observer rightly does not follow.
	 */
	data->e_angle += config->track_k *
			 (wrap_pi(data->theta_pll - data->ref_theta) -
			  data->e_angle);
	data->e_speed += config->track_k *
			 ((data->omega_pll - data->ref_omega) - data->e_speed);
	e_angle = fabsf(data->e_angle);
	e_speed = fabsf(data->e_speed);

	if (e_angle > TRACK_RESEED) {
		/* diverged (e.g. too slow for the observer) */
		track_seed(config, data, in);
		return;
	}

	/* no agreement at standstill (relative tolerance): never valid there */
	if ((e_angle <= TRACK_ANGLE_TOL) &&
	    (e_speed <= config->lock_tol * fabsf(data->ref_omega))) {
		if ((data->state == STATE_TRACK) &&
		    (++data->ticks >= config->lock_ticks)) {
			data->state = STATE_TRACK_LOCKED;
		}
	} else {
		data->state = STATE_TRACK;
		data->ticks = 0U;
	}
}

/*******************************************************************************
 * API
 ******************************************************************************/

static float flux_observer_get_eangle(const struct device *dev)
{
	struct flux_observer_data *data = dev->data;

	return data->theta * RAD_TO_DEG;
}

static float flux_observer_get_speed(const struct device *dev)
{
	struct flux_observer_data *data = dev->data;

	/* electrical Hz (same unit as halls_stm32) */
	return data->omega_pll / TWO_PI_F;
}

static const char *flux_observer_get_state_name(const struct device *dev)
{
	static const char *const names[] = {
		[STATE_ALIGN] = "align",
		[STATE_RAMP] = "ramp",
		[STATE_WAIT_LOCK] = "wait-lock",
		[STATE_BLEND] = "blend",
		[STATE_CLOSED] = "closed",
		[STATE_TRACK] = "track",
		[STATE_TRACK_LOCKED] = "locked",
	};
	struct flux_observer_data *data = dev->data;
	enum flux_observer_state state = data->state;

	if ((unsigned int)state >= ARRAY_SIZE(names)) {
		return "?";
	}

	return names[state];
}

static bool flux_observer_is_valid(const struct device *dev)
{
	struct flux_observer_data *data = dev->data;

	/*
	 * PLL is locked from the blend on: speed is the rotor speed (the angle
	 * still converges from forced to observer during the blend). Handing
	 * over to outer loops here avoids applying the startup current as
	 * torque during the whole blend.
	 */
	if (data->track) {
		return data->state == STATE_TRACK_LOCKED;
	}

	return (data->state >= STATE_BLEND) && (data->state <= STATE_CLOSED);
}

static void flux_observer_set_reference(const struct device *dev,
					float eangle, float speed, bool valid)
{
	struct flux_observer_data *data = dev->data;

	data->ref_theta = wrap_2pi(eangle * DEG_TO_RAD);
	data->ref_omega = speed * TWO_PI_F;
	data->ref_valid = valid;
}

static void flux_observer_update(const struct device *dev,
				 const struct feedback_input *in)
{
	struct flux_observer_data *data = dev->data;
	const struct flux_observer_params *config = &data->p;

	if (data->track) {
		track_step(config, data, in);
		return;
	}

	/* observer + PLL run in all states so they are converged at hand-over */
	if (data->state != STATE_ALIGN) {
		observer_step(config, data, in);
		pll_step(config, data);
	}

	startup_step(config, data);
}

#define MS_TO_TICKS(ms) MAX(1U, (uint32_t)((ms) * 1e-3f * F_REG))

static void pll_set(struct flux_observer_data *data, float wn)
{
	data->pll_wn = wn;
	data->p.pll_kp = 2.0f * PLL_ZETA * wn;
	data->p.pll_ki = wn * wn;
}

static int flux_observer_reset(const struct device *dev)
{
	const struct flux_observer_config *config = dev->config;
	struct flux_observer_data *data = dev->data;
	struct flux_observer_params *p = &data->p;
	const float lambda = spinner_cfg.motor.flux * 1e-3f;
	const float ramp_omega = spinner_cfg.obs.ramp_hz * TWO_PI_F;

	if ((spinner_cfg.motor.rs <= 0.0f) || (spinner_cfg.motor.ls <= 0.0f) ||
	    (lambda <= 0.0f)) {
		LOG_ERR("Sensorless needs motor/rs, motor/ls and motor/flux");
		return -EINVAL;
	}

	if (config->i_scale <= 0.0f) {
		LOG_ERR("Sensorless needs currsmp full-scale-current-ma");
		return -EINVAL;
	}

	p->r = spinner_cfg.motor.rs;
	p->l = spinner_cfg.motor.ls * 1e-3f;
	p->lambda = lambda;
	p->i_scale = config->i_scale;
	p->v_bus_fallback = spinner_cfg.cloop.vbus;
	p->gamma_half = 0.5f * spinner_cfg.obs.bw / (lambda * lambda);
	p->align_ticks = MS_TO_TICKS(spinner_cfg.fb.align_ms);
	p->lock_ticks = MS_TO_TICKS(spinner_cfg.obs.lock_ms);
	p->blend_ticks = MS_TO_TICKS(spinner_cfg.obs.blend_ms);
	p->ramp_omega = ramp_omega;
	p->ramp_acc = ramp_omega / (spinner_cfg.obs.ramp_ms * 1e-3f);
	p->lock_tol = spinner_cfg.obs.lock_tol * 0.01f;
	p->track_k = MIN(1.0f, 4.0f / (float)p->lock_ticks);
	pll_set(data, spinner_cfg.fb.pll_bw);

	LOG_DBG("R=%d mOhm L=%d uH lambda=%d uWb, f_reg=%d Hz",
		(int)(p->r * 1e3f), (int)(p->l * 1e6f), (int)(p->lambda * 1e6f),
		(int)F_REG);

	/* hybrid: high speed feedback next to a sensor */
	data->track = (spinner_cfg_fb_hs_type() == SPINNER_FB_SENSORLESS) &&
		      (spinner_cfg_fb_type() != SPINNER_FB_SENSORLESS);

	startup_reset(data);
	observer_reset(p, data);
	data->theta = wrap_2pi(forced_eangle(data));

	if (data->track) {
		data->state = STATE_TRACK;
		data->seeded = false;
		data->ref_valid = false;
		data->ref_theta = 0.0f;
		data->ref_omega = 0.0f;
		data->theta = 0.0f;
	}

	return 0;
}

static int flux_observer_get_param(const struct device *dev,
				   enum feedback_param param, float *val)
{
	struct flux_observer_data *data = dev->data;

	if (param != FEEDBACK_PARAM_PLL_BW) {
		return -ENOTSUP;
	}

	*val = data->pll_wn;

	return 0;
}

static int flux_observer_set_param(const struct device *dev,
				   enum feedback_param param, float val)
{
	struct flux_observer_data *data = dev->data;

	if (param != FEEDBACK_PARAM_PLL_BW) {
		return -ENOTSUP;
	}

	if (!(val >= 10.0f) || (val > 0.05f * TWO_PI_F * F_REG)) {
		return -EINVAL;
	}

	pll_set(data, val);

	return 0;
}

static const struct feedback_driver_api flux_observer_driver_api = {
	.get_param = flux_observer_get_param,
	.set_param = flux_observer_set_param,
	.get_eangle = flux_observer_get_eangle,
	.get_speed = flux_observer_get_speed,
	.update = flux_observer_update,
	.reset = flux_observer_reset,
	.get_state_name = flux_observer_get_state_name,
	.is_valid = flux_observer_is_valid,
	.set_reference = flux_observer_set_reference,
};

/*******************************************************************************
 * Init
 ******************************************************************************/

static int flux_observer_init(const struct device *dev)
{
	struct flux_observer_data *data = dev->data;

	/* settings come from the configuration at each start */
	data->state = STATE_ALIGN;
	data->theta = 0.0f;

	return 0;
}

#define CURRSMP_NODE DT_NODELABEL(currsmp)

#define FLUX_OBSERVER_DEFINE(n)                                                \
	static const struct flux_observer_config flux_observer_config_##n = {  \
		.i_scale = DT_PROP_OR(CURRSMP_NODE, full_scale_current_ma, 0) * \
			   1e-3f,                                              \
	};                                                                     \
                                                                              \
	static struct flux_observer_data flux_observer_data_##n;               \
                                                                              \
	DEVICE_DT_INST_DEFINE(n, flux_observer_init, NULL,                     \
			      &flux_observer_data_##n,                         \
			      &flux_observer_config_##n, POST_KERNEL,          \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE,              \
			      &flux_observer_driver_api);

DT_INST_FOREACH_STATUS_OKAY(FLUX_OBSERVER_DEFINE)

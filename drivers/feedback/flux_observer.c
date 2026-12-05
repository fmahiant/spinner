/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Sensorless feedback: non-linear flux observer + PLL + startup sequencer.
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

#include <spinner/drivers/feedback.h>

LOG_MODULE_REGISTER(flux_observer, CONFIG_SPINNER_FEEDBACK_LOG_LEVEL);

/*******************************************************************************
 * Private
 ******************************************************************************/

#define PI_F 3.14159265358979f
#define TWO_PI_F (2.0f * PI_F)
#define RAD_TO_DEG (180.0f / PI_F)

/** Regulation (observer) rate: one regulation per PWM period. */
#define F_REG ((float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)
#define T_REG (1.0f / F_REG)

/** PLL damping factor. */
#define PLL_ZETA 0.707f

/** Lost lock: PLL speed below this fraction of ramp speed during lock-ms. */
#define LOST_LOCK_RATIO 0.3f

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
};

struct flux_observer_config {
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
};

struct flux_observer_data {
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

static void observer_step(const struct flux_observer_config *config,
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

static void pll_step(const struct flux_observer_config *config,
		     struct flux_observer_data *data)
{
	float e;

	e = wrap_pi(data->theta_obs - data->theta_pll);

	data->omega_pll += config->pll_ki * e * T_REG;
	data->theta_pll = wrap_2pi(
		data->theta_pll + (data->omega_pll + config->pll_kp * e) * T_REG);
}

static void observer_reset(const struct flux_observer_config *config,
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

static void startup_step(const struct flux_observer_config *config,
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
	return data->state >= STATE_BLEND;
}

static void flux_observer_update(const struct device *dev,
				 const struct feedback_input *in)
{
	const struct flux_observer_config *config = dev->config;
	struct flux_observer_data *data = dev->data;

	/* observer + PLL run in all states so they are converged at hand-over */
	if (data->state != STATE_ALIGN) {
		observer_step(config, data, in);
		pll_step(config, data);
	}

	startup_step(config, data);
}

static void flux_observer_reset(const struct device *dev)
{
	const struct flux_observer_config *config = dev->config;
	struct flux_observer_data *data = dev->data;

	startup_reset(data);
	observer_reset(config, data);
	data->theta = wrap_2pi(forced_eangle(data));
}

static const struct feedback_driver_api flux_observer_driver_api = {
	.get_eangle = flux_observer_get_eangle,
	.get_speed = flux_observer_get_speed,
	.update = flux_observer_update,
	.reset = flux_observer_reset,
	.get_state_name = flux_observer_get_state_name,
	.is_valid = flux_observer_is_valid,
};

/*******************************************************************************
 * Init
 ******************************************************************************/

static int flux_observer_init(const struct device *dev)
{
	const struct flux_observer_config *config = dev->config;

	ARG_UNUSED(config); /* only used when debug logging is enabled */

	LOG_DBG("R=%d mOhm L=%d uH lambda=%d uWb, f_reg=%d Hz",
		(int)(config->r * 1e3f), (int)(config->l * 1e6f),
		(int)(config->lambda * 1e6f), (int)F_REG);

	flux_observer_reset(dev);

	return 0;
}

#define MS_TO_TICKS(ms) MAX(1U, (uint32_t)((uint64_t)(ms) * \
				CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ / 1000U))

#define MOTOR(n) DT_INST_PHANDLE(n, motor)
#define CURRSMP_NODE DT_NODELABEL(currsmp)
#define LAMBDA(n) (DT_PROP_OR(MOTOR(n), flux_linkage_uwb, 1) * 1e-6f)
#define PLL_WN(n) ((float)DT_INST_PROP(n, pll_bandwidth))
#define RAMP_OMEGA(n) (DT_INST_PROP(n, ramp_speed_dhz) * 0.1f * TWO_PI_F)

#define FLUX_OBSERVER_DEFINE(n)                                                \
	BUILD_ASSERT(DT_NODE_HAS_PROP(MOTOR(n), phase_resistance_mohm) &&      \
		     DT_NODE_HAS_PROP(MOTOR(n), phase_inductance_uh) &&        \
		     DT_NODE_HAS_PROP(MOTOR(n), flux_linkage_uwb),             \
		     "motor needs phase-resistance-mohm, "                     \
		     "phase-inductance-uh and flux-linkage-uwb");              \
	BUILD_ASSERT(DT_PROP_OR(MOTOR(n), flux_linkage_uwb, 0) > 0,            \
		     "flux-linkage-uwb must be > 0");                          \
	BUILD_ASSERT(DT_NODE_HAS_PROP(CURRSMP_NODE, full_scale_current_ma),    \
		     "currsmp needs full-scale-current-ma");                   \
	BUILD_ASSERT(DT_INST_PROP(n, ramp_ms) > 0, "ramp-ms must be > 0");     \
	BUILD_ASSERT(DT_INST_NODE_HAS_PROP(n, vbus_mv) ||                      \
		     DT_NODE_HAS_PROP(DT_NODELABEL(currsmp), vbus_channel),    \
		     "vbus-mv is required without bus voltage sampling");      \
                                                                               \
	static const struct flux_observer_config flux_observer_config_##n = {  \
		.r = DT_PROP_OR(MOTOR(n), phase_resistance_mohm, 0) * 1e-3f,   \
		.l = DT_PROP_OR(MOTOR(n), phase_inductance_uh, 0) * 1e-6f,     \
		.lambda = LAMBDA(n),                                           \
		.i_scale = DT_PROP_OR(CURRSMP_NODE, full_scale_current_ma, 0) * \
			   1e-3f,                                              \
		.v_bus_fallback = DT_INST_PROP_OR(n, vbus_mv, 0) * 1e-3f,      \
		.gamma_half = 0.5f * DT_INST_PROP(n, observer_bandwidth) /    \
			      (LAMBDA(n) * LAMBDA(n)),                         \
		.pll_kp = 2.0f * PLL_ZETA * PLL_WN(n),                         \
		.pll_ki = PLL_WN(n) * PLL_WN(n),                               \
		.align_ticks = MS_TO_TICKS(DT_INST_PROP(n, align_ms)),         \
		.lock_ticks = MS_TO_TICKS(DT_INST_PROP(n, lock_ms)),           \
		.blend_ticks = MS_TO_TICKS(DT_INST_PROP(n, blend_ms)),         \
		.ramp_omega = RAMP_OMEGA(n),                                   \
		.ramp_acc = RAMP_OMEGA(n) /                                    \
			    (DT_INST_PROP(n, ramp_ms) * 1e-3f),                \
		.lock_tol = DT_INST_PROP(n, lock_tolerance_pct) * 0.01f,       \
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

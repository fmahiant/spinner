/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Feedback from an absolute angle sensor with an analog output (e.g. AS5600
 * OUT pin), converted by the current sampling ADC as its auxiliary channel.
 *
 * feedback_update() runs in the regulation IRQ right after the conversion:
 * every cycle brings a new sample, tracked by a PLL (enc_track.h) with a
 * glitch gate (the output passes through intermediate levels when it jumps
 * at the 0/360 deg wrap).
 */

#define DT_DRV_COMPAT spinner_analog_encoder_feedback

#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <spinner/drivers/currsmp.h>
#include <spinner/drivers/feedback.h>

#include "enc_track.h"

LOG_MODULE_REGISTER(analog_encoder_feedback, CONFIG_SPINNER_FEEDBACK_LOG_LEVEL);

/*******************************************************************************
 * Private
 ******************************************************************************/

/** Regulation rate: one regulation (and one sample) per PWM period. */
#define F_REG ((float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)
#define T_REG (1.0f / F_REG)

/** PLL damping factor. */
#define PLL_ZETA 0.707f

/** Samples before the PLL output is trusted (~3 ms at 30 kHz). */
#define SETTLE_SAMPLES 100U

/** Glitch gate: 20 deg mechanical, up to 1 ms in a row. */
#define GATE_TURNS (20.0f / 360.0f)
#define GATE_MAX_SAMPLES ((uint32_t)(1e-3f * F_REG))

/*
 * ADC saturation (fraction of full scale): the sensor output is at or beyond
 * a rail of the ADC range, so the sample does not tell the angle. Seen on
 * the C2208 (AS5600 OUT, 3.3 V supply) near the 0/360 deg wrap: the level
 * clips at full scale and maps to ~14 deg instead of ~358 deg, an error
 * below the glitch gate (about 110 deg el.) that reverses the torque and can
 * trap the rotor in an oscillation around the wrap. Such samples are
 * skipped (the PLL extrapolates), up to SAT_MAX_SAMPLES in a row; beyond
 * that they are used again so that tracking cannot drift away, and the state
 * reports it.
 */
#define SAT_LOW 0.002f
#define SAT_HIGH 0.998f
/*
 * Levels this far beyond the output range (turns, 4.5 deg) are not noise
 * around the wrap either (e.g. an oversampled average over a partly
 * saturated window): skipped the same way.
 */
#define FOLD_MAX 0.0125f
#define SAT_MAX_SAMPLES ((uint32_t)(3e-3f * F_REG))

struct analog_encoder_feedback_config {
	const struct device *currsmp;
	/* output level (fraction of ADC full scale) at 0 and 360 deg */
	float out_min;
	float out_span;
	/* tracking defaults (devicetree), copied to data->cfg at init */
	struct enc_track_cfg track;
	float pll_wn;
};

struct analog_encoder_feedback_data {
	/* last sample out of the output range */
	bool out_of_range;
	/* consecutive samples at an ADC rail (see SAT_LOW/SAT_HIGH) */
	uint32_t sat_run;
	struct enc_track track;
	/* tracking parameters in use (tunable at run time) */
	struct enc_track_cfg cfg;
	float pll_wn;
};

/*******************************************************************************
 * API
 ******************************************************************************/

static float analog_encoder_feedback_get_eangle(const struct device *dev)
{
	struct analog_encoder_feedback_data *data = dev->data;

	return data->track.eangle;
}

static float analog_encoder_feedback_get_speed(const struct device *dev)
{
	struct analog_encoder_feedback_data *data = dev->data;

	return enc_track_speed(&data->track, &data->cfg);
}

static void analog_encoder_feedback_update(const struct device *dev,
					   const struct feedback_input *in)
{
	const struct analog_encoder_feedback_config *config = dev->config;
	struct analog_encoder_feedback_data *data = dev->data;
	float level, meas;

	ARG_UNUSED(in);

	level = currsmp_get_aux(config->currsmp);
	meas = (level - config->out_min) / config->out_span;

	/* small excursions (noise around 0/360 deg) are folded back */
	data->out_of_range = (meas < -0.05f) || (meas > 1.05f);

	if ((level <= SAT_LOW) || (level >= SAT_HIGH) || (meas < -FOLD_MAX) ||
	    (meas > 1.0f + FOLD_MAX)) {
		if (data->sat_run < UINT32_MAX) {
			data->sat_run++;
		}
	} else {
		data->sat_run = 0U;
	}

	meas = enc_track_wrap1(meas);

	/* skip saturated samples, except before the PLL is seeded */
	enc_track_step(&data->track, &data->cfg, T_REG,
		       (data->sat_run == 0U) ||
			       (data->sat_run > SAT_MAX_SAMPLES) ||
			       (data->track.n_meas == 0U),
		       meas, 0.0f);
}

static void analog_encoder_feedback_reset(const struct device *dev)
{
	struct analog_encoder_feedback_data *data = dev->data;

	data->sat_run = 0U;
	enc_track_reset(&data->track);
}

static const char *analog_encoder_feedback_get_state_name(const struct device *dev)
{
	static const char *const names[] = {
		[ENC_TRACK_ALIGN_HOLD] = "align-hold",
		[ENC_TRACK_ALIGN_TURN] = "align-turn",
		[ENC_TRACK_RUN] = "run",
		[ENC_TRACK_ALIGN_FAILED] = "align-failed",
	};
	struct analog_encoder_feedback_data *data = dev->data;
	enum enc_track_state state = data->track.state;

	if (data->out_of_range) {
		return "sensor: output out of range";
	}

	if (data->sat_run > SAT_MAX_SAMPLES) {
		return "sensor: output at ADC rail or beyond range";
	}

	if ((unsigned int)state >= ARRAY_SIZE(names)) {
		return "?";
	}

	return names[state];
}

static bool analog_encoder_feedback_is_valid(const struct device *dev)
{
	struct analog_encoder_feedback_data *data = dev->data;

	return enc_track_valid(&data->track, &data->cfg);
}

static float analog_encoder_feedback_get_measured_angle(const struct device *dev)
{
	const struct analog_encoder_feedback_config *config = dev->config;

	/*
	 * Read the sensor level now rather than the last regulation sample:
	 * with a free running auxiliary ADC (currsmp aux-adc) the angle then
	 * also follows the shaft while the loop is stopped (turning it by
	 * hand); with the injected sequence it is the last sample anyway.
	 */
	return enc_track_wrap1((currsmp_get_aux(config->currsmp) -
				config->out_min) /
			       config->out_span) *
	       360.0f;
}

static int analog_encoder_feedback_get_param(const struct device *dev,
					     enum feedback_param param,
					     float *val)
{
	struct analog_encoder_feedback_data *data = dev->data;

	switch (param) {
	case FEEDBACK_PARAM_PLL_BW:
		*val = data->pll_wn;
		return 0;
	case FEEDBACK_PARAM_LATENCY_US:
		*val = data->cfg.latency * 1e6f;
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int analog_encoder_feedback_set_param(const struct device *dev,
					     enum feedback_param param,
					     float val)
{
	struct analog_encoder_feedback_data *data = dev->data;

	switch (param) {
	case FEEDBACK_PARAM_PLL_BW:
		/* the discrete PLL stays well behaved far below F_REG */
		if (!(val >= 10.0f) || (val > 0.05f * 2.0f * 3.14159265f * F_REG)) {
			return -EINVAL;
		}
		data->pll_wn = val;
		data->cfg.alpha = 2.0f * PLL_ZETA * val * T_REG;
		data->cfg.beta = val * val * T_REG;
		return 0;
	case FEEDBACK_PARAM_LATENCY_US:
		if (!(val >= 0.0f) || (val > 20000.0f)) {
			return -EINVAL;
		}
		data->cfg.latency = val * 1e-6f;
		return 0;
	default:
		return -ENOTSUP;
	}
}

static const struct feedback_driver_api analog_encoder_feedback_driver_api = {
	.get_param = analog_encoder_feedback_get_param,
	.set_param = analog_encoder_feedback_set_param,
	.get_eangle = analog_encoder_feedback_get_eangle,
	.get_speed = analog_encoder_feedback_get_speed,
	.update = analog_encoder_feedback_update,
	.reset = analog_encoder_feedback_reset,
	.get_state_name = analog_encoder_feedback_get_state_name,
	.is_valid = analog_encoder_feedback_is_valid,
	.get_measured_angle = analog_encoder_feedback_get_measured_angle,
};

/*******************************************************************************
 * Init
 ******************************************************************************/

static int analog_encoder_feedback_init(const struct device *dev)
{
	const struct analog_encoder_feedback_config *config = dev->config;
	struct analog_encoder_feedback_data *data = dev->data;

	if (!device_is_ready(config->currsmp)) {
		LOG_ERR("Current sampling device not ready");
		return -ENODEV;
	}

	data->cfg = config->track;
	data->pll_wn = config->pll_wn;
	enc_track_reset(&data->track);

	return 0;
}

#define PLL_WN(n) ((float)DT_INST_PROP(n, pll_bandwidth))
#define MOTOR(n) DT_INST_PHANDLE(n, motor)
#define CURRSMP(n) DT_INST_PHANDLE(n, currsmp)
#define OUT_MIN(n) DT_INST_PROP_BY_IDX(n, output_range_permille, 0)
#define OUT_MAX(n) DT_INST_PROP_BY_IDX(n, output_range_permille, 1)

#define ANALOG_ENCODER_FEEDBACK_DEFINE(n)                                      \
	BUILD_ASSERT(DT_NODE_HAS_PROP(CURRSMP(n), aux_channel),                \
		     "currsmp needs aux-channel (sensor output)");             \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, output_range_permille) == 2,          \
		     "output-range-permille needs <min max>");                 \
	BUILD_ASSERT(OUT_MAX(n) > OUT_MIN(n) && OUT_MAX(n) <= 1000,            \
		     "output-range-permille: 0 <= min < max <= 1000");         \
                                                                               \
	static const struct analog_encoder_feedback_config                     \
		analog_encoder_feedback_config_##n = {                         \
		.currsmp = DEVICE_DT_GET(CURRSMP(n)),                          \
		.out_min = OUT_MIN(n) * 1e-3f,                                 \
		.out_span = (OUT_MAX(n) - OUT_MIN(n)) * 1e-3f,                 \
		.track = {                                                     \
			.alpha = 2.0f * PLL_ZETA * PLL_WN(n) * T_REG,          \
			.beta = PLL_WN(n) * PLL_WN(n) * T_REG,                 \
			.latency = DT_INST_PROP(n, latency_us) * 1e-6f,        \
			.pole_pairs = DT_PROP(MOTOR(n), pole_pairs),           \
			.align_step = DT_INST_PROP(n, align_ms) * 0.5e-3f,     \
			.settle = SETTLE_SAMPLES,                              \
			.gate = GATE_TURNS,                                    \
			.gate_max = GATE_MAX_SAMPLES,                          \
		},                                                             \
		.pll_wn = PLL_WN(n),                                           \
	};                                                                     \
                                                                               \
	static struct analog_encoder_feedback_data                             \
		analog_encoder_feedback_data_##n;                              \
                                                                               \
	DEVICE_DT_INST_DEFINE(n, analog_encoder_feedback_init, NULL,           \
			      &analog_encoder_feedback_data_##n,               \
			      &analog_encoder_feedback_config_##n, POST_KERNEL, \
			      CONFIG_SPINNER_FEEDBACK_ANALOG_ENCODER_INIT_PRIORITY, \
			      &analog_encoder_feedback_driver_api);

DT_INST_FOREACH_STATUS_OKAY(ANALOG_ENCODER_FEEDBACK_DEFINE)

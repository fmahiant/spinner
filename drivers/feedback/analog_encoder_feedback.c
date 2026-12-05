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

struct analog_encoder_feedback_config {
	const struct device *currsmp;
	/* output level (fraction of ADC full scale) at 0 and 360 deg */
	float out_min;
	float out_span;
	struct enc_track_cfg track;
};

struct analog_encoder_feedback_data {
	/* last sample out of the output range */
	bool out_of_range;
	struct enc_track track;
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
	const struct analog_encoder_feedback_config *config = dev->config;
	struct analog_encoder_feedback_data *data = dev->data;

	return enc_track_speed(&data->track, &config->track);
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
	meas = enc_track_wrap1(meas);

	enc_track_step(&data->track, &config->track, T_REG, true, meas, 0.0f);
}

static void analog_encoder_feedback_reset(const struct device *dev)
{
	struct analog_encoder_feedback_data *data = dev->data;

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

	if ((unsigned int)state >= ARRAY_SIZE(names)) {
		return "?";
	}

	return names[state];
}

static bool analog_encoder_feedback_is_valid(const struct device *dev)
{
	const struct analog_encoder_feedback_config *config = dev->config;
	struct analog_encoder_feedback_data *data = dev->data;

	return enc_track_valid(&data->track, &config->track);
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

static const struct feedback_driver_api analog_encoder_feedback_driver_api = {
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

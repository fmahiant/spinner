/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Feedback from an AS5600 magnetic angle sensor (I2C).
 *
 * A thread reads the raw angle at sample-rate-hz and publishes it with a
 * timestamp. The regulation IRQ (feedback_update()) tracks it with a PLL
 * (enc_track.h), extrapolating between samples.
 *
 * The regulation IRQ may be a zero latency IRQ, which irq_lock() does not
 * mask and which must not call kernel services (e.g. k_cycle_get_32()):
 * - samples are handed over through a double buffer (the IRQ always reads
 *   the slot the thread is not writing);
 * - time is counted in regulation cycles: the IRQ increments a counter that
 *   the thread reads to timestamp samples.
 */

#define DT_DRV_COMPAT spinner_as5600_feedback

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <spinner/drivers/feedback.h>

#include "enc_track.h"

LOG_MODULE_REGISTER(as5600_feedback, CONFIG_SPINNER_FEEDBACK_LOG_LEVEL);

/*******************************************************************************
 * Private
 ******************************************************************************/

#define AS5600_REG_CONF_H 0x07U
#define AS5600_REG_STATUS 0x0BU
#define AS5600_REG_RAW_ANGLE_H 0x0CU

#define AS5600_CONF_H_SF_MASK 0x03U
#define AS5600_CONF_H_FTH_POS 2U
#define AS5600_CONF_H_FTH_MASK (0x07U << AS5600_CONF_H_FTH_POS)

#define AS5600_STATUS_MH BIT(3)
#define AS5600_STATUS_ML BIT(4)
#define AS5600_STATUS_MD BIT(5)

#define AS5600_COUNTS 4096.0f

/** Magnet status is checked every N samples. */
#define STATUS_PERIOD 100U

/** Samples before the PLL output is trusted. */
#define SETTLE_SAMPLES 20U

/** PLL damping factor. */
#define PLL_ZETA 0.707f

/** Regulation rate: one regulation per PWM period. */
#define T_REG (1.0f / (float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)

enum sensor_status {
	SENSOR_NO_DATA,
	SENSOR_OK,
	SENSOR_NO_MAGNET,
	SENSOR_MAGNET_WEAK,
	SENSOR_MAGNET_STRONG,
	SENSOR_BUS_ERROR,
};

struct as5600_feedback_config {
	struct i2c_dt_spec i2c;
	uint32_t period_us;
	uint8_t sf;
	uint8_t fth;
	struct enc_track_cfg track;
	k_thread_stack_t *stack;
	size_t stack_size;
};

struct sample {
	/* regulation cycle count when sampled */
	uint32_t cycles;
	uint16_t raw;
	uint16_t seq;
};

struct as5600_feedback_data {
	/* thread -> IRQ */
	struct sample slot[2];
	volatile uint8_t active;
	volatile enum sensor_status status;
	uint32_t errors;
	/* IRQ (cycles is read by the thread) */
	volatile uint32_t cycles;
	uint16_t seq;
	/* last sample, mechanical angle (deg) */
	float meas_angle;
	struct enc_track track;
	/* thread */
	struct k_thread thread;
	struct k_timer timer;
};

static void publish(struct as5600_feedback_data *data, uint16_t raw,
		    uint32_t cycles)
{
	uint8_t next = data->active ^ 1U;
	struct sample *s = &data->slot[next];

	s->raw = raw;
	s->cycles = cycles;
	s->seq = data->slot[data->active].seq + 1U;

	/* slot contents must be visible before it becomes active */
	barrier_dmem_fence_full();

	data->active = next;
}

static int point_to_raw_angle(const struct as5600_feedback_config *config)
{
	uint8_t reg = AS5600_REG_RAW_ANGLE_H;

	/*
	 * The address pointer is not incremented when reading RAW ANGLE from
	 * its high byte: later reads need no register write.
	 */
	return i2c_write_dt(&config->i2c, &reg, 1U);
}

static enum sensor_status check_status(const struct as5600_feedback_config *config)
{
	uint8_t status;

	if (i2c_reg_read_byte_dt(&config->i2c, AS5600_REG_STATUS, &status) <
	    0) {
		return SENSOR_BUS_ERROR;
	}

	if ((status & AS5600_STATUS_MD) == 0U) {
		return SENSOR_NO_MAGNET;
	} else if ((status & AS5600_STATUS_ML) != 0U) {
		return SENSOR_MAGNET_WEAK;
	} else if ((status & AS5600_STATUS_MH) != 0U) {
		return SENSOR_MAGNET_STRONG;
	}

	return SENSOR_OK;
}

static void as5600_feedback_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	const struct as5600_feedback_config *config = dev->config;
	struct as5600_feedback_data *data = dev->data;
	uint32_t n = 0U;
	bool pointed = false;
	uint8_t buf[2];
	uint32_t t0, t1;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_timer_start(&data->timer, K_USEC(config->period_us),
		      K_USEC(config->period_us));

	for (;;) {
		(void)k_timer_status_sync(&data->timer);

		if ((n++ % STATUS_PERIOD) == 0U) {
			/* status read moves the address pointer */
			data->status = check_status(config);
			pointed = false;
		}

		if (!pointed) {
			if (point_to_raw_angle(config) < 0) {
				data->status = SENSOR_BUS_ERROR;
				data->errors++;
				continue;
			}
			pointed = true;
		}

		t0 = data->cycles;
		if (i2c_read_dt(&config->i2c, buf, sizeof(buf)) < 0) {
			data->status = SENSOR_BUS_ERROR;
			data->errors++;
			pointed = false;
			continue;
		}
		t1 = data->cycles;

		/* a magnet problem makes the angle meaningless */
		if ((data->status == SENSOR_NO_MAGNET) ||
		    (data->status == SENSOR_BUS_ERROR)) {
			continue;
		}

		/* sampled during the transfer: take its middle */
		publish(data, sys_get_be16(buf) & 0x0FFFU, t0 + (t1 - t0) / 2U);
	}
}

/*******************************************************************************
 * API
 ******************************************************************************/

static float as5600_feedback_get_eangle(const struct device *dev)
{
	struct as5600_feedback_data *data = dev->data;

	return data->track.eangle;
}

static float as5600_feedback_get_speed(const struct device *dev)
{
	const struct as5600_feedback_config *config = dev->config;
	struct as5600_feedback_data *data = dev->data;

	return enc_track_speed(&data->track, &config->track);
}

static void as5600_feedback_update(const struct device *dev,
				   const struct feedback_input *in)
{
	const struct as5600_feedback_config *config = dev->config;
	struct as5600_feedback_data *data = dev->data;
	const struct sample *s;
	uint32_t now;
	float age = 0.0f, meas = 0.0f;
	bool has_meas = false;

	ARG_UNUSED(in);

	now = data->cycles + 1U;
	data->cycles = now;

	/* the thread never writes the active slot */
	s = &data->slot[data->active];
	if (s->seq != data->seq) {
		data->seq = s->seq;
		has_meas = true;
		meas = (float)s->raw * (1.0f / AS5600_COUNTS);
		age = (float)(now - s->cycles) * T_REG;
		data->meas_angle = meas * 360.0f;
	}

	enc_track_step(&data->track, &config->track, T_REG, has_meas, meas,
		       age);
}

static void as5600_feedback_reset(const struct device *dev)
{
	struct as5600_feedback_data *data = dev->data;

	enc_track_reset(&data->track);
	data->seq = data->slot[data->active].seq;
}

static const char *as5600_feedback_get_state_name(const struct device *dev)
{
	static const char *const sensor_names[] = {
		[SENSOR_NO_DATA] = "sensor: no data",
		[SENSOR_OK] = "ok",
		[SENSOR_NO_MAGNET] = "sensor: no magnet",
		[SENSOR_MAGNET_WEAK] = "sensor: magnet too weak",
		[SENSOR_MAGNET_STRONG] = "sensor: magnet too strong",
		[SENSOR_BUS_ERROR] = "sensor: I2C error",
	};
	static const char *const track_names[] = {
		[ENC_TRACK_ALIGN_HOLD] = "align-hold",
		[ENC_TRACK_ALIGN_TURN] = "align-turn",
		[ENC_TRACK_RUN] = "run",
		[ENC_TRACK_ALIGN_FAILED] = "align-failed",
	};
	struct as5600_feedback_data *data = dev->data;
	enum sensor_status status = data->status;
	enum enc_track_state state = data->track.state;

	/* weak/strong magnet still gives an angle: report the tracking state */
	if ((status != SENSOR_OK) && (status != SENSOR_MAGNET_WEAK) &&
	    (status != SENSOR_MAGNET_STRONG) &&
	    ((unsigned int)status < ARRAY_SIZE(sensor_names))) {
		return sensor_names[status];
	}

	if ((unsigned int)state >= ARRAY_SIZE(track_names)) {
		return "?";
	}

	return track_names[state];
}

static float as5600_feedback_get_measured_angle(const struct device *dev)
{
	struct as5600_feedback_data *data = dev->data;

	return data->meas_angle;
}

static bool as5600_feedback_is_valid(const struct device *dev)
{
	const struct as5600_feedback_config *config = dev->config;
	struct as5600_feedback_data *data = dev->data;

	return enc_track_valid(&data->track, &config->track);
}

static const struct feedback_driver_api as5600_feedback_driver_api = {
	.get_eangle = as5600_feedback_get_eangle,
	.get_speed = as5600_feedback_get_speed,
	.update = as5600_feedback_update,
	.reset = as5600_feedback_reset,
	.get_state_name = as5600_feedback_get_state_name,
	.is_valid = as5600_feedback_is_valid,
	.get_measured_angle = as5600_feedback_get_measured_angle,
};

/*******************************************************************************
 * Init
 ******************************************************************************/

static int as5600_feedback_init(const struct device *dev)
{
	const struct as5600_feedback_config *config = dev->config;
	struct as5600_feedback_data *data = dev->data;
	uint8_t conf;
	int ret;

	data->status = SENSOR_NO_DATA;
	enc_track_reset(&data->track);

	if (!i2c_is_ready_dt(&config->i2c)) {
		LOG_ERR("I2C bus not ready");
		return -ENODEV;
	}

	/* filters (other CONF_H bits, e.g. watchdog, kept) */
	ret = i2c_reg_read_byte_dt(&config->i2c, AS5600_REG_CONF_H, &conf);
	if (ret == 0) {
		conf &= ~(AS5600_CONF_H_SF_MASK | AS5600_CONF_H_FTH_MASK);
		conf |= config->sf |
			(uint8_t)(config->fth << AS5600_CONF_H_FTH_POS);
		ret = i2c_reg_write_byte_dt(&config->i2c, AS5600_REG_CONF_H,
					    conf);
	}
	if (ret < 0) {
		/* keep going: the thread reports the bus state */
		LOG_ERR("Could not configure AS5600 filters (%d)", ret);
	}

	k_timer_init(&data->timer, NULL, NULL);
	(void)k_thread_create(&data->thread, config->stack, config->stack_size,
			      as5600_feedback_thread, (void *)dev, NULL, NULL,
			      CONFIG_SPINNER_FEEDBACK_AS5600_THREAD_PRIORITY,
			      0, K_NO_WAIT);
	k_thread_name_set(&data->thread, "as5600");

	return 0;
}

/* CONF.SF encoding: 16x -> 0, 8x -> 1, 4x -> 2, 2x -> 3 */
#define SF_BITS(n)                                                             \
	((DT_INST_PROP(n, slow_filter) == 2)   ? 3U                            \
	 : (DT_INST_PROP(n, slow_filter) == 4) ? 2U                            \
	 : (DT_INST_PROP(n, slow_filter) == 8) ? 1U                            \
					       : 0U)

#define PLL_WN(n) ((float)DT_INST_PROP(n, pll_bandwidth))
#define T_SAMPLE(n) (1.0f / (float)DT_INST_PROP(n, sample_rate_hz))
#define MOTOR(n) DT_INST_PHANDLE(n, motor)

#define AS5600_FEEDBACK_DEFINE(n)                                              \
	BUILD_ASSERT(DT_NODE_HAS_COMPAT(DT_INST_PHANDLE(n, sensor),            \
					ams_as5600),                           \
		     "sensor must be an ams,as5600 node");                     \
	BUILD_ASSERT(!IS_ENABLED(CONFIG_AMS_AS5600),                           \
		     "Zephyr AS5600 sensor driver would share the device");    \
	BUILD_ASSERT(DT_INST_PROP(n, fast_filter_threshold) <= 7,              \
		     "fast-filter-threshold must be 0..7");                    \
	BUILD_ASSERT(DT_INST_PROP(n, sample_rate_hz) > 0 &&                    \
		     DT_INST_PROP(n, sample_rate_hz) <= 10000,                 \
		     "sample-rate-hz must be 1..10000");                       \
                                                                               \
	K_THREAD_STACK_DEFINE(as5600_feedback_stack_##n,                       \
			      CONFIG_SPINNER_FEEDBACK_AS5600_THREAD_STACK_SIZE); \
                                                                               \
	static const struct as5600_feedback_config                             \
		as5600_feedback_config_##n = {                                 \
		.i2c = I2C_DT_SPEC_GET(DT_INST_PHANDLE(n, sensor)),            \
		.period_us = 1000000U / DT_INST_PROP(n, sample_rate_hz),       \
		.sf = SF_BITS(n),                                              \
		.fth = DT_INST_PROP(n, fast_filter_threshold),                 \
		.track = {                                                     \
			.alpha = 2.0f * PLL_ZETA * PLL_WN(n) * T_SAMPLE(n),    \
			.beta = PLL_WN(n) * PLL_WN(n) * T_SAMPLE(n),           \
			.latency = DT_INST_PROP(n, latency_us) * 1e-6f,        \
			.pole_pairs = DT_PROP(MOTOR(n), pole_pairs),           \
			.align_step = DT_INST_PROP(n, align_ms) * 0.5e-3f,     \
			.settle = SETTLE_SAMPLES,                              \
		},                                                             \
		.stack = as5600_feedback_stack_##n,                            \
		.stack_size = K_THREAD_STACK_SIZEOF(as5600_feedback_stack_##n), \
	};                                                                     \
                                                                               \
	static struct as5600_feedback_data as5600_feedback_data_##n;           \
                                                                               \
	DEVICE_DT_INST_DEFINE(n, as5600_feedback_init, NULL,                   \
			      &as5600_feedback_data_##n,                       \
			      &as5600_feedback_config_##n, POST_KERNEL,        \
			      CONFIG_SPINNER_FEEDBACK_AS5600_INIT_PRIORITY,    \
			      &as5600_feedback_driver_api);

DT_INST_FOREACH_STATUS_OKAY(AS5600_FEEDBACK_DEFINE)

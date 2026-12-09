/*
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Feedback from an incremental A/B (quadrature) encoder, STM32 timer in
 * encoder mode (x4).
 *
 * The counter wraps every mechanical turn (auto-reload = 4 x lines - 1), so
 * that it reads as an angle within a turn. The regulation IRQ reads it on
 * every cycle (feedback_update()) and tracks it with a PLL (enc_track.h),
 * which filters the quantization and provides the speed.
 *
 * The counter starts at an arbitrary position: the electrical offset and the
 * counting direction come from an alignment at the first start after boot
 * (or after the timer was used by another feedback, or the configuration
 * changed), as for absolute sensors. The index (Z) is not used.
 */

#define DT_DRV_COMPAT st_stm32_encoder

#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <stm32_ll_tim.h>

#include <spinner/config.h>
#include <spinner/drivers/feedback.h>
#include <spinner/utils/stm32_tim.h>

#include "enc_track.h"

LOG_MODULE_REGISTER(encoder_stm32, CONFIG_SPINNER_FEEDBACK_LOG_LEVEL);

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

struct encoder_stm32_config {
	TIM_TypeDef *timer;
	struct stm32_pclken pclken;
	const struct pinctrl_dev_config *pcfg;
};

struct encoder_stm32_data {
	/* counts per mechanical turn in use */
	uint32_t counts;
	struct enc_track track;
	struct enc_track_cfg cfg;
	float pll_wn;
};

static void pll_set(struct encoder_stm32_data *data, float wn)
{
	data->pll_wn = wn;
	data->cfg.alpha = 2.0f * PLL_ZETA * wn * T_REG;
	data->cfg.beta = wn * wn * T_REG;
}

static int timer_setup(const struct device *dev, uint32_t counts)
{
	const struct encoder_stm32_config *config = dev->config;
	const struct device *clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
	LL_TIM_InitTypeDef init;
	LL_TIM_ENCODER_InitTypeDef enc;
	int ret;

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("pinctrl setup failed (%d)", ret);
		return ret;
	}

	ret = clock_control_on(clk, (clock_control_subsys_t)&config->pclken);
	if (ret < 0) {
		LOG_ERR("Could not turn on timer clock (%d)", ret);
		return ret;
	}

	(void)LL_TIM_DeInit(config->timer);

	LL_TIM_StructInit(&init);
	init.Autoreload = counts - 1U;
	if (LL_TIM_Init(config->timer, &init) != SUCCESS) {
		LOG_ERR("Could not initialize timer");
		return -EIO;
	}

	LL_TIM_ENCODER_StructInit(&enc);
	enc.EncoderMode = LL_TIM_ENCODERMODE_X4_TI12;
	enc.IC1Filter = LL_TIM_IC_FILTER_FDIV1_N4;
	enc.IC2Filter = LL_TIM_IC_FILTER_FDIV1_N4;
	if (LL_TIM_ENCODER_Init(config->timer, &enc) != SUCCESS) {
		LOG_ERR("Could not initialize encoder mode");
		return -EIO;
	}

	LL_TIM_EnableCounter(config->timer);

	return 0;
}

static inline float encoder_read(const struct encoder_stm32_config *config,
				 const struct encoder_stm32_data *data)
{
	return (float)LL_TIM_GetCounter(config->timer) / (float)data->counts;
}

/*******************************************************************************
 * API
 ******************************************************************************/

static float encoder_stm32_get_eangle(const struct device *dev)
{
	struct encoder_stm32_data *data = dev->data;

	return data->track.eangle;
}

static float encoder_stm32_get_speed(const struct device *dev)
{
	struct encoder_stm32_data *data = dev->data;

	return enc_track_speed(&data->track, &data->cfg);
}

static void encoder_stm32_update(const struct device *dev,
				 const struct feedback_input *in)
{
	const struct encoder_stm32_config *config = dev->config;
	struct encoder_stm32_data *data = dev->data;

	ARG_UNUSED(in);

	enc_track_step(&data->track, &data->cfg, T_REG, true,
		       encoder_read(config, data), 0.0f);
}

static int encoder_stm32_reset(const struct device *dev)
{
	const struct encoder_stm32_config *config = dev->config;
	struct encoder_stm32_data *data = dev->data;
	uint32_t lines = (uint32_t)spinner_cfg.fb.enc_cpr;
	uint32_t pp = (uint32_t)spinner_cfg.motor.pole_pairs;
	uint32_t counts = 4U * lines;
	bool owned;
	int ret;

	if ((lines == 0U) || (pp == 0U)) {
		LOG_ERR("Encoder needs fb/enc_cpr and motor/pole_pairs");
		return -EINVAL;
	}

	if (!IS_TIM_32B_COUNTER_INSTANCE(config->timer) && (counts > 65536U)) {
		LOG_ERR("fb/enc_cpr: 16-bit timer, at most 16384 lines");
		return -EINVAL;
	}

	owned = stm32_tim_claim(config->timer, dev);
	if (!owned || (counts != data->counts)) {
		ret = timer_setup(dev, counts);
		if (ret < 0) {
			(void)stm32_tim_claim(config->timer, NULL);
			return ret;
		}
		data->counts = counts;
		/* counter restarted from 0: alignment is lost */
		data->track.calibrated = false;
	}

	if (pp != data->cfg.pole_pairs) {
		data->track.calibrated = false;
	}

	data->cfg.pole_pairs = pp;
	data->cfg.latency = spinner_cfg.fb.latency_us * 1e-6f;
	data->cfg.align_step = spinner_cfg.fb.align_ms * 0.5e-3f;
	data->cfg.settle = SETTLE_SAMPLES;
	data->cfg.gate = 0.0f;
	data->cfg.gate_max = 0U;
	pll_set(data, spinner_cfg.fb.pll_bw);

	enc_track_reset(&data->track);

	return 0;
}

static const char *encoder_stm32_get_state_name(const struct device *dev)
{
	static const char *const names[] = {
		[ENC_TRACK_ALIGN_HOLD] = "align-hold",
		[ENC_TRACK_ALIGN_TURN] = "align-turn",
		[ENC_TRACK_RUN] = "run",
		[ENC_TRACK_ALIGN_FAILED] = "align-failed",
	};
	struct encoder_stm32_data *data = dev->data;
	enum enc_track_state state = data->track.state;

	if ((unsigned int)state >= ARRAY_SIZE(names)) {
		return "?";
	}

	return names[state];
}

static bool encoder_stm32_is_valid(const struct device *dev)
{
	struct encoder_stm32_data *data = dev->data;

	return enc_track_valid(&data->track, &data->cfg);
}

static float encoder_stm32_get_measured_angle(const struct device *dev)
{
	const struct encoder_stm32_config *config = dev->config;
	struct encoder_stm32_data *data = dev->data;

	if (data->counts == 0U) {
		return 0.0f;
	}

	/* counter reading now: follows the shaft also while stopped */
	return encoder_read(config, data) * 360.0f;
}

static int encoder_stm32_get_param(const struct device *dev,
				   enum feedback_param param, float *val)
{
	struct encoder_stm32_data *data = dev->data;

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

static int encoder_stm32_set_param(const struct device *dev,
				   enum feedback_param param, float val)
{
	struct encoder_stm32_data *data = dev->data;

	switch (param) {
	case FEEDBACK_PARAM_PLL_BW:
		/* the discrete PLL stays well behaved far below F_REG */
		if (!(val >= 10.0f) || (val > 0.05f * 2.0f * 3.14159265f * F_REG)) {
			return -EINVAL;
		}
		pll_set(data, val);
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

static const struct feedback_driver_api encoder_stm32_driver_api = {
	.get_param = encoder_stm32_get_param,
	.set_param = encoder_stm32_set_param,
	.get_eangle = encoder_stm32_get_eangle,
	.get_speed = encoder_stm32_get_speed,
	.update = encoder_stm32_update,
	.reset = encoder_stm32_reset,
	.get_state_name = encoder_stm32_get_state_name,
	.is_valid = encoder_stm32_is_valid,
	.get_measured_angle = encoder_stm32_get_measured_angle,
};

/*******************************************************************************
 * Init
 ******************************************************************************/

static int encoder_stm32_init(const struct device *dev)
{
	struct encoder_stm32_data *data = dev->data;

	/* the timer may be shared: configured when this feedback starts */
	data->counts = 0U;
	pll_set(data, 300.0f);
	enc_track_uncalibrate(&data->track);

	return 0;
}

#define ENCODER_STM32_DEFINE(n)                                                \
	PINCTRL_DT_INST_DEFINE(n);                                             \
                                                                               \
	static const struct encoder_stm32_config encoder_stm32_config_##n = {  \
		.timer = (TIM_TypeDef *)DT_REG_ADDR(DT_INST_PARENT(n)),        \
		.pclken = STM32_CLOCK_INFO(0, DT_INST_PARENT(n)),              \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                     \
	};                                                                     \
                                                                               \
	static struct encoder_stm32_data encoder_stm32_data_##n;               \
                                                                               \
	DEVICE_DT_INST_DEFINE(n, encoder_stm32_init, NULL,                     \
			      &encoder_stm32_data_##n,                         \
			      &encoder_stm32_config_##n, POST_KERNEL,          \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE,              \
			      &encoder_stm32_driver_api);

DT_INST_FOREACH_STATUS_OKAY(ENCODER_STM32_DEFINE)

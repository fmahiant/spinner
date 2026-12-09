/*
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Feedback from 3 Hall sensors (120 deg), STM32 timer in Hall interface
 * mode.
 *
 * The timer XORs the three inputs and captures its free running counter on
 * every Hall edge (CH1 on TRC), with no interrupt: the regulation IRQ polls
 * the Hall state (feedback_update()) and, on a change, reads the edge time.
 *
 * Calibration (first start without stored angles): the current vector is
 * held at 0 deg el., then turned slowly by two electrical turns forward and
 * two backward. The rotor follows it: the mean current angle seen in each
 * Hall state (averaged over both directions, so that the rotor lag cancels)
 * is the electrical angle of the state centre. Any wiring order and
 * polarity works. The angles are written to the configuration (fb/hall1..6,
 * "config save" stores them).
 *
 * Running: on an edge the rotor is at the boundary between the two states
 * (midway between their centres); between edges the angle is extrapolated
 * at the speed measured over the last electrical turn (up to 6 edges),
 * never beyond the next boundary. At very low speed the angle is the centre
 * of the current state.
 */

#define DT_DRV_COMPAT st_stm32_halls

#include <math.h>
#include <string.h>

#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <stm32_ll_tim.h>

#include <arm_math.h>

#include <spinner/config.h>
#include <spinner/drivers/feedback.h>
#include <spinner/utils/stm32_tim.h>

LOG_MODULE_REGISTER(halls_stm32, CONFIG_SPINNER_FEEDBACK_LOG_LEVEL);

/*******************************************************************************
 * Private
 ******************************************************************************/

/** Regulation rate: one regulation (one poll) per PWM period. */
#define T_REG (1.0f / (float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)

/** Edge time base: ~10 MHz (32-bit timer), ~100 kHz (16-bit timer). */
#define TICK_HZ_32B 10000000U
#define TICK_HZ_16B 100000U

/** Calibration: current vector speed (el. deg/s) and turns each way. */
#define CAL_RATE 360.0f
#define CAL_TURNS 2.0f

/** Accepted spacing between consecutive state centres (deg el.). */
#define CAL_SPACING_MIN 20.0f
#define CAL_SPACING_MAX 100.0f

/** No edge for this long: standstill (speed 0, angle at state centre). */
#define STALL_S 0.25f

/** Speed is averaged over up to one electrical turn (6 edges). */
#define HIST_N 6U

/** Invalid states (000/111) in a row before reporting a sensor fault. */
#define BAD_MAX 30U

/* see enc_track.h: report a - 90 deg to hold the rotor d axis at a */
#define HOLD(a) ((a) < 90.0f ? (a) + 270.0f : (a) - 90.0f)

#define DEG(r) ((r) * (180.0f / 3.14159265358979f))

enum halls_state {
	CAL_HOLD,
	CAL_FWD,
	CAL_REV,
	CAL_FAILED,
	RUN,
};

struct halls_stm32_config {
	TIM_TypeDef *timer;
	struct stm32_pclken pclken;
	struct gpio_dt_spec h1;
	struct gpio_dt_spec h2;
	struct gpio_dt_spec h3;
	const struct pinctrl_dev_config *pcfg;
};

/** Hall state (1..6) -> angles, from the state centres. */
struct halls_map {
	float center[8];
	/* boundary between s and next[s] (deg el.) */
	float bound[8];
	/* width of state s (deg el.) */
	float width[8];
	uint8_t next[8];
	uint8_t prev[8];
};

struct halls_stm32_data {
	enum halls_state state;
	struct halls_map map;
	/* timer */
	float tick_hz;
	uint32_t mask;
	/* last valid Hall state, consecutive invalid reads */
	uint8_t hall;
	uint32_t bad;
	/* last edge: time (ticks), angle, direction (+1/-1, 0: unknown) */
	uint32_t edge_t;
	float edge_angle;
	int8_t dir;
	/* consecutive edges in the same direction (capped) */
	uint32_t run_edges;
	/* speed history: intervals (ticks) and travels (deg) */
	uint32_t hist_dt[HIST_N];
	float hist_da[HIST_N];
	uint32_t hist_n;
	uint32_t hist_i;
	/* outputs */
	float eangle;
	float speed;
	/* calibration */
	float cal_t;
	float cal_a;
	float cal_cos[8];
	float cal_sin[8];
	uint32_t cal_n[8];
	uint32_t cal_bad;
};

static inline float wrap360(float x)
{
	return x - 360.0f * floorf(x * (1.0f / 360.0f));
}

static uint8_t halls_read(const struct halls_stm32_config *config)
{
	return (uint8_t)((gpio_pin_get_raw(config->h3.port, config->h3.pin) << 2) |
			 (gpio_pin_get_raw(config->h2.port, config->h2.pin) << 1) |
			 gpio_pin_get_raw(config->h1.port, config->h1.pin));
}

static inline bool hall_valid(uint8_t h)
{
	return (h >= 1U) && (h <= 6U);
}

/**
 * Build the map from the state centres (deg el.): states sorted by angle,
 * each consecutive pair spaced by CAL_SPACING_MIN..MAX.
 */
static bool map_build(struct halls_map *m, const float center[8])
{
	uint8_t order[6];

	for (uint8_t s = 1U; s <= 6U; s++) {
		if (!(center[s] >= 0.0f) || !(center[s] <= 360.0f)) {
			return false;
		}
		m->center[s] = wrap360(center[s]);
		order[s - 1U] = s;
	}

	/* insertion sort by angle */
	for (int i = 1; i < 6; i++) {
		uint8_t s = order[i];
		int j = i - 1;

		while ((j >= 0) && (m->center[order[j]] > m->center[s])) {
			order[j + 1] = order[j];
			j--;
		}
		order[j + 1] = s;
	}

	for (int i = 0; i < 6; i++) {
		uint8_t s = order[i];
		uint8_t n = order[(i + 1) % 6];
		float d = wrap360(m->center[n] - m->center[s]);

		if ((d < CAL_SPACING_MIN) || (d > CAL_SPACING_MAX)) {
			return false;
		}

		m->next[s] = n;
		m->prev[n] = s;
		m->bound[s] = wrap360(m->center[s] + 0.5f * d);
	}

	for (uint8_t s = 1U; s <= 6U; s++) {
		m->width[s] = wrap360(m->bound[s] - m->bound[m->prev[s]]);
	}

	return true;
}

static void speed_reset(struct halls_stm32_data *data)
{
	data->hist_n = 0U;
	data->hist_i = 0U;
	data->run_edges = 0U;
	data->dir = 0;
	data->speed = 0.0f;
}

static void run_start(struct halls_stm32_data *data, uint8_t h, uint32_t now)
{
	speed_reset(data);
	data->state = RUN;
	data->hall = hall_valid(h) ? h : 1U;
	data->edge_t = now;
	data->edge_angle = data->map.center[data->hall];
	data->eangle = data->edge_angle;
}

static void on_edge(struct halls_stm32_data *data, uint8_t h, uint32_t t)
{
	const struct halls_map *m = &data->map;
	uint8_t last = data->hall;
	uint32_t dt = (t - data->edge_t) & data->mask;
	int8_t dir;

	data->hall = h;
	data->edge_t = t;

	if (h == m->next[last]) {
		dir = 1;
		data->edge_angle = m->bound[last];
	} else if (h == m->prev[last]) {
		dir = -1;
		data->edge_angle = m->bound[h];
	} else {
		/* skipped a state (noise, or a wrong map): start over */
		speed_reset(data);
		data->edge_angle = m->center[h];
		return;
	}

	if (dir != data->dir) {
		/* reversal (or first edge): this edge is the time reference */
		speed_reset(data);
		data->dir = dir;
	} else if (data->run_edges >= 1U) {
		data->hist_dt[data->hist_i] = dt;
		data->hist_da[data->hist_i] = m->width[last];
		data->hist_i = (data->hist_i + 1U) % HIST_N;
		if (data->hist_n < HIST_N) {
			data->hist_n++;
		}
	}

	if (data->run_edges < UINT32_MAX) {
		data->run_edges++;
	}
}

static void run_step(const struct halls_stm32_config *config,
		     struct halls_stm32_data *data)
{
	const struct halls_map *m = &data->map;
	uint32_t cap, now, elapsed, sum_dt = 0U;
	float sum_da = 0.0f, t_el, sp, delta;
	uint8_t h, h2;

	/* an edge between the two reads: handled on the next cycle */
	h = halls_read(config);
	cap = LL_TIM_IC_GetCaptureCH1(config->timer);
	h2 = halls_read(config);
	now = LL_TIM_GetCounter(config->timer);

	if (!hall_valid(h)) {
		if (data->bad < UINT32_MAX) {
			data->bad++;
		}
	} else {
		data->bad = 0U;
		if ((h == h2) && (h != data->hall)) {
			on_edge(data, h, cap);
		}
	}

	elapsed = (now - data->edge_t) & data->mask;
	t_el = (float)elapsed / data->tick_hz;

	for (uint32_t i = 0U; i < data->hist_n; i++) {
		sum_dt += data->hist_dt[i];
		sum_da += data->hist_da[i];
	}

	if ((data->hist_n == 0U) || (t_el > STALL_S) || (sum_dt == 0U)) {
		if (t_el > STALL_S) {
			speed_reset(data);
		}
		data->speed = 0.0f;
		data->eangle = m->center[data->hall];
		return;
	}

	/* |speed| (el. turns/s) over the last edges */
	sp = (sum_da / 360.0f) / ((float)sum_dt / data->tick_hz);

	/* overdue edge: slowing down, at most one state width since */
	if ((float)elapsed > 2.0f * (float)sum_dt / (float)data->hist_n) {
		sp = fminf(sp, (m->width[data->hall] / 360.0f) / t_el);
	}

	delta = fminf(360.0f * sp * t_el, m->width[data->hall]);
	data->eangle = wrap360(data->edge_angle + (float)data->dir * delta);
	data->speed = (float)data->dir * sp;
}

static void cal_finish(struct halls_stm32_data *data)
{
	float center[8] = {0};
	uint32_t total = 0U;

	for (uint8_t s = 1U; s <= 6U; s++) {
		total += data->cal_n[s];
		if (data->cal_n[s] == 0U) {
			LOG_ERR("Calibration: Hall state %u never seen", s);
			data->state = CAL_FAILED;
			return;
		}
		center[s] = wrap360(DEG(atan2f(data->cal_sin[s], data->cal_cos[s])));
	}

	if (data->cal_bad > total / 100U) {
		LOG_ERR("Calibration: %u invalid Hall states (000/111)",
			data->cal_bad);
		data->state = CAL_FAILED;
		return;
	}

	if (!map_build(&data->map, center)) {
		LOG_ERR("Calibration: states not ~60 deg apart (wiring, "
			"rotor blocked or not enough current?)");
		data->state = CAL_FAILED;
		return;
	}

	for (uint8_t s = 1U; s <= 6U; s++) {
		/* 0.1 deg resolution is plenty, and prints nicely */
		spinner_cfg.fb.hall[s - 1U] = roundf(center[s] * 10.0f) * 0.1f;
		LOG_INF("Hall state %u: %d deg el.", s, (int)center[s]);
	}
}

static void cal_step(const struct halls_stm32_config *config,
		     struct halls_stm32_data *data)
{
	const float hold = spinner_cfg.fb.align_ms * 1e-3f;
	const float travel = 360.0f * CAL_TURNS;
	uint8_t h = halls_read(config);

	data->cal_t += T_REG;

	switch (data->state) {
	case CAL_HOLD:
		data->cal_a = 0.0f;
		if (data->cal_t >= hold) {
			data->state = CAL_FWD;
			data->cal_t = 0.0f;
		}
		break;
	case CAL_FWD:
		data->cal_a = fminf(CAL_RATE * data->cal_t, travel);
		if (data->cal_a >= travel) {
			data->state = CAL_REV;
			data->cal_t = 0.0f;
		}
		break;
	case CAL_REV:
		data->cal_a = fmaxf(travel - CAL_RATE * data->cal_t, 0.0f);
		if (data->cal_a <= 0.0f) {
			cal_finish(data);
			if (data->state != CAL_FAILED) {
				run_start(data, h,
					  LL_TIM_GetCounter(config->timer));
			}
			return;
		}
		break;
	default:
		break;
	}

	if ((data->state == CAL_FWD) || (data->state == CAL_REV)) {
		if (hall_valid(h)) {
			float sn, cs;

			/* CMSIS: degrees, no libm range reduction */
			arm_sin_cos_f32(wrap360(data->cal_a) - 180.0f, &sn, &cs);
			data->cal_cos[h] -= cs;
			data->cal_sin[h] -= sn;
			data->cal_n[h]++;
		} else {
			data->cal_bad++;
		}
	}

	data->eangle = HOLD(wrap360(data->cal_a));
	data->speed = 0.0f;
}

static int timer_setup(const struct device *dev)
{
	const struct halls_stm32_config *config = dev->config;
	struct halls_stm32_data *data = dev->data;
	const struct device *clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
	LL_TIM_InitTypeDef init;
	uint32_t tim_clk, psc;
	bool is32;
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

	ret = stm32_tim_clk_get(&config->pclken, &tim_clk);
	if (ret < 0) {
		return ret;
	}

	is32 = IS_TIM_32B_COUNTER_INSTANCE(config->timer);
	psc = MAX(tim_clk / (is32 ? TICK_HZ_32B : TICK_HZ_16B), 1U) - 1U;
	data->tick_hz = (float)tim_clk / (float)(psc + 1U);
	data->mask = is32 ? UINT32_MAX : UINT16_MAX;

	(void)LL_TIM_DeInit(config->timer);

	LL_TIM_StructInit(&init);
	init.Prescaler = psc;
	init.Autoreload = data->mask;
	if (LL_TIM_Init(config->timer, &init) != SUCCESS) {
		LOG_ERR("Could not initialize timer");
		return -EIO;
	}

	/* TI1 = H1 xor H2 xor H3; capture CH1 on its edges (TRC = TI1F_ED) */
	LL_TIM_IC_EnableXORCombination(config->timer);
	LL_TIM_SetTriggerInput(config->timer, LL_TIM_TS_TI1F_ED);
	LL_TIM_IC_Config(config->timer, LL_TIM_CHANNEL_CH1,
			 LL_TIM_ACTIVEINPUT_TRC | LL_TIM_ICPSC_DIV1 |
				 LL_TIM_IC_FILTER_FDIV1_N8 |
				 LL_TIM_IC_POLARITY_RISING);
	LL_TIM_CC_EnableChannel(config->timer, LL_TIM_CHANNEL_CH1);
	LL_TIM_EnableCounter(config->timer);

	return 0;
}

/*******************************************************************************
 * API
 ******************************************************************************/

static float halls_stm32_get_eangle(const struct device *dev)
{
	struct halls_stm32_data *data = dev->data;

	return data->eangle;
}

static float halls_stm32_get_speed(const struct device *dev)
{
	struct halls_stm32_data *data = dev->data;

	return data->speed;
}

static void halls_stm32_update(const struct device *dev,
			       const struct feedback_input *in)
{
	const struct halls_stm32_config *config = dev->config;
	struct halls_stm32_data *data = dev->data;

	ARG_UNUSED(in);

	switch (data->state) {
	case RUN:
		run_step(config, data);
		break;
	case CAL_FAILED:
		data->eangle = HOLD(0.0f);
		data->speed = 0.0f;
		break;
	default:
		cal_step(config, data);
		break;
	}
}

static int halls_stm32_reset(const struct device *dev)
{
	const struct halls_stm32_config *config = dev->config;
	struct halls_stm32_data *data = dev->data;
	float center[8] = {0};
	bool stored = true;
	int ret;

	if (!stm32_tim_claim(config->timer, dev)) {
		ret = timer_setup(dev);
		if (ret < 0) {
			return ret;
		}
	}

	for (uint8_t s = 1U; s <= 6U; s++) {
		center[s] = spinner_cfg.fb.hall[s - 1U];
		stored = stored && (center[s] >= 0.0f);
	}

	data->bad = 0U;

	if (stored && map_build(&data->map, center)) {
		run_start(data, halls_read(config),
			  LL_TIM_GetCounter(config->timer));
		return 0;
	}

	if (stored) {
		LOG_WRN("Stored Hall angles are inconsistent: calibrating");
	}

	memset(data->cal_cos, 0, sizeof(data->cal_cos));
	memset(data->cal_sin, 0, sizeof(data->cal_sin));
	memset(data->cal_n, 0, sizeof(data->cal_n));
	data->cal_bad = 0U;
	data->cal_t = 0.0f;
	data->cal_a = 0.0f;
	data->state = CAL_HOLD;
	data->eangle = HOLD(0.0f);
	data->speed = 0.0f;

	return 0;
}

static const char *halls_stm32_get_state_name(const struct device *dev)
{
	static const char *const names[] = {
		[CAL_HOLD] = "calib-hold",
		[CAL_FWD] = "calib-fwd",
		[CAL_REV] = "calib-rev",
		[CAL_FAILED] = "calib-failed",
		[RUN] = "run",
	};
	struct halls_stm32_data *data = dev->data;

	if (data->bad > BAD_MAX) {
		return "sensor: invalid Hall state (000/111)";
	}

	if ((unsigned int)data->state >= ARRAY_SIZE(names)) {
		return "?";
	}

	return names[data->state];
}

static bool halls_stm32_is_valid(const struct device *dev)
{
	struct halls_stm32_data *data = dev->data;

	return data->state == RUN;
}

static const struct feedback_driver_api halls_stm32_driver_api = {
	.get_eangle = halls_stm32_get_eangle,
	.get_speed = halls_stm32_get_speed,
	.update = halls_stm32_update,
	.reset = halls_stm32_reset,
	.get_state_name = halls_stm32_get_state_name,
	.is_valid = halls_stm32_is_valid,
};

/*******************************************************************************
 * Init
 ******************************************************************************/

static int halls_stm32_init(const struct device *dev)
{
	const struct halls_stm32_config *config = dev->config;
	struct halls_stm32_data *data = dev->data;

	if (!gpio_is_ready_dt(&config->h1) || !gpio_is_ready_dt(&config->h2) ||
	    !gpio_is_ready_dt(&config->h3)) {
		LOG_ERR("H1/H2/H3 GPIO device/s not ready");
		return -ENODEV;
	}

	/* the timer may be shared: configured when this feedback starts */
	data->state = CAL_FAILED;

	return 0;
}

#define HALLS_STM32_DEFINE(n)                                                  \
	PINCTRL_DT_INST_DEFINE(n);                                             \
                                                                               \
	static const struct halls_stm32_config halls_stm32_config_##n = {      \
		.timer = (TIM_TypeDef *)DT_REG_ADDR(DT_INST_PARENT(n)),        \
		.pclken = STM32_CLOCK_INFO(0, DT_INST_PARENT(n)),              \
		.h1 = GPIO_DT_SPEC_INST_GET(n, h1_gpios),                      \
		.h2 = GPIO_DT_SPEC_INST_GET(n, h2_gpios),                      \
		.h3 = GPIO_DT_SPEC_INST_GET(n, h3_gpios),                      \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                     \
	};                                                                     \
                                                                               \
	static struct halls_stm32_data halls_stm32_data_##n;                   \
                                                                               \
	DEVICE_DT_INST_DEFINE(n, halls_stm32_init, NULL,                       \
			      &halls_stm32_data_##n, &halls_stm32_config_##n,  \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, \
			      &halls_stm32_driver_api);

DT_INST_FOREACH_STATUS_OKAY(HALLS_STM32_DEFINE)

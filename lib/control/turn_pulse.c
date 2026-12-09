/*
 * Once per turn pulse output, home input and homing move, see
 * turn_pulse.h.
 *
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <spinner/config.h>
#include <spinner/control/cloop.h>
#include <spinner/control/turn_pulse.h>
#include <spinner/drivers/feedback.h>

LOG_MODULE_REGISTER(turn_pulse, CONFIG_SPINNER_CLOOP_LOG_LEVEL);

#define TP_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(spinner_turn_pulse)
#define HAS_HOME DT_NODE_HAS_PROP(TP_NODE, home_gpios)
#define HAS_TIMER DT_NODE_HAS_PROP(TP_NODE, timer)

#if HAS_TIMER
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <stm32_ll_tim.h>
#include <spinner/utils/stm32_tim.h>

#define TIM_NODE DT_PHANDLE(TP_NODE, timer)

BUILD_ASSERT(DT_NODE_HAS_COMPAT(TIM_NODE, st_stm32_timers),
	     "turn pulse timer must be an STM32 timer");
BUILD_ASSERT(ZERO_LATENCY_LEVELS >= 2,
	     "turn pulse timer needs CONFIG_ZERO_LATENCY_LEVELS >= 2");

/** Edge timer tick rate target (Hz): about 50 ns resolution. */
#define TIM_TICK_HZ 20000000U

/**
 * Predicted crossings closer than this (s) are output at once: the timer
 * would not start before.
 */
#define T_MIN 0.5e-6f

/**
 * Lead (control cycles): a crossing predicted within this many cycles is
 * timed from the current cycle, so that a slightly low speed estimate does
 * not let it slip past the next cycle.
 */
#define LEAD_CYCLES 1.5f
#endif

/** Regulation rate (one update per PWM period). */
#define F_REG ((float)CONFIG_SPINNER_SVPWM_STM32_PWM_FREQ)

/**
 * Hysteresis (turns): after a pulse, the position must move this far from
 * the offset before the next one, so that a rotor resting on the offset
 * (sensor noise, encoder count dithering) does not chatter.
 */
#define HYST 0.05f

/** Homing move supervision period (ms). */
#define HOMING_PERIOD_MS 10

/**
 * Homing stop: standstill below this fraction of the homing speed (or
 * HOMING_STOP_HZ el.), deceleration time allowed on top of the speed ramp.
 */
#define HOMING_STOP_FRAC 0.05f
#define HOMING_STOP_HZ 0.2f
#define HOMING_STOP_MARGIN_MS 1000

static const struct gpio_dt_spec out = GPIO_DT_SPEC_GET(TP_NODE, out_gpios);

#if HAS_HOME
static const struct gpio_dt_spec home_in = GPIO_DT_SPEC_GET(TP_NODE, home_gpios);
static struct gpio_callback home_cb;
#endif

static void homing_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(homing_work, homing_handler);

static struct {
	/* regulation IRQ state */
	bool running;
	/* position known (measured angle, or integrated since a start) */
	bool have_raw;
	/* re-initialize the crossing detector / electrical integration */
	bool sync;
	bool sync_e;
	/* raw position (turns, 0..1) and speed (turns/s, integrated mode) */
	float raw;
	float omega;
	uint32_t t_cyc;
	float e_prev;
	/* home and offset used by the last update (change -> sync) */
	float home_used;
	float offset_used;
	float phase_prev;
	bool armed;
	uint32_t pulse_left;
	/* home */
	bool homed;
	/* homing move */
	volatile enum turn_pulse_homing homing;
	volatile bool found;
	volatile bool cancel;
	int result;
	int64_t t0;
	float ehz;
	turn_pulse_home_cb_t cb;
	/* counters */
	uint32_t home_edges;
	uint32_t pulses;
	/* pulses output when the crossing was seen, not predicted */
	uint32_t late;
} tp;

static inline float wrap1(float x)
{
	return x - floorf(x);
}

static inline float wrap_half(float x)
{
	return x - floorf(x + 0.5f);
}

/*******************************************************************************
 * Edge timer
 *
 * The control loop predicts, from the speed, when the rotor crosses the
 * pulse angle within the next cycle and starts a one-shot timer for that
 * time. The timer interrupt (zero latency, above the control loop) drives
 * the output edge, then times the pulse width. Without a timer, the edges
 * follow the control loop cycles (one PWM period of jitter).
 ******************************************************************************/

#if HAS_TIMER
enum tp_edge {
	EDGE_IDLE,
	EDGE_RISE,
	EDGE_FALL,
};

static struct {
	TIM_TypeDef *tim;
	/* tick rate (Hz) */
	float f_tick;
	/* pending edge, ticks left beyond the running one-shot */
	volatile enum tp_edge edge;
	volatile uint32_t left;
	uint32_t width;
	bool ready;
} et;

static inline void out_write(bool active)
{
	gpio_port_pins_t pin = BIT(out.pin);

	if (active != ((out.dt_flags & GPIO_ACTIVE_LOW) != 0U)) {
		(void)gpio_port_set_bits_raw(out.port, pin);
	} else {
		(void)gpio_port_clear_bits_raw(out.port, pin);
	}
}

/** Start the one-shot for @p ticks (the rest is chained by the IRQ). */
static inline void et_load(uint32_t ticks)
{
	/* update event ARR + 1 ticks after the start (ARR 0 blocks) */
	uint32_t n = CLAMP(ticks, 2U, (uint32_t)UINT16_MAX + 1U);

	et.left = (ticks > n) ? (ticks - n) : 0U;
	LL_TIM_SetAutoReload(et.tim, n - 1U);
	LL_TIM_SetCounter(et.tim, 0U);
	LL_TIM_EnableCounter(et.tim);
}

/** Stop the timer, no edge pending (callers: IRQ-safe sequence). */
static inline void et_cancel(void)
{
	LL_TIM_DisableIT_UPDATE(et.tim);
	LL_TIM_DisableCounter(et.tim);
	LL_TIM_ClearFlag_UPDATE(et.tim);
	NVIC_ClearPendingIRQ(DT_IRQN(TIM_NODE));
	et.edge = EDGE_IDLE;
}

ISR_DIRECT_DECLARE(tp_timer_isr)
{
	if (!LL_TIM_IsActiveFlag_UPDATE(et.tim)) {
		return 0;
	}
	LL_TIM_ClearFlag_UPDATE(et.tim);

	if (et.left > 0U) {
		et_load(et.left);
		return 0;
	}

	if (et.edge == EDGE_RISE) {
		out_write(true);
		et.edge = EDGE_FALL;
		et_load(et.width);
	} else {
		out_write(false);
		LL_TIM_DisableIT_UPDATE(et.tim);
		et.edge = EDGE_IDLE;
	}

	return 0;
}

/**
 * Output a pulse whose rising edge is @p dt seconds from now (0: at once).
 * A pulse still high is extended (the new edge restarts the width).
 */
static void et_pulse(float dt)
{
	uint32_t ticks;

	et_cancel();
	et.width = MAX((uint32_t)(spinner_cfg.pulse.width_us * 1e-6f *
				  et.f_tick + 0.5f),
		       1U);

	if (dt < T_MIN) {
		out_write(true);
		et.edge = EDGE_FALL;
		ticks = et.width;
	} else {
		et.edge = EDGE_RISE;
		ticks = (uint32_t)(dt * et.f_tick + 0.5f);
	}

	LL_TIM_EnableIT_UPDATE(et.tim);
	et_load(ticks);
}

static int et_init(void)
{
	const struct device *clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
	const struct stm32_pclken pclken = STM32_CLOCK_INFO(0, TIM_NODE);
	LL_TIM_InitTypeDef init;
	uint32_t f_tim;
	int ret;

	et.tim = (TIM_TypeDef *)DT_REG_ADDR(TIM_NODE);

	ret = clock_control_on(clk, (clock_control_subsys_t)&pclken);
	if (ret < 0) {
		return ret;
	}

	ret = stm32_tim_clk_get(&pclken, &f_tim);
	if (ret < 0) {
		return ret;
	}

	LL_TIM_StructInit(&init);
	init.Prescaler = (f_tim + TIM_TICK_HZ - 1U) / TIM_TICK_HZ - 1U;
	init.Autoreload = UINT16_MAX;
	if (LL_TIM_Init(et.tim, &init) != SUCCESS) {
		return -EIO;
	}
	et.f_tick = (float)f_tim / (float)(init.Prescaler + 1U);

	/* one-shot, update interrupt from overflow only (not from UG) */
	LL_TIM_SetOnePulseMode(et.tim, LL_TIM_ONEPULSEMODE_SINGLE);
	LL_TIM_SetUpdateSource(et.tim, LL_TIM_UPDATESOURCE_COUNTER);
	LL_TIM_DisableARRPreload(et.tim);
	LL_TIM_DisableCounter(et.tim);
	LL_TIM_ClearFlag_UPDATE(et.tim);

	/* zero latency, above the control loop (level 1, see currsmp) */
	IRQ_DIRECT_CONNECT(DT_IRQN(TIM_NODE), 0, tp_timer_isr,
			   IRQ_ZERO_LATENCY);
	irq_enable(DT_IRQN(TIM_NODE));

	et.ready = true;

	return 0;
}
#endif /* HAS_TIMER */

/** Output a pulse now (crossing seen by the control loop). */
static void pulse_now(void)
{
	uint32_t n;

#if HAS_TIMER
	if (et.ready) {
		et_pulse(0.0f);
		return;
	}
#endif
	n = (uint32_t)ceilf(spinner_cfg.pulse.width_us * 1e-6f * F_REG);

	(void)gpio_pin_set_dt(&out, 1);
	tp.pulse_left = MAX(n, 1U);
}

static void pulse_off(void)
{
#if HAS_TIMER
	if (et.ready) {
		et_cancel();
	}
#endif
	tp.pulse_left = 0U;
	(void)gpio_pin_set_dt(&out, 0);
}

static enum turn_pulse_home_mode home_mode(void)
{
	return (enum turn_pulse_home_mode)(int)spinner_cfg.pulse.home_mode;
}

static bool fb_absolute(const struct device *fb)
{
	return (fb != NULL) && feedback_has_measured_angle(fb);
}

/**
 * Raw position now (turns, 0..1): the sensor angle if the feedback measures
 * it, else the last integrated position extrapolated with the speed.
 * Returns false if not known.
 */
static bool raw_now(float *raw)
{
	const struct device *fb = cloop_get_feedback();
	unsigned int key;
	float r, w;
	uint32_t t;

	if (fb_absolute(fb)) {
		*raw = wrap1(feedback_get_measured_angle(fb) * (1.0f / 360.0f));
		return true;
	}

	key = irq_lock();
	if (!tp.have_raw) {
		irq_unlock(key);
		return false;
	}
	r = tp.raw;
	w = tp.running ? tp.omega : 0.0f;
	t = tp.t_cyc;
	irq_unlock(key);

	*raw = wrap1(r + w * (float)(k_cycle_get_32() - t) /
				 (float)sys_clock_hw_cycles_per_sec());

	return true;
}

static void home_write(float raw)
{
	/* the regulation IRQ sees the change and re-syncs (no false pulse) */
	spinner_cfg.pulse.home = raw * 360.0f;
	tp.homed = true;
}

#if HAS_HOME
static void home_handler(const struct device *port, struct gpio_callback *cb,
			 uint32_t pins)
{
	const struct device *fb = cloop_get_feedback();
	bool seek = (tp.homing == TURN_PULSE_HOMING_SEEK);
	float raw;

	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	tp.home_edges++;

	if ((home_mode() == TURN_PULSE_HOME_OFF) ||
	    (!seek && (home_mode() != TURN_PULSE_HOME_EVERY))) {
		return;
	}

	/*
	 * Integrated position: only meaningful while running with a valid
	 * feedback (not during the sensorless open-loop startup).
	 */
	if (!fb_absolute(fb) &&
	    (!tp.running || (fb == NULL) || !feedback_is_valid(fb))) {
		return;
	}

	if (!raw_now(&raw)) {
		return;
	}

	home_write(raw);

	if (seek) {
		tp.found = true;
		(void)k_work_reschedule(&homing_work, K_NO_WAIT);
	}
}
#endif

/** (Re)configure the home input interrupt for the configuration in use. */
static void home_config(void)
{
#if HAS_HOME
	gpio_flags_t edge = ((int)spinner_cfg.pulse.home_edge == 0)
				    ? GPIO_INT_EDGE_RISING
				    : GPIO_INT_EDGE_FALLING;
	int ret;

	if (home_mode() == TURN_PULSE_HOME_OFF) {
		edge = GPIO_INT_DISABLE;
	}

	ret = gpio_pin_interrupt_configure_dt(&home_in, edge);
	if (ret < 0) {
		LOG_ERR("Home input interrupt setup failed (%d)", ret);
	}
#endif
}

/*******************************************************************************
 * Homing move
 ******************************************************************************/

#ifdef CONFIG_SPINNER_CLOOP_SPEED
static void homing_finish(int result)
{
	turn_pulse_home_cb_t cb = tp.cb;

	tp.cb = NULL;
	tp.homing = TURN_PULSE_HOMING_IDLE;

	if (cb != NULL) {
		cb(result);
	}
}

/** Decelerate to standstill (then stop), reporting @p result. */
static void homing_decelerate(int result)
{
	tp.result = result;
	tp.t0 = k_uptime_get();
	tp.homing = TURN_PULSE_HOMING_STOPPING;
	cloop_set_speed(0.0f);
}
#endif

static void homing_handler(struct k_work *work)
{
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	const struct device *fb = cloop_get_feedback();
	int64_t t = k_uptime_get() - tp.t0;
	float t_stop;

	ARG_UNUSED(work);

	if (tp.homing == TURN_PULSE_HOMING_IDLE) {
		return;
	}

	if (!cloop_is_running()) {
		/* stopped by a command or a fault */
		homing_finish((tp.homing == TURN_PULSE_HOMING_STOPPING)
				      ? tp.result
				      : -ECANCELED);
		return;
	}

	if (tp.homing == TURN_PULSE_HOMING_SEEK) {
		if (tp.found) {
			tp.found = false;
			if ((int)spinner_cfg.pulse.home_end ==
			    TURN_PULSE_END_RUN) {
				homing_finish(0);
				return;
			}
			homing_decelerate(0);
		} else if (tp.cancel) {
			homing_decelerate(-ECANCELED);
		} else if (t > (int64_t)spinner_cfg.pulse.home_ms) {
			homing_decelerate(-ETIMEDOUT);
		}
	} else {
		/* standstill, feedback lost (sensorless) or ramp time over */
		t_stop = fabsf(tp.ehz) / spinner_cfg.cloop.speed_acc * 1000.0f +
			 (float)HOMING_STOP_MARGIN_MS;
		if ((fabsf(feedback_get_speed(fb)) <
		     MAX(HOMING_STOP_FRAC * fabsf(tp.ehz), HOMING_STOP_HZ)) ||
		    !feedback_is_valid(fb) || ((float)t > t_stop)) {
			cloop_stop();
			homing_finish(tp.result);
			return;
		}
	}

	(void)k_work_reschedule(&homing_work, K_MSEC(HOMING_PERIOD_MS));
#else
	ARG_UNUSED(work);
#endif
}

int turn_pulse_home_start(turn_pulse_home_cb_t cb)
{
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	const float pp = spinner_cfg.motor.pole_pairs;
	int ret;

	if (!HAS_HOME) {
		return -ENOTSUP;
	}
	if ((home_mode() == TURN_PULSE_HOME_OFF) || (pp < 1.0f) ||
	    (spinner_cfg.pulse.home_rpm == 0.0f)) {
		return -EINVAL;
	}
	if (tp.homing != TURN_PULSE_HOMING_IDLE) {
		return -EALREADY;
	}

	tp.ehz = spinner_cfg.pulse.home_rpm * pp / 60.0f;
	tp.found = false;
	tp.cancel = false;
	tp.cb = cb;
	tp.t0 = k_uptime_get();
	tp.homing = TURN_PULSE_HOMING_SEEK;

	cloop_set_speed(tp.ehz);
	if (!cloop_is_running()) {
		ret = cloop_start();
		if (ret < 0) {
			tp.cb = NULL;
			tp.homing = TURN_PULSE_HOMING_IDLE;
			return ret;
		}
	}

	(void)k_work_reschedule(&homing_work, K_MSEC(HOMING_PERIOD_MS));

	return 0;
#else
	ARG_UNUSED(cb);

	return -ENOTSUP;
#endif
}

void turn_pulse_home_cancel(void)
{
	if (tp.homing == TURN_PULSE_HOMING_SEEK) {
		tp.cancel = true;
		(void)k_work_reschedule(&homing_work, K_NO_WAIT);
	}
}

/*******************************************************************************
 * Control loop
 ******************************************************************************/

void turn_pulse_init(void)
{
	int ret;

	if (!gpio_is_ready_dt(&out)) {
		LOG_ERR("Pulse output not ready");
		return;
	}

	ret = gpio_pin_configure_dt(&out, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		LOG_ERR("Pulse output setup failed (%d)", ret);
	}

#if HAS_TIMER
	ret = et_init();
	if (ret < 0) {
		LOG_ERR("Pulse edge timer setup failed (%d)", ret);
	}
#endif

#if HAS_HOME
	if (!gpio_is_ready_dt(&home_in)) {
		LOG_ERR("Home input not ready");
		return;
	}

	ret = gpio_pin_configure_dt(&home_in, GPIO_INPUT);
	if (ret < 0) {
		LOG_ERR("Home input setup failed (%d)", ret);
		return;
	}

	gpio_init_callback(&home_cb, home_handler, BIT(home_in.pin));
	(void)gpio_add_callback(home_in.port, &home_cb);
#endif

	home_config();
}

void turn_pulse_start(void)
{
	pulse_off();
	tp.sync = true;
	tp.sync_e = true;
	tp.omega = 0.0f;
	tp.t_cyc = k_cycle_get_32();
	tp.running = true;
}

void turn_pulse_stop(void)
{
	tp.running = false;
	pulse_off();

	/* homing move: report at once */
	if (tp.homing != TURN_PULSE_HOMING_IDLE) {
		(void)k_work_reschedule(&homing_work, K_NO_WAIT);
	}
}

void turn_pulse_cfg_applied(const struct spinner_cfg_entry *e)
{
	if ((strcmp(e->key, "pulse/home_mode") == 0) ||
	    (strcmp(e->key, "pulse/home_edge") == 0)) {
		home_config();
	}
}

void turn_pulse_update(const struct device *fb, float eangle, float speed)
{
	const float pp = spinner_cfg.motor.pole_pairs;
	float home = spinner_cfg.pulse.home;
	float offset = spinner_cfg.pulse.offset;
	float phase, d;

	if (tp.pulse_left > 0U) {
		tp.pulse_left--;
		if (tp.pulse_left == 0U) {
			(void)gpio_pin_set_dt(&out, 0);
		}
	}

	if (fb_absolute(fb)) {
		tp.raw = wrap1(feedback_get_measured_angle(fb) *
			       (1.0f / 360.0f));
		tp.have_raw = true;
	} else {
		if (pp < 1.0f) {
			/* no mechanical position without pole pairs */
			return;
		}
		if (tp.sync_e) {
			tp.e_prev = eangle;
			tp.sync_e = false;
			if (!tp.have_raw) {
				tp.raw = 0.0f;
				tp.have_raw = true;
			}
		}
		d = wrap_half((eangle - tp.e_prev) * (1.0f / 360.0f));
		tp.e_prev = eangle;
		tp.raw = wrap1(tp.raw + d / pp);
		tp.omega = speed / pp;
		tp.t_cyc = k_cycle_get_32();
	}

	if ((home != tp.home_used) || (offset != tp.offset_used)) {
		tp.home_used = home;
		tp.offset_used = offset;
		tp.sync = true;
	}

	phase = wrap1(tp.raw - (home + offset) * (1.0f / 360.0f));

	if (tp.sync) {
		tp.sync = false;
		tp.phase_prev = phase;
		tp.armed = (phase >= HYST) && (phase <= 1.0f - HYST);
		return;
	}

	if (!tp.armed) {
		tp.armed = (phase >= HYST) && (phase <= 1.0f - HYST);
	} else if (fabsf(phase - tp.phase_prev) > 0.5f) {
		/*
		 * went through the offset (less than half a turn per cycle)
		 * without a prediction: output at once
		 */
		pulse_now();
		tp.armed = false;
		tp.pulses++;
		tp.late++;
	}
#if HAS_TIMER
	else if (et.ready && (pp >= 1.0f)) {
		/* crossing within the lead time: time its edge */
		float w = speed / pp;
		float dt = -1.0f;

		if (w > 0.0f) {
			dt = (1.0f - phase) / w;
		} else if (w < 0.0f) {
			dt = phase / -w;
		}

		if ((dt >= 0.0f) && (dt < LEAD_CYCLES / F_REG)) {
			et_pulse(dt);
			tp.armed = false;
			tp.pulses++;
		}
	}
#endif

	tp.phase_prev = phase;
}

/*******************************************************************************
 * Public
 ******************************************************************************/

int turn_pulse_home_set(float angle)
{
	float raw;

	if (!raw_now(&raw)) {
		return -EAGAIN;
	}

	home_write(wrap1(raw - angle * (1.0f / 360.0f)));

	return 0;
}

void turn_pulse_get_status(struct turn_pulse_status *st)
{
	const struct device *fb = cloop_get_feedback();
	float raw = 0.0f;

	memset(st, 0, sizeof(*st));

	st->absolute = fb_absolute(fb);
	st->tracking = raw_now(&raw);
	st->raw = raw * 360.0f;
	st->pos = wrap1(raw - spinner_cfg.pulse.home * (1.0f / 360.0f)) *
		  360.0f;
	st->homed = tp.homed;
	st->homing = tp.homing;
	st->has_home = HAS_HOME;
	st->home_level = -1;
#if HAS_HOME
	st->home_level = gpio_pin_get_dt(&home_in);
#endif
	st->home_edges = tp.home_edges;
	st->pulses = tp.pulses;
	st->late = tp.late;
#if HAS_TIMER
	st->timed = et.ready;
#endif
}

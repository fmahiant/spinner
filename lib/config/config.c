/*
 * Motor configuration: entry table, settings (ZMS) storage.
 *
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <spinner/config.h>

LOG_MODULE_REGISTER(spinner_config, CONFIG_SPINNER_CONFIG_LOG_LEVEL);

/** Settings subtree. */
#define SUBTREE "sp"

struct spinner_config spinner_cfg;

static const struct spinner_cfg_hooks *hooks;

static const char *const fb_names[SPINNER_FB_COUNT] = {
	[SPINNER_FB_NONE] = "none",
	[SPINNER_FB_SENSORLESS] = "sensorless",
	[SPINNER_FB_HALLS] = "halls",
	[SPINNER_FB_ENCODER] = "encoder",
	[SPINNER_FB_ANALOG] = "analog",
	[SPINNER_FB_AS5600] = "as5600",
};

#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
static const char *const home_mode_names[] = {"off", "cmd", "every"};
static const char *const home_edge_names[] = {"rising", "falling"};
static const char *const home_end_names[] = {"stop", "run"};
#endif

#define C (&spinner_cfg)

#define F(k, v, d, lo, hi, u, h, fl)                                           \
	{.key = k, .unit = u, .help = h, .val = &(v), .def = d, .min = lo,     \
	 .max = hi, .kind = SPINNER_CFG_FLOAT, .flags = fl}
#define I(k, v, d, lo, hi, u, h, fl)                                           \
	{.key = k, .unit = u, .help = h, .val = &(v), .def = d, .min = lo,     \
	 .max = hi, .kind = SPINNER_CFG_INT, .flags = fl}
#define HALL(n)                                                                \
	F("fb/hall" #n, C->fb.hall[n - 1], -1.0f, -1.0f, 360.0f, "deg",        \
	  "Hall state " #n " centre (el.), -1: calibrate at next start", 0)

static const struct spinner_cfg_entry entries[] = {
	/* motor */
	I("motor/pole_pairs", C->motor.pole_pairs, 0.0f, 0.0f, 100.0f, "",
	  "pole pairs (el. speed = pole pairs x mech. speed)", 0),
	F("motor/rs", C->motor.rs, 0.0f, 0.0f, 1000.0f, "Ohm",
	  "phase resistance (half line-to-line), 0: unknown", 0),
	F("motor/ls", C->motor.ls, 0.0f, 0.0f, 1000.0f, "mH",
	  "phase inductance (half line-to-line), 0: unknown", 0),
	F("motor/flux", C->motor.flux, 0.0f, 0.0f, 1000.0f, "mWb",
	  "PM flux linkage (peak phase BEMF / el. rad/s), 0: unknown", 0),

	/* feedback, common */
	{.key = "fb/type", .help = "feedback in use", .val = &C->fb.type,
	 .def = SPINNER_FB_NONE, .min = 0.0f, .max = SPINNER_FB_COUNT - 1,
	 .names = fb_names, .kind = SPINNER_CFG_ENUM},
	F("fb/pll_bw", C->fb.pll_bw, 300.0f, 10.0f, 10000.0f, "rad/s",
	  "tracking/observer PLL natural frequency", SPINNER_CFG_LIVE),
	F("fb/latency_us", C->fb.latency_us, 0.0f, 0.0f, 20000.0f, "us",
	  "sensor delay compensation (encoders)", SPINNER_CFG_LIVE),
	F("fb/align_ms", C->fb.align_ms, 500.0f, 10.0f, 10000.0f, "ms",
	  "rotor alignment duration (encoders, sensorless, Hall calib.)", 0),

	/* hybrid: sensorless above a speed */
	{.key = "fb/hs_type",
	 .help = "high speed feedback, takes over from fb/type above fb/hs_rpm",
	 .val = &C->fb.hs_type, .def = SPINNER_FB_NONE, .min = 0.0f,
	 .max = SPINNER_FB_SENSORLESS, .names = fb_names,
	 .kind = SPINNER_CFG_ENUM},
	F("fb/hs_rpm", C->fb.hs_rpm, 1000.0f, 1.0f, 100000.0f, "rpm",
	  "hand-over speed to fb/hs_type (mech.)", SPINNER_CFG_LIVE),
	F("fb/hs_band", C->fb.hs_band, 20.0f, 1.0f, 90.0f, "%",
	  "blending band below fb/hs_rpm (% of it)", SPINNER_CFG_LIVE),

	/* A/B encoder */
	I("fb/enc_cpr", C->fb.enc_cpr, 0.0f, 0.0f, 16384.0f, "lines",
	  "encoder lines per turn (counts / 4), 0: unknown", 0),

	/* Halls */
	HALL(1), HALL(2), HALL(3), HALL(4), HALL(5), HALL(6),

	/* analog encoder */
	F("fb/an_min", C->fb.an_min, 0.0f, 0.0f, 1.0f, "fs",
	  "analog sensor output at 0 deg (fraction of ADC full scale)", 0),
	F("fb/an_max", C->fb.an_max, 1.0f, 0.0f, 1.0f, "fs",
	  "analog sensor output at 360 deg (fraction of ADC full scale)", 0),

	/* AS5600 */
	I("fb/as_rate", C->fb.as_rate, 1000.0f, 1.0f, 10000.0f, "Hz",
	  "AS5600 read rate", 0),
	I("fb/as_sf", C->fb.as_sf, 2.0f, 2.0f, 16.0f, "x",
	  "AS5600 slow filter (2, 4, 8 or 16)", 0),
	I("fb/as_fth", C->fb.as_fth, 0.0f, 0.0f, 7.0f, "",
	  "AS5600 fast filter threshold (0: slow filter only)", 0),

	/* sensorless observer */
	F("obs/bw", C->obs.bw, 1000.0f, 1.0f, 100000.0f, "rad/s",
	  "flux observer convergence rate", 0),
	F("obs/ramp_ms", C->obs.ramp_ms, 1500.0f, 1.0f, 60000.0f, "ms",
	  "open-loop (I/f) ramp duration", 0),
	F("obs/ramp_hz", C->obs.ramp_hz, 50.0f, 0.1f, 1000.0f, "Hz_el",
	  "open-loop ramp final speed", 0),
	F("obs/lock_ms", C->obs.lock_ms, 100.0f, 1.0f, 10000.0f, "ms",
	  "PLL lock time before hand-over (also lost lock detection)", 0),
	F("obs/lock_tol", C->obs.lock_tol, 20.0f, 1.0f, 100.0f, "%",
	  "PLL speed match tolerance for the hand-over", 0),
	F("obs/blend_ms", C->obs.blend_ms, 50.0f, 1.0f, 10000.0f, "ms",
	  "forced -> observer angle blending", 0),

	/* control loops */
	F("cloop/cur_bw", C->cloop.cur_bw, 500.0f, 0.0f, 5000.0f, "Hz",
	  "current loop bandwidth (needs motor/rs, motor/ls), 0: cur_kp/ki",
	  SPINNER_CFG_LIVE),
	F("cloop/cur_kp", C->cloop.cur_kp, 1.5f, 0.0f, 100.0f, "Vbus/fs",
	  "current PI proportional, when not from the motor model",
	  SPINNER_CFG_LIVE),
	F("cloop/cur_ki", C->cloop.cur_ki, 0.0f, 0.0f, 10.0f, "Vbus/fs/cycle",
	  "current PI integral, when not from the motor model",
	  SPINNER_CFG_LIVE),
	F("cloop/vbus", C->cloop.vbus, 12.0f, 1.0f, 100.0f, "V",
	  "bus voltage used when it is not measured", SPINNER_CFG_LIVE),
	F("cloop/speed_kp", C->cloop.speed_kp, 0.001f, 0.0f, 10.0f, "fs/Hz_el",
	  "speed PI proportional", SPINNER_CFG_LIVE),
	F("cloop/speed_ki", C->cloop.speed_ki, 0.02f, 0.0f, 1000.0f,
	  "fs/Hz_el/s", "speed PI integral", SPINNER_CFG_LIVE),
	F("cloop/iq_max", C->cloop.iq_max, 0.15f, 0.0f, 1.0f, "fs",
	  "speed loop i_q limit", SPINNER_CFG_LIVE),
	F("cloop/iq_start", C->cloop.iq_start, 0.1f, 0.0f, 1.0f, "fs",
	  "speed mode i_q while the feedback is not valid (align, ramp)",
	  SPINNER_CFG_LIVE),
	F("cloop/speed_acc", C->cloop.speed_acc, 200.0f, 0.1f, 100000.0f,
	  "Hz_el/s", "speed reference slew rate", SPINNER_CFG_LIVE),

#ifdef CONFIG_SPINNER_CLOOP_TURN_PULSE
	/* once per turn pulse output, home input */
	F("pulse/offset", C->pulse.offset, 0.0f, 0.0f, 360.0f, "deg",
	  "pulse output angle from home (mech.)", SPINNER_CFG_LIVE),
	F("pulse/width_us", C->pulse.width_us, 100.0f, 1.0f, 100000.0f, "us",
	  "pulse width (PWM periods without edge timer)", SPINNER_CFG_LIVE),
	F("pulse/home", C->pulse.home, 0.0f, 0.0f, 360.0f, "deg",
	  "raw position of home (set by \"pulse home\")", SPINNER_CFG_LIVE),
	{.key = "pulse/home_mode",
	 .help = "home input: off, cmd (homing move only), every edge",
	 .val = &C->pulse.home_mode, .def = 1.0f, .min = 0.0f, .max = 2.0f,
	 .names = home_mode_names, .kind = SPINNER_CFG_ENUM,
	 .flags = SPINNER_CFG_LIVE},
	{.key = "pulse/home_edge", .help = "home input active edge",
	 .val = &C->pulse.home_edge, .def = 0.0f, .min = 0.0f, .max = 1.0f,
	 .names = home_edge_names, .kind = SPINNER_CFG_ENUM,
	 .flags = SPINNER_CFG_LIVE},
	F("pulse/home_rpm", C->pulse.home_rpm, 30.0f, -10000.0f, 10000.0f,
	  "rpm", "homing move speed (mech., sign: direction)", SPINNER_CFG_LIVE),
	I("pulse/home_ms", C->pulse.home_ms, 10000.0f, 100.0f, 600000.0f, "ms",
	  "homing move timeout (motor stopped)", SPINNER_CFG_LIVE),
	{.key = "pulse/home_end",
	 .help = "after home is found: stop, or run on (sensorless)",
	 .val = &C->pulse.home_end, .def = 0.0f, .min = 0.0f, .max = 1.0f,
	 .names = home_end_names, .kind = SPINNER_CFG_ENUM,
	 .flags = SPINNER_CFG_LIVE},
#endif
};

/*******************************************************************************
 * Entries
 ******************************************************************************/

static bool in_range(const struct spinner_cfg_entry *e, float val)
{
	/* also rejects NaN */
	if (!((val >= e->min) && (val <= e->max))) {
		return false;
	}

	if ((e->kind != SPINNER_CFG_FLOAT) && (val != floorf(val))) {
		return false;
	}

	return true;
}

static void set_defaults(void)
{
	for (size_t i = 0U; i < ARRAY_SIZE(entries); i++) {
		*entries[i].val = entries[i].def;
	}
}

static bool is_idle(void)
{
	return (hooks == NULL) || (hooks->is_idle == NULL) || hooks->is_idle();
}

void spinner_cfg_set_hooks(const struct spinner_cfg_hooks *h)
{
	hooks = h;
}

unsigned int spinner_cfg_count(void)
{
	return ARRAY_SIZE(entries);
}

const struct spinner_cfg_entry *spinner_cfg_entry_get(unsigned int idx)
{
	return idx < ARRAY_SIZE(entries) ? &entries[idx] : NULL;
}

const struct spinner_cfg_entry *spinner_cfg_find(const char *key)
{
	for (size_t i = 0U; i < ARRAY_SIZE(entries); i++) {
		if (strcmp(entries[i].key, key) == 0) {
			return &entries[i];
		}
	}

	return NULL;
}

int spinner_cfg_set(const struct spinner_cfg_entry *e, float val)
{
	if (!in_range(e, val)) {
		return -EINVAL;
	}

	if ((hooks != NULL) && (hooks->apply != NULL)) {
		return hooks->apply(e, val);
	}

	spinner_cfg_write(e, val);

	return 0;
}

int spinner_cfg_set_str(const struct spinner_cfg_entry *e, const char *str)
{
	char *end;
	float val;

	if (e->kind == SPINNER_CFG_ENUM) {
		for (int i = (int)e->min; i <= (int)e->max; i++) {
			if (strcmp(e->names[i], str) == 0) {
				return spinner_cfg_set(e, (float)i);
			}
		}
	}

	val = strtof(str, &end);
	if ((end == str) || (*end != '\0')) {
		return -EINVAL;
	}

	return spinner_cfg_set(e, val);
}

int spinner_cfg_reset(const char *prefix)
{
	size_t len = (prefix != NULL) ? strlen(prefix) : 0U;
	int ret = 0;

	for (size_t i = 0U; i < ARRAY_SIZE(entries); i++) {
		const struct spinner_cfg_entry *e = &entries[i];
		int r;

		if (strncmp(e->key, prefix != NULL ? prefix : "", len) != 0) {
			continue;
		}

		r = spinner_cfg_set(e, e->def);
		if ((r < 0) && (ret == 0)) {
			ret = r;
		}
	}

	return ret;
}

const char *spinner_cfg_fb_name(enum spinner_fb_type type)
{
	return ((unsigned int)type < SPINNER_FB_COUNT) ? fb_names[type] : "?";
}

/*******************************************************************************
 * Storage
 ******************************************************************************/

static int cfg_settings_set(const char *name, size_t len,
			    settings_read_cb read_cb, void *cb_arg)
{
	const struct spinner_cfg_entry *e = spinner_cfg_find(name);
	float val;
	ssize_t rd;

	if (e == NULL) {
		/* entry of another firmware version: ignored */
		LOG_WRN("Unknown stored key: %s", name);
		return 0;
	}

	if (len != sizeof(val)) {
		LOG_WRN("%s: bad size %u", name, (unsigned int)len);
		return 0;
	}

	rd = read_cb(cb_arg, &val, sizeof(val));
	if (rd != (ssize_t)sizeof(val)) {
		return (rd < 0) ? (int)rd : -EIO;
	}

	if (!in_range(e, val)) {
		LOG_WRN("%s: stored value out of range, default kept", name);
		return 0;
	}

	spinner_cfg_write(e, val);

	return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(spinner_cfg, SUBTREE, NULL, cfg_settings_set,
			       NULL, NULL);

int spinner_cfg_save(void)
{
	char name[SETTINGS_MAX_NAME_LEN + 1];
	int ret;

	if (!is_idle()) {
		return -EBUSY;
	}

	/*
	 * Only values that differ from their default are stored (a new key
	 * costs ~90 bytes of ZMS entries: name, value, list nodes); a value
	 * back to its default is deleted (no write if it was not stored).
	 */
	for (size_t i = 0U; i < ARRAY_SIZE(entries); i++) {
		const struct spinner_cfg_entry *e = &entries[i];

		(void)snprintk(name, sizeof(name), SUBTREE "/%s", e->key);
		if (*e->val == e->def) {
			ret = settings_delete(name);
		} else {
			ret = settings_save_one(name, e->val, sizeof(float));
		}
		if (ret < 0) {
			LOG_ERR("Could not save %s (%d)", name, ret);
			return ret;
		}
	}

	return 0;
}

int spinner_cfg_load(void)
{
	if (!is_idle()) {
		return -EBUSY;
	}

	set_defaults();

	return settings_load_subtree(SUBTREE);
}

static int spinner_cfg_init(void)
{
	int ret;

	set_defaults();

	ret = settings_subsys_init();
	if (ret < 0) {
		LOG_ERR("Settings init failed (%d): defaults in use", ret);
		return 0;
	}

	ret = settings_load_subtree(SUBTREE);
	if (ret < 0) {
		LOG_ERR("Settings load failed (%d)", ret);
	}

	return 0;
}

SYS_INIT(spinner_cfg_init, APPLICATION, CONFIG_SPINNER_CONFIG_INIT_PRIORITY);

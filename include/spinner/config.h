/**
 * @file
 *
 * Motor configuration, stored in non-volatile memory.
 *
 * Devicetree describes the hardware (power stage, current sampling, sensor
 * inputs). Everything that depends on the motor plugged into it is stored
 * here instead, so that one firmware drives different motors: the motor
 * electrical model, the feedback in use (one of those the board provides)
 * and its settings, and the control loop tuning.
 *
 * Values live in RAM (spinner_cfg) and are persisted with the Zephyr
 * settings subsystem (ZMS backend), under the "sp/" subtree. They are loaded
 * at boot; changes are written to flash only by spinner_cfg_save().
 *
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _SPINNER_CONFIG_H_
#define _SPINNER_CONFIG_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @defgroup spinner_config Motor configuration
 * @{
 */

/** @brief Feedback types (value of "fb/type"). */
enum spinner_fb_type {
	/** No feedback selected: the loop cannot start. */
	SPINNER_FB_NONE,
	/** Sensorless flux observer ("spinner,flux-observer"). */
	SPINNER_FB_SENSORLESS,
	/** 3 Hall sensors ("st,stm32-halls"). */
	SPINNER_FB_HALLS,
	/** A/B quadrature encoder ("st,stm32-encoder"). */
	SPINNER_FB_ENCODER,
	/** Analog output angle sensor ("spinner,analog-encoder-feedback"). */
	SPINNER_FB_ANALOG,
	/** AS5600 over I2C ("spinner,as5600-feedback"). */
	SPINNER_FB_AS5600,
	SPINNER_FB_COUNT,
};

/** Number of Hall states (1..6). */
#define SPINNER_CFG_HALL_STATES 6U

/**
 * @brief Configuration values (RAM copy).
 *
 * All values are floats (also integers and enumerations), in the units
 * given by the entry table (see spinner_cfg_entry_get()).
 */
struct spinner_config {
	struct {
		/** Pole pairs (0: unknown). */
		float pole_pairs;
		/** Phase resistance (Ohm), 0 if unknown. */
		float rs;
		/** Phase inductance (mH), 0 if unknown. */
		float ls;
		/** PM flux linkage (mWb), 0 if unknown. */
		float flux;
	} motor;
	struct {
		/** Feedback type (enum spinner_fb_type). */
		float type;
		/** Tracking PLL natural frequency (rad/s). */
		float pll_bw;
		/** Sensor delay compensation (us). */
		float latency_us;
		/** Alignment duration (ms). */
		float align_ms;
		/**
		 * High speed feedback (enum spinner_fb_type: none or
		 * sensorless), used above hs_rpm in place of "type".
		 */
		float hs_type;
		/** Hand-over speed (mechanical rpm). */
		float hs_rpm;
		/** Blending band below hs_rpm (% of hs_rpm). */
		float hs_band;
		/** Encoder lines per mechanical turn (counts / 4). */
		float enc_cpr;
		/**
		 * Electrical angle (deg) of the centre of Hall states 1..6,
		 * -1 if not calibrated.
		 */
		float hall[SPINNER_CFG_HALL_STATES];
		/** Analog sensor output at 0 and 360 deg (ADC full scale). */
		float an_min;
		float an_max;
		/** AS5600 read rate (Hz), slow filter (2..16), fast filter. */
		float as_rate;
		float as_sf;
		float as_fth;
	} fb;
	struct {
		/** Observer convergence rate (rad/s). */
		float bw;
		/** Open-loop ramp duration (ms) and final speed (Hz el.). */
		float ramp_ms;
		float ramp_hz;
		/** Lock detection time (ms) and tolerance (%). */
		float lock_ms;
		float lock_tol;
		/** Forced -> observer angle blending time (ms). */
		float blend_ms;
	} obs;
	struct {
		/** Current loop bandwidth (Hz), 0: use cur_kp/cur_ki. */
		float cur_bw;
		/** Normalized current PI gains (when not from the model). */
		float cur_kp;
		float cur_ki;
		/** Bus voltage used when it is not measured (V). */
		float vbus;
		/** Speed PI gains (fs/Hz_el, fs/Hz_el/s). */
		float speed_kp;
		float speed_ki;
		/** Speed loop i_q limit and startup i_q (full scale). */
		float iq_max;
		float iq_start;
		/** Speed reference slew rate (Hz_el/s). */
		float speed_acc;
	} cloop;
	struct {
		/** Pulse angle from home (deg, mech.). */
		float offset;
		/** Pulse width (us). */
		float width_us;
		/** Raw position of home (0 deg) (deg, mech.). */
		float home;
		/** Home input mode (enum turn_pulse_home_mode). */
		float home_mode;
		/** Home input edge (0: rising, 1: falling). */
		float home_edge;
		/** Homing move speed (mech. rpm, sign: direction). */
		float home_rpm;
		/** Homing move timeout (ms). */
		float home_ms;
		/** End of the homing move (enum turn_pulse_home_end). */
		float home_end;
	} pulse;
};

/** Configuration in use. */
extern struct spinner_config spinner_cfg;

/** @brief Entry value kind (all are stored as float). */
enum spinner_cfg_kind {
	SPINNER_CFG_FLOAT,
	SPINNER_CFG_INT,
	SPINNER_CFG_ENUM,
};

/** Entry flag: applied immediately, also while the motor runs. */
#define SPINNER_CFG_LIVE 0x01U

/** @brief Configuration entry description. */
struct spinner_cfg_entry {
	/** Key, e.g. "motor/pole_pairs" (stored as "sp/<key>"). */
	const char *key;
	/** Unit (NULL for enumerations). */
	const char *unit;
	/** One line description. */
	const char *help;
	/** Value in spinner_cfg. */
	float *val;
	/** Default, range. */
	float def;
	float min;
	float max;
	/** Enumeration names (index = value), SPINNER_CFG_ENUM only. */
	const char *const *names;
	uint8_t kind;
	uint8_t flags;
};

/**
 * @brief Hooks, provided by the user of the configuration (control loop).
 */
struct spinner_cfg_hooks {
	/**
	 * Apply a new value: write it (spinner_cfg_write()) and apply it, or
	 * refuse it (e.g. -EBUSY: not a live entry and the motor runs,
	 * -ENODEV: feedback not available on this board).
	 */
	int (*apply)(const struct spinner_cfg_entry *e, float val);
	/**
	 * Whether the motor is stopped: flash may be written (erasing stalls
	 * the CPU, regulation included) and all values may be reloaded.
	 */
	bool (*is_idle)(void);
};

/** @brief Install hooks (NULL: values are written, flash always allowed). */
void spinner_cfg_set_hooks(const struct spinner_cfg_hooks *hooks);

/** @brief Number of entries. */
unsigned int spinner_cfg_count(void);

/** @brief Entry by index, NULL if out of range. */
const struct spinner_cfg_entry *spinner_cfg_entry_get(unsigned int idx);

/** @brief Entry by key, NULL if unknown. */
const struct spinner_cfg_entry *spinner_cfg_find(const char *key);

/**
 * @brief Change a value (RAM): range check, then the apply hook.
 *
 * @retval 0 Success.
 * @retval -EINVAL Out of range (or not an integer / valid enumeration).
 * @retval <0 Refused by the apply hook.
 */
int spinner_cfg_set(const struct spinner_cfg_entry *e, float val);

/**
 * @brief Parse and change a value: a number, or a name for enumerations.
 */
int spinner_cfg_set_str(const struct spinner_cfg_entry *e, const char *str);

/** @brief Write a value without checks or hooks (for apply hooks). */
static inline void spinner_cfg_write(const struct spinner_cfg_entry *e,
				     float val)
{
	*e->val = val;
}

/**
 * @brief Restore defaults (RAM) of the entries whose key starts with
 * @p prefix (NULL or "" for all). Applied through the apply hook.
 *
 * @return 0, or the first error returned by the apply hook.
 */
int spinner_cfg_reset(const char *prefix);

/**
 * @brief Write all values to flash (values equal to their default are not
 * stored, or deleted if they were).
 *
 * @retval -EBUSY Flash cannot be written now (motor running).
 */
int spinner_cfg_save(void);

/**
 * @brief Reload the stored values (unsaved changes are lost), defaults for
 * values never stored.
 *
 * @retval -EBUSY Not now (motor running).
 */
int spinner_cfg_load(void);

/** @brief Name of a feedback type ("?" if out of range). */
const char *spinner_cfg_fb_name(enum spinner_fb_type type);

/** @brief Feedback type in use. */
static inline enum spinner_fb_type spinner_cfg_fb_type(void)
{
	return (enum spinner_fb_type)(int)spinner_cfg.fb.type;
}

/** @brief High speed feedback type (SPINNER_FB_NONE: not used). */
static inline enum spinner_fb_type spinner_cfg_fb_hs_type(void)
{
	return (enum spinner_fb_type)(int)spinner_cfg.fb.hs_type;
}

/** @} */

#endif /* _SPINNER_CONFIG_H_ */

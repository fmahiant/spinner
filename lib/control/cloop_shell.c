/*
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/printk.h>

#include <spinner/config.h>
#include <spinner/control/cloop.h>
#include <spinner/drivers/svpwm.h>

/*
 * Control works in electrical units; the shell converts to mechanical units
 * (rpm) when the motor pole pairs are known (configuration
 * "motor/pole_pairs").
 */
#define POLE_PAIRS ((uint32_t)spinner_cfg.motor.pole_pairs)

/** Electrical Hz -> mechanical rpm (meaningful only if POLE_PAIRS > 0). */
static inline float ehz_to_rpm(float ehz)
{
	return ehz * 60.0f / (float)MAX(POLE_PAIRS, 1U);
}

#ifdef CONFIG_SPINNER_CLOOP_SPEED
/** Mechanical rpm -> electrical Hz (meaningful only if POLE_PAIRS > 0). */
static inline float rpm_to_ehz(float rpm)
{
	return rpm * (float)POLE_PAIRS / 60.0f;
}
#endif

static int cmd_cloop_start(const struct shell *shell, size_t argc, char **argv)
{
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = cloop_start();
	if ((ret == -ENODEV) || (ret == -EINVAL)) {
		enum spinner_fb_type t = cloop_start_failed_fb();
		const char *key = (t == spinner_cfg_fb_type()) ? "fb/type"
								 : "fb/hs_type";

		if (t == SPINNER_FB_NONE) {
			shell_error(shell, "No feedback selected: "
					   "\"config set fb/type <name>\"");
		} else if (ret == -ENODEV) {
			shell_error(shell, "Feedback \"%s\" (%s) not available "
					   "on this board",
				    spinner_cfg_fb_name(t), key);
		} else {
			shell_error(shell, "Configuration incomplete for "
					   "feedback \"%s\" (%s, see log, "
					   "\"config show\")",
				    spinner_cfg_fb_name(t), key);
		}
	} else if (ret == -EALREADY) {
		shell_error(shell, "Already running");
	} else if (ret < 0) {
		shell_error(shell, "Start failed (%d)", ret);
	}

	return ret;
}

static int cmd_cloop_stop(const struct shell *shell, size_t argc, char **argv)
{
	ARG_UNUSED(shell);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	cloop_stop();

	return 0;
}

static int cmd_cloop_set(const struct shell *shell, size_t argc, char **argv)
{
	float i_d = 0.0f;

	if ((argc < 2) || (argc > 3)) {
		shell_help(shell);
		return -EINVAL;
	}

	/* i_d defaults to 0 (PMSM); a d-axis step gives no torque, so it
	 * measures the winding R/L and the current loop response
	 */
	if (argc == 3) {
		i_d = strtof(argv[2], NULL);
	}

	cloop_set_ref(i_d, strtof(argv[1], NULL));

	return 0;
}

#ifdef CONFIG_SPINNER_CLOOP_SPEED
static int cmd_cloop_speed(const struct shell *shell, size_t argc,
			   char **argv)
{
	char *end;
	float rpm;

	if (argc != 2) {
		shell_help(shell);
		return -EINVAL;
	}

	if (POLE_PAIRS == 0) {
		shell_error(shell, "Unknown pole pairs: "
				   "\"config set motor/pole_pairs <n>\"");
		return -ENOTSUP;
	}

	rpm = strtof(argv[1], &end);
	if (end == argv[1] || *end != '\0') {
		shell_error(shell, "Invalid speed: %s", argv[1]);
		return -EINVAL;
	}

	cloop_set_speed(rpm_to_ehz(rpm));

	return 0;
}
#endif

static int cmd_cloop_vbus(const struct shell *shell, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(shell, "%d mV", (int)(cloop_get_vbus() * 1000.0f));

	return 0;
}

/** Format @p x with 3 decimals (no float printf support needed). */
static const char *fmt3(char *buf, size_t len, float x)
{
	int32_t m = (int32_t)(x * 1000.0f + (x < 0.0f ? -0.5f : 0.5f));
	uint32_t a = (uint32_t)(m < 0 ? -m : m);

	(void)snprintk(buf, len, "%s%u.%03u", m < 0 ? "-" : "", a / 1000U,
		       a % 1000U);

	return buf;
}

/**
 * Optional CSV column: ",<x>" with 3 decimals, or "" when @p has is false
 * (e.g. measured angle with a sensorless feedback).
 */
static const char *opt_col(char *buf, size_t len, bool has, float x)
{
	char v[16];

	if (!has) {
		return "";
	}

	(void)snprintk(buf, len, ",%s", fmt3(v, sizeof(v), x));

	return buf;
}

static int cmd_cloop_status(const struct shell *shell, size_t argc,
			    char **argv)
{
	struct cloop_status st;
	char b1[16], b2[16], b3[16], b4[16];

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	cloop_get_status(&st);

	shell_print(shell, "running: %s, feedback: %s%s, state: %s",
		    st.running ? "yes" : "no", spinner_cfg_fb_name(st.fb_type),
		    st.fb_present ? "" : " (not available on this board)",
		    st.fb_state != NULL ? st.fb_state : "n/a");
	if (!st.fb_present) {
		char avail[64];
		size_t off = 0U;

		avail[0] = '\0';
		for (int t = SPINNER_FB_NONE + 1; t < SPINNER_FB_COUNT; t++) {
			if (cloop_feedback_available((enum spinner_fb_type)t) &&
			    (off < sizeof(avail))) {
				off += snprintk(&avail[off], sizeof(avail) - off,
						" %s",
						spinner_cfg_fb_name(
							(enum spinner_fb_type)t));
			}
		}
		shell_print(shell, "available feedback:%s", avail);
	}
	if (st.fault != 0U) {
		shell_print(shell, "fault: power stage trip (break%s%s), outputs off "
				   "by hardware, loop stopped: check the supply "
				   "(Vbus dip/rise) and currents, then start "
				   "again",
			    (st.fault & SVPWM_FAULT_BREAK) != 0U ? " BKIN" : "",
			    (st.fault & SVPWM_FAULT_BREAK2) != 0U ? " BKIN2" : "");
	}
	if (st.hs_type != SPINNER_FB_NONE) {
		shell_print(shell, "high speed feedback: %s%s, state: %s, "
				   "weight: %d %%",
			    spinner_cfg_fb_name(st.hs_type),
			    st.hs_present ? "" : " (not available)",
			    st.hs_state != NULL ? st.hs_state : "n/a",
			    (int)(st.hs_weight * 100.0f + 0.5f));
		shell_print(shell, "  its angle: %s deg (el.), speed: %s rpm",
			    fmt3(b1, sizeof(b1), st.hs_eangle),
			    fmt3(b2, sizeof(b2), ehz_to_rpm(st.hs_speed)));
	}
	shell_print(shell, "i_d: %s (ref %s), i_q: %s (ref %s) [full scale]",
		    fmt3(b1, sizeof(b1), st.i_d), fmt3(b2, sizeof(b2), st.i_d_ref),
		    fmt3(b3, sizeof(b3), st.i_q), fmt3(b4, sizeof(b4), st.i_q_ref));
	shell_print(shell, "v_d: %s, v_q: %s [Vbus]",
		    fmt3(b1, sizeof(b1), st.v_d), fmt3(b2, sizeof(b2), st.v_q));
	shell_print(shell, "angle: %s deg (el.), vbus: %s V",
		    fmt3(b1, sizeof(b1), st.eangle),
		    fmt3(b2, sizeof(b2), st.v_bus));
	if (st.has_meas_angle) {
		shell_print(shell, "measured angle: %s deg (mech., sensor)",
			    fmt3(b1, sizeof(b1), st.meas_angle));
	}
	if (POLE_PAIRS > 0) {
		shell_print(shell, "speed: %s rpm (%s Hz el.)",
			    fmt3(b1, sizeof(b1), ehz_to_rpm(st.speed)),
			    fmt3(b2, sizeof(b2), st.speed));
	} else {
		shell_print(shell, "speed: %s Hz el. (rpm: pole pairs unknown)",
			    fmt3(b1, sizeof(b1), st.speed));
	}
	shell_print(shell, "current PI: Kp %s, Ki %s /cycle [normalized], %s",
		    fmt3(b1, sizeof(b1), st.i_kp),
		    fmt3(b2, sizeof(b2), st.i_ki),
		    st.gains_from_motor ? "from motor model (cloop/cur_bw)"
					: "cloop/cur_kp, cloop/cur_ki");
	if (st.speed_mode) {
		shell_print(shell, "speed mode: ref %s rpm (ramp %s rpm), %s",
			    fmt3(b1, sizeof(b1), ehz_to_rpm(st.speed_ref)),
			    fmt3(b2, sizeof(b2), ehz_to_rpm(st.speed_ref_ramp)),
			    !st.speed_active ? "startup current"
			    : st.v_limited ? "speed loop active, voltage limited"
					   : "speed loop active");
	} else {
		shell_print(shell, "torque mode");
	}

	return 0;
}

/* speed column: rpm when pole pairs are known, else el. Hz */
#define SPEED_UNIT (POLE_PAIRS > 0 ? "rpm" : "hz_el")

static inline float speed_out(float ehz)
{
	return POLE_PAIRS > 0 ? ehz_to_rpm(ehz) : ehz;
}

#ifdef CONFIG_SPINNER_CLOOP_STREAM
static const struct shell *stream_sh;
static uint32_t stream_period;
static void stream_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(stream_work, stream_handler);

static void stream_header(const struct shell *shell)
{
	struct cloop_status st;

	cloop_get_status(&st);

	shell_print(shell,
		    "#t_ms,state,i_d,i_q,i_q_ref,v_d,v_q,angle,speed_%s,"
		    "speed_ref_%s,v_bus%s",
		    SPEED_UNIT, SPEED_UNIT,
		    st.has_meas_angle ? ",meas_angle" : "");
}

static void stream_handler(struct k_work *work)
{
	struct cloop_status st;
	char b[10][16];

	cloop_get_status(&st);

	shell_print(stream_sh, ">%u,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s%s",
		    k_uptime_get_32(),
		    !st.running ? (st.fault != 0U ? "fault" : "stopped")
				: (st.fb_state != NULL ? st.fb_state : "run"),
		    fmt3(b[0], sizeof(b[0]), st.i_d),
		    fmt3(b[1], sizeof(b[1]), st.i_q),
		    fmt3(b[2], sizeof(b[2]), st.i_q_ref),
		    fmt3(b[3], sizeof(b[3]), st.v_d),
		    fmt3(b[4], sizeof(b[4]), st.v_q),
		    fmt3(b[5], sizeof(b[5]), st.eangle),
		    fmt3(b[6], sizeof(b[6]), speed_out(st.speed)),
		    fmt3(b[7], sizeof(b[7]),
			 st.speed_mode ? speed_out(st.speed_ref_ramp) : 0.0f),
		    fmt3(b[8], sizeof(b[8]), st.v_bus),
		    opt_col(b[9], sizeof(b[9]), st.has_meas_angle,
			    st.meas_angle));

	(void)k_work_reschedule(k_work_delayable_from_work(work),
				K_MSEC(stream_period));
}

static int cmd_cloop_stream(const struct shell *shell, size_t argc,
			    char **argv)
{
	char *end;
	unsigned long period = CONFIG_SPINNER_CLOOP_STREAM_PERIOD;

	if (argc > 2) {
		shell_help(shell);
		return -EINVAL;
	}

	if ((argc == 2) && (strcmp(argv[1], "off") == 0)) {
		(void)k_work_cancel_delayable_sync(
			&stream_work, &(struct k_work_sync){});
		stream_sh = NULL;
		return 0;
	}

	if (argc == 2) {
		period = strtoul(argv[1], &end, 10);
		if ((end == argv[1]) || (*end != '\0') || (period < 10U) ||
		    (period > 10000U)) {
			shell_error(shell, "Invalid period (10..10000 ms): %s",
				    argv[1]);
			return -EINVAL;
		}
	}

	stream_period = (uint32_t)period;
	stream_sh = shell;
	stream_header(shell);
	(void)k_work_reschedule(&stream_work, K_NO_WAIT);

	return 0;
}
#endif /* CONFIG_SPINNER_CLOOP_STREAM */

#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
static const char *const capture_state_names[] = {
	[CLOOP_CAPTURE_IDLE] = "idle",
	[CLOOP_CAPTURE_ARMED] = "armed (waiting for start/set/speed)",
	[CLOOP_CAPTURE_TRIGGERED] = "triggered (recording)",
	[CLOOP_CAPTURE_DONE] = "done",
};

static int capture_arm(const struct shell *shell, size_t argc, char **argv,
		       bool now)
{
	char *end;
	unsigned long decim = 1U;
	struct cloop_capture_info info;
	char b1[16], b2[16];

	if (argc > 2) {
		shell_help(shell);
		return -EINVAL;
	}

	if (argc == 2) {
		decim = strtoul(argv[1], &end, 10);
		if ((end == argv[1]) || (*end != '\0') || (decim == 0U) ||
		    (decim > 100000U)) {
			shell_error(shell, "Invalid decimation: %s", argv[1]);
			return -EINVAL;
		}
	}

	(void)cloop_capture_arm((uint32_t)decim, now);

	cloop_capture_get_info(&info);
	shell_print(shell, "%u samples every %s ms (%s ms total)",
		    info.samples, fmt3(b1, sizeof(b1), info.period * 1000.0f),
		    fmt3(b2, sizeof(b2),
			 info.period * 1000.0f * (float)info.samples));

	return 0;
}

static int cmd_cloop_capture_now(const struct shell *shell, size_t argc,
				 char **argv)
{
	return capture_arm(shell, argc, argv, true);
}

static int cmd_cloop_capture_arm(const struct shell *shell, size_t argc,
				 char **argv)
{
	return capture_arm(shell, argc, argv, false);
}

static int cmd_cloop_capture_cancel(const struct shell *shell, size_t argc,
				    char **argv)
{
	ARG_UNUSED(shell);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	cloop_capture_cancel();

	return 0;
}

static int cmd_cloop_capture_status(const struct shell *shell, size_t argc,
				    char **argv)
{
	struct cloop_capture_info info;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	cloop_capture_get_info(&info);
	shell_print(shell, "%s", capture_state_names[info.state]);

	return 0;
}

static int cmd_cloop_capture_dump(const struct shell *shell, size_t argc,
				  char **argv)
{
	struct cloop_capture_info info;
	struct cloop_capture_sample s;
	char b[11][20];
	int32_t t_us;
#ifdef CONFIG_SPINNER_CLOOP_STREAM
	bool streaming = (stream_sh != NULL);
#endif

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	cloop_capture_get_info(&info);
	if (info.state != CLOOP_CAPTURE_DONE) {
		shell_error(shell, "No capture: %s",
			    capture_state_names[info.state]);
		return -EBUSY;
	}

#ifdef CONFIG_SPINNER_CLOOP_STREAM
	/* do not interleave stream lines with the CSV */
	if (streaming) {
		(void)k_work_cancel_delayable_sync(
			&stream_work, &(struct k_work_sync){});
	}
#endif

	shell_print(shell, "#capture,%u samples,decim %u,trigger at %u",
		    info.samples, info.decim, info.pretrigger);
	shell_print(shell,
		    "t_us,i_d,i_q,i_q_ref,v_d,v_q,angle,speed_%s,v_bus%s%s",
		    SPEED_UNIT, info.has_meas_angle ? ",meas_angle" : "",
		    info.has_hs ? ",hs_angle,hs_weight" : "");

	for (uint32_t i = 0U; i < info.samples; i++) {
		if (cloop_capture_get(i, &s) < 0) {
			break;
		}

		t_us = (int32_t)(((int32_t)i - (int32_t)info.pretrigger) *
				 info.period * 1.0e6f);

		shell_print(shell, "%d,%s,%s,%s,%s,%s,%s,%s,%s%s%s%s", t_us,
			    fmt3(b[0], sizeof(b[0]), s.i_d),
			    fmt3(b[1], sizeof(b[1]), s.i_q),
			    fmt3(b[2], sizeof(b[2]), s.i_q_ref),
			    fmt3(b[3], sizeof(b[3]), s.v_d),
			    fmt3(b[4], sizeof(b[4]), s.v_q),
			    fmt3(b[5], sizeof(b[5]), s.eangle),
			    fmt3(b[6], sizeof(b[6]), speed_out(s.speed)),
			    fmt3(b[7], sizeof(b[7]), s.v_bus),
			    opt_col(b[8], sizeof(b[8]), info.has_meas_angle,
				    s.meas_angle),
			    opt_col(b[9], sizeof(b[9]), info.has_hs,
				    s.hs_eangle),
			    opt_col(b[10], sizeof(b[10]), info.has_hs,
				    s.hs_weight));
	}

	shell_print(shell, "#end");

#ifdef CONFIG_SPINNER_CLOOP_STREAM
	if (streaming) {
		stream_header(stream_sh);
		(void)k_work_reschedule(&stream_work, K_NO_WAIT);
	}
#endif

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_cloop_capture,
	SHELL_CMD(now, NULL,
		  "Capture now, one sample every N cycles [N, default 1]",
		  cmd_cloop_capture_now),
	SHELL_CMD(arm, NULL,
		  "Capture on next start/set/speed, with pre-trigger "
		  "[N, default 1]",
		  cmd_cloop_capture_arm),
	SHELL_CMD(status, NULL, "Show capture state", cmd_cloop_capture_status),
	SHELL_CMD(dump, NULL, "Print captured samples as CSV",
		  cmd_cloop_capture_dump),
	SHELL_CMD(cancel, NULL, "Cancel capture", cmd_cloop_capture_cancel),
	SHELL_SUBCMD_SET_END);
#endif /* CONFIG_SPINNER_CLOOP_CAPTURE */

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_cloop,
	SHELL_CMD(start, NULL, "Start current regulation loop",
		  cmd_cloop_start),
	SHELL_CMD(stop, NULL, "Stop current regulation loop", cmd_cloop_stop),
	SHELL_CMD(set, NULL,
		  "Torque mode: set targets (full scale) <i_q> [i_d]",
		  cmd_cloop_set),
#ifdef CONFIG_SPINNER_CLOOP_SPEED
	SHELL_CMD(speed, NULL,
		  "Speed mode: set speed target (mechanical rpm) <rpm>",
		  cmd_cloop_speed),
#endif
	SHELL_CMD(vbus, NULL, "Show DC bus voltage (updated while running)",
		  cmd_cloop_vbus),
	SHELL_CMD(status, NULL,
		  "Show loop status: currents, voltages, angle, speed, "
		  "Vbus, feedback state",
		  cmd_cloop_status),
#ifdef CONFIG_SPINNER_CLOOP_STREAM
	SHELL_CMD(stream, NULL,
		  "Stream status as CSV lines ('>' prefix) "
		  "[period_ms | off]",
		  cmd_cloop_stream),
#endif
#ifdef CONFIG_SPINNER_CLOOP_CAPTURE
	SHELL_CMD(capture, &sub_cloop_capture,
		  "Record fast transients from the regulation IRQ", NULL),
#endif
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(cloop, &sub_cloop, "Current Loop Control", NULL);

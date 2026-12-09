/*
 * Turn pulse shell: "pulse".
 *
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdlib.h>

#include <zephyr/shell/shell.h>
#include <zephyr/sys/printk.h>

#include <spinner/config.h>
#include <spinner/control/turn_pulse.h>

/** Shell that started the homing move (result printed there). */
static const struct shell *home_sh;

/** Format @p x with 2 decimals (no float printf support needed). */
static const char *fmt2(char *buf, size_t len, float x)
{
	int32_t m = (int32_t)(x * 100.0f + (x < 0.0f ? -0.5f : 0.5f));
	uint32_t a = (uint32_t)(m < 0 ? -m : m);

	(void)snprintk(buf, len, "%s%u.%02u", m < 0 ? "-" : "", a / 100U,
		       a % 100U);

	return buf;
}

static int cmd_pulse_status(const struct shell *shell, size_t argc,
			    char **argv)
{
	static const char *const modes[] = {"off", "cmd", "every"};
	static const char *const homing[] = {"idle", "seeking the edge",
					     "found, stopping"};
	struct turn_pulse_status st;
	char b1[16], b2[16];

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	turn_pulse_get_status(&st);

	if (st.tracking) {
		shell_print(shell, "position: %s deg (raw %s deg, %s), homed: %s",
			    fmt2(b1, sizeof(b1), st.pos),
			    fmt2(b2, sizeof(b2), st.raw),
			    st.absolute ? "sensor angle"
					: "integrated electrical angle",
			    st.homed ? "yes" : "no (pulse/home from config)");
	} else {
		shell_print(shell, "position: unknown (feedback without "
				   "measured angle: start the motor)");
	}
	shell_print(shell, "pulse: offset %s deg, width %s us, %u pulses "
			   "(%u late), edges %s",
		    fmt2(b1, sizeof(b1), spinner_cfg.pulse.offset),
		    fmt2(b2, sizeof(b2), spinner_cfg.pulse.width_us),
		    st.pulses, st.late,
		    st.timed ? "timed (predicted crossing)"
			     : "on control cycles");
	if (!st.has_home) {
		shell_print(shell, "home input: none on this board");
		return 0;
	}
	shell_print(shell, "home input: mode %s, level %d, %u edges, "
			   "homing: %s",
		    modes[(int)spinner_cfg.pulse.home_mode], st.home_level,
		    st.home_edges, homing[st.homing]);

	return 0;
}

static void home_done(int result)
{
	const struct shell *sh = home_sh;

	if (sh == NULL) {
		return;
	}

	switch (result) {
	case 0:
		shell_print(sh, "Home found (%s): \"config save\" keeps "
				"pulse/home",
			    (int)spinner_cfg.pulse.home_end == TURN_PULSE_END_RUN
				    ? "motor running"
				    : "motor stopped");
		break;
	case -ETIMEDOUT:
		shell_error(sh, "Homing: no home input edge within "
				"pulse/home_ms, motor stopped");
		break;
	default:
		shell_error(sh, "Homing cancelled (motor stopped)");
		break;
	}
}

static int cmd_pulse_home(const struct shell *shell, size_t argc, char **argv)
{
	char b[16];
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	home_sh = shell;
	ret = turn_pulse_home_start(home_done);
	switch (ret) {
	case 0:
		shell_print(shell, "Homing at %s rpm, until the home input "
				   "edge (\"pulse home cancel\" to stop)",
			    fmt2(b, sizeof(b), spinner_cfg.pulse.home_rpm));
		break;
	case -ENOTSUP:
		shell_error(shell, "No home input on this board (or no speed "
				   "loop): use \"pulse home set [deg]\"");
		break;
	case -EINVAL:
		shell_error(shell, "Needs pulse/home_mode cmd or every, "
				   "pulse/home_rpm and motor/pole_pairs");
		break;
	case -EALREADY:
		shell_error(shell, "Homing already in progress");
		break;
	default:
		shell_error(shell, "Could not start the motor (%d): "
				   "\"cloop start\" for details",
			    ret);
		break;
	}

	return ret;
}

static int cmd_pulse_home_set(const struct shell *shell, size_t argc,
			      char **argv)
{
	float angle = 0.0f;
	char *end;
	int ret;

	if (argc > 1) {
		angle = strtof(argv[1], &end);
		if ((end == argv[1]) || (*end != '\0')) {
			shell_error(shell, "Invalid angle");
			return -EINVAL;
		}
	}

	ret = turn_pulse_home_set(angle);
	if (ret == -EAGAIN) {
		shell_error(shell, "Position unknown: start the motor first "
				   "(Halls/sensorless)");
		return ret;
	}

	shell_print(shell, "Home set (pulse/home: \"config save\" to keep it)");

	return ret;
}

static int cmd_pulse_home_cancel(const struct shell *shell, size_t argc,
				 char **argv)
{
	ARG_UNUSED(shell);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	turn_pulse_home_cancel();

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_pulse_home,
	SHELL_CMD_ARG(set, NULL,
		      "Current position becomes [deg] (default 0) from home",
		      cmd_pulse_home_set, 1, 1),
	SHELL_CMD(cancel, NULL, "Stop the homing move", cmd_pulse_home_cancel),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_pulse,
	SHELL_CMD(status, NULL, "Show position, home and pulse state",
		  cmd_pulse_status),
	SHELL_CMD(home, &sub_pulse_home,
		  "Homing move: turn at pulse/home_rpm until the home input "
		  "edge, then stop",
		  cmd_pulse_home),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(pulse, &sub_pulse,
		   "Turn pulse output and home (settings: config show pulse/)",
		   NULL);

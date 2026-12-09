/*
 * Motor configuration shell: "config".
 *
 * Copyright (c) 2026 Spinner contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/shell/shell.h>
#include <zephyr/sys/printk.h>

#include <spinner/config.h>

/**
 * Format @p x with up to 6 decimals, trailing zeros removed (no float printf
 * support needed).
 */
static const char *fmt6(char *buf, size_t len, float x)
{
	int64_t m = (int64_t)((double)x * 1e6 + (x < 0.0f ? -0.5 : 0.5));
	uint64_t a = (uint64_t)(m < 0 ? -m : m);
	char frac[8];
	int n;

	(void)snprintk(frac, sizeof(frac), "%06u", (uint32_t)(a % 1000000U));
	for (n = 6; (n > 0) && (frac[n - 1] == '0'); n--) {
	}
	frac[n] = '\0';

	(void)snprintk(buf, len, "%s%u%s%s", m < 0 ? "-" : "",
		       (uint32_t)(a / 1000000U), n > 0 ? "." : "", frac);

	return buf;
}

static void entry_print(const struct shell *shell,
			const struct spinner_cfg_entry *e)
{
	char b[24];

	if (e->kind == SPINNER_CFG_ENUM) {
		char choices[80];
		size_t off = 0U;

		for (int i = (int)e->min; i <= (int)e->max; i++) {
			off += snprintk(&choices[off], sizeof(choices) - off,
					"%s%s", i > (int)e->min ? "|" : "",
					e->names[i]);
			if (off >= sizeof(choices)) {
				break;
			}
		}

		shell_print(shell, "%-17s %12s %-13s %s (%s)", e->key,
			    e->names[(int)*e->val], "", e->help, choices);
		return;
	}

	shell_print(shell, "%-17s %12s %-13s %s%s", e->key,
		    fmt6(b, sizeof(b), *e->val), e->unit, e->help,
		    (e->flags & SPINNER_CFG_LIVE) ? " [live]" : "");
}

static int cmd_config_show(const struct shell *shell, size_t argc,
			   char **argv)
{
	const char *prefix = (argc > 1) ? argv[1] : "";
	size_t len = strlen(prefix);
	bool found = false;

	for (unsigned int i = 0U; i < spinner_cfg_count(); i++) {
		const struct spinner_cfg_entry *e = spinner_cfg_entry_get(i);

		if (strncmp(e->key, prefix, len) == 0) {
			entry_print(shell, e);
			found = true;
		}
	}

	if (!found) {
		shell_error(shell, "No key starts with \"%s\"", prefix);
		return -ENOENT;
	}

	return 0;
}

static int cmd_config_set(const struct shell *shell, size_t argc, char **argv)
{
	const struct spinner_cfg_entry *e;
	int ret;

	e = spinner_cfg_find(argv[1]);
	if (e == NULL) {
		shell_error(shell, "Unknown key: %s (\"config show\" lists them)",
			    argv[1]);
		return -ENOENT;
	}

	ret = spinner_cfg_set_str(e, argv[2]);
	if (ret == -EBUSY) {
		shell_error(shell, "Not a live value: stop the motor first");
		return ret;
	} else if (ret == -ENODEV) {
		shell_error(shell, "Feedback not available on this board");
		return ret;
	} else if (ret < 0) {
		shell_error(shell, "Invalid value: %s (%d)", argv[2], ret);
		return ret;
	}

	entry_print(shell, e);

	return 0;
}

static int cmd_config_save(const struct shell *shell, size_t argc,
			   char **argv)
{
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = spinner_cfg_save();
	if (ret == -EBUSY) {
		shell_error(shell, "Stop the motor first (flash writes stall "
				   "the CPU)");
	} else if (ret < 0) {
		shell_error(shell, "Save failed (%d)", ret);
	} else {
		shell_print(shell, "Saved");
	}

	return ret;
}

static int cmd_config_load(const struct shell *shell, size_t argc,
			   char **argv)
{
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = spinner_cfg_load();
	if (ret == -EBUSY) {
		shell_error(shell, "Stop the motor first");
	} else if (ret < 0) {
		shell_error(shell, "Load failed (%d)", ret);
	} else {
		shell_print(shell, "Stored values loaded");
	}

	return ret;
}

static int cmd_config_reset(const struct shell *shell, size_t argc,
			    char **argv)
{
	int ret;

	ret = spinner_cfg_reset(argc > 1 ? argv[1] : NULL);
	if (ret == -EBUSY) {
		shell_error(shell, "Some values are not live: stop the motor "
				   "first");
	} else if (ret < 0) {
		shell_error(shell, "Reset failed (%d)", ret);
	} else {
		shell_print(shell, "Defaults restored (not saved: \"config "
				   "save\" to store them)");
	}

	return ret;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_config,
	SHELL_CMD_ARG(show, NULL, "Show values [key prefix, e.g. motor/]",
		      cmd_config_show, 1, 1),
	SHELL_CMD_ARG(set, NULL,
		      "Set a value <key> <value>; live values apply at once, "
		      "others at the next start",
		      cmd_config_set, 3, 0),
	SHELL_CMD(save, NULL, "Store all values in flash (motor stopped)",
		  cmd_config_save),
	SHELL_CMD(load, NULL, "Reload stored values (drop unsaved changes)",
		  cmd_config_load),
	SHELL_CMD_ARG(reset, NULL, "Restore defaults [key prefix]",
		      cmd_config_reset, 1, 1),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(config, &sub_config, "Motor configuration (stored)",
		   cmd_config_show);

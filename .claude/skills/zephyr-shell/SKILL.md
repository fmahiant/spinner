---
name: zephyr-shell
description: Talk to the Zephyr shell of a board on its serial port (ST-LINK VCP) — run shell commands such as `cloop status`, `cloop vbus`, `kernel version`, read asynchronous output (logs, faults, `cloop stream` telemetry), record stream CSV, or save `cloop capture dump` as CSV. Use when asked to query, command or test the firmware on hardware, read what the board printed, or drive the motor from the shell.
---

# Zephyr shell over serial

Two ways in, same parsing (VT100 colours, echo, prompt redraws removed):

1. **`shell` MCP server** (`scripts/shell_mcp/server.py`, registered in
   `/.mcp.json`) — preferred. Keeps the port open; a reader thread logs every
   line with a sequence number and host time, so nothing the board prints
   between calls is lost. ~0.1 s per command.
2. **`zsh.py` CLI** (`scripts/shell_mcp/zsh.py`) — fallback when the MCP tools
   are not loaded in this session. Opens/closes the port per call (~0.5 s), and
   **loses whatever the board prints between calls**.

Both need exclusive use of the port: they exclude each other and PuTTY /
STM32CubeMonitor. Spinner: ST-LINK VCP (LPUART1), 115200 8N1; the port is
auto-detected (ST-LINK, J-Link, CMSIS-DAP), else `ZSH_PORT` / `port`.

## MCP tools

| Tool | Use |
|---|---|
| `shell_cmd(commands, timeout=5)` | run commands; per-command `output`, `error` flag, `timeout` flag; `cursor` = seq before the first command; `async_lines` counts stream/log lines received meanwhile |
| `shell_read(cursor, kinds, max_lines, wait_s, pattern)` | lines after a cursor: `"<seq> <time> <kind> <text>"`, kinds `out` `echo` `stream` `log`; `pattern` + `wait_s` waits for a regex (e.g. a fault or state change) |
| `shell_save(cursor, kind="stream"\|"all", until, path)` | stream `>` lines → CSV (header from `#t_…`), or all lines → log |
| `shell_record(seconds, send, after, kind, path)` | send, receive N s, run `after` even on error, save |
| `shell_capture_dump(path)` | `cloop capture dump` → CSV |
| `shell_status` / `shell_connect(port)` / `shell_disconnect` | state; pick port; release port for PuTTY |

Files default to `build/shell_mcp/` (git-ignored); the full session log is
`build/shell_mcp/shell-<time>.log`.

Pattern: keep the `cursor` from `shell_cmd`, act, then `shell_read(cursor=…)`
to see everything that happened since, logs and faults included. Page with
the returned `cursor` while `more` is true.

When the user wants their terminal back, call `shell_disconnect`. The port is
opened lazily on the first tool call, not at session start.

## CLI fallback

```
python scripts/shell_mcp/zsh.py ports
python scripts/shell_mcp/zsh.py cmd "cloop status" "cloop vbus"      # -t timeout, -s show stream
python scripts/shell_mcp/zsh.py watch -t 5 --stream-csv -o run.csv --send "cloop stream 20" --after "cloop stream off"
python scripts/shell_mcp/zsh.py dump -o capture.csv
```

Exit codes of `cmd`: 0 ok, 1 output looks like a shell error, 2 no prompt in
time. Keep a scenario (start → record → stop) in ONE call (`watch --send
--after`, or several commands in one `cmd`) so nothing falls in a gap.

## Rules

- **Port busy**: PuTTY, a serial monitor, STM32CubeMonitor, or the other access
  path (MCP server ↔ CLI). Name the program if you can see it
  (`Get-Process putty, ttermpro, STM32CubeMonitor`) and ask the user to close
  it; never kill their programs. MCP server holding it: `shell_disconnect`.
- **No prompt**: wrong port/baud, build without `shell.conf`, not flashed, or a
  fault. Read what arrived (`shell_read`, or `zsh.py watch -t 3`).
- Discover commands with `help` and `<cmd> -h` (`cloop -h`), they depend on Kconfig.
- Quote what the target printed when it matters; summarise long output.

## Safety: commands that energise the motor

`cloop start`, `cloop set <i_q>`, `cloop speed <rpm>` drive current into the
motor. Read-only (always fine): `status`, `vbus`, `help`, `stream`,
`capture status|dump`, `kernel …`.

- Run a motor command only when the user asked for that run (or a test plan
  they gave lists it); state the current/speed first.
- Bench-safe currents (HANDOFF-sensorless.md): start at `cloop set 0.05`
  (≈0.33 A, IHM16M1 full scale 6.545 A).
- Always end with `cloop stop`, also on error: `shell_record(..., after=["cloop stop"])`.
- Anything wrong (timeout, error, fault line) → `shell_cmd(["cloop stop"])` first.
- `fault: power stage trip` / stream state `fault`: the PWM break turned the
  outputs off and the loop stopped itself. Find the cause (Vbus dip/rise in
  a capture, over-current) before `cloop start` again.

## Spinner `cloop` reference

| Command | Effect |
|---|---|
| `cloop start` / `stop` | start / stop the current regulation loop |
| `cloop set <i_q>` | torque mode, i_q target in full-scale units |
| `cloop speed <rpm>` | speed mode, mechanical rpm (needs `motor/pole_pairs`) |
| `cloop vbus` | DC bus voltage |
| `cloop status` | feedback type and state, currents, voltages, angle, speed, Vbus, PI gains; `fault:` line after a power stage trip, `voltage limited` in speed mode |
| `cloop stream [ms\|off]` | `#t_ms,state,i_d,…` header, then `>` CSV lines (min 10 ms) |
| `cloop capture now\|arm [N]` | ISR record every N cycles (33 µs at N=1), 512 samples; `arm` triggers on next start/set/speed |
| `cloop capture status\|dump\|cancel` | `dump`: `#capture…`, header, rows, `#end` |

## Motor configuration (`config`)

The motor is not in the firmware: motor model, feedback type and settings and
loop tuning are stored in flash (settings over ZMS) and edited with `config`.
Ready-made command lists for bench motors are in `motors/*.cfg` (send the
non-comment lines, then `config save`).

| Command | Effect |
|---|---|
| `config show [prefix]` | keys, values, units (`[live]`: applied at once, also while running) |
| `config set <key> <value>` | numbers, or names for `fb/type` (`none`, `sensorless`, `halls`, `encoder`, `analog`, `as5600`) |
| `config save` / `load` | store in flash / drop unsaved changes (refused while running) |
| `config reset [prefix]` | defaults in RAM (`config save` to store) |

- Non-live keys are refused while running ("stop the motor first"); they apply
  at the next `cloop start`.
- Changing live gains (`cloop/*`, `fb/pll_bw`) while running can start a
  sustained oscillation: watch it, `cloop stop` if needed.
- `cloop start` fails with a message when `fb/type` is missing on the board
  (`cloop status` lists the available ones) or the configuration is
  incomplete (pole pairs, encoder lines, R/L/flux for sensorless).
- Hybrid: `fb/hs_type sensorless` (with a sensor in `fb/type`) blends to
  the observer between `fb/hs_rpm` x (1 - `fb/hs_band`/100) and `fb/hs_rpm`;
  `cloop status` shows its state (`track`, `locked`) and weight.
- Halls: the first start without `fb/hall1..6` calibrates them (needs
  current: `cloop set 0.05` before start). `config save` keeps the result.
- Never `config save` unless the user asked for it: it overwrites their stored
  motor setup.

Stream needs `CONFIG_SPINNER_CLOOP_STREAM` (default with the shell), capture
needs `spinner/telemetry.conf`. At 115200 baud the stream tops out around one
line per 30 ms (measured with `cloop stream 20`); use capture for fast transients.

Startup capture (motor run: confirm first):

```
shell_cmd(["cloop capture arm 30", "cloop speed 860", "cloop start"])
shell_record(2, after=["cloop stop"], kind="all")
shell_capture_dump()
```

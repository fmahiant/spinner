# Spinner motor tool (GUI)

A small desktop tool for configuring and testing a motor on a Spinner board.
It uses the firmware's Zephyr shell (`config` and `cloop` commands) over the
NUCLEO ST-LINK virtual COM port, so it needs no firmware changes.

```
python -m pip install pyserial matplotlib
python scripts/spinner_gui/spinner_gui.py          # real board
python scripts/spinner_gui/spinner_gui.py --sim    # simulated board, no hardware
```

matplotlib is optional: without it you get no plot, but the numbers still update.

## Tabs

| Tab | What it does |
|---|---|
| **Setup guide** | Wiring for the selected power stage and feedback (phases, Hall/encoder connector J3, analog sensor on PB2), the build and flash command, how to connect the tool, the equivalent `config set` commands for the form, first-run checks |
| **Configuration** | *Read from board* (`config show`): a form generated from what the firmware reports (keys, units, ranges, `live` flag), filtered to the selected `fb/type` (*Show all keys* overrides). Changed values are marked ●. *Write to board* sends only the changed ones (`config set`, RAM), *Save to flash* (`config save`), *Reload stored* (`config load`), *Reset defaults* (`config reset`). *Open .cfg…* loads a `motors/*.cfg` into the form, *Export .cfg…* writes one |
| **Run & telemetry** | Torque (`cloop set <i_q> [i_d]`, full scale, shown in A) or speed (`cloop speed <rpm>`) setpoint, START (the setpoint is sent, then `cloop start`), STOP. Readouts: state, speed / reference / error, i_q / reference / error, i_d, Vbus, angle, v_d/v_q, plus a 20 s plot. The data comes from `cloop stream` (build with `telemetry.conf`); without it the tool polls `cloop status` at 2 Hz |
| **Console** | All shell traffic and firmware log lines, and a box for typing commands by hand |

## High speed feedback (hybrid)

With a sensor in `fb/type` (halls, encoder, analog, as5600), the Configuration
tab shows `fb/hs_type` (`none` or `sensorless`). With `sensorless` selected, the
tab also shows `fb/hs_rpm` (hand-over speed, mech.), `fb/hs_band` (blending band
below it, % of `fb/hs_rpm`) and the sensorless observer group (`obs/*`, including
`obs/blend_ms`). It warns before writing when the combination will fail at
`cloop start`: a hybrid without a sensor, `motor/pole_pairs` missing, or the
observer model (`motor/rs`, `motor/ls`, `motor/flux`) at 0. `fb/hs_type` is
written right after `fb/type`. The Setup guide then adds a section on the
hand-over.

The Run tab shows the **High speed fb weight** (0 % = sensor, 100 % = observer)
with the observer state, and its speed. These values come from `cloop status`,
because `cloop stream` has no hybrid columns: with the stream on, the tool also
reads `cloop status` once a second while `fb/hs_type` is set.

## Safety

- **STOP MOTOR** (top right) and **Esc** send `cloop stop` from any tab, without waiting for queued commands.
- START asks for confirmation and shows the current or speed first (you can turn this off).
- Closing the window, or *Disconnect*, sends `cloop stop` and `cloop stream off`.
- Values not marked `live` are refused while the motor runs: the firmware's message is shown.
- Nothing is written to flash until you click *Save to flash*, which asks first.

## Notes

- **Position mode is greyed out**: the firmware has no position loop yet. The
  tool enables it on its own when `cloop -h` lists a `pos` or `position`
  subcommand, and then sends `cloop <cmd> <deg>`.
- The serial port is used by one program at a time. Close PuTTY, STM32CubeMonitor
  and the `shell` MCP server (`shell_disconnect`) before you connect.
- The current full scale (A) converts the full-scale units to amperes: 6.545 A for
  the IHM16M1. The IHM07M1 has no described full scale, so the A values from it
  are only indicative.
- At 115200 baud the stream keeps up to about one line every 30 ms.

## Files

| File | Content |
|---|---|
| `spinner_gui.py` | tkinter application |
| `board.py` | serial link (reader thread, command and prompt handling), `config show` / `cloop status` / stream parsing; usable without the GUI |
| `guide.py` | wiring and build guide text (from `motors/*.md`) |
| `sim.py` | simulated board (shell and a rough motor model) for `--sim` |

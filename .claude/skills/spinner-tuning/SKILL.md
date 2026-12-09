---
name: spinner-tuning
description: Bench procedure to tune a motor and its feedback on the running Spinner board without changing firmware - set motor model, feedback, current/speed loop and hybrid parameters with the shell `config` command, run the motor safely, measure with `cloop status`, `cloop stream` and `cloop capture`, analyse the CSVs, and record the results. Use when asked to tune, characterise or check a motor, a sensor (Halls, encoder, analog, AS5600), the sensorless observer or the hybrid hand-over on hardware.
---

# Tuning motor and feedback on the bench

Scope: everything the stored configuration (`config`) can change, on the
firmware already flashed. **No firmware edits, builds or flashing here.** If a
measurement shows that the firmware itself must change (missing diagnostic,
wrong algorithm), stop, explain the evidence and propose the change: the user
decides (it is a separate task).

Read with this skill:

- `zephyr-shell` (shell MCP tools, `cloop` and `config` commands, motor
  safety rules) - the tools used here.
- `motors/README.md` and `motors/<motor>.md` / `.cfg` - wiring, keys,
  values already found for each bench motor.
- `spinner-variables` only if SWD reads work (see "Monitoring" below).

## Safety and etiquette

- Motor commands (`cloop start`, `cloop set`, `cloop speed`) only for a run
  the user asked for. Say the current/speed before running. Start small:
  0.03..0.05 fs (IHM16M1: 1 fs = 6.545 A, 0.05 fs = 0.33 A).
- Every run ends with `cloop stop`, also on error. Keep the motor running
  between tool calls only for a few seconds; stop at once on anything odd
  (runaway speed estimate, stall, fault line, unexpected sign of i_q).
- `config set` changes RAM only; a reset or flash loses it. **Never
  `config save`** unless the user asked; before saving, `config show` the
  keys, save, then `config load` + `config show` to check what was stored.
- Write down the old value before changing a key; change one key at a
  time.
- Live keys (`[live]` in `config show`) apply while running; others need
  `cloop stop` first and apply at the next start.
- Ports: COM5 is used by the shell MCP server, the GUI
  (`scripts/spinner_gui`, "Disconnect" button) or a terminal - ask the user
  to free it, never kill their programs. Release it when done
  (`shell_disconnect`).

## Run pattern

```
shell_cmd(["config set ...", "cloop set 0.03", "cloop start"])
shell_read(wait_s=2.5, pattern="NEVERMATCH", max_lines=1)   # = wait
shell_cmd(["cloop status", "cloop status", "cloop capture now 4"])
shell_capture_dump()
shell_cmd(["cloop stop"])
```

- Streams: `shell_record(seconds, send=["cloop speed 300", "cloop stream 50",
  "cloop start"], after=["cloop stop", "cloop stream off"])` (min ~30 ms at
  115200 baud).
- Capture: `cloop capture now <decim>` (512 samples, decim x 33 us:
  1 = 17 ms, 4 = 68 ms, 30 = 0.5 s) or `cloop capture arm <decim>` before
  `cloop start` / `cloop set` / `cloop speed` to catch a transient.
- Analyse: `uv run .claude/skills/spinner-tuning/scripts/capture_report.py
  <csv...> [--plot out.png] [--from-ms T]` - statistics, voltage limit
  share, v_d and observer error by mechanical angle, hybrid weight
  transitions. Show plots to the user (SendUserFile).

## Monitoring

- `cloop status`: feedback state, i_d/i_q (fs), v_d/v_q (Vbus), angle,
  speed, Vbus, PI gains; with the hybrid also the observer's own angle,
  speed, state and weight. Several calls in a row give snapshots.
- SWD (mcu-monitor) usually fails on the G431: the core sleeps in WFI and
  reads return garbage (`probe_link.reliable: false`). Don't rely on it;
  use status/stream/capture.
- Read first, every session: `cloop status` while running shows `vbus`.
  **Vbus ~0 V = power supply off**: symptoms are v_d/v_q at the limit,
  i_q ~0, the motor does not turn.
- Registers with `devmem <addr> [32]` (read-only use unless needed). TIM1
  (G431, 0x40012C00): SR 0x40012C10 (BIF bit 7, B2IF bit 8; write 0 to
  clear), BDTR 0x40012C44 (MOE bit 15: 0 = outputs off by a break). EGR
  0x40012C14 bit 7 (`devmem 0x40012C14 32 0x80`) forces a software break:
  safe test of the trip handling (outputs off).
- `fault:` line in `cloop status` (stream state `fault`): power stage trip,
  loop stopped by the firmware. Capture `v_bus` around the event: a rise
  during braking then a dip means the supply cannot absorb regenerated
  energy (D45 2026-12-06: 12.4 -> 13.55 -> 5.6 V, then trip).

## Units and quick formulas

- Voltages are fractions of Vbus: phase peak volts = v x Vbus x 2/3.
  Limit: |v| = 0.866 (both v_d and v_q at +-0.866 = saturated).
- Speed: Hz el. = rpm x pole_pairs / 60; omega_e = 2 pi Hz el.
- Steady state (true angle): v_d = R i_d - omega L i_q (small at no load),
  v_q = R i_q + omega L i_d + omega lambda. A large v_d at steady speed
  means the feedback angle is wrong (v_d < 0: angle late).

## Procedures

Steady speed for measurements: **torque mode** (`cloop set 0.03`) lets an
unloaded motor run up to its voltage-limited speed, independent of the speed
loop tuning. Use speed mode only once the speed loop is tuned.

1. **R and L**: d-axis step `cloop capture arm 1`, `cloop set 0 <i_d>`,
   start (no torque). R = v_d x Vbus x 2/3 / (i_d x I_fs) once settled;
   L/R = time to 63 % of the current step (with a slow current loop) or
   from the voltage step. Phase values (half the line-to-line ones).
2. **Flux**: at no-load steady speed, lambda = (|v| x Vbus x 2/3 - R |i|)
   / omega_e. Voltage-limited runs give an upper bound. C2208: 7.6 mWb at
   1310 rpm (120 Kv suggested 6.6: datasheet-style estimates can be 15 %
   off).
3. **Current loop**: with R, L and `cloop/cur_bw` > 0 the gains come from
   the model (IHM16M1). By hand: `cloop/cur_bw 0`, Ki/Kp = Ts / (L/R)
   (Ts = 33 us), raise Kp until the step (capture decim 1, `cloop set 0
   <i_d>`) rises fast with < 5 % overshoot.
4. **Sensor delay** (`fb/latency_us`, live): at steady high speed, sweep in
   250..500 us steps and watch v_d go toward 0 and the speed rise. Too much
   makes the speed estimate run away (rotor stalls, estimate thousands of
   rpm): stop immediately, go back one step. C2208 (AS5600 analog, slow
   filter): 1000 us; 1500 us ran away.
5. **Tracking PLL** (`fb/pll_bw`, live): higher follows faster, lower
   filters quantization/noise; check speed std in a stream at constant
   speed.
6. **Sensor errors over a turn**: capture decim 4 at steady speed, look at
   v_d (and the hybrid observer error) by mechanical angle
   (`capture_report.py`). A pattern that repeats per turn is the sensor
   (analog nonlinearity x pole pairs, encoder eccentricity), not the
   motor. Analog sensors: check `fb/an_min` / `fb/an_max` against the
   output range.
7. **Halls**: `config reset fb/hall` + start recalibrates (free shaft,
   enough `cloop/iq_start`). States ~60 deg apart; `calib-failed` = missing
   signal or rotor not following.
8. **Encoder / absolute sensors**: alignment at each first start;
   `align-failed` = wrong `motor/pole_pairs`, `fb/enc_cpr`, missing signal,
   or rotor not following.
9. **Sensorless** (`fb/type sensorless`): speed mode only; check the
   states `align, ramp, wait-lock, blend, closed`; tune `obs/ramp_hz`,
   `obs/ramp_ms`, `cloop/iq_start` for the start, `obs/bw`, `fb/pll_bw`.
10. **Hybrid** (`fb/hs_type sensorless` with a sensor): first set
    `fb/hs_rpm 100000` (never hands over) and check at steady speed that
    the observer reaches `locked` and its angle/speed agree with the sensor
    (status "its angle"; capture `hs_angle`). Fix the flux and the sensor
    delay first. Then set the real `fb/hs_rpm` / `fb/hs_band`, capture the
    start (`cloop capture arm 30` + `cloop start`) and the coast down
    (`cloop capture arm 30` + `cloop set 0`): the weight must move without
    current steps. Lock is lost during fast deceleration (C2208: from
    ~880 rpm): that hands back early, harmlessly.
11. **Speed loop** (`cloop/speed_kp`, `speed_ki`, `iq_max`, `speed_acc`,
    live): stream 50 ms at a few speeds, compare mean/std of `speed_rpm`;
    oscillation that is the same with and without the hybrid is the speed
    loop. C2208 gains are tuned for 6 rpm and oscillate by +-150 rpm at
    300 rpm.
12. **Top speed and braking**: find the voltage-limited top speed in torque
    mode (or status "voltage limited" in speed mode). References above it
    are held at measured i_q + 10 % of `cloop/iq_max` (no wind-up). Test
    speed steps down from the top speed with `cloop capture arm 60` and
    check `v_bus`: braking returns energy; with a supply that cannot sink
    it, the bus rises and may trip the stage. D45 at 12.4 V: top speed
    2956 rpm; 3000 -> 600 rpm is clean since the anti-windup (Vbus within
    12.38..12.41 V).

## Recording results

Report numbers with what was measured (speed, current, Vbus). Once the user
accepts values: `config save` (only if asked), and update
`motors/<motor>.cfg` (commands + comments: how each value was found, date,
limits like "do not raise") and `motors/<motor>.md` (configuration block,
bench results). Save CSVs/plots under `build/shell_mcp/` (git-ignored).

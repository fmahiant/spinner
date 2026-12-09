---
name: spinner-variables
description: Meaning, units and safe use of the Spinner firmware's live variables (current loop, speed loop, flux observer, capture buffer) for monitoring the board with the mcu-monitor tools. Use together with the mcu-monitor skill whenever reading, recording or tuning Spinner variables on hardware.
---

# Spinner variables for mcu-monitor

Generic usage (connect, record, dashboard, safety) is in the `mcu-monitor`
skill. This project has a `.mcu-monitor.toml`: `connect(project_dir=...)` with
no other argument finds the matching build in `../zephyrproject/build*`, and
offers aliases (`i_d`, `i_q`, `i_q_ref`, `v_bus`, `obs_speed`, `obs_state`)
and watch sets `current_loop`, `speed_loop`, `observer`.

**Sleeping core:** on the NUCLEO-G431RB, SWD reads fail while Zephyr's idle
executes WFI (proven 2026-12-05). With the motor stopped the core sleeps
almost all the time and every read fails; while the 30 kHz loop runs, about
2 out of 3 reads fail. Firmware without WFI in idle is needed for trustworthy
values: propose it, but don't change firmware unless the user asks.

## Variables

Which parts exist depends on the build: `connect` reports the Zephyr board,
shields and extra conf files. Feedback driver data (`flux_observer_data_0`,
`halls_stm32_data_0`, `encoder_stm32_data_0`, ...) exists for every feedback
the board provides; the one in use is `spinner_cfg.fb.type` (`config show
fb/type`). `capture` exists only with `telemetry.conf`, and the `speed*`
fields only with `CONFIG_SPINNER_CLOOP_SPEED`.

- `cloop` (lib/control/cloop.c), last regulation cycle, normalized units:
  `running`, `i_d`, `i_q`, `v_d`, `v_q`, references `i_q_ref` and `i_d_ref`,
  `v_bus` (filtered, V), `v_alpha_prev` / `v_beta_prev`, PI controllers
  `pid_i_q` / `pid_i_d` (`Kp`, `Ki`, `state[]`), `v_scale`.
  Speed mode: `speed_mode`, `speed_active`, `speed_from_startup`, and
  `speed.{ref, ref_ramp, integ, kp, ki, out_max, out_hi, out_lo, acc}`
  (el. Hz; `out_hi`/`out_lo`: reachable range, measured i_q + margin while
  voltage limited), `v_limited`, `sat_n` / `iq_sum` (current speed
  period). `fault`: SVPWM_FAULT_* flags that stopped the loop (power stage
  trip), 0 if none.
  Feedback used this cycle: `fb_eangle` (deg el.), `fb_speed` (Hz el.),
  `fb_valid`; hybrid (`fb/hs_type`): `hs_w` (weight of the observer, 0..1),
  `hs_lo` / `hs_k` (blend band, el. Hz), `hs_dw` (max weight change/cycle).
- `flux_observer_data_0` (drivers/feedback/flux_observer.c): `state`
  (startup state machine), `ticks`, `x_alpha` / `x_beta` (flux, Wb),
  `theta_obs`, `theta_pll`, `omega_pll` (rad/s el.; the `obs_speed` alias
  gives Hz el.), `theta_f` / `omega_f` (forced I/f), `blend` (0..1), `theta`.
  Hybrid: `track` (tracking a sensor instead of the startup), `seeded`,
  `ref_valid`, `ref_theta` (rad), `ref_omega` (rad/s el.); `state` 5 =
  track, 6 = locked.
  Observer parameters in use (computed at start from the configuration) are
  in `flux_observer_data_0.p`.
- `halls_stm32_data_0`: `state` (calibration / run), `hall` (last state
  1..6), `eangle`, `speed` (Hz el.), `map.center[]` / `map.bound[]` (deg el.).
  `encoder_stm32_data_0`: `track` (PLL, alignment), `counts` per turn.
- Stored configuration (RAM copy): `spinner_cfg` (`motor.*`, `fb.*`, `obs.*`,
  `cloop.*`, units as in `config show`). Change it with the shell `config`
  command rather than by writing memory: the shell applies live values safely.
- Other drivers: `symbols("_data_0|_config_0")`.

The regulation ISR runs at the PWM rate (30 kHz): recordings over SWD
(about 0.5-1 kHz) alias anything faster. For ISR-rate waveforms use the
capture buffer.

## Capture buffer (telemetry.conf)

`capture.buf[512][9]` (int16), written by the ISR every `capture.decim` cycles.
Columns and scales (value = raw / scale): `i_d, i_q, i_q_ref, v_d, v_q` /8192
(normalized), `angle` /100 (deg el.), `speed` /10 (Hz el.), `v_bus` /500 (V),
`meas_angle` /50 (deg).

- **Trigger now:** with `capture.state` at `CLOOP_CAPTURE_IDLE` or
  `CLOOP_CAPTURE_DONE`, write in this order: `capture.decim` (1 = 33 µs per
  sample, so 512 samples = 17 ms × decim), then `capture.div` = 0,
  `capture.wr` = 0, `capture.count` = 0, `capture.pre` = 0,
  `capture.post` = 512, and last `capture.state` = `CLOOP_CAPTURE_TRIGGERED`.
- **Catch an event instead:** do the same resets without `post`, then set
  `capture.state` = `CLOOP_CAPTURE_ARMED`. The firmware triggers on cloop
  start, `set_ref` or `set_speed`, keeping 10 % of pre-trigger history.
- **Read it:** `wait_for("capture.state", "== CLOOP_CAPTURE_DONE")`, then:

```
dump_array("capture.buf",
  columns=["i_d","i_q","i_q_ref","v_d","v_q","angle","speed","v_bus","meas_angle"],
  scales=[8192,8192,8192,8192,8192,100,10,500,50],
  rotate_by="capture.wr", count_by="capture.count")
```

The UART shell (`zephyr-shell` skill: `cloop capture ...`) is an
alternative that doesn't depend on the debug port.

## Safety

The motor may be powered. Change references (`cloop.i_q_ref`,
`cloop.speed.ref`) and gains in small steps, one at a time, and report old ->
new values. Never halt the core with the power stage on. Don't write
`*_config_*` or pointers.

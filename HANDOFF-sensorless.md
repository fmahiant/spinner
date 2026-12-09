# Handoff: sensorless FOC on P-NUCLEO-IHM03 (from claude.ai session, 2026-11-19)

> **Note (2026-12-05):** the motor node, the motor shields and the Kconfig
> gains described below were replaced by the stored motor configuration
> (`config` shell command, settings over ZMS): see `motors/README.md`. The
> GBM2804H-100T and C2208-100T values now live in `motors/*.cfg`.

## Goal
Develop the Spinner (Zephyr FOC firmware) drive further on the **P-NUCLEO-IHM03** kit,
moving towards **sensorless FOC**.

## Hardware
- P-NUCLEO-IHM03 = NUCLEO-G431RB (STM32G431RB, 170 MHz) + X-NUCLEO-IHM16M1 (STSPIN830)
  + GBM2804H-100T gimbal motor + 12 V / 2 A supply.
- IHM16M1: 7–45 V, 1.5 A rms max; 3-shunt or 1-shunt (jumpers) – Spinner expects 3-shunt;
  has BEMF sensing dividers, Vbus divider, potentiometer, Hall/encoder connector.
- Motor: 14.8 V max, 7 pole pairs, 2180 rpm max (~250 Hz electrical).
- Motor has **no Hall sensors and no encoder** (confirmed by user 2026-11-20) → sensorless
  is mandatory; the Hall setup in step 1 below can only be tested open-loop.

## Spinner status for this kit (already supported)
- `boards/extensions/nucleo_g431rb/nucleo_g431rb.overlay`: TIM1 svpwm, ADC1 currsmp
  (inj. trigger TIM1 TRGO), TIM2 halls (phase-shift 60).
- `boards/shields/ihm16m1/`: STSPIN830 enables (morpho R11/R13/R15), Halls,
  pinctrl PA8/PA9/PA10 + BKIN2 PA11, shunts PA1/PB1/PB0 (ADC1 ch 2/12/15).
- Build: `west build -b nucleo_g431rb spinner -- -DSHIELD=ihm16m1`
- Unlike B-G431B-ESC1 (blocked: multi-ADC + op-amps, needs dead time), this kit fits
  Spinner as-is: single ADC, STSPIN830 handles dead time internally (INx + ENx inputs).
- Only feedback driver today: `drivers/feedback/halls_stm32.c`.

## Reference project
`C:\Users\Lenovo\.st_workbench\projects\ElectronicSpeedControl_ESC-G4` = ST MC Workbench /
MCSDK v6.4.2 project for B-G431B-ESC1 (STM32G431). Idea: also generate the MCSDK
P-NUCLEO-IHM03 FOC example as a known-good reference (motor params Rs/Ls/Ke, PI gains,
ADC timing, STO+PLL tuning). Motor Profiler can measure Rs, Ls, Ke.

## Sensorless approach discussed
- Six-step + BEMF zero-crossing: simple, uses IHM16M1 BEMF dividers, torque ripple. Not the target.
- **Target: FOC + observer.** v = R·i + L·di/dt + e → estimate e (BEMF) from measured
  iαβ and applied vαβ (scaled by measured Vbus), then PLL → θ̂, ω̂.
  Candidates: ST STO+PLL (Luenberger), sliding-mode observer, nonlinear flux observer
  (Ortega, as in VESC). HFI not suitable (surface PM gimbal motor, low saliency).
- Startup: align (fixed-angle current) → I/f open-loop ramp → switch-over when observer
  speed matches ramp for some time, with angle blending.
- Limits: unusable near zero speed; gimbal motor's low-speed use case is the weak spot
  (encoder needed for holding/crawling). R drifts with temperature.

## Progress (2026-11-20, Claude Code session)
- Feedback API: optional `feedback_update()` (iαβ + applied vαβ, normalized) and
  `feedback_reset()`; cloop calls them, and now limits |v| itself so the observer
  sees the voltage really applied.
- New driver `drivers/feedback/flux_observer.c` (`spinner,flux-observer`):
  Ortega non-linear flux observer (γ = bw/λ²) → type-2 PLL (angle + speed, el. Hz)
  → startup sequencer align → I/f ramp → wait lock → blend → closed (restarts on lost lock).
  The startup lives in the driver: cloop only needs an i_q reference.
- `spinner/sensorless_ihm03.overlay` swaps Halls for the observer, with MCSDK 6.4.2
  values: Rs 5.292 Ω, Ls 1.058 mH, λ 5.529 mWb, 6.545 A ADC full span, Vbus fixed 12 V.
  (Superseded 2026-12-03 by the `gbm2804h_100t` motor shield, see "Motors in devicetree".)
- `CONFIG_FPU=y` added to prj.conf (was only in debug.conf; soft-float would overrun 30 kHz ISR).
- Host simulation (PMSM model + cloop replica + real driver code) locks and runs
  closed loop; R ±30 %, 10× inertia OK. Not yet run on hardware.
- Vbus measurement done: currsmp appends PA0 (ADC1_IN1, 47.5-cycle sampling,
  divider 16 → `vbus-scale-mv = 3300*16`) as 3rd injected rank after the two
  shunts; `currsmp_get_vbus()` (V, 0 if absent); cloop low-pass filters it
  (τ≈1 ms), passes it in `feedback_input.v_bus`, `cloop vbus` shell command.
  Observer falls back to optional `vbus-mv` only when not measured. Sim: with
  fixed 12 V but real 9 V/15 V the observer loses lock; measured Vbus keeps it.
  No over/under-voltage protection yet.
- Default cloop gains (Kp 1.5, Ki 0, normalized) are untuned for this motor: P-only
  limits speed; with Ki the sim reaches ~1700 rpm (voltage limit).

## Kit bring-up plan (sensorless, P-NUCLEO-IHM03)
Safety basis: bench supply current limit + STSPIN830 OCP (EN/FAULT → TIM1 BKIN2
on PA11, active low; outputs stay off until next `cloop start`). No software
overcurrent trip, no speed loop: once closed loop, the motor accelerates to the
voltage limit (~1700 rpm at 12 V, ~1100 rpm at 8 V; motor max 2180 rpm).

### 0. Before hardware (code/config) — DONE 2026-11-20
`spinner/sensorless_ihm03.conf` (gains) and `cloop status` (prints running,
feedback state, i_d/i_q + refs [full scale], v_d/v_q [Vbus], angle, speed
[el. Hz], Vbus [V]) added. Also fixed halls_stm32 get_speed() divide-by-zero
at standstill (raw_speed 0), which `cloop status` would otherwise trigger.
- Current PI gains (sim-validated; default P-only Kp 1.5/Ki 0 does NOT start
  at bench-safe currents): 500 Hz bandwidth → `CONFIG_SPINNER_CLOOP_T_KP=2719`,
  `T_KI=453`, `F_KP=2719`, `F_KI=453` (Kp = L·ωc, Ki = R·ωc·Ts, normalized by
  6.545 A and ⅔·12 V). Put in `spinner/sensorless_ihm03.conf`.
- Add `cloop status` shell command: startup state, PLL speed, angle, Vbus,
  measured i_d/i_q. Without it steps 3–6 are blind.
- Keep `cloop_start()` commented out in main.c (current local change): nothing
  drives the motor until commanded from the shell.
- Build without debug.conf (-Og slows the 30 kHz ISR):
  `west build -b nucleo_g431rb spinner -p always -- "-DSHIELD=ihm16m1;gbm2804h_100t" "-DEXTRA_CONF_FILE=shell.conf;telemetry.conf"`
  (current PI gains are now computed from the motor node, see below)
- Flash: `west flash -r openocd` (CubeProgrammer, the default runner, is not on PATH).
  Shell on ST-LINK VCP (LPUART1), 115200 8N1.

### 1. Board check (unpowered)
- IHM16M1: J5, J6 closed (op-amp bias / FOC gain); JP4, JP7 open (3-shunt).
- R33 mounted (VBUS → PA0); R29, R42, R36 mounted (I_U/V/W → PA1/PB1/PB0).
- Motor on U/V/W in any order (sensorless: order only sets direction). Rotor free.
- Supply 12 V, current limit 0.5 A.

### 2. Power-up, zero current
- Shell responds. `cloop start` (ref 0): no noise/motion, supply ≈ idle current.
- `cloop vbus` ≈ 12000 mV (±3 %). Wrong → divider/R33/scale. No PWM → check fault/BKIN2.
- `cloop status`: |i_d|,|i_q| < 0.005 (≈30 mA) → offsets OK. `cloop stop`.

### 3. Align only
- Temporarily `align-ms = <5000>`; `cloop start`, `cloop set 0.05` (≈0.33 A).
- Rotor snaps to a position and holds, springy by hand; i_q ≈ 0.05. `cloop stop`.

### 4. Open loop (I/f)
- Restore align-ms; `cloop set 0.05`, then `cloop start`.
- Expect: hold 0.5 s, smooth ramp to 50 Hz el (≈430 rpm) in 1.5 s.
- Observer check during ramp (state 1→2): PLL speed tracks forced speed.
  - PLL ≈ −forced → current or voltage sign/axis mismatch (check currsmp sign, Clarke).
  - Stays near 0 / noisy → current scale or λ wrong, or Vbus wrong.
- Stalls/vibrates → raise to `cloop set 0.1` or lengthen ramp-ms.

### 5. Closed loop
- State 3→4 within ~0.15 s after ramp end; motor then accelerates to voltage limit.
- Compare PLL speed with a tachometer/phone strobe (rpm = Hz_el·60/7).
- `cloop stop` → coasts. Optionally repeat at 8 V for lower top speed.

### 6. If stuck
- Generate the MCSDK P-NUCLEO-IHM03 FOC example (Workbench) and run the same
  motor: confirms hardware, gives reference current/speed behaviour.

### Speed mode (added 2026-11-20)
`cloop speed <rpm>` (mechanical; converted with the `motor` node's
`pole-pairs`, compatible `spinner,motor`, defined by the motor shield;
without it the command refuses). Internally everything stays electrical
(`cloop_set_speed()` takes el. Hz). Speed PI (`lib/control/speed_ctrl.h`,
conditional-integration anti-windup, ref slew 200 Hz/s) at 1 kHz sets i_q.
Until `feedback_is_valid()` (observer: from blend on, PLL locked) the startup
i_q (0.1 fs) is applied; coming out of startup the integrator starts at 0
(starting at the startup current made a light rotor overshoot to ~200 Hz).
`cloop set` returns to torque mode. Use: `cloop speed 860` then `cloop start`.
Sim: hand-over peak 102 Hz el. for ref 100 Hz el. ≈ 857 rpm (light rotor), ≤6 Hz overshoot on steps.
Found in sim, not fixed: heavy rotor (J 4e-5) + real R 20 % below the observer
R → stuck in wait-lock (rotor oscillates around forced speed beyond the 20 %
tolerance). Startup issue, exists in torque mode too. Ideas: wait-lock timeout
→ restart, filtered speed comparison, damping in I/f.

### Telemetry (added 2026-11-20)
- `cloop stream [period_ms|off]` (`CONFIG_SPINNER_CLOOP_STREAM`, default y with
  the shell; default period 50 ms, min 10 ms): header line
  `#t_ms,state,i_d,i_q,i_q_ref,v_d,v_q,angle,speed_rpm,speed_ref_rpm,v_bus`,
  then `>`-prefixed CSV lines from the system workqueue; shell stays usable.
  shell.conf raises the system workqueue stack to 2 KB for it.
- `cloop capture now|arm [N]`, `status`, `dump`, `cancel`
  (`CONFIG_SPINNER_CLOOP_CAPTURE`, on in spinner/telemetry.conf): ISR records one
  sample every N regulation cycles (N=1: 33 µs) into a ring of
  `_SAMPLES` (512 → 17 ms at N=1, 8 KB RAM, int16 × 8 channels:
  i_d, i_q, i_q_ref, v_d, v_q, angle, speed, v_bus). `arm` triggers on the next
  `cloop start`/`set`/`speed` with `_PRETRIGGER` % (10) history; `now`
  triggers at once. `dump` prints `t_us` (0 = trigger) CSV between
  `#capture…` and `#end`, pausing the stream meanwhile.
  Startup example: `cloop capture arm 30` (1 ms/sample, 0.5 s), `cloop speed 860`,
  `cloop start`, wait, `cloop capture dump`.
- Not run on hardware yet. No host plot script yet.
- Measured angle (2026-12-04): optional feedback op
  `feedback_get_measured_angle()` (raw sensor, mechanical deg 0..360), only
  implemented by as5600_feedback (last I2C sample). When present, `cloop
  status` prints it, and stream and capture dump add a last `meas_angle`
  column (header tells; sensorless/Halls builds keep the old columns).
  Capture now 9 channels, 18 B/sample (512 -> 9 KB).

### Motors in devicetree (2026-12-03)
Rule: devicetree holds physical facts, tuning stays in Kconfig / feedback
node properties.
- `spinner,motor` (label `motor`): pole-pairs (required), optional
  phase-resistance-mohm, phase-inductance-uh, flux-linkage-uwb.
- `st,stm32-currsmp-shunt`: `full-scale-current-ma` (power stage + ADC
  span), set to 6545 in both ihm16m1 board overlays.
- Flux observer: `motor = <&motor>` phandle; R/L/lambda from the motor,
  scale from currsmp. Only tuning (bandwidths, startup) stays on its node.
- cloop: `CONFIG_SPINNER_CLOOP_GAINS_FROM_MOTOR` (default y): if the motor
  has R and L and currsmp has full-scale-current-ma, Kp = L wc, Ki = R wc
  for `CONFIG_SPINNER_CLOOP_CURRENT_BW` (500 Hz); PI output in volts divided
  by measured Vbus (`_VBUS_NOMINAL_MV` if not measured). Else T_*/F_*
  Kconfig gains as before. `cloop status` prints the gains and their source.
  For the GBM2804 at 12 V this gives the same 2.719 / 0.453 as before.
- Motor shields, stacked after the power stage shield (order matters:
  they delete and redefine `&feedback`):
  - `gbm2804h_100t`: motor model (MCSDK) + flux observer; .conf has the
    speed loop tuning. `"-DSHIELD=ihm16m1;gbm2804h_100t"`.
  - `c2208_100t`: AS5600 on `&arduino_i2c` (NUCLEO D14 SDA / D15 SCL,
    400 kHz, needs pull-ups) + `spinner,as5600-feedback`.
    `"-DSHIELD=ihm16m1;c2208_100t"`. Motor data unknown: pole-pairs 7
    assumed (checked by alignment), no R/L -> conf has fallback gains
    (Kp 1.5, Ki 0.03). Measure R, L and add them to the motor node.
- `spinner/sensorless_ihm03.overlay/.conf` removed (replaced by the shield);
  `spinner/telemetry.conf` enables capture. sample.yaml has
  `spinner.ihm16m1.gbm2804h_100t` and `spinner.ihm16m1.c2208_100t`.

### AS5600 encoder feedback (2026-12-03)
- `drivers/feedback/as5600_feedback.c`: a thread (prio 2) reads RAW ANGLE
  at `sample-rate-hz` (1 kHz) with the address pointer left on RAW ANGLE
  (2-byte reads, ~70 us at 400 kHz), status every 100 samples. Sets
  CONF slow filter (`slow-filter`, default 2x instead of the 16x sensor
  default) and fast filter threshold.
- Hand-over to the regulation IRQ without locks (it is a zero latency IRQ:
  irq_lock() does not mask it, kernel calls such as k_cycle_get_32() are not
  allowed): double buffered samples, time counted in regulation cycles.
- `drivers/feedback/enc_track.h` (no Zephyr deps, reusable for other
  absolute encoders such as MT6701/AS5047): type-2 PLL at sample rate,
  extrapolated at 30 kHz with sample age + `latency-us`.
- Alignment once per boot (absolute sensor): hold 0 deg el., then turn one
  electrical turn and hold; rest positions = mean angle over the 2nd half
  of each step (a gimbal rotor keeps swinging). Travel must be
  1/pole-pairs turn within 10 % -> catches pole pairs off by one (up to 9),
  gives direction and offset. Else "align-failed" (cloop stop/start retries).
  Needs current: `cloop set 0.1` before `cloop start`, or speed mode.
- Host sim (scratch, sampled/delayed/quantized encoder, swinging rotor):
  7 pp both directions, 1/2/14 pp OK; 6/8/11 vs 7 rejected. Angle error at
  140 Hz el. ~2-3 deg el. with latency-us matching the delay, ~10 deg
  without (150 us). Not run on hardware.
- Bring-up: `cloop status` state goes "align-hold" -> "align-turn" -> "run".
  "sensor: ..." states report I2C/magnet problems.

### AS5600 analog output (2026-12-04)
The C2208 encoder board exposes only VCC, GND, OUT (no I2C), so the
`c2208_100t` shield now uses `spinner,analog-encoder-feedback`; the I2C
driver stays available for boards with SDA/SCL.
- currsmp: optional `aux-channel` (+ `aux-tsample`, 48 cycles) converted
  last in the injected sequence (rank 3, or 4 after Vbus);
  `currsmp_get_aux()` returns 0..1 of full scale. adc_calc_jsqr() takes a
  list of extra channels.
- `drivers/feedback/analog_encoder_feedback.c`: reads the aux level in
  feedback_update() (one sample per regulation cycle, 30 kHz), maps it with
  `output-range-permille` (default 0..1000 = AS5600 OUTS 00), tracks it with
  enc_track (PLL 300 rad/s) + glitch gate (20 deg mech, max 1 ms in a row)
  for intermediate levels at the wrap. Same alignment as the I2C driver.
  State "sensor: output out of range" if the level leaves the range by >5 %.
  Init priority 85 (after currsmp, 80).
- Pin: PB2 = ADC2_IN12, morpho CN10 pin 22. No ADC1 input is free with
  X-NUCLEO-IHM16M1: PB11 (first choice) carries the phase V current via R41,
  fitted on the user's board together with R42 (PB1). So currsmp got
  `aux-adc = <&adc2>`: ADC2 converts the aux channel alone, continuous mode
  (software start, overrun overwrites), get_aux reads ADC2 DR; ADC2 shares
  the ADC12 common clock configured for ADC1. Without aux-adc the aux
  channel stays in the ADC1 injected sequence. Board overlay
  `boards/shields/c2208_100t/boards/nucleo_g431rb.overlay` repeats the
  IHM16M1 analog pins in pinctrl-0 (cannot append) and adds PB2.
- Wiring: VCC -> 3.3 V CN7.16 (must not exceed ADC range), GND -> CN10.20,
  OUT -> CN10.22.
- AS5600 filter stays at the 16x default (no I2C): lag to compensate with
  `latency-us` on the feedback node (bench tuning). Sim with 0.5 ms
  first-order lag, noise, wrap glitches: 1.4 deg el. mean error at 140 Hz
  el. with matching latency-us, 24 deg without.
- Flashed 2026-12-04 (build-c2208). Not run with the motor yet.

### Known gaps found while planning
- arm_pid integrator has no anti-windup: winds up at the voltage limit.
- Lost-lock restart re-aligns at speed (jerk) — acceptable for bring-up.

## Proposed work in Spinner
1. Build + validate current Hall/open-loop setup on the kit (check 3-shunt jumpers).
2. Add Vbus measurement.
3. New feedback implementation `observer` (same API as halls: angle + speed) computed
   from currents/voltages.
4. Startup state machine (align → I/f ramp → closed loop) in control layer.
5. Compare against MCSDK on the same kit.

# Motor configurations

The motor is not part of the firmware build: devicetree only describes the
board (power stage, current sampling, sensor inputs). The motor model, the
feedback in use and the control tuning are stored in flash (Zephyr settings,
ZMS backend) and edited from the shell with the `config` command. One firmware
image therefore drives every motor below: only the wiring and the stored
configuration change.

## Guides (NUCLEO-G431RB)

| Motor | Feedback (`fb/type`) | Guide | Shell script |
|---|---|---|---|
| Any motor with 3 Hall sensors | `halls` | [halls.md](halls.md) | in the guide |
| Any motor with an A/B (quadrature) encoder | `encoder` | [encoder.md](encoder.md) | in the guide |
| iPower GBM2804H-100T (gimbal, no sensor) | `sensorless` | [gbm2804h_100t.md](gbm2804h_100t.md) | [gbm2804h_100t.cfg](gbm2804h_100t.cfg) |
| C2208-100T (gimbal, built-in AS5600) | `analog` | [c2208_100t.md](c2208_100t.md) | [c2208_100t.cfg](c2208_100t.cfg) |
| Nanotec DF45L024048-E (24 V, Hall sensors) | `halls` | [df45l024048_e.md](df45l024048_e.md) | [df45l024048_e.cfg](df45l024048_e.cfg) |
| Nanotec DF45L024048-E (24 V, 1024-line encoder) | `encoder` | [df45l024048_e_encoder.md](df45l024048_e_encoder.md) | [df45l024048_e_encoder.cfg](df45l024048_e_encoder.cfg) |

Each guide covers the wiring, the firmware build, the shell configuration,
the first run and what to check when it does not work. Read the common part
below first.

## Common to all motors

### Board stack

NUCLEO-G431RB with an X-NUCLEO-IHM16M1 power stage (recommended), or an
X-NUCLEO-IHM07M1:

| | X-NUCLEO-IHM16M1 | X-NUCLEO-IHM07M1 |
|---|---|---|
| Current full scale | 6.545 A (`1.0` fs) | not described: set by hand gains only |
| Bus voltage | measured (PA0) | not measured: `cloop/vbus` is used |
| Current gains from the motor model (`cloop/cur_bw`) | yes | no, use `cloop/cur_bw 0` and `cloop/cur_kp`, `cloop/cur_ki` |
| Sensorless (`fb/type sensorless`) | yes | no (needs the current full scale) |
| Hall / encoder connector | J3 | J3 |

Currents in the shell (`cloop set`, `cloop/iq_max`, `cloop/iq_start`) are in
*full scale* units: on IHM16M1, `0.1` = 0.65 A.

### Power and motor phases

1. Leave the power supply off while wiring.
2. Motor phases to the power stage's three motor outputs (U, V, W / OUT1..3).
   The order does not matter: the Hall calibration and the encoder
   alignment find it, and with the sensorless or analog feedback a swapped
   pair only reverses the direction.
3. DC supply to the power stage's power input, within the power stage and
   motor ratings (the guides below were set up at 12 V). Set the supply
   current limit low for the first run (e.g. 1 A).
4. NUCLEO USB to the PC: it powers the MCU, flashes it and carries the shell
   (ST-LINK virtual COM port, 115200 baud).

### Build and flash

One image for all motors (shell included, it is the only way to configure the
motor):

```
west build -b nucleo_g431rb spinner -- -DSHIELD=ihm16m1 -DEXTRA_CONF_FILE=shell.conf
west flash
```

Use `-DSHIELD=ihm07m1` for the IHM07M1. The C2208-100T also needs its own
shield listed after the power stage (see its guide). Add `telemetry.conf` to
`EXTRA_CONF_FILE` (`"shell.conf;telemetry.conf"`) for `cloop stream` and
`cloop capture`.

The NUCLEO-F302R8 cannot fit the shell, so it cannot be configured.

### The `config` command

```
config show [prefix]        # all values, or e.g. "config show fb/"
config set <key> <value>    # values marked [live] apply at once, others at next start
config save                 # store in flash (motor stopped)
config load                 # drop unsaved changes
config reset [prefix]       # defaults (then "config save" to store them)
```

`config show` prints each value with its unit, range and description. Only
the values that differ from their default are stored, and nothing reaches
flash before `config save`: a reset (or power cycle) without it returns to
the stored configuration.

The `.cfg` files are lists of shell commands. Lines starting with `#` are
comments for people: the Zephyr shell rejects them, so leave them out when
pasting.

### Running the motor

```
cloop set <i_q> [i_d]       # torque mode: current references (full scale)
cloop speed <rpm>           # speed mode (mechanical rpm, needs motor/pole_pairs)
cloop start
cloop status                # feedback, state, currents, angle, speed
cloop stop
```

Set a reference before `cloop start`: the feedback start-up (Hall
calibration, encoder alignment, sensorless ramp) needs current. In speed mode
it uses `cloop/iq_start`; in torque mode it uses the `cloop set` value.

`cloop status` gives the feedback state: `run` once it delivers a usable
angle. In speed mode it says `voltage limited` when the speed reference is
above what the supply voltage allows (the motor then runs at its top speed
for that voltage). A `fault:` line means the power stage protection tripped
(over-current, supply dip or rise...): the loop stopped, `cloop start`
restarts it. With a supply that cannot absorb current, braking hard from
high speed raises its voltage and can trip it: keep speed references within
reach, or add bulk capacitance. If `cloop start` fails it says why: the selected feedback is not on
this board (the available ones are listed), or its configuration is
incomplete (e.g. `fb/enc_cpr` or `motor/pole_pairs` missing).

### Hybrid: sensorless at high speed

With a sensor in `fb/type`, the sensorless observer can take over above a
speed (IHM16M1 only: it needs the current full scale):

```
config set motor/rs <phase R, Ohm>
config set motor/ls <phase L, mH>
config set motor/flux <flux, mWb>
config set fb/hs_type sensorless
config set fb/hs_rpm 600
config set fb/hs_band 20
config save
```

- The sensor starts the motor (alignment, Hall calibration) and drives it
  at low speed. The observer runs next to it from the start, seeded with
  the sensor angle, without its own open-loop start.
- Between `fb/hs_rpm` minus `fb/hs_band` % (480 rpm above) and `fb/hs_rpm`
  the angle and speed blend from the sensor to the observer, once the
  observer agrees with the sensor (`obs/lock_ms`, `obs/lock_tol`). A full
  hand-over takes at least `obs/blend_ms`; it goes back to the sensor the
  same way when the speed drops or the observer loses lock.
- `cloop status` shows a line `high speed feedback: sensorless, state:
  track|locked, weight: N %`.
- `fb/hs_rpm` and `fb/hs_band` are live; `fb/hs_type` applies at the next
  start. `config set fb/hs_type none` returns to the sensor alone.
- Choose `fb/hs_rpm` well above the lowest speed the observer handles for
  this motor (try sensorless alone first: the speed at which it stays
  `closed`), and below the top speed at the supply voltage.

### Setting up a new motor

1. `config reset`, then `motor/pole_pairs` and, when known, `motor/rs`,
   `motor/ls` (phase values, half the line-to-line ones) and `motor/flux`.
   With R and L the current PI gains come from the model (`cloop/cur_bw`).
2. Wire the sensor and select it with `config set fb/type <name>`, as in the
   guide for that feedback.
3. Run, tune, `config save`.

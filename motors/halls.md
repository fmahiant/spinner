# Motor with 3 Hall sensors (`fb/type halls`)

For any BLDC/PMSM motor with three Hall sensors placed 120 degrees (electrical)
apart, the usual layout: the six states 1..6 occur, never 000 or 111. Read
[README.md](README.md) first for the board stack, power wiring and build.

## Wiring (NUCLEO-G431RB + X-NUCLEO-IHM16M1 or IHM07M1)

The Hall sensors go to the power stage's Hall/encoder connector **J3**, whose
inputs are labelled H1/A, H2/B, H3/Z:

| Motor wire | J3 | MCU pin | NUCLEO morpho | Timer |
|---|---|---|---|---|
| Hall A (H1) | H1/A | PA15 | CN7 pin 17 | TIM2_CH1 |
| Hall B (H2) | H2/B | PB3 | CN10 pin 31 | TIM2_CH2 |
| Hall C (H3) | H3/Z | PB10 | CN10 pin 25 | TIM2_CH3 |
| Hall supply (+) | supply pin of J3 | | | |
| Hall ground | GND of J3 | | | |

- **Order and polarity do not matter**: the angle of each state is
  calibrated at the first start, so H1/H2/H3 can be connected in any order.
- **Supply**: most motor Hall sensors need 5 V (check the motor datasheet).
  Check on the power stage user manual or silkscreen which voltage J3
  provides.
- **Pull-ups**: Hall outputs are usually open collector. The firmware
  enables no internal pull-up, so the lines need pull-up resistors: check
  that the power stage has them on J3, otherwise add 4.7 kOhm to 10 kOhm from
  each Hall line to **3.3 V**. Pulling up to 3.3 V (not 5 V) keeps the
  levels safe for the MCU.
- The motor phases go to the power stage outputs in any order.

To check the wiring before running the motor, turn the shaft slowly by hand
and measure PA15, PB3 and PB10 (multimeter or scope): each must switch
between 0 V and 3.3 V, the three shifted by a third of a period, and never
all low or all high at the same time.

## Configuration

Replace the values in angle brackets with the motor's own:

```
config reset
config set motor/pole_pairs <pole pairs>
config set fb/type halls
config set cloop/iq_start 0.1
config save
```

- `motor/pole_pairs`: number of magnet poles / 2. Needed for the rpm
  display and speed mode.
- `motor/rs` and `motor/ls` (phase values) are optional: with them, the
  current loop gains come from the model (`cloop/cur_bw`, IHM16M1 only).
  Without them, set `config set cloop/cur_bw 0` and tune `cloop/cur_kp`
  (start at the default 1.5) and `cloop/cur_ki`.
- `cloop/iq_start`: current used for the calibration and the start in speed
  mode. Enough to turn the rotor against friction and load, within the motor
  rating (`0.1` = 0.65 A on IHM16M1).
- `cloop/iq_max`: current limit of the speed loop.
- `fb/align_ms` (default 500 ms): hold time at 0 degrees before the
  calibration turns.

## First run: calibration

The angles `fb/hall1` .. `fb/hall6` are `-1` (not calibrated). At the first
start the rotor is held at 0 degrees for `fb/align_ms`, then the current
vector turns slowly (one electrical turn per second), two turns forward and
two backward. **The shaft must be free to turn**, unloaded.

```
cloop set 0.1
cloop start
cloop status        # feedback state: calib-hold, calib-fwd, calib-rev, then run
cloop stop
config show fb/hall
```

Each `fb/hallN` now holds the electrical angle of the centre of state N.
Consecutive states should be about 60 degrees apart. Store them:

```
config save
```

They are used from now on, also after a reset. To calibrate again (other
motor, rewired sensors): `config reset fb/hall`, then start.

## Running

Torque mode:

```
cloop set 0.05
cloop start
cloop status
cloop stop
```

Speed mode:

```
cloop speed 500
cloop start
cloop speed 1000
cloop stop
```

Between two Hall edges the angle is extrapolated from the speed, so the motor
runs smoothly at speed; at very low speed (under one edge per 250 ms) it
falls back to the centre of the current state, i.e. 6 steps per electrical
turn.

## Sensorless at high speed (optional)

With the motor model known (`motor/rs`, `motor/ls`, `motor/flux`), the
sensorless observer can take over above a speed, with this sensor still
starting the motor and driving it at low speed: see "Hybrid: sensorless at
high speed" in [README.md](README.md).

## Troubleshooting

| Symptom | Cause |
|---|---|
| `cloop status` state `calib-failed` | A state was not seen, or states are not 20..100 degrees apart: a missing Hall signal (pull-up, supply, wire), 60-degree Hall placement, or the rotor did not follow (raise `cloop/iq_start`, unload the shaft). |
| `Feedback "halls" not available` | The build has no Hall input: build with `-DSHIELD=ihm16m1` or `ihm07m1`. |
| State `sensor: invalid Hall state (000/111)` | 000 or 111 read: a Hall line stuck (no pull-up, no supply, broken wire) or noise on long wires. |
| Runs rough, current high at speed | Calibrated with a loaded shaft, or rewired since: `config reset fb/hall` and calibrate again. |
| Stops with no torque in speed mode | `cloop/iq_max` too low for the load. |

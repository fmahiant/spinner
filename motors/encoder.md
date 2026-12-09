# Motor with an A/B encoder (`fb/type encoder`)

For any BLDC/PMSM motor with an incremental quadrature encoder (A and B
channels). The index (Z) is not used. Read [README.md](README.md) first for
the board stack, power wiring and build.

## Wiring (NUCLEO-G431RB + X-NUCLEO-IHM16M1 or IHM07M1)

The encoder goes to the power stage's Hall/encoder connector **J3**, the
same one as Hall sensors, whose inputs are labelled H1/A, H2/B, H3/Z:

| Encoder wire | J3 | MCU pin | NUCLEO morpho | Timer |
|---|---|---|---|---|
| A | H1/A | PA15 | CN7 pin 17 | TIM2_CH1 |
| B | H2/B | PB3 | CN10 pin 31 | TIM2_CH2 |
| Z (index) | not needed | | | |
| Supply (+) | supply pin of J3 | | | |
| Ground | GND of J3 | | | |

- **A/B order does not matter**: the counting direction is found by the
  alignment at start.
- **Supply**: check the encoder's supply range against the voltage J3
  provides (power stage user manual or silkscreen).
- **Output type**: open collector outputs need pull-ups to **3.3 V**
  (4.7 kOhm to 10 kOhm) if the power stage has none on J3: the firmware
  enables no internal pull-up. Push-pull outputs powered from 5 V must be
  brought to 3.3 V levels (divider or level shifter).
- **Differential encoders** (A+/A-, B+/B-) need a line receiver (e.g.
  AM26LS32) in front of J3: use its A and B outputs.
- The motor phases go to the power stage outputs in any order.

To check the wiring, turn the shaft slowly by hand and measure PA15 and PB3:
both must switch between 0 V and 3.3 V, a quarter of a period apart.

## Configuration

Replace the values in angle brackets with the motor's own:

```
config reset
config set motor/pole_pairs <pole pairs>
config set fb/type encoder
config set fb/enc_cpr <lines per turn>
config set cloop/iq_start 0.1
config save
```

- `fb/enc_cpr`: lines (pulses per channel) per mechanical turn, as given
  by the encoder datasheet, e.g. 1000 for a "1000 PPR" encoder. The timer
  counts 4 edges per line (4000 counts per turn). Up to 16384 lines.
  If the datasheet gives "CPR" as counts after x4, divide it by 4.
- `motor/pole_pairs`: number of magnet poles / 2. **Required**: the encoder
  angle is mechanical and the pole pairs convert it to the electrical
  angle. The alignment checks it.
- `motor/rs` and `motor/ls` (phase values) are optional: with them, the
  current loop gains come from the model (`cloop/cur_bw`, IHM16M1 only).
  Without them, set `config set cloop/cur_bw 0` and tune `cloop/cur_kp`
  (start at the default 1.5) and `cloop/cur_ki`.
- `cloop/iq_start`: current used for the alignment and the start in speed
  mode, enough to turn the rotor against friction and load, within the motor
  rating (`0.1` = 0.65 A on IHM16M1).
- `fb/align_ms` (default 500 ms): duration of each alignment step.
- `fb/pll_bw` (default 300 rad/s, live): bandwidth of the angle/speed
  tracking. Higher follows faster speed changes, lower filters more. With a
  fine encoder (1000 lines and more) 1000..2000 rad/s is a good start.
- `fb/latency_us` (live): not needed for an encoder (no sensor delay),
  leave it at 0.

## First run: alignment

The counter starts at an arbitrary position at power-up, so every first
start after a reset aligns the encoder: the rotor is pulled to a known
electrical angle, then turned, which gives the offset, the counting direction
and a check of `motor/pole_pairs` and `fb/enc_cpr`. **The shaft must be free
to turn**, unloaded. Nothing has to be saved: the alignment is kept until
the next reset or a change of `fb/enc_cpr`, `motor/pole_pairs` or
`fb/type`.

```
cloop set 0.1
cloop start
cloop status        # feedback state: align-hold, align-turn, then run
```

Once in `run`, `cloop status` also shows the measured mechanical angle,
which must advance by 360 degrees per shaft turn.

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

## Sensorless at high speed (optional)

With the motor model known (`motor/rs`, `motor/ls`, `motor/flux`), the
sensorless observer can take over above a speed, with this sensor still
starting the motor and driving it at low speed: see "Hybrid: sensorless at
high speed" in [README.md](README.md).

## Troubleshooting

| Symptom | Cause |
|---|---|
| `Configuration incomplete for feedback "encoder"` | `fb/enc_cpr` or `motor/pole_pairs` is 0. |
| State `align-failed` | The rotor did not turn by the expected angle: wrong `motor/pole_pairs` or `fb/enc_cpr`, missing A or B signal, or the rotor did not follow (raise `cloop/iq_start`, unload the shaft). |
| Angle does not move when turning | No signal on PA15/PB3: supply, pull-ups, wiring. |
| Angle drifts turn after turn | Wrong `fb/enc_cpr`, or noise adding counts (long wires, missing pull-ups, single-ended encoder near the motor phases). |
| Speed noisy | `fb/pll_bw` too high for a coarse encoder: lower it (live). |

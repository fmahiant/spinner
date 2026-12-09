# Nanotec DF45L024048-E, A/B encoder (`fb/type encoder`)

Same motor as [df45l024048_e.md](df45l024048_e.md) (24 V, 65 W, 8 pole
pairs, 0.28 Ohm / 0.135 mH / 2.7 mWb per phase), driven from its built-in
inductive incremental encoder (2 channels, 1024 lines) instead of its Hall
sensors. The motor data, the flux derivation and the power stage limits are
in that guide; the generic encoder wiring and alignment are in
[encoder.md](encoder.md). Read [README.md](README.md) first for the board
stack, power wiring and build.

Compared with the Halls, the encoder gives a fine angle at any speed (4096
counts per turn, against 48 Hall edges per turn), so the motor runs smoothly
down to standstill. It is not absolute: the angle is found by an alignment at
the first start after each reset.

## Wiring (NUCLEO-G431RB + X-NUCLEO-IHM16M1)

The encoder uses the same connector J3 and the same timer as the Halls:
**connect either the Halls or the encoder, not both.**

| Motor | Connect to |
|---|---|
| 3 phase wires | IHM16M1 motor outputs, any order |
| Encoder A, B | J3 H1/A, H2/B (PA15, PB3), any order |
| Encoder supply, ground | J3 supply and GND |
| Index, Hall wires | not connected |

Check the encoder supply range and output type in the motor datasheet
against J3: open collector outputs need pull-ups to 3.3 V, 5 V push-pull
outputs need a divider or level shifter (see [encoder.md](encoder.md)).

## Build and flash

Same image as for the Halls:

```
west build -b nucleo_g431rb spinner -- -DSHIELD=ihm16m1 -DEXTRA_CONF_FILE=shell.conf
west flash
```

## Configuration

Send the command lines of [df45l024048_e_encoder.cfg](df45l024048_e_encoder.cfg)
(skip the `#` comment lines), then store them:

```
config reset
config set motor/pole_pairs 8
config set motor/rs 0.28
config set motor/ls 0.135
config set motor/flux 2.7
config set fb/type encoder
config set fb/enc_cpr 1024
config set fb/pll_bw 1000
config set cloop/cur_bw 500
config set cloop/iq_start 0.1
config set cloop/iq_max 0.3
config set cloop/vbus 24
config set cloop/speed_kp 0.02
config set cloop/speed_ki 1
config save
```

- `fb/enc_cpr` 1024: lines per channel per turn. The datasheet says
  "1024 CPR", which are lines (4096 counts after x4): checked on the bench.
- `fb/pll_bw` 1000 rad/s (live): angle/speed tracking bandwidth, a good start
  for a fine encoder; lower it if the speed is noisy.
- `fb/latency_us` stays 0: an encoder has no sensor delay.
- `motor/rs`, `motor/ls`, `cloop/cur_bw`, `cloop/iq_start`, `cloop/iq_max`,
  `cloop/vbus`: as for the Halls, see [df45l024048_e.md](df45l024048_e.md).
- `config reset` drops the Hall angles stored for the Hall version: switching
  back to the Halls means calibrating them again.
- `cloop/speed_kp` 0.02, `cloop/speed_ki` 1 (live): tuned on the bench for
  smooth low speed (see below). With the defaults (0.001 / 0.02) the rotor
  turns in jerks at 6 rpm. **Do not go to 0.05 / 5**: the loop oscillates.

## First run: alignment

With the shaft free and unloaded:

```
cloop speed 300
cloop start
cloop status        # feedback state: align-hold, align-turn, then run
cloop stop
```

Speed mode keeps the speed at 300 rpm once aligned. In torque mode
(`cloop set 0.1`) the unloaded motor runs up to the speed the supply allows
(about 2950 rpm at 12.4 V): stop as soon as the state is `run`.

Once in `run`, `cloop status` shows the mechanical angle, which must advance
by 360 degrees per shaft turn. Nothing is stored: the alignment is redone at
the first start after every reset.

Bench result (2026-12-06, 12.4 V): `fb/enc_cpr 1024` is right (the
datasheet's "1024 CPR" are lines). The alignment took about 1 s, then the
motor held 299 rpm in speed mode with the default speed gains, i_q
0.021 fs (0.14 A, no load) and v_d within 0.01 Vbus of 0 (the angle is
right).

## Low speed: speed loop tuning

Bench, 2026-12-06, 12.4 V, no load, speed mode at 6 rpm (stream 50 ms):

| `speed_kp` / `speed_ki` | Speed (rpm) | Rotor movement per 60 ms (steady: 2.2 deg) |
|---|---|---|
| 0.001 / 0.02 (defaults) | 4.9 ± 22.6 | stuck, then jumps of 50..120 deg |
| **0.02 / 1** (kept) | **6.2 ± 2.7** | **1.2..4.1 deg, never stops** |
| 0.03 / 1.5 | 5.8 ± 3.1 | 1.5..3.4 deg |
| 0.05 / 5 | oscillates ±60 | barely advances, i_q ±0.26 fs |

With the defaults the integrator takes about 3 s to build the 0.05 fs
(0.35 A) needed to pull the rotor out of a detent, then the stored torque
throws it 50..120 deg forward before the loop reacts. The remaining ±3 rpm
with 0.02 / 1 is the detent torque, which the loop overcomes but does not
cancel. The same gains hold 300 rpm and follow a step to 1000 rpm along the
`cloop/speed_acc` ramp without overshoot (999 ± 5 rpm settled).

## Sensorless at high speed (optional)

As for the Halls: the motor model is complete, see "Hybrid: sensorless at
high speed" in [README.md](README.md). Not tried on this motor yet.

## Troubleshooting

See [encoder.md](encoder.md). Specific to this motor:

| Symptom | Cause |
|---|---|
| `align-failed` | Check `motor/pole_pairs` is 8 (16 poles) and `fb/enc_cpr` is 1024. |
| `Feedback "encoder" not available` | The firmware was built without the encoder driver: update and rebuild. |
| Angle jumps or drifts | Hall wires still on J3 instead of the encoder, or noise on A/B. |
| Weak torque, speed loop saturates | `cloop/iq_max` limited by the IHM16M1 rating. |

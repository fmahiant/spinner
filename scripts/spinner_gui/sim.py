"""Simulated Spinner board: a byte-level Zephyr shell with the `config` and
`cloop` commands, and a crude motor model. For trying the GUI without
hardware (`spinner_gui.py --sim`). Values and dynamics are not realistic.
"""

import math
import threading
import time

PROMPT = b"uart:~$ "

# key, default, unit, help, live, choices
ENTRIES = [
    ("motor/pole_pairs", 0, "", "pole pairs (el. speed = pole pairs x mech. speed)", False),
    ("motor/rs", 0, "Ohm", "phase resistance (half line-to-line), 0: unknown", False),
    ("motor/ls", 0, "mH", "phase inductance (half line-to-line), 0: unknown", False),
    ("motor/flux", 0, "mWb", "PM flux linkage (peak phase BEMF / el. rad/s), 0: unknown", False),
    ("fb/type", 0, None, "feedback in use", False),
    ("fb/pll_bw", 300, "rad/s", "tracking/observer PLL natural frequency", True),
    ("fb/latency_us", 0, "us", "sensor delay compensation (encoders)", True),
    ("fb/align_ms", 500, "ms", "rotor alignment duration (encoders, sensorless, Hall calib.)", False),
    ("fb/hs_type", 0, None, "high speed feedback, takes over from fb/type above fb/hs_rpm", False),
    ("fb/hs_rpm", 1000, "rpm", "hand-over speed to fb/hs_type (mech.)", True),
    ("fb/hs_band", 20, "%", "blending band below fb/hs_rpm (% of it)", True),
    ("fb/enc_cpr", 0, "lines", "encoder lines per turn (counts / 4), 0: unknown", False),
] + [(f"fb/hall{n}", -1, "deg", f"Hall state {n} centre (el.), -1: calibrate at next start", False)
     for n in range(1, 7)] + [
    ("fb/an_min", 0, "fs", "analog sensor output at 0 deg (fraction of ADC full scale)", False),
    ("fb/an_max", 1, "fs", "analog sensor output at 360 deg (fraction of ADC full scale)", False),
    ("fb/as_rate", 1000, "Hz", "AS5600 read rate", False),
    ("fb/as_sf", 2, "x", "AS5600 slow filter (2, 4, 8 or 16)", False),
    ("fb/as_fth", 0, "", "AS5600 fast filter threshold (0: slow filter only)", False),
    ("obs/bw", 1000, "rad/s", "flux observer convergence rate", False),
    ("obs/ramp_ms", 1500, "ms", "open-loop (I/f) ramp duration", False),
    ("obs/ramp_hz", 50, "Hz_el", "open-loop ramp final speed", False),
    ("obs/lock_ms", 100, "ms", "PLL lock time before hand-over (also lost lock detection)", False),
    ("obs/lock_tol", 20, "%", "PLL speed match tolerance for the hand-over", False),
    ("obs/blend_ms", 50, "ms", "forced -> observer angle blending", False),
    ("cloop/cur_bw", 500, "Hz", "current loop bandwidth (needs motor/rs, motor/ls), 0: cur_kp/ki", False),
    ("cloop/cur_kp", 1.5, "Vbus/fs", "current PI proportional, when not from the motor model", False),
    ("cloop/cur_ki", 0, "Vbus/fs/cycle", "current PI integral, when not from the motor model", False),
    ("cloop/vbus", 12, "V", "bus voltage used when it is not measured", True),
    ("cloop/speed_kp", 0.001, "fs/Hz_el", "speed PI proportional", True),
    ("cloop/speed_ki", 0.02, "fs/Hz_el/s", "speed PI integral", True),
    ("cloop/iq_max", 0.15, "fs", "speed loop i_q limit", True),
    ("cloop/iq_start", 0.1, "fs", "speed mode i_q while the feedback is not valid (align, ramp)", False),
    ("cloop/speed_acc", 200, "Hz_el/s", "speed reference slew rate", True),
]
FB = ["none", "sensorless", "halls", "encoder", "analog", "as5600"]
AVAILABLE = ["sensorless", "halls", "encoder"]
SENSORS = ["halls", "encoder", "analog", "as5600"]   # have an absolute reference
ENUM_MAX = {"fb/type": len(FB) - 1, "fb/hs_type": 1}  # hs: none|sensorless


def fmt(x):
    s = f"{x:.6f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


class SimBoard:
    def __init__(self):
        self.vals = {e[0]: float(e[1]) for e in ENTRIES}
        self.stored = dict(self.vals)
        self.meta = {e[0]: e for e in ENTRIES}
        self.out = bytearray(b"\r\n" + PROMPT)
        self.inp = b""
        self.lock = threading.Lock()
        self.running = False
        self.speed_mode = False
        self.i_d_ref = self.i_q_ref = 0.0
        self.i_q = self.i_d = 0.0
        self.speed = 0.0        # Hz el.
        self.speed_tgt = self.speed_ramp = 0.0
        self.angle = 0.0
        self.integ = 0.0
        self.state = "stopped"
        self.t_state = 0.0
        self.stream_ms = 0
        self.t0 = time.monotonic()
        self._last = time.monotonic()
        self._next_stream = 0.0
        self._closed = False
        threading.Thread(target=self._tick, daemon=True).start()

    # -- serial-like API ----------------------------------------------------
    def write(self, data):
        with self.lock:
            for b in data:
                c = bytes([b])
                if c == b"\r":
                    cmd = self.inp.decode(errors="replace").strip()
                    self.inp = b""
                    self.out += b"\r\n"
                    for ln in self._run(cmd):
                        self.out += ln.encode() + b"\r\n"
                    self.out += PROMPT
                elif c == b"\x15":
                    self.inp = b""
                elif c != b"\n":
                    self.inp += c
                    self.out += c
        return len(data)

    def read(self, n):
        time.sleep(0.01)
        with self.lock:
            data = bytes(self.out[:n])
            del self.out[:n]
        return data

    def close(self):
        self._closed = True

    # -- motor model ----------------------------------------------------------
    def _tick(self):
        while not self._closed:
            time.sleep(0.005)
            now = time.monotonic()
            dt, self._last = now - self._last, now
            with self.lock:
                self._step(dt)
                if self.stream_ms and now >= self._next_stream and not self.inp:
                    self._next_stream = now + self.stream_ms / 1000
                    self.out += (b"\x1b[8D\x1b[J>" + self._stream_line().encode()
                                 + b"\r\n" + PROMPT)

    def _step(self, dt):
        v = self.vals
        if not self.running:
            self.i_q += (0 - self.i_q) * min(1, dt * 200)
            self.i_d += (0 - self.i_d) * min(1, dt * 200)
            self.speed *= max(0.0, 1 - dt * 2)
        else:
            self.t_state += dt
            if self.state == "align" and self.t_state > v["fb/align_ms"] / 1000:
                self.state = "run"
            if self.speed_mode:
                acc = v["cloop/speed_acc"] * dt
                d = self.speed_tgt - self.speed_ramp
                self.speed_ramp += max(-acc, min(acc, d))
                if self.state == "run":
                    err = self.speed_ramp - self.speed
                    self.integ += err * v["cloop/speed_ki"] * dt
                    lim = v["cloop/iq_max"]
                    self.integ = max(-lim, min(lim, self.integ))
                    self.i_q_ref = max(-lim, min(lim, err * v["cloop/speed_kp"] + self.integ))
                else:
                    self.i_q_ref = v["cloop/iq_start"]
            self.i_q += (self.i_q_ref - self.i_q) * min(1, dt * 300)
            self.i_d += (self.i_d_ref - self.i_d) * min(1, dt * 300)
            if self.state == "run":
                self.speed += (self.i_q * 4000 - self.speed * 0.8) * dt
        self.angle = (self.angle + self.speed * 360 * dt) % 360

    def _pp(self):
        return self.vals["motor/pole_pairs"]

    def _spd(self, hz):
        return hz * 60 / self._pp() if self._pp() > 0 else hz

    def _stream_line(self):
        t = int((time.monotonic() - self.t0) * 1000)
        noise = 0.003 * math.sin(t * 0.37)
        st = self.state if self.running else "stopped"
        vals = [self.i_d + noise, self.i_q + noise, self.i_q_ref,
                self.i_d * 0.3, self.i_q * 0.5 + self.speed * 0.002, self.angle,
                self._spd(self.speed),
                self._spd(self.speed_ramp) if self.speed_mode else 0.0, 12.03]
        return f"{t},{st}," + ",".join(f"{x:.3f}" for x in vals)

    # -- shell ----------------------------------------------------------------
    def _hs(self):
        return FB[int(self.vals["fb/hs_type"])]

    def _hs_weight(self):
        """Blend weight from the speed band below fb/hs_rpm (no slew limit)."""
        hi = self.vals["fb/hs_rpm"]
        lo = hi * (1 - self.vals["fb/hs_band"] / 100)
        rpm = abs(self._spd(self.speed))
        return min(1.0, max(0.0, (rpm - lo) / (hi - lo))) if hi > lo else 0.0

    def _entry_line(self, key):
        k, _, unit, hlp, live = self.meta[key]
        val = self.vals[key]
        if unit is None:
            names = FB[:ENUM_MAX[key] + 1]
            return f"{key:<17} {FB[int(val)]:>12} {'':<13} {hlp} ({'|'.join(names)})"
        return f"{key:<17} {fmt(val):>12} {unit:<13} {hlp}{' [live]' if live else ''}"

    def _run(self, cmd):
        a = cmd.split()
        if not a:
            return []
        if a[0] == "kernel" and a[1:] == ["version"]:
            return ["Zephyr version 4.3.0 (simulated Spinner board)"]
        if a[0] == "config":
            return self._config(a[1:])
        if a[0] == "cloop":
            return self._cloop(a[1:])
        return [f"{a[0]}: command not found"]

    def _config(self, a):
        if not a or a[0] == "show":
            pre = a[1] if len(a) > 1 else ""
            return [self._entry_line(k) for k in self.vals if k.startswith(pre)]
        if a[0] == "-h":
            return ["config - Motor configuration (stored)", "Subcommands:",
                    "  show   : Show values", "  set    : Set a value",
                    "  save   : Store", "  load   : Reload", "  reset  : Defaults"]
        if a[0] == "set" and len(a) == 3:
            k, s = a[1], a[2]
            if k not in self.vals:
                return [f"Unknown key: {k} (\"config show\" lists them)"]
            if self.meta[k][2] is None:
                if s in FB[:ENUM_MAX[k] + 1]:
                    x = float(FB.index(s))
                else:
                    return [f"Invalid value: {s} (-22)"]
                if s not in AVAILABLE + ["none"]:
                    return ["Feedback not available on this board"]
            else:
                try:
                    x = float(s)
                except ValueError:
                    return [f"Invalid value: {s} (-22)"]
            if self.running and not self.meta[k][4]:
                return ["Not a live value: stop the motor first"]
            self.vals[k] = x
            return [self._entry_line(k)]
        if a[0] == "save":
            if self.running:
                return ["Stop the motor first (flash writes stall the CPU)"]
            self.stored = dict(self.vals)
            return ["Saved"]
        if a[0] == "load":
            if self.running:
                return ["Stop the motor first"]
            self.vals = dict(self.stored)
            return ["Stored values loaded"]
        if a[0] == "reset":
            pre = a[1] if len(a) > 1 else ""
            for k in self.vals:
                if k.startswith(pre):
                    self.vals[k] = float(self.meta[k][1])
            return ['Defaults restored (not saved: "config save" to store them)']
        return ["config: wrong parameter count"]

    def _cloop(self, a):
        if not a or a[0] == "-h":
            return ["cloop - Current Loop Control", "Subcommands:",
                    "  start    : Start current regulation loop",
                    "  stop     : Stop current regulation loop",
                    "  set      : Torque mode: set targets (full scale) <i_q> [i_d]",
                    "  speed    : Speed mode: set speed target (mechanical rpm) <rpm>",
                    "  vbus     : Show DC bus voltage",
                    "  status   : Show loop status",
                    "  stream   : Stream status as CSV lines ('>' prefix) [period_ms | off]"]
        c = a[0]
        fb = FB[int(self.vals["fb/type"])]
        if c == "start":
            if self.running:
                return ["Already running"]
            if fb not in AVAILABLE:
                return [f'Feedback "{fb}" not available: select one with "config set fb/type <name>"']
            if self._pp() == 0 or (fb == "encoder" and self.vals["fb/enc_cpr"] == 0):
                return [f'Configuration incomplete for feedback "{fb}" (see log, "config show")']
            hs = self._hs()
            if hs != "none" and (hs not in AVAILABLE):
                return [f'Feedback "{hs}" (fb/hs_type) not available on this board']
            if hs != "none" and (hs == fb or fb not in SENSORS or self._pp() == 0):
                return [f'Configuration incomplete for feedback "{hs}" (fb/hs_type, see log, '
                        '"config show")']
            self.running, self.state, self.t_state, self.integ = True, "align", 0.0, 0.0
            self.speed_ramp = 0.0
            return []
        if c == "stop":
            self.running, self.state = False, "stopped"
            self.i_q_ref = self.i_d_ref = 0.0
            return []
        if c == "set" and len(a) in (2, 3):
            self.speed_mode = False
            self.i_q_ref = float(a[1])
            self.i_d_ref = float(a[2]) if len(a) == 3 else 0.0
            return []
        if c == "speed" and len(a) == 2:
            if self._pp() == 0:
                return ['Unknown pole pairs: "config set motor/pole_pairs <n>"']
            self.speed_mode = True
            self.speed_tgt = float(a[1]) * self._pp() / 60
            return []
        if c == "vbus":
            return ["12030 mV"]
        if c == "status":
            pp = self._pp()
            lines = [f"running: {'yes' if self.running else 'no'}, feedback: {fb}"
                     f"{'' if fb in AVAILABLE else ' (not available on this board)'}, "
                     f"state: {self.state if self.running else 'n/a'}"]
            if fb not in AVAILABLE:
                lines.append("available feedback: " + " ".join(AVAILABLE))
            hs = self._hs()
            if hs != "none":
                w = self._hs_weight() if self.running else 0.0
                lines += [f"high speed feedback: {hs}, state: "
                          f"{('run' if w > 0 else 'track') if self.running else 'n/a'}, "
                          f"weight: {int(w * 100 + 0.5)} %",
                          f"  its angle: {self.angle:.3f} deg (el.), speed: "
                          f"{self._spd(self.speed) * 1.01:.3f} rpm"]
            lines += [f"i_d: {self.i_d:.3f} (ref {self.i_d_ref:.3f}), i_q: {self.i_q:.3f} "
                      f"(ref {self.i_q_ref:.3f}) [full scale]",
                      "v_d: 0.000, v_q: 0.000 [Vbus]",
                      f"angle: {self.angle:.3f} deg (el.), vbus: 12.030 V"]
            if pp:
                lines.append(f"speed: {self._spd(self.speed):.3f} rpm ({self.speed:.3f} Hz el.)")
            else:
                lines.append(f"speed: {self.speed:.3f} Hz el. (rpm: pole pairs unknown)")
            lines.append("current PI: Kp 1.500, Ki 0.000 /cycle [normalized], cloop/cur_kp, cloop/cur_ki")
            if self.speed_mode:
                lines.append(f"speed mode: ref {self._spd(self.speed_tgt):.3f} rpm "
                             f"(ramp {self._spd(self.speed_ramp):.3f} rpm), speed loop active")
            else:
                lines.append("torque mode")
            return lines
        if c == "stream":
            if len(a) == 2 and a[1] == "off":
                self.stream_ms = 0
                return []
            self.stream_ms = max(10, int(a[1])) if len(a) == 2 else 100
            u = "rpm" if self._pp() else "hz_el"
            return [f"#t_ms,state,i_d,i_q,i_q_ref,v_d,v_q,angle,speed_{u},speed_ref_{u},v_bus"]
        return ["cloop: wrong parameter count"]

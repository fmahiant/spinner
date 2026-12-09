"""Spinner board access over the Zephyr shell (serial port).

One reader thread owns the port: it splits what the board sends into lines,
routes `cloop stream` telemetry ('>' lines) to a callback and keeps the other
lines for the command in progress. Commands are serialized (one at a time).

The parsing (ANSI codes, echo, prompt redraws) follows scripts/shell_mcp/zsh.py.
"""

import re
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # the simulator still works without pyserial
    serial = None
    list_ports = None

ANSI = re.compile(rb"\x1b\[[0-9;?]*[A-Za-z]|\x1b[()][A-Za-z0-9]|\x1b[=>78]")
ERASE = re.compile(rb"\x1b\[\d*D\x1b\[J")  # cursor back + erase: line redrawn
PROMPT = re.compile(r"^[\w.\-]*:~\$ ?$")  # "uart:~$ "
LOG_LINE = re.compile(r"^\[\d\d:\d\d:\d\d\.\d{3},\d{3}\] <(\w+)>")
# Probe VIDs: ST-LINK, SEGGER J-Link, ARM CMSIS-DAP, NXP LPC-Link
PROBE_VIDS = {0x0483, 0x1366, 0x0D28, 0x1FC9}

ERROR_HINTS = ("command not found", "wrong parameter count", "Invalid",
               "Unknown", "not available", "incomplete", "failed",
               "Stop the motor", "stop the motor", "Already running",
               "Not a live value", "not supported")

FB_TYPES = ["none", "sensorless", "halls", "encoder", "analog", "as5600"]


def clean(raw):
    raw = ERASE.split(raw)[-1]
    text = ANSI.sub(b"", raw).decode("utf-8", "replace")
    text = text.split("\r")[-1]
    while "\x08" in text:
        text = re.sub(r"[^\x08]\x08", "", text, count=1).lstrip("\x08")
    return text.rstrip("\n")


def list_board_ports():
    """[(device, description, is_probe)], probes first."""
    if list_ports is None:
        return []
    ports = [(p.device, p.description, p.vid in PROBE_VIDS)
             for p in list_ports.comports()]
    return sorted(ports, key=lambda p: (not p[2], p[0]))


class ShellError(Exception):
    pass


class Link:
    """Serial (or simulated) transport + line splitter + command runner."""

    def __init__(self, transport, on_stream=None, on_log=None):
        self.t = transport
        self.on_stream = on_stream or (lambda cols, header: None)
        self.on_log = on_log or (lambda line: None)
        self.header = None          # stream columns from "#t_ms,..."
        self._buf = b""
        self._lines = []
        self._activity = 0.0
        self._cv = threading.Condition()
        self._cmd_lock = threading.Lock()
        self._stop = False
        self._th = threading.Thread(target=self._reader, daemon=True)
        self._th.start()

    @classmethod
    def open_serial(cls, port, baud=115200, **kw):
        if serial is None:
            raise ShellError("pyserial missing: python -m pip install pyserial")
        try:
            t = serial.Serial(port, baud, timeout=0.05)
        except serial.SerialException as e:
            msg = str(e)
            if "Access" in msg or "PermissionError" in msg or "busy" in msg:
                raise ShellError(
                    f"{port} is busy: close PuTTY, CubeMonitor, a serial "
                    f"monitor or the 'shell' MCP server (shell_disconnect)")
            raise ShellError(f"cannot open {port}: {msg}")
        return cls(t, **kw)

    def close(self):
        self._stop = True
        self._th.join(timeout=1.0)
        try:
            self.t.close()
        except Exception:
            pass

    # -- reader thread ----------------------------------------------------
    def _reader(self):
        while not self._stop:
            try:
                data = self.t.read(4096)
            except Exception as e:  # unplugged
                self.on_log(f"[link] read error: {e}")
                self._stop = True
                break
            if not data:
                continue
            with self._cv:
                self._buf += data
                while True:
                    m = re.search(rb"\r?\n|\r(?!\n)", self._buf)
                    if not m:
                        break
                    raw = self._buf[:m.start()]
                    self._buf = self._buf[m.end():]
                    self._line(clean(raw))
                self._cv.notify_all()

    def _line(self, ln):
        if not ln.strip() or PROMPT.match(ln):
            return
        if ln.startswith(">"):
            if self.header:
                self.on_stream(ln[1:].split(","), self.header)
            return
        if ln.startswith("#t_ms"):
            self.header = ln[1:].split(",")
            return
        if LOG_LINE.match(ln):
            self.on_log(ln)
            return
        self._lines.append(ln)
        self._activity = time.monotonic()

    def _prompt_pending(self):
        return bool(PROMPT.match(clean(self._buf)))

    @property
    def alive(self):
        return not self._stop

    # -- commands ---------------------------------------------------------
    def sync(self, timeout=1.5):
        """Clear a half-typed line and wait for a prompt."""
        with self._cmd_lock:
            self.t.write(b"\x15\r")
            end = time.monotonic() + timeout
            with self._cv:
                while time.monotonic() < end:
                    if self._prompt_pending():
                        self._lines.clear()
                        return True
                    self._cv.wait(0.05)
            return False

    def command(self, cmd, timeout=3.0, quiet=0.12):
        """Run one shell command, return its output lines.

        Raises ShellError on timeout (no prompt back).
        """
        if not self.alive:
            raise ShellError("not connected")
        with self._cmd_lock:
            with self._cv:
                self._lines.clear()
                self._buf = b""
            data = cmd.encode() + b"\r"
            for i in range(0, len(data), 16):  # small RX ring buffers
                self.t.write(data[i:i + 16])
                time.sleep(0.002)
            self.on_log(f"$ {cmd}")
            end = time.monotonic() + timeout
            with self._cv:
                while time.monotonic() < end:
                    echo = next((i for i, l in enumerate(self._lines)
                                 if l.rstrip().endswith(cmd)), None)
                    if (echo is not None and self._prompt_pending()
                            and time.monotonic() - self._activity > quiet):
                        out = self._lines[echo + 1:]
                        self._lines.clear()
                        for ln in out:
                            self.on_log(ln)
                        return out
                    self._cv.wait(0.03)
                out = list(self._lines)
            raise ShellError(f"no answer to '{cmd}' within {timeout:.0f} s"
                             + (f" (got: {out[-1]})" if out else ""))


def is_error(lines):
    return any(h in ln for ln in lines for h in ERROR_HINTS)


# --- parsed board data ----------------------------------------------------

class Entry:
    """One `config show` line."""

    def __init__(self, key, value, unit, help, live, choices):
        self.key, self.value, self.unit = key, value, unit
        self.help, self.live, self.choices = help, live, choices

    @property
    def group(self):
        return self.key.split("/")[0]

    def __repr__(self):
        return f"Entry({self.key}={self.value} {self.unit})"


# "%-17s %12s %-13s %s%s": key, right-aligned value, 13-char unit, help
ENTRY_RE = re.compile(r"^(\S+/\S+)\s+(\S+) (.{13}) (.*)$")


def parse_entry(line):
    m = ENTRY_RE.match(line)
    if not m:
        return None
    key, value, unit, help_ = m.group(1), m.group(2), m.group(3).strip(), m.group(4)
    live = help_.endswith(" [live]")
    if live:
        help_ = help_[:-7]
    choices = None
    c = re.search(r"\(([\w|]+)\)$", help_)
    if not unit and c and "|" in c.group(1):
        choices = c.group(1).split("|")
        help_ = help_[:c.start()].rstrip()
    return Entry(key, value, unit, help_, live, choices)


def _num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def parse_status(lines):
    """`cloop status` lines -> dict (keys like the stream columns)."""
    st = {}
    text = "\n".join(lines)
    m = re.search(r"running: (\w+), feedback: ([\w]+)(.*?), state: (\S+)", text)
    if m:
        st["running"] = m.group(1) == "yes"
        st["feedback"] = m.group(2)
        st["fb_present"] = "not available" not in m.group(3)
        st["state"] = m.group(4) if st["running"] else "stopped"
    m = re.search(r"available feedback:(.*)", text)
    if m:
        st["available"] = m.group(1).split()
    # hybrid: "high speed feedback: sensorless, state: run, weight: 45 %"
    m = re.search(r"high speed feedback: (\w+)(.*?), state: (\S+), weight: (\d+) %", text)
    st["hs_type"] = m.group(1) if m else "none"
    if m:
        st["hs_present"] = "not available" not in m.group(2)
        st["hs_state"] = m.group(3)
        st["hs_weight"] = int(m.group(4)) / 100.0
    m = re.search(r"its angle: (\S+) deg \(el\.\), speed: (\S+) rpm", text)
    if m:
        st["hs_angle"], st["hs_speed_rpm"] = _num(m.group(1)), _num(m.group(2))
    m = re.search(r"i_d: (\S+) \(ref (\S+)\), i_q: (\S+) \(ref (\S+)\)", text)
    if m:
        st["i_d"], st["i_d_ref"], st["i_q"], st["i_q_ref"] = map(_num, m.groups())
    m = re.search(r"v_d: (\S+), v_q: (\S+)", text)
    if m:
        st["v_d"], st["v_q"] = _num(m.group(1).rstrip(",")), _num(m.group(2))
    m = re.search(r"angle: (\S+) deg \(el\.\), vbus: (\S+) V", text)
    if m:
        st["angle"], st["v_bus"] = _num(m.group(1)), _num(m.group(2))
    m = re.search(r"^speed: (\S+) rpm", text, re.M)  # not "its angle: .., speed:"
    if m:
        st["speed_rpm"] = _num(m.group(1))
    else:
        m = re.search(r"^speed: (\S+) Hz el\.", text, re.M)
        if m:
            st["speed_hz_el"] = _num(m.group(1))
    m = re.search(r"speed mode: ref (\S+) rpm \(ramp (\S+) rpm\)", text)
    st["speed_mode"] = bool(m)
    if m:
        st["speed_ref_rpm"] = _num(m.group(2))
        st["speed_target_rpm"] = _num(m.group(1))
    return st


def parse_stream(cols, header):
    """Stream CSV line -> dict, with the same key names as parse_status."""
    st = {}
    for name, val in zip(header, cols):
        if name == "state":
            st["state"] = val
            st["running"] = val != "stopped"
        else:
            v = _num(val)
            if name.startswith("speed_ref_"):
                st["speed_ref_" + name[10:]] = v
            else:
                st[name] = v
    return st


class Board:
    """High level Spinner commands."""

    def __init__(self, link):
        self.link = link
        self.commands = set()   # cloop subcommands offered by this firmware

    def cmd(self, c, timeout=3.0, check=True):
        out = self.link.command(c, timeout=timeout)
        if check and is_error(out):
            raise ShellError("\n".join(out))
        return out

    def probe(self):
        """Prompt, firmware info and cloop features."""
        if not self.link.sync():
            raise ShellError("no shell prompt: wrong port, firmware without "
                             "shell.conf, not flashed, or a fault")
        info = {}
        out = self.cmd("kernel version", check=False)
        info["kernel"] = out[0] if out else "?"
        out = self.cmd("cloop -h", check=False)
        if any("command not found" in l for l in out):
            raise ShellError("this firmware has no 'cloop' command")
        self.commands = set()
        for ln in out:
            m = re.match(r"^\s+(\w+)\s+:", ln)
            if m:
                self.commands.add(m.group(1))
        info["commands"] = sorted(self.commands)
        out = self.cmd("config -h", check=False)
        info["has_config"] = not any("command not found" in l for l in out)
        return info

    @property
    def position_cmd(self):
        for c in ("position", "pos"):
            if c in self.commands:
                return c
        return None

    def config_show(self):
        out = self.cmd("config show", timeout=5, check=False)
        entries = [e for e in map(parse_entry, out) if e]
        if not entries:
            raise ShellError("could not parse 'config show':\n" + "\n".join(out[:5]))
        return entries

    def config_set(self, key, value):
        out = self.cmd(f"config set {key} {value}", check=False)
        for e in map(parse_entry, out):
            if e and e.key == key:
                return e
        raise ShellError(f"{key} = {value}: " + (" ".join(out) or "refused"))

    def status(self):
        return parse_status(self.cmd("cloop status", check=False))

    def stream(self, period_ms):
        if "stream" not in self.commands:
            return False
        self.cmd("cloop stream off" if not period_ms else f"cloop stream {period_ms}")
        return True

    def stop(self):
        self.link.command("cloop stop")


# --- .cfg files ------------------------------------------------------------

def read_cfg(path):
    """motors/*.cfg -> list of commands (comments and blanks dropped)."""
    cmds = []
    with open(path, encoding="utf-8") as f:
        for ln in f:
            ln = ln.strip()
            if ln and not ln.startswith("#"):
                cmds.append(ln)
    return cmds

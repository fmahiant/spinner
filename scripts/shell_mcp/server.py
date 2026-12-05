# /// script
# requires-python = ">=3.10"
# dependencies = ["mcp>=1.2,<2", "pyserial>=3.5"]
# ///
# SPDX-License-Identifier: Apache-2.0
"""MCP server: Zephyr shell on the board's serial port, kept open.

A reader thread owns the port: every line the target sends is kept (ring of
50000 lines, with host time and a sequence number) and appended to a log in
build/shell_mcp/, so asynchronous output (logs, `cloop stream`, faults) is
never lost between tool calls. The port is opened on first use and released
with shell_disconnect (for PuTTY / CubeMonitor).

Run: uv run --script scripts/shell_mcp/server.py
Env:
  ZSH_PORT   serial port (else the first debug-probe VCP: ST-LINK, J-Link...)
  ZSH_BAUD   default 115200
"""

from __future__ import annotations

import collections
import datetime as _dt
import os
import re
import sys
import threading
import time
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import serial  # noqa: E402
from mcp.server.fastmcp import FastMCP  # noqa: E402

from zsh import ERROR_HINTS, PROMPT, clean, guess_port  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT_DIR = os.path.join(REPO, "build", "shell_mcp")
RING = 50000

ECHO = re.compile(r"^[\w.\-]*:~\$ (.*)$")  # prompt followed by typed text
LOG = re.compile(r"^\[\d{2}:\d{2}:\d{2}\.\d{3},\d{3}\] <(inf|wrn|err|dbg)>")
LINE_END = re.compile(rb"\r?\n|\r(?!\n)")

mcp = FastMCP("shell", instructions=(
    "Zephyr shell of the attached board over its serial port. The port stays "
    "open and every received line is logged with a sequence number (cursor), "
    "so asynchronous output can be read later with shell_read. Commands "
    "cloop start/set/speed energise the motor: see the zephyr-shell skill."))


@dataclass
class Line:
    seq: int
    t: float  # host wall clock, s
    kind: str  # out | echo | stream | log
    text: str

    def fmt(self):
        ts = _dt.datetime.fromtimestamp(self.t).strftime("%H:%M:%S.%f")[:-3]
        return f"{self.seq} {ts} {self.kind:6} {self.text}"


def classify(text):
    if text.startswith(">"):
        return "stream", text
    m = ECHO.match(text)
    if m:
        return "echo", m.group(1)
    if LOG.match(text):
        return "log", text
    return "out", text


def out_path(name, ext):
    os.makedirs(OUT_DIR, exist_ok=True)
    stamp = _dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    return os.path.join(OUT_DIR, f"{name}-{stamp}.{ext}")


class LiveShell:
    def __init__(self):
        self.ser: serial.Serial | None = None
        self.port = None
        self.lines: collections.deque[Line] = collections.deque(maxlen=RING)
        self.seq = 0
        self.raw = b""  # incomplete last line
        self.cv = threading.Condition()
        self.cmd_lock = threading.Lock()
        self.thread = None
        self.stop = threading.Event()
        self.log = None
        self.log_path = None
        self.error = None

    # ------------------------------------------------------------ port
    @property
    def connected(self):
        return self.ser is not None and self.thread is not None \
            and self.thread.is_alive()

    def open(self, port=None, baud=None):
        if self.connected:
            if port and port != self.port:
                self.close()
            else:
                return
        self.close()
        port = port or guess_port()
        if not port:
            raise RuntimeError("no board serial port found; pass port")
        baud = baud or int(os.environ.get("ZSH_BAUD", "115200"))
        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
        except serial.SerialException as e:
            self.ser = None
            if any(s in str(e) for s in ("PermissionError", "Access", "Acc", "busy")):
                raise RuntimeError(
                    f"{port} is busy: another program (PuTTY, a serial "
                    f"monitor, STM32CubeMonitor, zsh.py...) holds it. Ask "
                    f"the user to close it.") from None
            raise RuntimeError(f"cannot open {port}: {e}") from None
        self.port, self.error, self.raw = port, None, b""
        self.log_path = out_path("shell", "log")
        self.log = open(self.log_path, "a", encoding="utf-8", newline="\n")
        self.log.write(f"# {port} {baud} opened {_dt.datetime.now()}\n")
        self.stop.clear()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()
        self.ser.write(b"\x15\r")  # kill any half-typed line, get a prompt
        self.wait_prompt(1.0)

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(1.0)
        self.thread = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        if self.log:
            self.log.close()
            self.log = None

    def _reader(self):
        while not self.stop.is_set():
            try:
                data = self.ser.read(4096)
            except (serial.SerialException, OSError) as e:
                self.error = f"port lost: {e}"
                break
            if not data:
                with self.cv:
                    self.cv.notify_all()
                continue
            now = time.time()
            with self.cv:
                self.raw += data
                while True:
                    m = LINE_END.search(self.raw)
                    if not m:
                        break
                    seg, self.raw = self.raw[:m.start()], self.raw[m.end():]
                    text = clean(seg)
                    if not text.strip() or PROMPT.match(text):
                        continue
                    kind, text = classify(text)
                    self.seq += 1
                    ln = Line(self.seq, now, kind, text)
                    self.lines.append(ln)
                    self.log.write(ln.fmt() + "\n")
                self.log.flush()
                self.cv.notify_all()
        with self.cv:
            self.cv.notify_all()

    def ensure(self):
        if not self.connected:
            self.open(self.port)

    # ------------------------------------------------------------ lines
    def since(self, cursor):
        """Lines with seq > cursor (call with cv held)."""
        n = self.seq - cursor
        if n <= 0:
            return []
        n = min(n, len(self.lines))
        return list(self.lines)[-n:]

    def prompt_pending(self):
        return bool(PROMPT.match(clean(self.raw)))

    def wait_prompt(self, timeout):
        end = time.monotonic() + timeout
        with self.cv:
            while time.monotonic() < end:
                if self.prompt_pending():
                    return True
                self.cv.wait(0.05)
        return False

    def run(self, command, timeout=5.0, quiet=0.05):
        """Send one command; return (output lines, cursor before, timed out)."""
        with self.cmd_lock:
            self.ensure()
            with self.cv:
                start = cursor = self.seq
            data = command.encode() + b"\r"
            for i in range(0, len(data), 16):  # small target RX ring buffers
                self.ser.write(data[i:i + 16])
                time.sleep(0.002)
            out, echoed = [], False
            last = time.monotonic()
            end = last + timeout
            with self.cv:
                while True:
                    for ln in self.since(cursor):
                        cursor = ln.seq
                        if ln.kind == "echo" and not echoed \
                                and ln.text.rstrip().endswith(command):
                            echoed, last = True, time.monotonic()
                        elif echoed and ln.kind in ("out", "echo"):
                            out.append(ln.text)
                            last = time.monotonic()
                    now = time.monotonic()
                    if echoed and self.prompt_pending() and now - last > quiet:
                        return out, start, False
                    if now > end or not self.connected:
                        return out, start, True
                    self.cv.wait(0.02)


S = LiveShell()


def _cursor_now():
    with S.cv:
        return S.seq


def _stream_rows(lines, all_lines):
    """CSV text for '>' lines, header = last '#t_...' line before them."""
    first = lines[0].seq if lines else S.seq
    header = None
    for ln in all_lines:
        if ln.seq > first:
            break
        if ln.text.startswith("#t_"):
            header = ln.text[1:]
    rows = [ln.text[1:] for ln in lines]
    return header, rows


# ====================================================================== tools
@mcp.tool()
def shell_connect(port: str | None = None, baud: int | None = None) -> dict:
    """Open the board's serial port (auto-detected if omitted) and start logging.

    Other tools connect on first use; call this to pick a port explicitly."""
    S.open(port, baud)
    return shell_status()


@mcp.tool()
def shell_disconnect() -> str:
    """Release the serial port (so PuTTY, CubeMonitor or zsh.py can use it).
    Received lines stay readable; the next tool call reconnects."""
    S.close()
    return f"released {S.port}; log kept in {S.log_path}"


@mcp.tool()
def shell_status() -> dict:
    """Port, connection state, lines received, current cursor, log file."""
    with S.cv:
        return {"connected": S.connected, "port": S.port,
                "prompt": S.prompt_pending(), "cursor": S.seq,
                "lines_kept": len(S.lines), "log": S.log_path,
                "error": S.error}


@mcp.tool()
def shell_cmd(commands: list[str], timeout: float = 5.0) -> dict:
    """Run shell commands in order; return each one's output (echo, prompt,
    colours, '>' stream lines and Zephyr log lines removed).

    timeout: per command, s. 'cursor' is the sequence number before the first
    command: pass it to shell_read / shell_save to get everything (stream,
    logs) received since. Motor commands (cloop start/set/speed) need the
    user's go-ahead, see the zephyr-shell skill."""
    results, cursor = [], None
    for c in commands:
        out, start, to = S.run(c, timeout=timeout)
        cursor = start if cursor is None else cursor
        r = {"command": c, "output": "\n".join(out)}
        if to:
            r["timeout"] = True
        if any(h in ln for ln in out for h in ERROR_HINTS):
            r["error"] = True
        results.append(r)
        if to and not S.connected:
            break
    with S.cv:
        new = S.since(cursor)
    counts = collections.Counter(ln.kind for ln in new
                                 if ln.kind in ("stream", "log"))
    return {"results": results, "cursor": cursor, "now": _cursor_now(),
            "async_lines": dict(counts)}


@mcp.tool()
def shell_read(cursor: int | None = None, kinds: list[str] | None = None,
               max_lines: int = 200, wait_s: float = 0.0,
               pattern: str | None = None) -> dict:
    """Read received lines with seq > cursor ("<seq> <host time> <kind> <text>").

    cursor: omit for the last max_lines lines. kinds: subset of out, echo,
    stream, log (default all). wait_s: wait up to this long for new lines, or
    with pattern (regex) until a matching line arrives (then stops there).
    Returns 'cursor' to continue from; 'more' if max_lines cut the result.
    Lines older than the 50000-line ring are gone ('dropped')."""
    if wait_s > 0:
        S.ensure()
    end = time.monotonic() + wait_s
    rx = re.compile(pattern) if pattern else None
    with S.cv:
        if cursor is None:
            cursor = max(0, S.seq - max_lines)
        while True:
            new = S.since(cursor)
            hit = None
            if rx:
                hit = next((ln for ln in new if rx.search(ln.text)), None)
                if hit:
                    new = [ln for ln in new if ln.seq <= hit.seq]
            if hit or (not rx and new) or time.monotonic() >= end:
                break
            S.cv.wait(min(0.1, max(0.0, end - time.monotonic())))
        dropped = max(0, (S.seq - cursor) - len(S.lines))
    sel = [ln for ln in new if not kinds or ln.kind in kinds]
    more = len(sel) > max_lines
    sel = sel[:max_lines]
    last = sel[-1].seq if more else (new[-1].seq if new else cursor)
    r = {"lines": [ln.fmt() for ln in sel], "cursor": last, "more": more}
    if rx:
        r["matched"] = hit.fmt() if hit else None
    if dropped:
        r["dropped"] = dropped
    return r


@mcp.tool()
def shell_save(cursor: int, kind: str = "stream", until: int | None = None,
               path: str | None = None) -> dict:
    """Save lines received after cursor (up to 'until' cursor, default now).

    kind 'stream': '>' lines as CSV, header from the last '#t_...' line
    (cloop stream). kind 'all': every line with seq, host time and kind.
    path: default build/shell_mcp/<kind>-<time>.csv|.log."""
    with S.cv:
        lines = S.since(cursor)
        all_lines = list(S.lines)
    if until is not None:
        lines = [ln for ln in lines if ln.seq <= until]
    if kind == "stream":
        sl = [ln for ln in lines if ln.kind == "stream"]
        header, rows = _stream_rows(sl, all_lines)
        path = path or out_path("stream", "csv")
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            if header:
                fh.write(header + "\n")
            fh.writelines(r + "\n" for r in rows)
        return {"path": path, "rows": len(rows), "header": header}
    path = path or out_path("lines", "log")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.writelines(ln.fmt() + "\n" for ln in lines)
    return {"path": path, "lines": len(lines)}


@mcp.tool()
def shell_record(seconds: float, send: list[str] | None = None,
                 after: list[str] | None = None, kind: str = "stream",
                 path: str | None = None) -> dict:
    """Run 'send' commands, keep receiving for 'seconds', then run 'after'
    commands (always, also on error, e.g. ["cloop stop"]) and save what came
    in like shell_save. Example: send ["cloop stream 20"],
    after ["cloop stream off"]."""
    cursor = _cursor_now()
    outputs = []
    try:
        for c in send or []:
            out, start, to = S.run(c)
            cursor = min(cursor, start)
            outputs.append({"command": c, "output": "\n".join(out),
                            **({"timeout": True} if to else {})})
        time.sleep(seconds)
    finally:
        for c in after or []:
            out, _, to = S.run(c)
            outputs.append({"command": c, "output": "\n".join(out),
                            **({"timeout": True} if to else {})})
    saved = shell_save(cursor, kind=kind, path=path)
    return {"commands": outputs, **saved, "cursor": cursor}


@mcp.tool()
def shell_capture_dump(path: str | None = None,
                       command: str = "cloop capture dump",
                       timeout: float = 30.0) -> dict:
    """Run 'cloop capture dump' and save the block between '#capture' and
    '#end' as CSV (header without '#'). Default path build/shell_mcp/."""
    out, _, to = S.run(command, timeout=timeout, quiet=0.5)
    rows, inside, header, info = [], False, None, None
    for ln in out:
        if ln.startswith("#capture"):
            inside, info = True, ln
        elif ln.startswith("#end"):
            break
        elif inside:
            if header is None:
                header = ln.lstrip("#")
            else:
                rows.append(ln)
    if not inside:
        raise RuntimeError("no '#capture' block: " + " | ".join(out[:10]))
    path = path or out_path("capture", "csv")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(header + "\n")
        fh.writelines(r + "\n" for r in rows)
    return {"path": path, "samples": len(rows), "info": info, "header": header,
            **({"timeout": True} if to else {})}


if __name__ == "__main__":
    try:
        mcp.run()
    finally:
        S.close()

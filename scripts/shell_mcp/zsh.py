#!/usr/bin/env python3
"""Talk to a Zephyr shell over a serial port, non-interactively.

Subcommands:
  ports                       list serial ports (the guessed board port is marked)
  cmd  "c1" ["c2" ...]        run shell commands, print each one's output
  watch -t SECONDS            print (or save) everything the target sends
  dump                        "cloop capture dump" -> CSV file

The port defaults to $ZSH_PORT, else the first ST-LINK / J-Link / CMSIS-DAP
virtual COM port found. Needs pyserial.
"""

import argparse
import os
import re
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial missing: python -m pip install pyserial")

ANSI = re.compile(rb"\x1b\[[0-9;?]*[A-Za-z]|\x1b[()][A-Za-z0-9]|\x1b[=>78]")
PROMPT = re.compile(r"^[\w.\-]*:~\$ ?$")  # "uart:~$ ", "rtt:~$ ", ...
# Probe VIDs: ST-LINK, SEGGER J-Link, ARM CMSIS-DAP (mbed), NXP LPC-Link
PROBE_VIDS = {0x0483, 0x1366, 0x0D28, 0x1FC9}


def guess_port():
    env = os.environ.get("ZSH_PORT")
    if env:
        return env
    for p in list_ports.comports():
        if p.vid in PROBE_VIDS:
            return p.device
    return None


def open_port(args):
    port = args.port or guess_port()
    if not port:
        sys.exit("no board port found; pass --port (see 'zsh.py ports')")
    try:
        return serial.Serial(port, args.baud, timeout=0.05)
    except serial.SerialException as e:
        msg = str(e)
        if "PermissionError" in msg or "Access" in msg or "Acc" in msg or "busy" in msg:
            sys.exit(f"{port} is busy: another program (PuTTY, a serial "
                     f"monitor, CubeMonitor, the 'shell' MCP server...) holds it. "
                     f"Close it (MCP: shell_disconnect) and retry.")
        sys.exit(f"cannot open {port}: {msg}")


class Shell:
    def __init__(self, ser, stream_prefixes=(">",)):
        self.ser = ser
        self.buf = b""
        self.stream_prefixes = stream_prefixes

    def _read(self):
        data = self.ser.read(4096)
        if data:
            self.buf += data
        return bool(data)

    def lines(self, final=False):
        """Pop complete lines (ANSI stripped, CR handled) from the buffer."""
        out = []
        while True:
            m = re.search(rb"\r?\n|\r(?!\n)", self.buf)
            if not m:
                break
            raw, self.buf = self.buf[:m.start()], self.buf[m.end():]
            out.append(clean(raw))
        if final and self.buf:
            out.append(clean(self.buf))
            self.buf = b""
        return out

    def pending_prompt(self):
        return bool(PROMPT.match(clean(self.buf)))

    def is_stream(self, line):
        return line.startswith(self.stream_prefixes)

    def sync(self, timeout=1.0):
        """Get a fresh prompt: clear any half-typed line, then press Enter."""
        self.ser.reset_input_buffer()
        self.ser.write(b"\x15\r")  # Ctrl-U (kill line) + Enter
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._read()
            self.lines()
            if self.pending_prompt():
                return True
        return False

    def run(self, command, timeout=5.0, quiet=0.15):
        """Send one command; return (output_lines, stream_lines, timed_out).

        Done once the prompt is back after the echo and no non-stream byte
        arrived for `quiet` seconds (stream lines do not count as activity).
        """
        self.buf = b""
        data = command.encode() + b"\r"
        for i in range(0, len(data), 16):  # stay below small RX ring buffers
            self.ser.write(data[i:i + 16])
            self.ser.flush()
            time.sleep(0.002)
        out, stream = [], []
        echoed = False
        last = time.monotonic()
        end = last + timeout
        while time.monotonic() < end:
            got = self._read()
            for ln in self.lines():
                if self.is_stream(ln):
                    stream.append(ln)
                    continue
                # prompt redraws around async prints are not activity
                if PROMPT.match(ln) or not ln.strip():
                    continue
                last = time.monotonic()
                if not echoed and ln.rstrip().endswith(command):
                    echoed = True
                    continue
                out.append(ln)
            if echoed and self.pending_prompt() and time.monotonic() - last > quiet:
                return out, stream, False
            if not got and not self.buf:
                time.sleep(0.01)
        out += [ln for ln in self.lines(final=True)
                if not PROMPT.match(ln) and not self.is_stream(ln)]
        return out, stream, True


ERASE = re.compile(rb"\x1b\[\d*D\x1b\[J")  # cursor back + erase: line redrawn


def clean(raw):
    # async prints erase the prompt first ("uart:~$ \e[8D\e[J>data")
    raw = ERASE.split(raw)[-1]
    text = ANSI.sub(b"", raw).decode("utf-8", "replace")
    # keep what a terminal would show after carriage returns / backspaces
    text = text.split("\r")[-1]
    while "\x08" in text:
        text = re.sub(r"[^\x08]\x08", "", text, count=1).lstrip("\x08")
    return text.rstrip("\n")


ERROR_HINTS = ("command not found", "wrong parameter count", "Error",
               "error", "not supported", "Unknown")


def cmd_ports(args):
    guess = guess_port()
    for p in list_ports.comports():
        mark = "*" if p.device == guess else " "
        vid = f"{p.vid:04x}:{p.pid:04x}" if p.vid else "    -    "
        print(f"{mark} {p.device:8} {vid}  {p.description}")


def cmd_cmd(args):
    with open_port(args) as ser:
        sh = Shell(ser)
        if not sh.sync():
            print("warning: no shell prompt seen (wrong port/baud, shell "
                  "disabled, or target in a fault?)", file=sys.stderr)
        rc = 0
        for c in args.commands:
            out, stream, to = sh.run(c, timeout=args.timeout)
            if len(args.commands) > 1 or args.verbose:
                print(f"$ {c}")
            for ln in out:
                print(ln)
            if args.show_stream:
                for ln in stream:
                    print(ln)
            elif stream:
                print(f"[{len(stream)} stream lines hidden, --show-stream "
                      f"to print]", file=sys.stderr)
            if to:
                print(f"[timeout after {args.timeout}s waiting for prompt]",
                      file=sys.stderr)
                rc = 2
            elif any(h in ln for ln in out for h in ERROR_HINTS):
                rc = rc or 1
        sys.exit(rc)


def cmd_watch(args):
    with open_port(args) as ser:
        sh = Shell(ser)
        if args.send:
            sh.sync()
            for c in args.send:
                ser.write(c.encode() + b"\r")
                time.sleep(0.05)
        fh = open(args.output, "w", newline="\n") if args.output else sys.stdout
        n = 0
        end = time.monotonic() + args.time
        try:
            while time.monotonic() < end:
                sh._read()
                for ln in sh.lines():
                    if args.stream_csv:
                        if ln.startswith("#"):  # header "#t_ms,..." or notes
                            if ln.startswith("#t_"):
                                fh.write(ln[1:] + "\n")
                            continue
                        if not ln.startswith(">"):
                            continue
                        ln = ln[1:]
                    elif PROMPT.match(ln) or not ln.strip():
                        continue
                    fh.write(ln + "\n")
                    n += 1
                fh.flush()
        except KeyboardInterrupt:
            pass
        finally:
            if args.after:
                sh.sync()
                for c in args.after:
                    sh.run(c)
            if args.output:
                fh.close()
                print(f"{n} lines -> {args.output}", file=sys.stderr)


def cmd_dump(args):
    with open_port(args) as ser:
        sh = Shell(ser)
        sh.sync()
        out, _, to = sh.run(args.command, timeout=args.timeout, quiet=0.5)
    rows, inside, header = [], False, None
    for ln in out:
        if ln.startswith("#capture"):
            inside = True
            print(ln, file=sys.stderr)
            continue
        if ln.startswith("#end"):
            break
        if inside:
            if header is None:
                header = ln.lstrip("#")
            else:
                rows.append(ln)
    if not inside:
        sys.exit("no '#capture' block in the output:\n" + "\n".join(out[:20]))
    with open(args.output, "w", newline="\n") as fh:
        fh.write(header + "\n")
        fh.writelines(r + "\n" for r in rows)
    print(f"{len(rows)} samples -> {args.output}"
          + (" (TIMEOUT: may be truncated)" if to else ""), file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("-p", "--port", help="serial port (default: $ZSH_PORT or "
                    "first debug-probe VCP)")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    sub = ap.add_subparsers(dest="sub", required=True)

    sub.add_parser("ports").set_defaults(fn=cmd_ports)

    p = sub.add_parser("cmd", help="run commands")
    p.add_argument("commands", nargs="+")
    p.add_argument("-t", "--timeout", type=float, default=5.0,
                   help="per command, seconds (default 5)")
    p.add_argument("-s", "--show-stream", action="store_true",
                   help="also print '>' stream lines received meanwhile")
    p.add_argument("-v", "--verbose", action="store_true")
    p.set_defaults(fn=cmd_cmd)

    p = sub.add_parser("watch", help="record target output")
    p.add_argument("-t", "--time", type=float, default=5.0, help="seconds")
    p.add_argument("-o", "--output", help="file (default stdout)")
    p.add_argument("--send", action="append", default=[],
                   help="command to send first (repeatable)")
    p.add_argument("--after", action="append", default=[],
                   help="command to send at the end, also on Ctrl-C "
                   "(repeatable), e.g. 'cloop stop'")
    p.add_argument("--stream-csv", action="store_true",
                   help="keep only '#t_ms...' header and '>' lines, as CSV")
    p.set_defaults(fn=cmd_watch)

    p = sub.add_parser("dump", help="save 'cloop capture dump' as CSV")
    p.add_argument("-o", "--output", required=True)
    p.add_argument("-c", "--command", default="cloop capture dump")
    p.add_argument("-t", "--timeout", type=float, default=30.0)
    p.set_defaults(fn=cmd_dump)

    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()

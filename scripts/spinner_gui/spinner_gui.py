#!/usr/bin/env python3
"""Spinner motor configuration and test GUI.

Talks to the firmware's Zephyr shell (`config`, `cloop` commands) over the
NUCLEO ST-LINK virtual COM port:
  - Setup:        how to wire the board and build the firmware
  - Configuration: read / edit / write / save the stored motor settings
  - Run:          start / stop, torque / speed (/ position) setpoints,
                  live telemetry from `cloop stream`
  - Console:      shell traffic, manual commands

    python spinner_gui.py            # real board
    python spinner_gui.py --sim      # simulated board, no hardware
Needs pyserial (and matplotlib for the plot, optional).
"""

import argparse
import collections
import concurrent.futures
import os
import queue
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board as bd  # noqa: E402
import guide  # noqa: E402

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure
except ImportError:
    Figure = None

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
MOTORS_DIR = os.path.join(REPO, "motors")

# which keys matter for which feedback ("Show all" overrides)
RELEVANT = {
    "fb/pll_bw": {"sensorless", "halls", "encoder", "analog", "as5600"},
    "fb/latency_us": {"halls", "encoder", "analog", "as5600"},
    "fb/align_ms": {"sensorless", "halls", "encoder", "analog", "as5600"},
    "fb/enc_cpr": {"encoder"},
    "fb/hall": {"halls"},
    "fb/an_": {"analog"},
    "fb/as_": {"as5600"},
}
SENSORS = {"halls", "encoder", "analog", "as5600"}  # can hand over to fb/hs_type
GROUP_TITLES = {"motor": "Motor", "fb": "Feedback", "obs": "Sensorless observer",
                "cloop": "Control loops"}
HISTORY_S = 20.0


def relevant(key, fb, hs="none"):
    """Is `key` used with feedback `fb` and high speed feedback `hs`?"""
    if key == "fb/hs_type":
        return fb in SENSORS
    if key.startswith("fb/hs_"):
        return fb in SENSORS and hs != "none"
    if key.startswith("obs/"):
        return fb == "sensorless" or (fb in SENSORS and hs == "sensorless")
    for pre, fbs in RELEVANT.items():
        if key.startswith(pre):
            return fb in fbs
    return True


def fmt(x, nd=3):
    return "—" if x is None else f"{x:.{nd}f}"


class App:
    def __init__(self, root, sim=False):
        self.root = root
        self.sim = sim
        self.link = None
        self.board = None
        self.entries = {}          # key -> bd.Entry (as read from the board)
        self.vars = {}             # key -> tk.StringVar (form)
        self.rows = {}             # key -> list of widgets (for show/hide)
        self.telem_q = queue.Queue()
        self.log_q = queue.Queue()
        self.ui_q = queue.Queue()
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
        self.busy = 0
        self.last = {}             # last telemetry
        self.last_time = 0.0
        self.streaming = False
        self.i_d_sent = 0.0
        self.hs_st = {}            # last hybrid status (from 'cloop status')
        self._hs_tick = 0
        self.hist = collections.deque(maxlen=4000)

        root.title("Spinner motor tool" + (" — SIMULATED BOARD" if sim else ""))
        root.geometry("1180x800")
        root.minsize(980, 640)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind_all("<Escape>", lambda e: self.stop_motor())
        style = ttk.Style()
        if "vista" in style.theme_names():
            style.theme_use("vista")
        style.configure("Big.TLabel", font=("Segoe UI", 18, "bold"))
        style.configure("Name.TLabel", foreground="#555")
        style.configure("Changed.TLabel", foreground="#c05000")
        style.configure("Start.TButton", font=("Segoe UI", 12, "bold"), foreground="#006000")
        style.configure("Stop.TButton", font=("Segoe UI", 12, "bold"), foreground="#b00000")

        self._build_top()
        nb = ttk.Notebook(root)
        nb.pack(fill="both", expand=True, padx=6, pady=(0, 4))
        self.nb = nb
        self._build_setup(nb)
        self._build_config(nb)
        self._build_run(nb)
        self._build_console(nb)
        self.status = tk.StringVar(value="Not connected")
        ttk.Label(root, textvariable=self.status, anchor="w", relief="sunken"
                  ).pack(fill="x", side="bottom")
        self.refresh_ports()
        self._set_connected(False)
        root.after(50, self._pump)
        root.after(500, self._poll_status)

    # ------------------------------------------------------------- worker
    def run_bg(self, fn, done=None, what=None, quiet=False):
        """Run fn() on the worker thread; done(result) on the UI thread."""
        if what:
            self.status.set(what + "…")
        self.busy += 1

        def job():
            try:
                r = fn()
                self.ui_q.put((done, r, None, what, quiet))
            except Exception as e:  # noqa: BLE001
                self.ui_q.put((done, None, e, what, quiet))
        self.pool.submit(job)

    def _pump(self):
        while True:
            try:
                done, r, err, what, quiet = self.ui_q.get_nowait()
            except queue.Empty:
                break
            self.busy -= 1
            if err:
                msg = str(err)
                self.status.set(f"{what or 'Command'} failed: {msg.splitlines()[0]}")
                if not quiet:
                    messagebox.showerror("Spinner", f"{what or 'Command'} failed:\n\n{msg}")
            else:
                if what:
                    self.status.set(what + ": done")
                if done:
                    done(r)
        while True:
            try:
                ln = self.log_q.get_nowait()
            except queue.Empty:
                break
            self.console.insert("end", ln + "\n")
            self.console.see("end")
        n = 0
        while True:
            try:
                st = self.telem_q.get_nowait()
            except queue.Empty:
                break
            self._telemetry(st)
            n += 1
        if n:
            self._show_telemetry()
        if self.link and not self.link.alive:
            self.disconnect(lost=True)
        self.root.after(50, self._pump)

    # ------------------------------------------------------------- top bar
    def _build_top(self):
        f = ttk.Frame(self.root, padding=6)
        f.pack(fill="x")
        ttk.Label(f, text="Port").pack(side="left")
        self.port = tk.StringVar()
        self.port_cb = ttk.Combobox(f, textvariable=self.port, width=48, state="readonly")
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(f, text="↻", width=3, command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(f, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=6)
        self.conn_info = tk.StringVar()
        ttk.Label(f, textvariable=self.conn_info, style="Name.TLabel").pack(side="left", padx=8)
        ttk.Button(f, text="■ STOP MOTOR (Esc)", style="Stop.TButton",
                   command=self.stop_motor).pack(side="right")

    def refresh_ports(self):
        if self.sim:
            vals = ["SIM  (simulated board)"]
        else:
            vals = [f"{d}  {desc}" + ("" if probe else "") for d, desc, probe in bd.list_board_ports()]
        self.port_cb["values"] = vals
        if vals and not self.port.get():
            self.port.set(vals[0])

    def toggle_connect(self):
        if self.link:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        sel = self.port.get().split()
        if not sel:
            messagebox.showwarning("Spinner", "No serial port. Plug the NUCLEO USB and press ↻.")
            return

        def job():
            kw = dict(on_stream=lambda c, h: self.telem_q.put(bd.parse_stream(c, h)),
                      on_log=self.log_q.put)
            if self.sim:
                from sim import SimBoard
                link = bd.Link(SimBoard(), **kw)
            else:
                link = bd.Link.open_serial(sel[0], **kw)
            b = bd.Board(link)
            try:
                info = b.probe()
                st = b.status()
                entries = b.config_show() if info["has_config"] else []
            except Exception:
                link.close()
                raise
            return link, b, info, st, entries

        def done(r):
            self.link, self.board, info, st, entries = r
            self._set_connected(True)
            self._hs_to_ui(st)
            feats = ", ".join(c for c in ("speed", "stream", "position", "pos")
                              if c in info["commands"])
            self.conn_info.set(f"{info['kernel']}   cloop: {feats or 'torque only'}")
            if not info["has_config"]:
                messagebox.showwarning("Spinner", "This firmware has no 'config' command "
                                       "(older build): only the Run tab is usable.")
            self._fill_config(entries)
            self._update_modes()
            self._status_to_ui(st)
            if self.tele_on.get():
                self.set_stream()
        self.run_bg(job, done, what=f"Connecting to {sel[0]}")

    def disconnect(self, lost=False):
        link, self.link, self.board = self.link, None, None
        if link:
            def job():
                if not lost:
                    try:
                        link.command("cloop stop", timeout=1)
                        link.command("cloop stream off", timeout=1)
                    except Exception:  # noqa: BLE001
                        pass
                link.close()
            self.run_bg(job, quiet=True)
        self.streaming = False
        self._set_connected(False)
        self.status.set("Connection lost (board reset or unplugged?)" if lost else "Disconnected")

    def _set_connected(self, on):
        self.conn_btn.config(text="Disconnect" if on else "Connect")
        state = "normal" if on else "disabled"
        for w in self.need_conn:
            w.config(state=state)
        if not on:
            self.conn_info.set("")

    # ------------------------------------------------------------- setup tab
    def _build_setup(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="  Setup guide  ")
        top = ttk.Frame(f)
        top.pack(fill="x")
        ttk.Label(top, text="Power stage").pack(side="left")
        self.g_stage = tk.StringVar(value=list(guide.STAGES)[0])
        cb = ttk.Combobox(top, textvariable=self.g_stage, values=list(guide.STAGES),
                          state="readonly", width=20)
        cb.pack(side="left", padx=6)
        cb.bind("<<ComboboxSelected>>", lambda e: self.update_guide())
        ttk.Label(top, text="Feedback").pack(side="left", padx=(12, 0))
        self.g_fb = tk.StringVar(value="halls")
        cb = ttk.Combobox(top, textvariable=self.g_fb, values=bd.FB_TYPES[1:],
                          state="readonly", width=12)
        cb.pack(side="left", padx=6)
        cb.bind("<<ComboboxSelected>>", lambda e: self._guide_fb_changed())
        ttk.Label(top, text="(follows fb/type of the Configuration tab)",
                  style="Name.TLabel").pack(side="left", padx=8)
        self.g_text = tk.Text(f, wrap="none", font=("Consolas", 10), padx=8, pady=8)
        sb = ttk.Scrollbar(f, command=self.g_text.yview)
        self.g_text.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.g_text.pack(fill="both", expand=True, pady=(6, 0))

    def _guide_fb_changed(self):
        if "fb/type" in self.vars:
            self.vars["fb/type"].set(self.g_fb.get())
        self.update_guide()

    def update_guide(self):
        fb = self.g_fb.get()
        txt = guide.build_guide(self.g_stage.get(), fb, self.config_commands(only_changed=False),
                                hs=self._fb()[1] if fb in SENSORS else "none")
        self.g_text.config(state="normal")
        self.g_text.delete("1.0", "end")
        self.g_text.insert("1.0", txt)
        self.g_text.config(state="disabled")
        fs = guide.STAGES[self.g_stage.get()]["fs"]
        if fs and hasattr(self, "fs_amps"):
            self.fs_amps.set(str(fs))

    # ------------------------------------------------------------- config tab
    def _build_config(self, nb):
        self.need_conn = []
        f = ttk.Frame(nb, padding=6)
        nb.add(f, text="  Configuration  ")
        bar = ttk.Frame(f)
        bar.pack(fill="x")

        def btn(text, cmd, conn=True, side="left"):
            b = ttk.Button(bar, text=text, command=cmd)
            b.pack(side=side, padx=2)
            if conn:
                self.need_conn.append(b)
            return b
        btn("⟳ Read from board", self.read_config)
        btn("➜ Write to board", self.write_config)
        btn("💾 Save to flash", self.save_config)
        btn("Reload stored", self.load_config)
        btn("Reset defaults", self.reset_config)
        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=8)
        btn("Open .cfg…", self.open_cfg, conn=False)
        btn("Export .cfg…", self.export_cfg, conn=False)
        self.show_all = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="Show all keys", variable=self.show_all,
                        command=self._apply_visibility).pack(side="right")
        self.cfg_note = tk.StringVar(value="Connect, then 'Read from board'. "
                                     "Orange = changed, not written yet. [live] values apply while running.")
        ttk.Label(f, textvariable=self.cfg_note, style="Name.TLabel").pack(fill="x", pady=4)

        canvas = tk.Canvas(f, highlightthickness=0)
        sb = ttk.Scrollbar(f, orient="vertical", command=canvas.yview)
        self.cfg_frame = ttk.Frame(canvas)
        self.cfg_frame.bind("<Configure>",
                            lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=self.cfg_frame, anchor="nw")
        canvas.configure(yscrollcommand=sb.set)
        canvas.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        canvas.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(-e.delta // 120, "units")
                        if self.nb.index("current") == 1 else None)
        self._fill_config([])

    def _fill_config(self, entries):
        for w in self.cfg_frame.winfo_children():
            w.destroy()
        self.entries = {e.key: e for e in entries}
        if self.streaming:
            self.set_stream()
        self.vars, self.rows, self.flags, self.group_frames = {}, {}, {}, {}
        if not entries:
            ttk.Label(self.cfg_frame, text="No configuration read yet.",
                      padding=20).pack()
            self.update_guide()
            return
        groups = collections.OrderedDict()
        for e in entries:
            groups.setdefault(e.group, []).append(e)
        for g, es in groups.items():
            lf = ttk.LabelFrame(self.cfg_frame, text=GROUP_TITLES.get(g, g), padding=6)
            lf.pack(fill="x", padx=4, pady=4)
            self.group_frames[g] = (lf, [e.key for e in es])
            lf.columnconfigure(5, weight=1)
            for r, e in enumerate(es):
                var = tk.StringVar(value=e.value)
                self.vars[e.key] = var
                flag = ttk.Label(lf, text=" ", width=2, style="Changed.TLabel")
                name = ttk.Label(lf, text=e.key, width=18)
                if e.choices:
                    w = ttk.Combobox(lf, textvariable=var, values=e.choices,
                                     state="readonly", width=12)
                else:
                    w = ttk.Entry(lf, textvariable=var, width=14, justify="right")
                unit = ttk.Label(lf, text=e.unit, width=13)
                live = ttk.Label(lf, text="live" if e.live else "", width=5,
                                 foreground="#2a7")
                hlp = ttk.Label(lf, text=e.help, style="Name.TLabel")
                for c, wid in enumerate((flag, name, w, unit, live, hlp)):
                    wid.grid(row=r, column=c, sticky="w", padx=2, pady=1)
                self.rows[e.key] = (flag, name, w, unit, live, hlp)
                self.flags[e.key] = flag
                var.trace_add("write", lambda *a, k=e.key: self._changed(k))
        self._apply_visibility()
        self.update_guide()
        self.cfg_note.set(f"{len(entries)} values read. Orange ● = changed, not written yet. "
                          "Values without 'live' are refused while the motor runs.")
        self._hybrid_note()

    def _changed(self, key):
        e = self.entries.get(key)
        if not e:
            return
        self.flags[key].config(text="●" if self._differs(key) else " ")
        if key == "fb/type":
            self.g_fb.set(self.vars[key].get() if self.vars[key].get() != "none" else "halls")
        if key in ("fb/type", "fb/hs_type"):
            self._apply_visibility()
        if key in ("fb/type", "fb/hs_type") or key.startswith("motor/"):
            self._hybrid_note()
        self.update_guide()

    def _differs(self, key):
        a, b = self.vars[key].get().strip(), self.entries[key].value
        try:
            return abs(float(a) - float(b)) > 1e-9
        except ValueError:
            return a != b

    def _fb(self):
        """(fb/type, fb/hs_type) from the form."""
        g = lambda k: self.vars[k].get() if k in self.vars else "none"
        return g("fb/type"), g("fb/hs_type")

    def _hybrid_problem(self):
        fb, hs = self._fb()
        if hs == "none":
            return None
        if fb not in SENSORS:
            return (f"fb/hs_type {hs} needs a sensor in fb/type (halls, encoder, analog, "
                    f"as5600), not '{fb}': set fb/hs_type none, or cloop start fails.")
        try:
            pp = float(self.vars["motor/pole_pairs"].get())
        except (KeyError, ValueError):
            pp = 0
        if pp <= 0:
            return "fb/hs_type needs motor/pole_pairs (hand-over speed in rpm)."
        missing = [k for k in ("motor/rs", "motor/ls", "motor/flux")
                   if k in self.vars and self.vars[k].get().strip() in ("0", "0.0", "")]
        if missing:
            return ("The sensorless observer needs " + ", ".join(missing) +
                    ": the hand-over will not lock without them.")
        return None

    def _hybrid_note(self):
        p = self._hybrid_problem()
        fb, hs = self._fb()
        if p:
            self.cfg_note.set("⚠ " + p)
        elif self.cfg_note.get().startswith("⚠ "):
            self.cfg_note.set("")
        elif hs != "none":
            self.cfg_note.set(f"Hybrid: {fb} below, {hs} above fb/hs_rpm "
                              "(blended over fb/hs_band).")

    def _apply_visibility(self):
        fb, hs = self._fb()
        for key, widgets in self.rows.items():
            show = self.show_all.get() or relevant(key, fb, hs)
            for w in widgets:
                if show:
                    w.grid()
                else:
                    w.grid_remove()
        for lf, keys in self.group_frames.values():
            if self.show_all.get() or any(relevant(k, fb, hs) for k in keys):
                lf.pack(fill="x", padx=4, pady=4)
            else:
                lf.pack_forget()

    def config_commands(self, only_changed=True):
        """config set commands for the form: motor, fb/type, fb/hs_type first."""
        order = {"fb/type": 1, "fb/hs_type": 2}
        keys = list(self.vars)
        keys.sort(key=lambda k: 0 if k.startswith("motor/") else order.get(k, 3))
        fb, hs = self._fb()
        cmds = []
        for k in keys:
            if only_changed and not self._differs(k):
                continue
            if not only_changed and not relevant(k, fb, hs):
                continue
            cmds.append(f"config set {k} {self.vars[k].get().strip()}")
        return cmds

    def read_config(self):
        self.run_bg(self.board.config_show, self._fill_config, what="Reading configuration")

    def write_config(self):
        changes = [(k, self.vars[k].get().strip()) for k in
                   [c.split()[2] for c in self.config_commands()]]
        if not changes:
            self.status.set("Nothing to write: no value changed")
            return
        for k, v in changes:
            if not self.entries[k].choices:
                try:
                    float(v)
                except ValueError:
                    messagebox.showerror("Spinner", f"{k}: '{v}' is not a number")
                    return
        p = self._hybrid_problem()
        if p and not messagebox.askokcancel("Spinner", p + "\n\nWrite anyway?"):
            return
        b = self.board

        def job():
            done, errors = [], []
            for k, v in changes:
                try:
                    done.append(b.config_set(k, v))
                except bd.ShellError as e:
                    errors.append(f"{k} = {v}: {e}")
            return done, errors

        def fin(r):
            done, errors = r
            for e in done:
                self.entries[e.key] = e
                self.vars[e.key].set(e.value)
                self._changed(e.key)
            if self.streaming and any(e.key == "motor/pole_pairs" for e in done):
                self.set_stream()  # new header: speed in rpm / Hz el.
            msg = f"{len(done)} value(s) written to RAM (not saved: use 'Save to flash')."
            self.cfg_note.set(msg)
            if errors:
                messagebox.showwarning("Spinner", "Some values were refused:\n\n" + "\n".join(errors))
        self.run_bg(job, fin, what=f"Writing {len(changes)} value(s)")

    def save_config(self):
        pending = self.config_commands()
        txt = "Store the board's current values in flash? This replaces the stored motor setup."
        if pending:
            txt += f"\n\n{len(pending)} edited value(s) are not written yet and will NOT be saved."
        if not messagebox.askyesno("Save to flash", txt):
            return
        self.run_bg(lambda: self.board.cmd("config save"), what="Saving to flash")

    def load_config(self):
        def job():
            self.board.cmd("config load")
            return self.board.config_show()
        self.run_bg(job, self._fill_config, what="Reloading stored values")

    def reset_config(self):
        if not messagebox.askyesno("Reset defaults", "Restore all defaults on the board (RAM)?\n"
                                   "Nothing is stored until 'Save to flash'."):
            return

        def job():
            self.board.cmd("config reset")
            return self.board.config_show()
        self.run_bg(job, self._fill_config, what="Restoring defaults")

    def open_cfg(self):
        if not self.vars:
            messagebox.showinfo("Spinner", "Read the configuration from the board first "
                                "(the form lists the keys this firmware knows).")
            return
        path = filedialog.askopenfilename(initialdir=MOTORS_DIR, title="Motor configuration",
                                          filetypes=[("Spinner config", "*.cfg"), ("All", "*.*")])
        if not path:
            return
        unknown, n = [], 0
        cmds = bd.read_cfg(path)
        for c in cmds:
            p = c.split()
            if len(p) == 4 and p[:2] == ["config", "set"]:
                if p[2] in self.vars:
                    self.vars[p[2]].set(p[3])
                    n += 1
                else:
                    unknown.append(p[2])
        msg = f"{os.path.basename(path)}: {n} value(s) loaded in the form. 'Write to board' to send them."
        if "config reset" in cmds:
            msg += " The file starts with 'config reset': use 'Reset defaults' first for the same result."
        self.cfg_note.set(msg)
        if unknown:
            messagebox.showwarning("Spinner", "Keys unknown to this firmware: " + ", ".join(unknown))

    def export_cfg(self):
        if not self.vars:
            return
        path = filedialog.asksaveasfilename(initialdir=MOTORS_DIR, defaultextension=".cfg",
                                            filetypes=[("Spinner config", "*.cfg")])
        if not path:
            return
        fb, hs = self._fb()
        with open(path, "w", encoding="utf-8") as f:
            f.write(f"# Exported by spinner_gui on {time.strftime('%Y-%m-%d %H:%M')}\n"
                    f"# Feedback: {fb}" + (f", {hs} above fb/hs_rpm" if hs != "none" else "") +
                    ". Send the non-comment lines, then 'config save'.\n"
                    "config reset\n")
            for k in self.vars:
                if relevant(k, fb, hs):
                    f.write(f"config set {k} {self.vars[k].get().strip()}\n")
        self.cfg_note.set(f"Exported to {path}")

    # ------------------------------------------------------------- run tab
    def _build_run(self, nb):
        f = ttk.Frame(nb, padding=6)
        nb.add(f, text="  Run & telemetry  ")
        left = ttk.Frame(f)
        left.pack(side="left", fill="y")
        right = ttk.Frame(f)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))

        lf = ttk.LabelFrame(left, text="Control", padding=8)
        lf.pack(fill="x")
        self.mode = tk.StringVar(value="torque")
        self.mode_btns = {}
        for m, t in (("torque", "Torque (i_q, full scale)"), ("speed", "Speed (rpm, mech.)"),
                     ("position", "Position (deg, mech.)")):
            rb = ttk.Radiobutton(lf, text=t, value=m, variable=self.mode,
                                 command=self._mode_changed)
            rb.pack(anchor="w")
            self.mode_btns[m] = rb
        self.mode_note = ttk.Label(lf, text="", style="Name.TLabel", wraplength=250)
        self.mode_note.pack(anchor="w", pady=(2, 6))

        sp = ttk.Frame(lf)
        sp.pack(fill="x")
        ttk.Label(sp, text="Setpoint").grid(row=0, column=0, sticky="w")
        self.setpoint = tk.StringVar(value="0.05")
        e = ttk.Entry(sp, textvariable=self.setpoint, width=10, justify="right")
        e.grid(row=0, column=1, padx=4)
        e.bind("<Return>", lambda ev: self.apply_setpoint())
        self.sp_unit = ttk.Label(sp, text="fs", width=6)
        self.sp_unit.grid(row=0, column=2, sticky="w")
        self.sp_amps = ttk.Label(sp, text="", style="Name.TLabel")
        self.sp_amps.grid(row=1, column=1, columnspan=2, sticky="w")
        self.id_lbl = ttk.Label(sp, text="i_d")
        self.id_lbl.grid(row=2, column=0, sticky="w")
        self.id_ref = tk.StringVar(value="0")
        self.id_entry = ttk.Entry(sp, textvariable=self.id_ref, width=10, justify="right")
        self.id_entry.grid(row=2, column=1, padx=4, pady=2)
        ttk.Label(sp, text="fs (0: PMSM)").grid(row=2, column=2, sticky="w")
        self.setpoint.trace_add("write", lambda *a: self._sp_hint())

        self.slider = tk.DoubleVar(value=0.05)
        self.scale = ttk.Scale(lf, from_=-0.3, to=0.3, variable=self.slider,
                               command=lambda v: self.setpoint.set(f"{float(v):.3f}"))
        self.scale.pack(fill="x", pady=6)
        self.scale.bind("<ButtonRelease-1>", lambda e: self.link and self.last.get("running")
                        and self.apply_setpoint())

        b = ttk.Button(lf, text="Apply setpoint (Enter)", command=self.apply_setpoint)
        b.pack(fill="x", pady=2)
        self.need_conn.append(b)
        row = ttk.Frame(lf)
        row.pack(fill="x", pady=6)
        b = ttk.Button(row, text="▶ START", style="Start.TButton", command=self.start_motor)
        b.pack(side="left", expand=True, fill="x", padx=(0, 2))
        self.need_conn.append(b)
        b = ttk.Button(row, text="■ STOP", style="Stop.TButton", command=self.stop_motor)
        b.pack(side="left", expand=True, fill="x", padx=(2, 0))
        self.confirm_start = tk.BooleanVar(value=True)
        ttk.Checkbutton(lf, text="Confirm before start", variable=self.confirm_start).pack(anchor="w")

        tf = ttk.LabelFrame(left, text="Telemetry", padding=8)
        tf.pack(fill="x", pady=8)
        self.tele_on = tk.BooleanVar(value=True)
        ttk.Checkbutton(tf, text="Live stream (cloop stream)", variable=self.tele_on,
                        command=self.set_stream).grid(row=0, column=0, columnspan=3, sticky="w")
        ttk.Label(tf, text="Period").grid(row=1, column=0, sticky="w")
        self.period = tk.StringVar(value="50")
        ttk.Spinbox(tf, from_=30, to=1000, increment=10, textvariable=self.period,
                    width=6, command=self.set_stream).grid(row=1, column=1, padx=4)
        ttk.Label(tf, text="ms (≥30 at 115200 bd)").grid(row=1, column=2, sticky="w")
        ttk.Label(tf, text="Current full scale").grid(row=2, column=0, sticky="w")
        self.fs_amps = tk.StringVar(value="6.545")
        ttk.Entry(tf, textvariable=self.fs_amps, width=7, justify="right").grid(row=2, column=1, padx=4)
        ttk.Label(tf, text="A (IHM16M1: 6.545)").grid(row=2, column=2, sticky="w")
        ttk.Button(tf, text="Clear plot", command=self.hist.clear).grid(row=3, column=0, pady=4, sticky="w")
        self.tele_src = ttk.Label(tf, text="", style="Name.TLabel", wraplength=250)
        self.tele_src.grid(row=4, column=0, columnspan=3, sticky="w")

        # readouts
        ro = ttk.Frame(right)
        ro.pack(fill="x")
        self.ro = {}
        cells = [("state", "State", ""), ("speed", "Speed", "rpm"), ("speed_ref", "Speed ref", "rpm"),
                 ("speed_err", "Speed error", "rpm"),
                 ("iq", "Torque current i_q", "A"), ("iq_ref", "i_q ref", "A"),
                 ("iq_err", "Torque (i_q) error", "A"), ("id", "i_d (error vs ref)", "A"),
                 ("vbus", "Bus voltage", "V"), ("angle", "Angle (el.)", "deg"),
                 ("vdq", "v_d / v_q", "Vbus"), ("age", "Last sample", "s ago"),
                 ("hs", "High speed fb weight", "fb/hs_type"),
                 ("hs_speed", "High speed fb speed", "rpm")]
        for n, (k, title, unit) in enumerate(cells):
            c = ttk.Frame(ro, padding=(6, 2), relief="groove", borderwidth=1)
            c.grid(row=n // 4, column=n % 4, sticky="nsew", padx=2, pady=2)
            ttk.Label(c, text=title, style="Name.TLabel").pack(anchor="w")
            v = tk.StringVar(value="—")
            ttk.Label(c, textvariable=v, style="Big.TLabel").pack(anchor="w")
            u = ttk.Label(c, text=unit, style="Name.TLabel")
            u.pack(anchor="w")
            self.ro[k] = (v, u)
        for i in range(4):
            ro.columnconfigure(i, weight=1)

        if Figure:
            self.fig = Figure(figsize=(6, 4), dpi=96)
            self.ax1 = self.fig.add_subplot(211)
            self.ax2 = self.fig.add_subplot(212, sharex=self.ax1)
            self.fig.subplots_adjust(left=0.09, right=0.98, top=0.95, bottom=0.1, hspace=0.25)
            self.canvas = FigureCanvasTkAgg(self.fig, master=right)
            self.canvas.get_tk_widget().pack(fill="both", expand=True, pady=(6, 0))
            self._last_draw = 0.0
        else:
            ttk.Label(right, text="Install matplotlib for the live plot "
                      "(python -m pip install matplotlib)").pack(pady=20)
        self._mode_changed()

    def _update_modes(self):
        cmds = self.board.commands if self.board else set()
        self.mode_btns["speed"].config(state="normal" if "speed" in cmds else "disabled")
        pos = self.board.position_cmd if self.board else None
        self.mode_btns["position"].config(state="normal" if pos else "disabled")
        notes = []
        if self.board and not pos:
            notes.append("Position: this firmware has no position loop (no 'cloop pos' command).")
        if self.board and "speed" not in cmds:
            notes.append("Speed: firmware built without CONFIG_SPINNER_CLOOP_SPEED.")
        self.mode_note.config(text="\n".join(notes))
        if str(self.mode_btns[self.mode.get()].cget("state")) == "disabled":
            self.mode.set("torque")
            self._mode_changed()

    def _mode_changed(self):
        m = self.mode.get()
        if m == "torque":
            self.sp_unit.config(text="fs")
            self.scale.config(from_=-0.3, to=0.3)
            self.setpoint.set("0.05")
            self.id_entry.config(state="normal")
        elif m == "speed":
            self.sp_unit.config(text="rpm")
            self.scale.config(from_=-3000, to=3000)
            self.setpoint.set("300")
            self.id_entry.config(state="disabled")
        else:
            self.sp_unit.config(text="deg")
            self.scale.config(from_=-720, to=720)
            self.setpoint.set("0")
            self.id_entry.config(state="disabled")

    def _fs(self):
        try:
            return float(self.fs_amps.get())
        except ValueError:
            return None

    def _sp_hint(self):
        try:
            v = float(self.setpoint.get())
        except ValueError:
            self.sp_amps.config(text="not a number")
            return
        if self.mode.get() == "torque" and self._fs():
            self.sp_amps.config(text=f"= {v * self._fs():.2f} A")
        else:
            self.sp_amps.config(text="")

    def _setpoint_cmd(self):
        m = self.mode.get()
        v = float(self.setpoint.get())
        if m == "torque":
            i_d = float(self.id_ref.get() or 0)
            if abs(v) > 1 or abs(i_d) > 1:
                raise ValueError("currents are in full-scale units (-1..1)")
            self.i_d_sent = i_d
            return f"cloop set {v:g}" + (f" {i_d:g}" if i_d else "")
        if m == "speed":
            return f"cloop speed {v:g}"
        return f"cloop {self.board.position_cmd} {v:g}"

    def apply_setpoint(self):
        if not self.board:
            return
        try:
            c = self._setpoint_cmd()
        except ValueError as e:
            messagebox.showerror("Spinner", f"Invalid setpoint: {e}")
            return
        self.run_bg(lambda: self.board.cmd(c), what=c)

    def start_motor(self):
        if not self.board:
            return
        try:
            c = self._setpoint_cmd()
        except ValueError as e:
            messagebox.showerror("Spinner", f"Invalid setpoint: {e}")
            return
        if self.confirm_start.get():
            m = self.mode.get()
            if m == "torque" and self._fs():
                what = f"torque mode, i_q = {self.setpoint.get()} fs ({float(self.setpoint.get()) * self._fs():.2f} A)"
            elif m == "speed":
                iqs = self.vars.get("cloop/iq_start")
                what = (f"speed mode, {self.setpoint.get()} rpm"
                        + (f" (startup i_q {iqs.get()} fs, limit "
                           f"{self.vars['cloop/iq_max'].get()} fs)" if iqs else ""))
            else:
                what = f"{m} mode, setpoint {self.setpoint.get()}"
            if not messagebox.askokcancel("Start motor",
                                          f"Energise the motor?\n\n{what}\n\n"
                                          "Stop: the STOP button or Esc."):
                return
        b = self.board

        def job():
            b.cmd(c)
            b.cmd("cloop start")
        self.run_bg(job, what="Starting motor")

    def stop_motor(self):
        if not self.link:
            return
        link = self.link
        # bypass the queue: stop must not wait behind other jobs
        import threading
        threading.Thread(target=lambda: self._try(lambda: link.command("cloop stop", timeout=2)),
                         daemon=True).start()
        self.status.set("cloop stop sent")

    @staticmethod
    def _try(fn):
        try:
            fn()
        except Exception:  # noqa: BLE001
            pass

    def set_stream(self):
        if not self.board:
            return
        on = self.tele_on.get()
        try:
            period = max(10, min(10000, int(self.period.get())))
        except ValueError:
            period = 50
        b = self.board

        def job():
            return b.stream(period if on else 0)

        def fin(ok):
            self.streaming = bool(ok) and on
            if on and not ok:
                self.tele_src.config(text="This firmware has no 'cloop stream' (build with "
                                     "telemetry.conf): polling 'cloop status' at 2 Hz instead.")
            else:
                self.tele_src.config(text=f"Streaming every {period} ms." if on else
                                     "Telemetry off.")
        self.run_bg(job, fin, what="Telemetry " + ("on" if on else "off"), quiet=True)

    def _poll_status(self):
        """Fallback telemetry when there is no stream."""
        if (self.board and self.tele_on.get() and not self.streaming and self.busy == 0):
            b = self.board
            self.run_bg(b.status, self._status_to_ui, quiet=True)
        elif (self.board and self.tele_on.get() and self.streaming and self.busy == 0
              and self._hs_configured()):
            # the stream has no hybrid columns: read them from 'cloop status' at 1 Hz
            self._hs_tick += 1
            if self._hs_tick % 2 == 0:
                self.run_bg(self.board.status, self._hs_to_ui, quiet=True)
        self.root.after(500, self._poll_status)

    def _hs_configured(self):
        e = self.entries.get("fb/hs_type")
        return bool(e and e.value != "none")

    def _hs_to_ui(self, st):
        self.hs_st = st
        self._show_hs()

    def _show_hs(self):
        st = self.hs_st
        v, u = self.ro["hs"]
        vs, us = self.ro["hs_speed"]
        if st.get("hs_type", "none") == "none":
            v.set("off")
            u.config(text="fb/hs_type none")
            vs.set("—")
            return
        w = st.get("hs_weight")
        v.set("—" if w is None else f"{w * 100:.0f} %")
        u.config(text=f"{st['hs_type']}: {st.get('hs_state', '?')}"
                 + ("" if st.get("hs_present", True) else " (not available)"))
        vs.set(fmt(st.get("hs_speed_rpm"), 1))

    def _status_to_ui(self, st):
        self._hs_to_ui(st)
        s = dict(st)
        s["t_ms"] = time.monotonic() * 1000
        if "speed_ref_rpm" not in s and "speed_rpm" in s:
            s["speed_ref_rpm"] = 0.0
        self._telemetry(s)
        self._show_telemetry()

    def _telemetry(self, st):
        st["host_t"] = time.monotonic()
        self.last = st
        self.last_time = st["host_t"]
        self.hist.append(st)

    def _show_telemetry(self):
        st = self.last
        fs = self._fs()
        unit = "rpm" if "speed_rpm" in st else "Hz el."
        spd = st.get("speed_rpm", st.get("speed_hz_el"))
        ref = st.get("speed_ref_rpm", st.get("speed_ref_hz_el"))

        def amps(x):
            return None if x is None or not fs else x * fs

        iq, iqr, idd = st.get("i_q"), st.get("i_q_ref"), st.get("i_d")
        set_ = lambda k, v, u=None: (self.ro[k][0].set(v), u and self.ro[k][1].config(text=u))
        set_("state", st.get("state", "?"))
        set_("speed", fmt(spd, 1), unit)
        set_("speed_ref", fmt(ref, 1) if ref else "—", unit)
        set_("speed_err", fmt(ref - spd, 1) if ref and spd is not None else "—", unit)
        a = "A" if fs else "fs"
        conv = amps if fs else (lambda x: x)
        set_("iq", fmt(conv(iq)), a)
        set_("iq_ref", fmt(conv(iqr)), a)
        set_("iq_err", fmt(conv(iqr - iq)) if iq is not None and iqr is not None else "—", a)
        id_ref = st.get("i_d_ref", self.i_d_sent if self.mode.get() == "torque" else 0.0)
        set_("id", fmt(conv(idd - id_ref)) if idd is not None else "—", a)
        set_("vbus", fmt(st.get("v_bus"), 2))
        set_("angle", fmt(st.get("angle"), 1))
        set_("vdq", f"{fmt(st.get('v_d'), 2)} / {fmt(st.get('v_q'), 2)}")
        self.ro["age"][0].set("0.0")
        self._plot(unit, conv, a)

    def _tick_age(self):
        if self.last_time:
            self.ro["age"][0].set(f"{time.monotonic() - self.last_time:.1f}")
        self.root.after(250, self._tick_age)

    def _plot(self, unit, conv, a):
        if not Figure or time.monotonic() - self._last_draw < 0.2 or not self.hist:
            return
        if self.nb.index("current") != 2:
            return
        self._last_draw = time.monotonic()
        now = time.monotonic()
        h = [s for s in self.hist if now - s["host_t"] <= HISTORY_S]
        t = [s["host_t"] - now for s in h]

        def col(k, f=lambda x: x):
            return [f(s[k]) if s.get(k) is not None else float("nan") for s in h]
        sk = "speed_rpm" if "speed_rpm" in self.last else "speed_hz_el"
        rk = "speed_ref_rpm" if sk == "speed_rpm" else "speed_ref_hz_el"
        self.ax1.clear()
        self.ax1.plot(t, col(sk), label="speed", color="#1f6fb4")
        self.ax1.plot(t, col(rk), label="ref", color="#e08020", ls="--")
        self.ax1.set_ylabel(unit)
        self.ax1.legend(loc="upper left", fontsize=8)
        self.ax1.grid(alpha=0.3)
        self.ax2.clear()
        self.ax2.plot(t, col("i_q", conv), label="i_q", color="#2a9d55")
        self.ax2.plot(t, col("i_q_ref", conv), label="i_q ref", color="#e08020", ls="--")
        self.ax2.plot(t, col("i_d", conv), label="i_d", color="#aa3355", lw=0.8)
        self.ax2.set_ylabel(a)
        self.ax2.set_xlabel("s")
        self.ax2.legend(loc="upper left", fontsize=8)
        self.ax2.grid(alpha=0.3)
        self.ax2.set_xlim(-HISTORY_S, 0)
        self.canvas.draw_idle()

    # ------------------------------------------------------------- console
    def _build_console(self, nb):
        f = ttk.Frame(nb, padding=6)
        nb.add(f, text="  Console  ")
        bar = ttk.Frame(f)
        bar.pack(fill="x", side="bottom", pady=(4, 0))
        ttk.Label(bar, text="Shell command").pack(side="left")
        self.manual = tk.StringVar()
        e = ttk.Entry(bar, textvariable=self.manual)
        e.pack(side="left", fill="x", expand=True, padx=4)
        e.bind("<Return>", lambda ev: self.send_manual())
        b = ttk.Button(bar, text="Send", command=self.send_manual)
        b.pack(side="left")
        self.need_conn.append(b)
        ttk.Button(bar, text="Clear", command=lambda: self.console.delete("1.0", "end")).pack(side="left", padx=4)
        self.console = tk.Text(f, font=("Consolas", 9), wrap="none")
        sb = ttk.Scrollbar(f, command=self.console.yview)
        self.console.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.console.pack(fill="both", expand=True)

    def send_manual(self):
        c = self.manual.get().strip()
        if not c or not self.board:
            return
        self.manual.set("")
        self.run_bg(lambda: self.board.cmd(c, check=False), what=c, quiet=True)

    # ------------------------------------------------------------- close
    def on_close(self):
        if self.link:
            try:
                self.link.command("cloop stop", timeout=1)
                self.link.command("cloop stream off", timeout=1)
            except Exception:  # noqa: BLE001
                pass
            self.link.close()
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--sim", action="store_true", help="simulated board (no hardware)")
    args = ap.parse_args()
    root = tk.Tk()
    app = App(root, sim=args.sim)
    app._tick_age()
    root.mainloop()


if __name__ == "__main__":
    main()

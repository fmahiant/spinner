# /// script
# requires-python = ">=3.9"
# dependencies = ["matplotlib"]
# ///
"""Summarise Spinner telemetry CSVs (cloop capture dump / cloop stream).

  uv run capture_report.py <file.csv> [more.csv ...] [--plot out.png]
                           [--from-ms T]

Capture (header t_us,...): currents, voltages, speed statistics; with
meas_angle, the loop angle error to the voltage (v_d) by mechanical angle;
with hs_angle/hs_weight (hybrid), observer - loop angle and the weight
transitions. Stream (header t_ms,state,...): speed / i_q statistics of the
rows in state "run" (after --from-ms).
"""
import argparse
import csv
import math
import statistics as st


def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


def stats(name, xs, fmt="%.3f"):
    if not xs:
        return
    print(f"  {name:<10} mean {fmt % st.mean(xs)}  std {fmt % st.pstdev(xs)}"
          f"  min {fmt % min(xs)}  max {fmt % max(xs)}")


def col(rows, key):
    return [float(r[key]) for r in rows] if rows and key in rows[0] else []


def report(path, t_from):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    if not rows:
        print(path, ": empty")
        return None
    capture = "t_us" in rows[0]
    if capture:
        t = [int(r["t_us"]) / 1000.0 for r in rows]
    else:
        t = [float(r["t_ms"]) for r in rows]
        t = [x - t[0] for x in t]
        rows = [r for r in rows if r.get("state", "run") == "run"]
        t = t[len(t) - len(rows):]
    keep = [i for i, x in enumerate(t) if x >= t_from]
    rows = [rows[i] for i in keep]
    t = [t[i] for i in keep]
    speed_key = next((k for k in rows[0] if k.startswith("speed")), None)

    print(f"{path}: {'capture' if capture else 'stream'}, {len(rows)} rows,"
          f" {t[0]:.1f}..{t[-1]:.1f} ms")
    for k in ["i_d", "i_q", "i_q_ref", "v_d", "v_q", "v_bus"]:
        stats(k, col(rows, k))
    if speed_key:
        stats(speed_key, col(rows, speed_key), "%.1f")

    vd, vq = col(rows, "v_d"), col(rows, "v_q")
    if vd and vq:
        sat = sum(1 for a, b in zip(vd, vq) if math.hypot(a, b) > 0.85)
        print(f"  voltage near the limit (|v| > 0.85 Vbus): "
              f"{100.0 * sat / len(vd):.0f} % of rows")

    hs = col(rows, "hs_angle")
    if hs:
        ang, w = col(rows, "angle"), col(rows, "hs_weight")
        err = [wrap180(h - a) for h, a in zip(hs, ang)]
        part = [e for e, x in zip(err, w) if x < 0.999]
        stats("obs-loop", part, "%.1f")
        ch = [i for i in range(1, len(w)) if w[i] != w[i - 1]]
        if ch and speed_key:
            sp = col(rows, speed_key)
            print(f"  weight {w[ch[0] - 1]:.2f} -> {w[ch[-1]]:.2f} from"
                  f" {t[ch[0]]:.0f} ms ({sp[ch[0]]:.0f}) to {t[ch[-1]]:.0f}"
                  f" ms ({sp[ch[-1]]:.0f})")
    meas = col(rows, "meas_angle")
    if meas and vd:
        print("  by mechanical angle (30 deg bins): v_d"
              + (", observer - loop (deg el.)" if hs else ""))
        bins = {}
        for i, m in enumerate(meas):
            bins.setdefault(int(m // 30) % 12, []).append(i)
        for b in sorted(bins):
            ix = bins[b]
            line = f"    {b * 30:3d}-{b * 30 + 30:3d}: v_d {st.mean(vd[i] for i in ix):6.2f}"
            if hs:
                line += f"  err {st.mean(wrap180(hs[i] - ang[i]) for i in ix):6.1f}"
            print(line + f"  (n={len(ix)})")
    return path, rows, t, speed_key


def plot(results, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(3, len(results), figsize=(6 * len(results), 8),
                           sharex="col", squeeze=False)
    for c, (path, rows, t, speed_key) in enumerate(results):
        a = ax[0][c]
        if speed_key:
            a.plot(t, col(rows, speed_key), label=speed_key)
        w = col(rows, "hs_weight")
        if w:
            a2 = a.twinx()
            a2.plot(t, [x * 100 for x in w], "g", label="hs weight %")
            a2.set_ylim(-5, 105)
            a2.set_ylabel("hs weight %")
        a.set_title(path.replace("\\", "/").split("/")[-1], fontsize=9)
        a.legend(loc="upper left", fontsize=8)
        hs = col(rows, "hs_angle")
        if hs:
            ax[1][c].plot(t, [wrap180(h - x) for h, x in
                              zip(hs, col(rows, "angle"))], "r", lw=0.8)
            ax[1][c].set_ylabel("observer - loop (deg el.)")
        elif col(rows, "meas_angle"):
            ax[1][c].plot(t, col(rows, "meas_angle"), lw=0.8)
            ax[1][c].set_ylabel("meas_angle (deg mech.)")
        for k, style in [("i_q", "-"), ("i_q_ref", "--"), ("i_d", "-"),
                         ("v_d", "-"), ("v_q", "-")]:
            if col(rows, k):
                ax[2][c].plot(t, col(rows, k), style, lw=0.8, label=k)
        ax[2][c].set_ylabel("fs / Vbus")
        ax[2][c].set_xlabel("ms")
        ax[2][c].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=90)
    print("plot:", out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--plot")
    ap.add_argument("--from-ms", type=float, default=-1e9)
    args = ap.parse_args()
    results = [r for r in (report(f, args.from_ms) for f in args.files) if r]
    if args.plot and results:
        plot(results, args.plot)


if __name__ == "__main__":
    main()

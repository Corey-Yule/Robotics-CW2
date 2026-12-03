"""
snn_analysis.py -- analysis and figures for the spiking T-maze controller (Task 3).

    python Task3_SNN/analysis/snn_analysis.py [--png]

Needs the logs written by supervisor_snn (SNN_MODE=evaluate, sweep, replay).
No Webots needed: the network is re-run from recorded sensor sequences.

  3.B  snn_traces.svg  sensors, spike raster, membrane potentials and wheel
                       speeds for one trial in each maze (1 ms resolution,
                       reproduced exactly from the recorded inputs)
  3.C  snn_sweep.svg   correct turns and memory activity vs membrane time
                       constant and sensor gain (one parameter at a time)
  3.D  snn_replay.svg  closed loop vs open-loop replay, intact and lesioned
       replay_summary.json   the numbers behind the replay comparison

The replay is an analysis, not a controller: the recorded sensor sequence is
fed to the network and its motor output is NOT allowed to change the input.
"""

import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TASK = os.path.dirname(HERE)
ROOT = os.path.dirname(TASK)
sys.path.insert(0, os.path.join(TASK, "controllers", "epuck_snn"))
sys.path.insert(0, os.path.join(ROOT, "report_figures"))
import snn_model as snn  # noqa: E402
from make_figures import (SVG, Frame, legend, ticks, to_png, BLUE, ORANGE, AQUA,  # noqa: E402
                          TEXT, TEXT2, GRID, AXIS)

RESULTS = os.path.join(TASK, "controllers", "supervisor_snn", "results")
LOGS = os.path.join(RESULTS, "logs")
FIGS = os.path.join(TASK, "figures")
DT = 0.032


# ---------------------------------------------------------------------------
def load_log(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    col = lambda k, t=float: np.array([t(r[k]) for r in rows])  # noqa: E731
    return {"t": col("t"),
            "ps": np.stack([col("ps%d" % i) for i in range(8)], axis=1),
            "gs": np.stack([col("gs%d" % i) for i in range(3)], axis=1),
            "left": col("left"), "right": col("right"),
            "v": np.stack([col("v_" + n) for n in snn.NAMES], axis=1),
            "spk": np.stack([col("spk_" + n, int) for n in snn.NAMES], axis=1)}


def replay(log, params=None, record_ms=False):
    """Feed a recorded sensor sequence to a fresh network (open loop)."""
    net = snn.LIFNetwork(params)
    out = {"left": [], "right": [], "spk": [], "v": [], "rate": [], "v_ms": [], "s_ms": []}
    for ps, gs in zip(log["ps"], log["gs"]):
        res = net.step(ps, gs, record_ms=record_ms)
        out["left"].append(res[0])
        out["right"].append(res[1])
        out["spk"].append(res[2])
        out["v"].append(res[3])
        out["rate"].append(net.rate.copy())
        if record_ms:
            out["v_ms"].append(res[4])
            out["s_ms"].append(res[5])
    for k in ("left", "right", "spk", "v", "rate"):
        out[k] = np.array(out[k])
    if record_ms:
        out["v_ms"] = np.concatenate(out["v_ms"])
        out["s_ms"] = np.concatenate(out["s_ms"])
    return out


def features(log):
    p, dark = zip(*(snn.encode(ps, gs) for ps, gs in zip(log["ps"], log["gs"])))
    p = np.array(p)
    return {"dark": np.array(dark), "front": np.maximum(p[:, 0], p[:, 7]),
            "side_diff": p[:, 2] - p[:, 5]}           # right side minus left side


def first(mask):
    idx = np.flatnonzero(mask)
    return int(idx[0]) if idx.size else None


# ---------------------------------------------------------------------------
# 3.B neural traces
# ---------------------------------------------------------------------------
RASTER = ["G", "FL", "FR", "SL", "SR", "J", "ML", "MR1", "MR2", "TL", "TR", "GO"]


def trace_column(svg, x0, log, rep, title, subtitle):
    f_ = features(log)
    t_ms = np.arange(rep["v_ms"].shape[0]) / 1000.0
    tmax = log["t"][-1]
    w = 500
    svg.text(x0, 70, title, 14, TEXT, weight="bold")
    svg.text(x0, 88, subtitle, 11, TEXT2)
    marker = np.flatnonzero(f_["dark"] > 0.5)
    junction = first(rep["spk"][:, snn.IDX["J"]] > 0)

    def shade(fr):
        if marker.size:
            a, b = log["t"][marker[0]], log["t"][marker[-1]]
            svg.rect(fr.X(a), fr.y0, fr.X(b) - fr.X(a), fr.h, "#222222", opacity=0.08)
        if junction is not None:
            svg.line(fr.X(log["t"][junction]), fr.y0, fr.X(log["t"][junction]), fr.y0 + fr.h, AXIS, 1, "4,3")

    # sensors
    fr = Frame(svg, x0, 105, w, 70, (0, tmax), (0, 1))
    shade(fr)
    fr.axes([], [0, 1], "", "")
    svg.polyline([(fr.X(a), fr.Y(b)) for a, b in zip(log["t"], f_["dark"])], TEXT, 1.5)
    svg.polyline([(fr.X(a), fr.Y(b)) for a, b in zip(log["t"], f_["front"])], ORANGE, 1.5)
    svg.text(x0 + w + 6, 125, "ground", 10, TEXT)
    svg.text(x0 + w + 6, 140, "front", 10, ORANGE)
    # raster
    y0, rh = 195, 13
    for k, name in enumerate(RASTER):
        y = y0 + k * rh
        svg.text(x0 - 6, y + 9, name, 10, TEXT2, "end")
        idx = snn.IDX[name]
        times = t_ms[rep["s_ms"][:, idx]]
        if len(times):
            path = " ".join("M%.1f,%.1fv%d" % (x0 + tt / tmax * w, y + 1, rh - 3) for tt in times)
            svg.add('<path d="%s" stroke="%s" stroke-width="0.6"/>' % (path, BLUE if name not in ("MR1", "MR2", "TR") else ORANGE))
    fr = Frame(svg, x0, y0, w, rh * len(RASTER), (0, tmax), (0, 1))
    shade(fr)
    # membrane potentials (memory, then decision)
    for row, names, colors in ((0, ("ML", "MR1"), (BLUE, ORANGE)), (1, ("TL", "TR"), (BLUE, ORANGE))):
        fr = Frame(svg, x0, 375 + row * 95, w, 70, (0, tmax), (-0.2, 1.2))
        shade(fr)
        fr.axes([], [0, 1], "", "")
        svg.line(fr.x0, fr.Y(1.0), fr.x0 + w, fr.Y(1.0), AXIS, 1, "2,3")
        for name, color in zip(names, colors):
            v = np.clip(rep["v_ms"][::4, snn.IDX[name]], -0.2, 1.2)    # inhibited V can dip far below
            svg.polyline([(fr.X(a), fr.Y(b)) for a, b in zip(t_ms[::4], v)], color, 0.8, 0.85)
        svg.text(x0 + w + 6, fr.y0 + 20, "V " + names[0], 10, BLUE)
        svg.text(x0 + w + 6, fr.y0 + 35, "V " + names[1], 10, ORANGE)
    # wheels
    fr = Frame(svg, x0, 575, w, 80, (0, tmax), (-3, 3))
    shade(fr)
    fr.axes(ticks(0, tmax, 6), [-3, 0, 3], "Time in trial (s)", "")
    svg.polyline([(fr.X(a), fr.Y(b)) for a, b in zip(log["t"], log["left"])], BLUE, 1.5)
    svg.polyline([(fr.X(a), fr.Y(b)) for a, b in zip(log["t"], log["right"])], ORANGE, 1.5)
    svg.text(x0 + w + 6, fr.y0 + 20, "left", 10, BLUE)
    svg.text(x0 + w + 6, fr.y0 + 35, "right", 10, ORANGE)


def fig_traces(png):
    paths = [os.path.join(LOGS, "eval_%s.csv" % m) for m in "AB"]
    if not all(os.path.exists(p) for p in paths):
        return None
    trials = {}
    if os.path.exists(os.path.join(RESULTS, "snn_trials.csv")):
        with open(os.path.join(RESULTS, "snn_trials.csv")) as f:
            for r in csv.DictReader(f):
                trials.setdefault(r["maze"], r)
    svg = SVG(1240, 750)
    svg.text(70, 30, "Spiking controller: sensors, spikes, membrane potentials and wheel commands",
             16, TEXT, weight="bold")
    svg.text(70, 50, "Shaded: ground sensors over the black marker.  Dashed: junction neuron J first fires. "
                     "Dotted: threshold.", 12, TEXT2)
    check = {}
    for k, maze in enumerate("AB"):
        log = load_log(paths[k])
        rep = replay(log, record_ms=True)
        check[maze] = int(np.sum(rep["spk"] != log["spk"]))
        r = trials.get(maze, {})
        sub = "%s -> reached %s zone at %s s, %s wall contacts" % (
            "no marker" if maze == "A" else "marker", r.get("arm_reached", "?"),
            r.get("time_to_zone_s", "?"), r.get("wall_contacts", "?"))
        trace_column(svg, 90 + k * 610, log, rep, "T-Maze %s" % maze, sub)
    legend(svg, 90, 738, [("left-turn side / ML / TL / left wheel", BLUE, "line"),
                          ("right-turn side / MR / TR / right wheel", ORANGE, "line")])
    out = os.path.join(FIGS, "snn_traces.svg")
    svg.save(out)
    if png:
        to_png(out)
    return check


# ---------------------------------------------------------------------------
# 3.C parameter sweep
# ---------------------------------------------------------------------------
def nanmean(x):
    x = [v for v in x if v == v]
    return sum(x) / len(x) if x else float("nan")


def fig_sweep(png):
    path = os.path.join(RESULTS, "sweep.csv")
    if not os.path.exists(path):
        return None
    with open(path) as f:
        rows = list(csv.DictReader(f))
    summary = {}
    svg = SVG(1000, 560)
    svg.text(70, 30, "Changing one parameter at a time (5 trials per maze per value)", 16, TEXT, weight="bold")
    labels = {"tau_m_ms": "Membrane time constant τm (ms)", "sensor_gain": "Sensor gain (× default)"}
    for col, param in enumerate(("tau_m_ms", "sensor_gain")):
        values = sorted(set(float(r["value"]) for r in rows if r["parameter"] == param))
        x0 = 80 + col * 470
        summary[param] = {}
        for v in values:
            sel = [r for r in rows if r["parameter"] == param and float(r["value"]) == v]
            entry = {}
            for m in "AB":
                s = [r for r in sel if r["maze"] == m]
                entry[m] = {"correct": sum(r["outcome"] == "SUCCESS" for r in s),
                            "wrong": sum(r["outcome"] == "WRONG_TURN" for r in s),
                            "timeout": sum(r["outcome"] == "TIMEOUT" for r in s),
                            "contacts": sum(int(r["wall_contacts"]) for r in s), "n": len(s),
                            "MR1_Hz": float(nanmean([float(r["late_stem_rate_MR1"]) for r in s])),
                            "ML_Hz": float(nanmean([float(r["late_stem_rate_ML"]) for r in s]))}
            summary[param][v] = entry
        pos = dict((v, i) for i, v in enumerate(values))
        # correct turns
        fr = Frame(svg, x0, 80, 380, 180, (-0.5, len(values) - 0.5), (0, 5))
        fr.axes([], [0, 1, 2, 3, 4, 5], "", "Correct (of 5)")
        svg.text(x0, 70, labels[param], 13, TEXT, weight="bold")
        for m, color, dx in (("A", BLUE, -0.12), ("B", ORANGE, 0.12)):
            pts = [(fr.X(pos[v] + dx), fr.Y(summary[param][v][m]["correct"])) for v in values]
            svg.polyline(pts, color, 1.5, 0.5)
            for (px, py), v in zip(pts, values):
                svg.add('<circle cx="%.1f" cy="%.1f" r="5" fill="%s" stroke="#ffffff" stroke-width="2"/>' % (px, py, color))
                e = summary[param][v][m]
                tag = ("%dW" % e["wrong"] if e["wrong"] else "") + (" %dT" % e["timeout"] if e["timeout"] else "")
                if tag:
                    svg.text(px, py + (16 if m == "B" else -9), tag.strip(), 9, TEXT2, "middle")
        # memory content in both mazes (A should stay silent, B should be high)
        fr = Frame(svg, x0, 320, 380, 150, (-0.5, len(values) - 0.5), (0, 350))
        fr.axes([], [0, 100, 200, 300], "", "MR1 rate (Hz)")
        for m, color, dx in (("A", BLUE, -0.06), ("B", ORANGE, 0.06)):
            seg = []
            for v in values + [None]:
                hz = summary[param][v][m]["MR1_Hz"] if v is not None else float("nan")
                if hz == hz:
                    seg.append((fr.X(pos[v] + dx), fr.Y(min(350, hz))))
                    continue
                if len(seg) > 1:
                    svg.polyline(seg, color, 2)
                for px, py in seg:
                    svg.add('<circle cx="%.1f" cy="%.1f" r="3.5" fill="%s"/>' % (px, py, color))
                seg = []
        for v in values:
            missing = [m for m in "AB" if summary[param][v][m]["MR1_Hz"] != summary[param][v][m]["MR1_Hz"]]
            if missing:
                svg.text(fr.X(pos[v]), fr.Y(75), "never got", 9, TEXT2, "middle")
                svg.text(fr.X(pos[v]), fr.Y(75) + 12, "there (%s)" % " ".join(missing), 9, TEXT2, "middle")
            svg.text(fr.X(pos[v]), fr.y0 + fr.h + 18, "%g" % v, 11, TEXT2, "middle")
            c = summary[param][v]["A"]["contacts"] + summary[param][v]["B"]["contacts"]
            svg.text(fr.X(pos[v]), fr.y0 + fr.h + 36, "%d contacts" % c, 9, TEXT2, "middle")
        svg.text(x0, 312, "Memory neuron MR1 in the 2nd half of the stem (A should be 0, B high)", 11, TEXT2)
    legend(svg, 80, 540, [("T-Maze A (no marker)", BLUE, "line"), ("T-Maze B (marker)", ORANGE, "line")])
    svg.text(560, 540, "W = wrong turns, T = timeouts (of 5)", 11, TEXT2)
    out = os.path.join(FIGS, "snn_sweep.svg")
    svg.save(out)
    if png:
        to_png(out)
    with open(os.path.join(RESULTS, "sweep_summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    return summary


def sweep_openloop():
    """Same recorded sensor sequence (intact closed-loop runs), each swept parameter
    value: what does the network do with identical input? Isolates the neural cause
    of each closed-loop failure in the sweep."""
    paths = dict((m, os.path.join(LOGS, "closed_%s.csv" % m)) for m in "AB")
    if not all(os.path.exists(p) for p in paths.values()):
        return None
    logs = dict((m, load_log(p)) for m, p in paths.items())
    mk = features(logs["B"])["dark"] > 0.5
    m0, m1 = logs["B"]["t"][np.flatnonzero(mk)[[0, -1]]]
    jB = first(logs["B"]["spk"][:, snn.IDX["J"]] > 0)
    jA = first(logs["A"]["spk"][:, snn.IDX["J"]] > 0)

    def hz(r, t, name, lo, hi):
        s_ = (t >= lo) & (t < hi)
        return float(r["spk"][s_, snn.IDX[name]].sum() / max(1, s_.sum()) / DT)

    out = []
    for param, values in (("tau_m_ms", [5, 10, 20, 40, 80]), ("sensor_gain", [0.25, 0.5, 1, 2, 4])):
        for v in values:
            row = {"parameter": param, "value": v}
            for m, jstep in (("A", jA), ("B", jB)):
                lg = logs[m]
                t = lg["t"]
                r = replay(lg, {param: float(v)})
                tj = t[jstep]
                row[m] = {
                    "forward_rad_s": float(np.mean((r["left"] + r["right"])[t < m0]) / 2),
                    "GO_Hz": hz(r, t, "GO", 0, m0),
                    "G_on_marker_Hz": hz(r, t, "G", m0, m1),
                    "MR1_on_marker_Hz": hz(r, t, "MR1", m0, m1),
                    "MR1_before_junction_Hz": hz(r, t, "MR1", tj - 2, tj),
                    "ML_before_junction_Hz": hz(r, t, "ML", tj - 2, tj),
                    "TL_TR_in_stem_Hz": hz(r, t, "TL", 0, tj - 0.5) + hz(r, t, "TR", 0, tj - 0.5),
                    "J_in_stem_Hz": hz(r, t, "J", 0, tj - 0.5),
                    "TR_minus_TL_at_junction_Hz": hz(r, t, "TR", tj, tj + 1.2) - hz(r, t, "TL", tj, tj + 1.2),
                }
            out.append(row)
    with open(os.path.join(RESULTS, "sweep_openloop.json"), "w") as f:
        json.dump({"marker_s": [float(m0), float(m1)], "junction_s": {"A": float(logs["A"]["t"][jA]),
                   "B": float(logs["B"]["t"][jB])}, "rows": out}, f, indent=2)
    return out


# ---------------------------------------------------------------------------
# 3.D replay
# ---------------------------------------------------------------------------
def replay_experiment(png):
    paths = dict((k, os.path.join(LOGS, k + ".csv")) for k in ("closed_B", "closed_B_lesion"))
    if not all(os.path.exists(p) for p in paths.values()):
        return None
    with open(os.path.join(LOGS, "closed_B_lesion_params.json")) as f:
        lesion_info = json.load(f)
    with open(os.path.join(LOGS, "closed_B_params.json")) as f:
        intact_info = json.load(f)
    lesion = lesion_info["params"]
    ci = load_log(paths["closed_B"])              # closed loop, intact
    cl = load_log(paths["closed_B_lesion"])       # closed loop, lesioned
    ri = replay(ci)                               # open loop, intact (same inputs as ci)
    rl = replay(ci, lesion)                       # open loop, lesioned, inputs of the INTACT run
    cl_rep = replay(cl, lesion)                   # reproduces cl exactly (for its rate traces)

    mr, tl, tr, j = (snn.IDX[n] for n in ("MR1", "TL", "TR", "J"))
    marker_end = int(np.flatnonzero(features(ci)["dark"] > 0.5)[-1])
    n = min(len(ci["t"]), len(cl["t"]))
    turn = lambda r: r["rate"][:, tr] - r["rate"][:, tl]  # noqa: E731
    summary = {
        "intact_replay_vs_closed": {
            "steps": len(ci["t"]),
            "spike_count_mismatches": int(np.sum(ri["spk"] != ci["spk"])),
            "max_wheel_difference_rad_s": float(max(np.max(np.abs(ri["left"] - ci["left"])),
                                                    np.max(np.abs(ri["right"] - ci["right"])))),
            "max_membrane_difference": float(np.max(np.abs(ri["v"] - ci["v"]))),
        },
        "lesion": lesion,
        "closed_intact_outcome": intact_info["arm_reached"],
        "closed_lesion_outcome": lesion_info["arm_reached"],
        "marker_end_s": float(ci["t"][marker_end]),
        "MR1_last_spike_after_marker_s": {
            "closed_intact": float(ci["t"][np.flatnonzero(ci["spk"][:, mr])[-1]]),
            "replay_lesion": float(ci["t"][np.flatnonzero(rl["spk"][:, mr])[-1]]),
            "closed_lesion": float(cl["t"][np.flatnonzero(cl["spk"][:, mr])[-1]]),
        },
        "junction_first_J_s": {
            "closed_intact": float(ci["t"][first(ci["spk"][:, j] > 0)]),
            "replay_lesion": float(ci["t"][first(rl["spk"][:, j] > 0)]),
            "closed_lesion": float(cl["t"][first(cl["spk"][:, j] > 0)]),
        },
        "turn_spikes_TL_TR": {
            "closed_intact": [int(ci["spk"][:, tl].sum()), int(ci["spk"][:, tr].sum())],
            "replay_lesion": [int(rl["spk"][:, tl].sum()), int(rl["spk"][:, tr].sum())],
            "closed_lesion": [int(cl["spk"][:, tl].sum()), int(cl["spk"][:, tr].sum())],
        },
        # Same input, different network: when does the lesion first reach the wheels?
        "replay_lesion_motor_first_differs_from_intact_replay_s":
            float(ci["t"][first((np.abs(rl["left"] - ri["left"]) > 1e-6) | (np.abs(rl["right"] - ri["right"]) > 1e-6))]),
        # Two closed-loop runs never share an input sequence (sensor noise, then the
        # robot's own actions), so their differences cannot be pinned on the network.
        "closed_runs_max_raw_proximity_difference_before_marker_end":
            float(np.max(np.abs(cl["ps"][:marker_end + 1] - ci["ps"][:marker_end + 1]))),
        "closed_runs_max_wheel_difference_before_junction_rad_s":
            float(np.max(np.abs(np.stack([cl["left"][:n] - ci["left"][:n], cl["right"][:n] - ci["right"][:n]])[:, :first(ci["spk"][:, j] > 0)]))),
        "closed_runs_steps_to_zone": [len(ci["t"]), len(cl["t"])],
    }
    with open(os.path.join(RESULTS, "replay_summary.json"), "w") as f:
        json.dump(summary, f, indent=2)

    # figure
    tmax = max(ci["t"][-1], cl["t"][-1])
    svg = SVG(900, 720)
    svg.text(70, 30, "Breaking the loop: closed-loop runs vs open-loop replay (T-Maze B)", 16, TEXT, weight="bold")
    svg.text(70, 50, "Replay = the intact run's recorded sensor sequence fed to the network; "
                     "its motor output cannot change that input.", 12, TEXT2)
    series = [("Closed loop, intact (= intact replay)", ci, ri, BLUE, None),
              ("Open-loop replay, lesioned (w_MM = 0)", ci, rl, ORANGE, "6,4"),
              ("Closed loop, lesioned (w_MM = 0)", cl, cl_rep, AQUA, None)]
    panels = [("Input: right − left side proximity", lambda lg, rp: features(lg)["side_diff"], (-1, 1)),
              ("Memory: MR1 rate (Hz)", lambda lg, rp: rp["rate"][:, mr], (0, 250)),
              ("Decision: TR − TL rate (Hz)", lambda lg, rp: turn(rp), (-80, 80)),
              ("Motor: left − right wheel (rad/s)", lambda lg, rp: rp["left"] - rp["right"], (-6, 6))]
    for k, (title, fn, yr) in enumerate(panels):
        fr = Frame(svg, 90, 85 + k * 145, 700, 105, (0, tmax), yr)
        fr.axes(ticks(0, tmax, 8) if k == 3 else [], [yr[0], 0, yr[1]], "Time in trial (s)" if k == 3 else "", "")
        svg.text(90, 80 + k * 145, title, 12, TEXT, weight="bold")
        svg.rect(fr.X(ci["t"][0]), fr.y0, fr.X(ci["t"][marker_end]) - fr.X(ci["t"][0]), fr.h, "#ffffff", opacity=0)
        for name, lg, rp, color, dash in series:
            svg.polyline([(fr.X(a), fr.Y(max(yr[0], min(yr[1], b)))) for a, b in zip(lg["t"], fn(lg, rp))],
                         color, 1.6, 0.9, dash)
    legend(svg, 90, 705, [(s[0], s[3], "dash" if s[4] else "line") for s in series])
    out = os.path.join(FIGS, "snn_replay.svg")
    svg.save(out)
    if png:
        to_png(out)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--png", action="store_true")
    args = ap.parse_args()
    os.makedirs(FIGS, exist_ok=True)
    check = fig_traces(args.png)
    if check is not None:
        print("3.B traces: replay reproduces the logged spikes exactly? mismatches per maze:", check)
    sweep = fig_sweep(args.png)
    if sweep is not None:
        for param, vals in sweep.items():
            for v, e in vals.items():
                print("3.C %-11s %-5g A %d/5 (W%d T%d)  B %d/5 (W%d T%d)  B late-stem MR1 %5.0f Hz  contacts %d"
                      % (param, v, e["A"]["correct"], e["A"]["wrong"], e["A"]["timeout"], e["B"]["correct"],
                         e["B"]["wrong"], e["B"]["timeout"], e["B"]["MR1_Hz"], e["A"]["contacts"] + e["B"]["contacts"]))
    ol = sweep_openloop()
    if ol is not None:
        print("3.C open loop (same recorded input):  fwd  GO  G@mk MR1@mk MR1@J ML@J TLTR J  TR-TL@J")
        for r in ol:
            for m in "AB":
                e = r[m]
                print("  %-11s %-5g %s %5.2f %4.0f %4.0f %5.0f %5.0f %4.0f %4.0f %4.1f %6.1f" % (
                    r["parameter"], r["value"], m, e["forward_rad_s"], e["GO_Hz"], e["G_on_marker_Hz"],
                    e["MR1_on_marker_Hz"], e["MR1_before_junction_Hz"], e["ML_before_junction_Hz"],
                    e["TL_TR_in_stem_Hz"], e["J_in_stem_Hz"], e["TR_minus_TL_at_junction_Hz"]))
    rep = replay_experiment(args.png)
    if rep is not None:
        print("3.D", json.dumps(rep, indent=2))


if __name__ == "__main__":
    main()

"""
compare.py -- side-by-side comparison of the three controllers (BBR, ER, SNN),
nominal start and the shared start-pose perturbation (TM_PERTURB=start).

    python report_figures/compare.py --png

Reads each task's results/*_trials[_perturbed].csv and writes into report_figures/:
  comparison.csv / comparison.md   one row per controller x condition x maze
  comparison_stats.json            success rates with 95% Wilson intervals; paired sign
                                   tests between controllers on the shared perturbed starts
  robustness.svg                   success nominal vs perturbed, and the outcome of
                                   every perturbed start (offset x heading grid)
  trajectories_perturbed.svg       top-down paths of all perturbed trials
Standard library only; not part of the controllers.
"""

import argparse
import csv
import os
import statistics as st

from make_figures import (AXIS, AQUA, BBR_CTRL, BLUE, ER_CTRL, GRID, HERE, ORANGE, SNN_CTRL, SVG, TEXT,
                          TEXT2, legend, maze_panel, read_csv, to_png)

CONTROLLERS = [("BBR", os.path.join(BBR_CTRL, "supervisor_bbr", "results"), "bbr"),
               ("ER", os.path.join(ER_CTRL, "supervisor_er", "results"), "er"),
               ("SNN", os.path.join(SNN_CTRL, "supervisor_snn", "results"), "snn")]
CONDITIONS = [("nominal", ""), ("perturbed", "_perturbed")]
WRONG, TIMEOUT = "#d64550", "#a0a0a0"
OFFSETS = [-8.0, -4.0, 0.0, 4.0, 8.0]
HEADINGS = [15.0, 5.0, -5.0, -15.0]          # rows, top = turned most to the left


def mean_sd(values, fmt):
    if not values:
        return "–"
    if len(values) == 1:
        return fmt % values[0]
    return (fmt + " ± " + fmt) % (st.mean(values), st.stdev(values))


def summarise(rows):
    ok = [r for r in rows if r["outcome"] == "SUCCESS"]
    reached = [r for r in rows if r["time_to_zone_s"]]
    return {
        "n": len(rows),
        "success": len(ok),
        "wrong": sum(r["outcome"] == "WRONG_TURN" for r in rows),
        "timeout": sum(r["outcome"] == "TIMEOUT" for r in rows),
        "contacts": sum(int(r["wall_contacts"]) for r in rows),
        "trials_with_contact": sum(int(r["wall_contacts"]) > 0 for r in rows),
        "time": [float(r["time_to_zone_s"]) for r in reached],
        "path": [float(r["path_length_m"]) for r in reached],
        "effort": [float(r["wheel_effort_rad"]) for r in reached],
        "clearance": [float(r["min_clearance_mm"]) for r in rows],
    }


def load():
    data = {}
    for name, folder, prefix in CONTROLLERS:
        for cond, suffix in CONDITIONS:
            path = os.path.join(folder, "%s_trials%s.csv" % (prefix, suffix))
            if os.path.exists(path):
                rows = read_csv(path)
                data[(name, cond)] = dict((m, [r for r in rows if r["maze"] == m]) for m in "AB")
    return data


def write_tables(data):
    header = ["controller", "condition", "maze", "trials", "success", "wrong_turn", "timeout",
              "wall_contacts", "trials_with_contact", "time_to_zone_s", "path_length_m",
              "wheel_effort_rad", "min_clearance_mm_mean", "min_clearance_mm_worst"]
    lines = ["| Controller | Start | Maze | Success | Wrong turn | Timeout | Wall contacts (trials) | "
             "Time to zone (s) | Path (m) | Wheel effort (rad) | Min clearance (mm), mean / worst |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    with open(os.path.join(HERE, "comparison.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for (name, cond), mazes in data.items():
            for m in "AB":
                s = summarise(mazes[m])
                if not s["n"]:
                    continue
                w.writerow([name, cond, m, s["n"], s["success"], s["wrong"], s["timeout"], s["contacts"],
                            s["trials_with_contact"], mean_sd(s["time"], "%.2f"), mean_sd(s["path"], "%.3f"),
                            mean_sd(s["effort"], "%.1f"), "%.1f" % st.mean(s["clearance"]),
                            "%.1f" % min(s["clearance"])])
                lines.append("| %s | %s | %s | %d/%d (%d%%) | %d | %d | %d (%d) | %s | %s | %s | %.1f / %.1f |" % (
                    name, cond, m, s["success"], s["n"], round(100 * s["success"] / s["n"]), s["wrong"],
                    s["timeout"], s["contacts"], s["trials_with_contact"], mean_sd(s["time"], "%.2f"),
                    mean_sd(s["path"], "%.3f"), mean_sd(s["effort"], "%.1f"), st.mean(s["clearance"]),
                    min(s["clearance"])))
    with open(os.path.join(HERE, "comparison.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n\nTime, path and effort: trials that reached a zone (mean ± s.d.).\n")
    return lines


def fig_robustness(data, path):
    names = [n for n, _, _ in CONTROLLERS if (n, "perturbed") in data]
    if not names:
        return False
    svg = SVG(1100, 640)
    svg.text(40, 30, "Robustness to a shifted and rotated start (same 20 starts per maze for every controller)",
             16, TEXT, weight="bold")
    reps = max(len(data[(n, "perturbed")]["A"]) for n in names) // 20
    svg.text(40, 50, "Start offset −8…+8 mm sideways × heading −15…+15° (+ = turned left), each start run %d× "
                     "(one stripe per run); nominal = the standard start, 20 trials per maze." % reps, 12, TEXT2)
    # (1) success rate, nominal vs perturbed, per controller and maze
    x0, y0, h, bw = 70, 100, 170, 26
    svg.text(40, 85, "Correct turns (%)", 13, TEXT, weight="bold")
    for v in (0, 50, 100):
        y = y0 + h - h * v / 100
        svg.line(x0, y, x0 + 330, y, GRID)
        svg.text(x0 - 8, y + 4, "%d" % v, 11, TEXT2, "end")
    for k, name in enumerate(names):
        gx = x0 + 15 + k * 110
        for j, (m, color) in enumerate((("A", BLUE), ("B", ORANGE))):
            for i, cond in enumerate(("nominal", "perturbed")):
                rows = data.get((name, cond), {}).get(m, [])
                if not rows:
                    continue
                pct = 100.0 * sum(r["outcome"] == "SUCCESS" for r in rows) / len(rows)
                bx = gx + j * 2 * (bw + 1) + i * (bw + 1)
                svg.rect(bx, y0 + h - h * pct / 100, bw, h * pct / 100, color, opacity=1.0 if i == 0 else 0.45)
                svg.text(bx + bw / 2, y0 + h - h * pct / 100 - 4, "%d" % round(pct), 9, TEXT2, "middle")
        svg.text(gx + 2 * bw + 2, y0 + h + 18, name, 12, TEXT, "middle", weight="bold")
    svg.line(x0, y0 + h, x0 + 330, y0 + h, AXIS)
    legend(svg, 40, y0 + h + 48, [("Maze A, nominal", BLUE, "line"), ("Maze B, nominal", ORANGE, "line")])
    svg.text(40, y0 + h + 70, "Paler bar = same maze, perturbed start", 11, TEXT2)

    # (2) per-start outcome grids
    gx0, gy0, cw, ch = 470, 100, 30, 26
    svg.text(gx0, 85, "Outcome of every perturbed start", 13, TEXT, weight="bold")
    for k, name in enumerate(names):
        for j, m in enumerate("AB"):
            ox = gx0 + j * 290
            oy = gy0 + k * 170
            rows = data[(name, "perturbed")][m]
            cell = {}
            for r in rows:
                cell.setdefault((float(r["start_dx_mm"]), float(r["start_heading_deg"])), []).append(r)
            svg.text(ox, oy + 10, "%s — Maze %s" % (name, m), 12, TEXT, weight="bold")
            for a, dh in enumerate(HEADINGS):
                svg.text(ox + 52, oy + 22 + a * ch + 17, "%+g°" % dh, 10, TEXT2, "end")
                for b, dx in enumerate(OFFSETS):
                    reps = cell.get((dx, dh), [])
                    cx, cy = ox + 58 + b * cw, oy + 22 + a * ch
                    if not reps:
                        svg.rect(cx, cy, cw - 3, ch - 3, "#ffffff", stroke=GRID)
                        continue
                    sw = (cw - 3) / len(reps)            # one stripe per repeat of this start
                    for i, r in enumerate(sorted(reps, key=lambda r: r["outcome"] != "SUCCESS")):
                        color = {"SUCCESS": AQUA, "WRONG_TURN": WRONG}.get(r["outcome"], TIMEOUT)
                        svg.rect(cx + i * sw, cy, sw - (1 if i < len(reps) - 1 else 0), ch - 3, color)
                    if any(int(r["wall_contacts"]) for r in reps):
                        svg.add('<circle cx="%.1f" cy="%.1f" r="3.5" fill="#ffffff"/>' % (cx + (cw - 3) / 2, cy + (ch - 3) / 2))
            if k == len(names) - 1:
                for b, dx in enumerate(OFFSETS):
                    svg.text(ox + 58 + b * cw + 13, oy + 22 + 4 * ch + 14, "%+g" % dx, 10, TEXT2, "middle")
                svg.text(ox + 58 + 2.5 * cw, oy + 22 + 4 * ch + 30, "start offset (mm, + = right)", 10, TEXT2, "middle")
    legend(svg, 40, 385, [("correct arm", AQUA, "line"), ("wrong arm", WRONG, "line"),
                          ("timeout", TIMEOUT, "line")])
    if any(int(r["wall_contacts"]) for n in names for m in "AB" for r in data[(n, "perturbed")][m]):
        svg.text(40, 407, "White dot = at least one wall contact", 11, TEXT2)
    else:
        svg.text(40, 407, "No perturbed trial touched a wall.", 11, TEXT2)
    svg.save(path)
    return True


def fig_perturbed_paths(path):
    """Top-down paths of the perturbed trials; wrong turns drawn in red on top."""
    panels = []
    for name, folder, prefix in CONTROLLERS:
        tp = os.path.join(folder, "%s_trajectories_perturbed.csv" % prefix)
        rp = os.path.join(folder, "%s_trials_perturbed.csv" % prefix)
        if not (os.path.exists(tp) and os.path.exists(rp)):
            continue
        outcome = dict((r["trial"], r["outcome"]) for r in read_csv(rp))
        trials = {}
        for r in read_csv(tp):
            trials.setdefault((r["trial"], r["maze"]), []).append((float(r["x"]), float(r["z"])))
        ok = [(pts, BLUE if m == "A" else ORANGE) for (t, m), pts in trials.items() if outcome[t] == "SUCCESS"]
        bad = [(pts, WRONG) for (t, m), pts in trials.items() if outcome[t] != "SUCCESS"]
        panels.append(("%s (%d wrong)" % (name, len(bad)), ok + bad))
    if not panels:
        return False
    size = 330
    svg = SVG(40 + (size + 50) * len(panels), size + 130)
    svg.text(30, 28, "Robot paths from the 20 perturbed starts per maze (robot centre, top-down)", 16, TEXT,
             weight="bold")
    for k, (title, trajs) in enumerate(panels):
        maze_panel(svg, 30 + k * (size + 50), 70, size, title, trajs)
    legend(svg, 30, size + 115, [("Maze A, correct (left)", BLUE, "line"), ("Maze B, correct (right)", ORANGE, "line"),
                                 ("wrong arm (either maze)", WRONG, "line")])
    svg.save(path)
    return True


def wilson(k, n, z=1.96):
    """95% Wilson score interval for k successes out of n (percent)."""
    if not n:
        return (float("nan"), float("nan"))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * ((p * (1 - p) / n + z * z / (4 * n * n)) ** 0.5) / d
    return (100 * max(0.0, c - h), 100 * min(1.0, c + h))


def paired_tests(data):
    """Exact two-sided sign test on discordant starts (each controller faced the same starts):
    per start, the success fraction over its repeats is compared between two controllers."""
    from math import comb
    names = [n for n, _, _ in CONTROLLERS if (n, "perturbed") in data]
    per_start = {}
    for n in names:
        d = {}
        for m in "AB":
            for r in data[(n, "perturbed")][m]:
                key = (m, float(r["start_dx_mm"]), float(r["start_heading_deg"]))
                d.setdefault(key, []).append(r["outcome"] == "SUCCESS")
        per_start[n] = dict((k, sum(v) / len(v)) for k, v in d.items())
    out = {}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            keys = set(per_start[a]) & set(per_start[b])
            a_better = sum(per_start[a][k] > per_start[b][k] for k in keys)
            b_better = sum(per_start[b][k] > per_start[a][k] for k in keys)
            n = a_better + b_better
            p = min(1.0, 2 * sum(comb(n, j) for j in range(min(a_better, b_better) + 1)) / 2 ** n) if n else 1.0
            out["%s_vs_%s" % (a, b)] = {"starts": len(keys), "%s_better" % a: a_better,
                                         "%s_better" % b: b_better, "p_two_sided": p}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--png", action="store_true")
    args = ap.parse_args()
    data = load()
    for line in write_tables(data):
        print(line)
    import json
    stats = {"success_95ci_percent": {}, "paired_sign_tests": paired_tests(data)}
    for (name, cond), mazes in data.items():
        rows = mazes["A"] + mazes["B"]
        for label, rs in (("A", mazes["A"]), ("B", mazes["B"]), ("both", rows)):
            k = sum(r["outcome"] == "SUCCESS" for r in rs)
            stats["success_95ci_percent"]["%s %s %s" % (name, cond, label)] = {
                "success": k, "n": len(rs), "percent": round(100.0 * k / len(rs), 1) if rs else None,
                "ci95": [round(v, 1) for v in wilson(k, len(rs))]}
    with open(os.path.join(HERE, "comparison_stats.json"), "w") as f:
        json.dump(stats, f, indent=2)
    print(json.dumps(stats["paired_sign_tests"], indent=2))
    made = []
    if fig_robustness(data, os.path.join(HERE, "robustness.svg")):
        made.append(os.path.join(HERE, "robustness.svg"))
    out = os.path.join(HERE, "trajectories_perturbed.svg")
    if fig_perturbed_paths(out):
        made.append(out)
    if args.png:
        for m in made:
            to_png(m)


if __name__ == "__main__":
    main()

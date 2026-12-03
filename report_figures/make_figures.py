"""
make_figures.py -- poster/report figures as SVG, from the result CSVs (standard library only).

    python report_figures/make_figures.py            # all figures that have data
    python report_figures/make_figures.py --run run1 # choose the ER evolution run

Writes task figures into each task's figures/ folder and cross-task ones into report_figures/:
  er_fitness.svg       best / mean fitness per generation with IQR and min-max bands
  er_outcomes.svg      individuals succeeding in Maze A, Maze B and both, per generation
  trajectories.svg     top-down robot paths, BBR vs ER vs SNN, Maze A vs Maze B (all trials)
  er_hidden.svg        evolved hidden-unit activity over time, Maze A vs Maze B
With --png, each SVG is also rendered to PNG using Microsoft Edge / Chrome (headless).
Not part of the controllers, so it is not bound by the coursework library list.
"""

import argparse
import csv
import os
import shutil
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BBR_CTRL = os.path.join(ROOT, "Task1_BBR", "controllers")
ER_CTRL = os.path.join(ROOT, "Task2_ER", "controllers")
ER_FIG = os.path.join(ROOT, "Task2_ER", "figures")
SNN_CTRL = os.path.join(ROOT, "Task3_SNN", "controllers")

# Palette: first three validated categorical slots + neutral inks.
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
TEXT, TEXT2, GRID, AXIS = "#191919", "#666666", "#e6e6e6", "#999999"
FONT = "Arial, Helvetica, sans-serif"

# Wall boxes (x, z, size_x, size_z) of the supplied world, for the maze map.
WALLS = [(-0.002842, -0.432401, 0.9, 0.03), (-0.002842, -0.242401, 0.9, 0.06),
         (-0.432842, -0.002401, 0.03, 0.9), (0.437158, -0.002401, 0.03, 0.9),
         (0.087, 0.181, 0.05, 0.5), (-0.07, 0.173, 0.05, 0.5),
         (-0.002842, 0.437599, 0.9, 0.03), (-0.244, -0.082401, 0.4, 0.05),
         (0.261, -0.082401, 0.4, 0.05)]
MARKER = (0.01, 0.193, 0.11, 0.08)


class SVG:
    def __init__(self, w, h):
        self.w, self.h, self.parts = w, h, []

    def add(self, s):
        self.parts.append(s)

    def text(self, x, y, s, size=12, color=TEXT, anchor="start", weight="normal", rotate=None):
        tr = ' transform="rotate(%d %.1f %.1f)"' % (rotate, x, y) if rotate else ""
        self.add('<text x="%.1f" y="%.1f" font-size="%d" fill="%s" text-anchor="%s" '
                 'font-weight="%s"%s>%s</text>' % (x, y, size, color, anchor, weight, tr, s))

    def line(self, x1, y1, x2, y2, color=GRID, width=1, dash=None):
        d = ' stroke-dasharray="%s"' % dash if dash else ""
        self.add('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="%s"%s/>'
                 % (x1, y1, x2, y2, color, width, d))

    def polyline(self, pts, color, width=2, opacity=1.0, dash=None):
        if len(pts) < 2:
            return
        d = ' stroke-dasharray="%s"' % dash if dash else ""
        self.add('<polyline points="%s" fill="none" stroke="%s" stroke-width="%s" '
                 'stroke-opacity="%.2f" stroke-linejoin="round" stroke-linecap="round"%s/>'
                 % (" ".join("%.1f,%.1f" % p for p in pts), color, width, opacity, d))

    def polygon(self, pts, fill, opacity):
        self.add('<polygon points="%s" fill="%s" fill-opacity="%.2f" stroke="none"/>'
                 % (" ".join("%.1f,%.1f" % p for p in pts), fill, opacity))

    def rect(self, x, y, w, h, fill, stroke="none", opacity=1.0, rx=0):
        self.add('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%s" fill="%s" '
                 'fill-opacity="%.2f" stroke="%s"/>' % (x, y, w, h, rx, fill, opacity, stroke))

    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            f.write('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
                    'font-family="%s">\n<rect width="100%%" height="100%%" fill="#ffffff"/>\n'
                    % (self.w, self.h, self.w, self.h, FONT))
            f.write("\n".join(self.parts))
            f.write("\n</svg>\n")
        print("wrote", os.path.relpath(path, ROOT))


class Frame:
    """A plot area with linear x/y scales, recessive grid and axis labels."""

    def __init__(self, svg, x0, y0, w, h, xr, yr):
        self.svg, self.x0, self.y0, self.w, self.h, self.xr, self.yr = svg, x0, y0, w, h, xr, yr

    def X(self, v):
        return self.x0 + (v - self.xr[0]) / (self.xr[1] - self.xr[0]) * self.w

    def Y(self, v):
        return self.y0 + self.h - (v - self.yr[0]) / (self.yr[1] - self.yr[0]) * self.h

    def axes(self, xticks, yticks, xlabel, ylabel, yfmt="%g"):
        s = self.svg
        for v in yticks:
            s.line(self.x0, self.Y(v), self.x0 + self.w, self.Y(v), GRID)
            s.text(self.x0 - 8, self.Y(v) + 4, yfmt % v, 11, TEXT2, "end")
        for v in xticks:
            s.text(self.X(v), self.y0 + self.h + 18, "%g" % v, 11, TEXT2, "middle")
        s.line(self.x0, self.y0 + self.h, self.x0 + self.w, self.y0 + self.h, AXIS)
        s.text(self.x0 + self.w / 2, self.y0 + self.h + 40, xlabel, 12, TEXT2, "middle")
        s.text(self.x0 - 48, self.y0 + self.h / 2, ylabel, 12, TEXT2, "middle", rotate=-90)


def legend(svg, x, y, items):
    """items: (label, color, kind) with kind 'line', 'band' or 'dash'."""
    for label, color, kind in items:
        if kind == "band":
            svg.rect(x, y - 9, 22, 12, color, opacity=0.25)
        elif kind == "dash":
            svg.line(x, y - 3, x + 22, y - 3, color, 1.5, "5,4")
        else:
            svg.line(x, y - 3, x + 22, y - 3, color, 2.5)
        svg.text(x + 28, y + 1, label, 12, TEXT)
        x += 40 + 7 * len(label)


def ticks(lo, hi, n=6):
    span = hi - lo
    step = 10 ** int(("%e" % (span / n)).split("e")[1])
    for m in (1, 2, 5, 10):
        if span / (step * m) <= n:
            step *= m
            break
    v = step * int(lo / step)
    out = []
    while v <= hi + 1e-9:
        if v >= lo - 1e-9:
            out.append(round(v, 6))
        v += step
    return out


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------------------
def fig_fitness(gens, path):
    g = [int(r["generation"]) for r in gens]
    col = lambda k: [float(r[k]) for r in gens]  # noqa: E731
    best, mean, lo, q1, q3 = col("best"), col("mean"), col("min"), col("q1"), col("q3")
    hi = best                                   # the population maximum is the best individual
    svg = SVG(820, 470)
    svg.text(70, 30, "ER fitness over evolution (population %d)" % gens[0]["pop"], 16, TEXT, weight="bold")
    svg.text(70, 50, "Each generation: every genome evaluated once in T-Maze A and once in T-Maze B",
             12, TEXT2)
    ymin = min(-1.0, min(lo)) - 0.1
    f = Frame(svg, 70, 90, 660, 300, (0, max(g) if max(g) > 0 else 1), (ymin, 4.2))
    f.axes(ticks(0, max(g) or 1, 8), ticks(-1, 4, 5), "Generation", "Fitness (mean trial score)")
    svg.polygon([(f.X(a), f.Y(b)) for a, b in zip(g, hi)] + [(f.X(a), f.Y(b)) for a, b in zip(g[::-1], lo[::-1])],
                "#999999", 0.15)
    svg.polygon([(f.X(a), f.Y(b)) for a, b in zip(g, q3)] + [(f.X(a), f.Y(b)) for a, b in zip(g[::-1], q1[::-1])],
                ORANGE, 0.25)
    for yref, lab in ((3.9, "≈ perfect in both mazes"), (1.7, "≈ always turning the same way")):
        svg.line(f.x0, f.Y(yref), f.x0 + f.w, f.Y(yref), AXIS, 1, "5,4")
        svg.text(f.x0 + 6, f.Y(yref) - 5, lab, 11, TEXT2)
    svg.polyline([(f.X(a), f.Y(b)) for a, b in zip(g, mean)], ORANGE, 2)
    svg.polyline([(f.X(a), f.Y(b)) for a, b in zip(g, best)], BLUE, 2)
    svg.text(f.X(g[-1]) + 6, f.Y(best[-1]) + 4, "Best", 12, TEXT, weight="bold")
    svg.text(f.X(g[-1]) + 6, f.Y(mean[-1]) + 4, "Mean", 12, TEXT, weight="bold")
    legend(svg, 70, 455, [("Best", BLUE, "line"), ("Mean", ORANGE, "line"),
                          ("Interquartile range", ORANGE, "band"), ("Min–max", "#999999", "band")])
    svg.save(path)


def fig_outcomes(gens, pop, path):
    g = [int(r["generation"]) for r in gens]
    a = [int(r["success_A"]) for r in gens]
    b = [int(r["success_B"]) for r in gens]
    both = [int(r["n_solved"]) for r in gens]
    svg = SVG(820, 440)
    svg.text(70, 30, "Individuals reaching the correct reward zone, per generation", 16, TEXT, weight="bold")
    svg.text(70, 50, "Out of %d genomes; 'both' = correct in Maze A and Maze B (uses the cue)" % pop, 12, TEXT2)
    f = Frame(svg, 70, 80, 660, 280, (0, max(g) or 1), (0, pop))
    f.axes(ticks(0, max(g) or 1, 8), ticks(0, pop, 4), "Generation", "Individuals")
    for series, color, name in ((a, BLUE, "Maze A"), (b, ORANGE, "Maze B"), (both, AQUA, "Both")):
        svg.polyline([(f.X(x), f.Y(y)) for x, y in zip(g, series)], color, 2)
        svg.text(f.X(g[-1]) + 6, f.Y(series[-1]) + 4, name, 12, TEXT, weight="bold")
    legend(svg, 70, 425, [("Maze A correct", BLUE, "line"), ("Maze B correct", ORANGE, "line"),
                          ("Both correct", AQUA, "line")])
    svg.save(path)


def fig_seeds(runs, path):
    """Best (solid) and mean (dashed) fitness per generation for several independent runs."""
    colors = [BLUE, ORANGE, AQUA]
    gmax = max(int(r[-1]["generation"]) for _, r in runs) or 1
    svg = SVG(820, 450)
    svg.text(70, 30, "ER fitness across independent runs (different random seeds)", 16, TEXT, weight="bold")
    svg.text(70, 50, "Solid: best genome of the generation. Dashed: population mean. "
                     "Runs stop once solved cleanly.", 12, TEXT2)
    f = Frame(svg, 70, 80, 660, 290, (0, gmax), (-1.2, 4.2))
    f.axes(ticks(0, gmax, 8), ticks(-1, 4, 5), "Generation", "Fitness (mean trial score)")
    svg.line(f.x0, f.Y(3.9), f.x0 + f.w, f.Y(3.9), AXIS, 1, "5,4")
    svg.text(f.x0 + 6, f.Y(3.9) - 5, "≈ perfect in both mazes", 11, TEXT2)
    items = []
    for (name, gens), color in zip(runs, colors):
        g = [int(r["generation"]) for r in gens]
        svg.polyline([(f.X(a), f.Y(float(r["mean"]))) for a, r in zip(g, gens)], color, 1.5, dash="5,4")
        svg.polyline([(f.X(a), f.Y(float(r["best"]))) for a, r in zip(g, gens)], color, 2)
        svg.text(f.X(g[-1]) + 6, f.Y(float(gens[-1]["best"])) + 4, name, 12, TEXT, weight="bold")
        items.append((name, color, "line"))
    legend(svg, 70, 430, items + [("mean (dashed)", AXIS, "dash")])
    svg.save(path)


def maze_panel(svg, x0, y0, size, title, trajs):
    """Top-down maze (world x right, start at the bottom) with trajectories."""
    s = size / 0.9
    X = lambda x: x0 + (x + 0.45) * s  # noqa: E731
    Y = lambda z: y0 + (z + 0.45) * s  # noqa: E731
    svg.text(x0, y0 - 10, title, 14, TEXT, weight="bold")
    svg.rect(x0, y0, size, size, "#fafafa", stroke="#dddddd")
    zl, zh = -0.212, -0.107
    svg.rect(X(-0.418), Y(zl), (0.418 - 0.25) * s, (zh - zl) * s, "#9a9a9a", opacity=0.18)
    svg.rect(X(0.25), Y(zl), (0.422 - 0.25) * s, (zh - zl) * s, "#9a9a9a", opacity=0.18)
    svg.text(X(-0.334), Y(zh) + 13, "left zone", 10, TEXT2, "middle")
    svg.text(X(0.336), Y(zh) + 13, "right zone", 10, TEXT2, "middle")
    for x, z, sx, sz in WALLS:
        svg.rect(X(x - sx / 2), Y(z - sz / 2), sx * s, sz * s, "#b8b8b8")
    mx, mz, msx, msz = MARKER
    svg.rect(X(mx - msx / 2), Y(mz - msz / 2), msx * s, msz * s, "#222222", opacity=0.85)
    svg.text(X(mx + msx / 2) + 6, Y(mz) + 4, "marker (B)", 10, TEXT2)
    for pts, color in trajs:
        svg.polyline([(X(x), Y(z)) for x, z in pts], color, 1.5, 0.45)
    svg.rect(X(0.007) - 3, Y(0.35) - 3, 6, 6, TEXT)
    svg.text(X(0.007) + 8, Y(0.35) + 4, "start", 10, TEXT2)


def load_trajs(path):
    trials = {}
    for r in read_csv(path):
        trials.setdefault((r["trial"], r["maze"]), []).append((float(r["x"]), float(r["z"])))
    return [(pts, BLUE if maze == "A" else ORANGE) for (_, maze), pts in trials.items()]


def fig_trajectories(panels, path, title="Robot paths, all evaluation trials (robot centre, top-down)"):
    size = 330
    svg = SVG(max(820, 40 + (size + 50) * len(panels)), size + 130)
    svg.text(30, 28, title, 16, TEXT, weight="bold")
    for k, (title, trajs) in enumerate(panels):
        maze_panel(svg, 30 + k * (size + 50), 70, size, title, trajs)
    legend(svg, 30, size + 115, [("T-Maze A (no marker, correct = left)", BLUE, "line"),
                                 ("T-Maze B (marker, correct = right)", ORANGE, "line")])
    svg.save(path)


def fig_hidden(traj_path, path):
    rows = read_csv(traj_path)
    first = {}
    for r in rows:
        first.setdefault(r["maze"], r["trial"])
    series = {}
    for maze in ("A", "B"):
        rs = [r for r in rows if r["trial"] == first.get(maze) and r["hidden"]]
        if not rs:                               # (the first step has no robot report yet)
            return
        series[maze] = ([float(r["t"]) for r in rs], [[float(v) for v in r["hidden"].split(";")] for r in rs],
                        [float(r["z"]) for r in rs])
    n = len(series["A"][1][0])
    tmax = max(max(series["A"][0]), max(series["B"][0]))
    ph, gap = 70, 22
    svg = SVG(820, 110 + n * (ph + gap) + 30)
    svg.text(70, 30, "Evolved hidden-unit activity, Maze A vs Maze B (one trial each)", 16, TEXT, weight="bold")
    svg.text(70, 50, "Shaded: Maze B robot's ground sensors over the black marker. "
                     "Dashed: robot enters the crossbar (B).", 12, TEXT2)
    tb, _, zb = series["B"]
    on = [t for t, z in zip(tb, zb) if 0.179 <= z <= 0.259]
    cross = next((t for t, z in zip(tb, zb) if z < -0.107), None)
    for u in range(n):
        f = Frame(svg, 70, 80 + u * (ph + gap), 660, ph, (0, tmax), (-1, 1))
        if on:
            svg.rect(f.X(min(on)), f.y0, f.X(max(on)) - f.X(min(on)), ph, "#222222", opacity=0.08)
        if cross:
            svg.line(f.X(cross), f.y0, f.X(cross), f.y0 + ph, AXIS, 1, "4,3")
        for v in (-1, 0, 1):
            svg.line(f.x0, f.Y(v), f.x0 + f.w, f.Y(v), GRID)
            svg.text(f.x0 - 8, f.Y(v) + 4, "%g" % v, 10, TEXT2, "end")
        for maze, color in (("A", BLUE), ("B", ORANGE)):
            t, h, _ = series[maze]
            svg.polyline([(f.X(a), f.Y(b[u])) for a, b in zip(t, h)], color, 1.8)
        svg.text(f.x0 + f.w + 8, f.y0 + ph / 2 + 4, "h%d" % (u + 1), 12, TEXT, weight="bold")
    yb = 80 + n * (ph + gap)
    for v in ticks(0, tmax, 8):
        svg.text(f.X(v), yb - gap + 14, "%g" % v, 11, TEXT2, "middle")
    svg.text(70 + 330, yb + 12, "Time in trial (s)", 12, TEXT2, "middle")
    legend(svg, 70, yb + 34, [("T-Maze A", BLUE, "line"), ("T-Maze B", ORANGE, "line")])
    svg.save(path)


def to_png(svg_path):
    browser = None
    for c in (r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
              r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
              shutil.which("google-chrome") or "", shutil.which("chromium") or "", shutil.which("msedge") or ""):
        if c and os.path.isfile(c):
            browser = c
            break
    if browser is None:
        print("no headless browser found; skipping PNG")
        return
    with open(svg_path) as f:
        head = f.read(300)
    w = int(head.split('width="')[1].split('"')[0])
    h = int(head.split('height="')[1].split('"')[0])
    png = svg_path[:-4] + ".png"
    page = svg_path[:-4] + "_render.html"           # 2x-resolution page around the SVG
    with open(page, "w") as f:
        f.write('<html><body style="margin:0"><img src="%s" width="%d" height="%d"></body></html>'
                % (os.path.basename(svg_path), 2 * w, 2 * h))
    subprocess.run([browser, "--headless=new", "--disable-gpu", "--hide-scrollbars",
                    "--screenshot=" + png, "--window-size=%d,%d" % (2 * w, 2 * h),
                    "file:///" + page.replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
    os.remove(page)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="run1", help="ER run folder under controllers/supervisor_er/runs")
    ap.add_argument("--png", action="store_true")
    ap.add_argument("--seeds", default="run1,run2,run3", help="runs compared in er_seeds.svg")
    args = ap.parse_args()
    made = []
    run_dir = os.path.join(ER_CTRL, "supervisor_er", "runs", args.run)
    gen_csv = os.path.join(run_dir, "generations.csv")
    gens = read_csv(gen_csv) if os.path.exists(gen_csv) else []
    if gens:
        import json
        with open(os.path.join(run_dir, "config.json")) as f:
            pop = json.load(f)["ga"]["pop_size"]
        for r in gens:
            r["pop"] = pop
        fig_fitness(gens, os.path.join(ER_FIG, "er_fitness.svg"))
        fig_outcomes(gens, pop, os.path.join(ER_FIG, "er_outcomes.svg"))
        made += [os.path.join(ER_FIG, "er_fitness.svg"), os.path.join(ER_FIG, "er_outcomes.svg")]
    runs = []
    for name in args.seeds.split(","):
        p = os.path.join(ER_CTRL, "supervisor_er", "runs", name, "generations.csv")
        if os.path.exists(p) and read_csv(p):
            runs.append((name, read_csv(p)))
    if len(runs) > 1:
        fig_seeds(runs[:3], os.path.join(ER_FIG, "er_seeds.svg"))
        made.append(os.path.join(ER_FIG, "er_seeds.svg"))
    panels = []
    for name, p in (("BBR", os.path.join(BBR_CTRL, "supervisor_bbr", "results", "bbr_trajectories.csv")),
                    ("ER", os.path.join(ER_CTRL, "supervisor_er", "results", "er_trajectories.csv")),
                    ("SNN", os.path.join(SNN_CTRL, "supervisor_snn", "results", "snn_trajectories.csv"))):
        if os.path.exists(p):
            panels.append((name, load_trajs(p)))
    if panels:
        fig_trajectories(panels, os.path.join(HERE, "trajectories.svg"))
        made.append(os.path.join(HERE, "trajectories.svg"))
    er_traj = os.path.join(ER_CTRL, "supervisor_er", "results", "er_trajectories.csv")
    if os.path.exists(er_traj):
        fig_hidden(er_traj, os.path.join(ER_FIG, "er_hidden.svg"))
        if os.path.exists(os.path.join(ER_FIG, "er_hidden.svg")):
            made.append(os.path.join(ER_FIG, "er_hidden.svg"))
    if args.png:
        for m in made:
            to_png(m)


if __name__ == "__main__":
    main()

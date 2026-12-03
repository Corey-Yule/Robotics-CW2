"""
supervisor_snn.py -- trial manager for the spiking (LIF) T-maze controller.

Uses the shared protocol (common/tmaze_trials.py): same start pose, marker
positions, 32 ms step, 60 s limit, controller reset and scoring as BBR and ER.

Modes (environment variable SNN_MODE):
  gui       (default) evaluates the default network on start (5 trials per maze).
            Keys (click the 3D view first): E = evaluate again, R = demo both mazes.
  evaluate  SNN_REPEATS trials per maze, then quit. Writes results/snn_trials.csv,
            results/snn_trajectories.csv and per-step neural logs of the first
            trial in each maze (results/logs/eval_A.csv, eval_B.csv).
  sweep     3.C: change ONE parameter at a time (membrane time constant, sensor gain),
            SNN_SWEEP_REPEATS trials per maze per value -> results/sweep.csv
  replay    3.D: record closed-loop trials for the replay analysis -> results/logs/
            closed_A.csv, closed_B.csv (intact network) and closed_B_lesion.csv
            (slow recurrent memory synapses removed, w_MM = 0).
            Then run analysis/snn_analysis.py (no Webots needed).
  With TM_PERTURB=start (shared start-pose perturbation) results go to *_perturbed files.
  probe     single logged trials with chosen parameters (SNN_PROBES, see probe()).
"""

import csv
import json
import os
import sys

from controller import Keyboard, Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "common"))   # lab4/common
import tmaze_trials as tm  # noqa: E402

MODE = os.environ.get("SNN_MODE", "gui")
REPEATS = int(os.environ.get("SNN_REPEATS", "5"))
SWEEP_REPEATS = int(os.environ.get("SNN_SWEEP_REPEATS", "5"))
RESULTS = os.path.join(HERE, "results")
LOGS = os.path.join(RESULTS, "logs")

# 3.C: two parameters, changed one at a time around the defaults (20 ms, x1).
SWEEPS = [("tau_m_ms", [5.0, 10.0, 20.0, 40.0, 80.0]),
          ("sensor_gain", [0.25, 0.5, 1.0, 2.0, 4.0])]
LESION = {"w_MM": 0.0}
REPORTED = ["ML", "MR1", "J", "TL", "TR"]


def window_rates(rows, z_hi=0.10, z_lo=-0.08):
    """Mean firing rate (Hz) of the reported neurons while the robot is in the
    second half of the stem (after the marker, before the junction)."""
    sums, n = [0] * len(REPORTED), 0
    for row in rows:
        z = float(row[2])
        if z_lo < z < z_hi and row[6]:
            for k, c in enumerate(row[6].split(";")):
                sums[k] += int(c)
            n += 1
    return dict((name, (s / (n * 0.032) if n else float("nan"))) for name, s in zip(REPORTED, sums))


class SNNSupervisor:
    def __init__(self):
        self.supervisor = Supervisor()
        self.maze = tm.TMaze(self.supervisor, show_labels=(MODE == "gui"))
        os.makedirs(LOGS, exist_ok=True)

    def set_params(self, params):
        self.maze.send("PARAMS " + json.dumps(params))

    def trial(self, maze, log_path=None, title="SNN"):
        self.maze.send("LOG " + (log_path if log_path else "OFF"))
        res = self.maze.run_trial(maze, log=True, title=title)
        self.maze.send("LOG OFF")
        return res

    @staticmethod
    def report(n, maze, res):
        print("Trial %2d  %-24s %-10s arm %-5s zone %5.2f s  path %.2f m  effort %5.1f rad  "
              "contacts %d  min clearance %.1f mm"
              % (n, tm.MAZES[maze]["label"], res["outcome"], res["arm_reached"],
                 res["time_to_zone_s"], res["path_length_m"], res["wheel_effort_rad"],
                 res["wall_contacts"], res["min_clearance_mm"]), flush=True)

    # ------------------------------------------------------------------
    def evaluate(self, repeats):
        self.set_params({})
        trials_path = os.path.join(RESULTS, "snn_trials%s.csv" % tm.RESULT_SUFFIX)
        traj_path = os.path.join(RESULTS, "snn_trajectories%s.csv" % tm.RESULT_SUFFIX)
        with open(trials_path, "w", newline="") as f:
            csv.writer(f).writerow(tm.TRIAL_FIELDS + ["late_stem_rate_" + n for n in REPORTED])
        with open(traj_path, "w", newline="") as f:
            csv.writer(f).writerow(["trial", "maze", "t", "x", "z", "behaviour", "left_wheel",
                                    "right_wheel", "spikes_" + "_".join(REPORTED)])
        print("=== SNN evaluation: %d trials per maze ===" % repeats, flush=True)
        results, n = {"A": [], "B": []}, 0
        for r in range(repeats):
            for maze in ("A", "B"):
                n += 1
                log = os.path.join(LOGS, "eval_%s%s.csv" % (maze, tm.RESULT_SUFFIX)) if r == 0 else None
                res = self.trial(maze, log)
                results[maze].append(res)
                rates = window_rates(res["rows"])
                with open(traj_path, "a", newline="") as f:
                    csv.writer(f).writerows([[n, maze] + row for row in res["rows"]])
                with open(trials_path, "a", newline="") as f:
                    csv.writer(f).writerow(tm.trial_row(n, res) + ["%.1f" % rates[k] for k in REPORTED])
                self.report(n, maze, res)
        tm.summarise(results)

    def sweep(self, repeats):
        path = os.path.join(RESULTS, "sweep.csv")
        with open(path, "w", newline="") as f:
            csv.writer(f).writerow(["parameter", "value", "maze", "repeat", "outcome", "arm_reached",
                                    "time_to_zone_s", "wall_contacts", "min_clearance_mm",
                                    "path_length_m"] + ["late_stem_rate_" + n for n in REPORTED])
        for name, values in SWEEPS:
            for value in values:
                self.set_params({name: value})
                print("=== %s = %g ===" % (name, value), flush=True)
                for r in range(repeats):
                    for maze in ("A", "B"):
                        res = self.trial(maze, title="%s=%g" % (name, value))
                        rates = window_rates(res["rows"])
                        with open(path, "a", newline="") as f:
                            csv.writer(f).writerow(
                                [name, value, maze, r, res["outcome"], res["arm_reached"],
                                 "%.2f" % res["time_to_zone_s"] if res["time_to_zone_s"] == res["time_to_zone_s"] else "",
                                 res["wall_contacts"], "%.1f" % res["min_clearance_mm"],
                                 "%.3f" % res["path_length_m"]] + ["%.1f" % rates[k] for k in REPORTED])
                        print("  %s maze %s: %-10s arm %-5s  MR1 %.0f Hz  ML %.0f Hz  contacts %d"
                              % (name, maze, res["outcome"], res["arm_reached"], rates["MR1"],
                                 rates["ML"], res["wall_contacts"]), flush=True)
        self.set_params({})

    def record_for_replay(self):
        for tag, maze, params in (("closed_A", "A", {}), ("closed_B", "B", {}),
                                  ("closed_B_lesion", "B", LESION)):
            self.set_params(params)
            res = self.trial(maze, os.path.join(LOGS, tag + ".csv"), title=tag)
            with open(os.path.join(LOGS, tag + "_params.json"), "w") as f:
                json.dump({"maze": maze, "params": params, "outcome": res["outcome"],
                           "arm_reached": res["arm_reached"]}, f, indent=2)
            print("%-16s %-10s arm %s" % (tag, res["outcome"], res["arm_reached"]), flush=True)
        self.set_params({})

    def probe(self):
        """Single logged trials with chosen parameters, to explain sweep failures.
        SNN_PROBES = JSON list of [tag, maze, {params}] -> logs/probe_<tag>.csv (neural log)
        and logs/probe_<tag>_traj.csv (t, x, z, wheels)."""
        for tag, maze, params in json.loads(os.environ.get("SNN_PROBES", "[]")):
            self.set_params(params)
            res = self.trial(maze, os.path.join(LOGS, "probe_%s.csv" % tag), title=tag)
            with open(os.path.join(LOGS, "probe_%s_traj.csv" % tag), "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "x", "z", "behaviour", "left_wheel", "right_wheel", "spikes"])
                w.writerows(res["rows"])
            print("%-12s %s %-10s arm %-5s contacts %d" % (tag, maze, res["outcome"], res["arm_reached"],
                                                          res["wall_contacts"]), flush=True)
        self.set_params({})

    def demo(self):
        self.set_params({})
        for maze in ("A", "B"):
            res = self.trial(maze, title="SNN demo")
            self.maze.show("%s: %s (%s arm)" % (tm.MAZES[maze]["label"], res["outcome"],
                                                res["arm_reached"]), 2)

    # ------------------------------------------------------------------
    def run(self):
        if MODE in ("evaluate", "sweep", "replay", "probe"):
            {"evaluate": lambda: self.evaluate(REPEATS), "sweep": lambda: self.sweep(SWEEP_REPEATS),
             "replay": self.record_for_replay, "probe": self.probe}[MODE]()
            for _ in range(10):
                self.maze.step()
            self.supervisor.simulationQuit(0)
            return
        keyboard = Keyboard()
        keyboard.enable(50)
        print("SNN supervisor: E = evaluate, R = demo both mazes", flush=True)
        self.evaluate(REPEATS)
        while True:
            self.maze.step()
            key = keyboard.getKey()
            if key in (ord("E"), ord("e")):
                self.evaluate(REPEATS)
            elif key in (ord("R"), ord("r")):
                self.demo()


if __name__ == "__main__":
    SNNSupervisor().run()

"""
supervisor_bbr.py -- Trial manager / evaluator for the BBR T-maze controller.

Runs repeated trials of T-Maze A (marker hidden -> correct arm LEFT) and
T-Maze B (marker visible -> correct arm RIGHT) using the shared protocol in
common/tmaze_trials.py (same start pose, marker positions,
32 ms step, 60 s limit, controller reset and scoring as every other approach).

Evaluation trials end when the robot enters a reward zone (or at 60 s); the
single-trial demos (keys A/B) let the robot carry on to the end of the arm.

Results go next to this file: results/bbr_trials.csv (one row per trial) and
results/bbr_trajectories.csv (x, z, active behaviour every step).

Keyboard (click the 3D view first):
  E = run the evaluation again   A = one T-Maze A demo trial   B = one T-Maze B demo trial

Environment variables (optional, used for batch testing):
  BBR_REPEATS=<n>       trials per maze in the evaluation (default 5)
  BBR_QUIT_WHEN_DONE=1  quit Webots when the first evaluation finishes
  TM_PERTURB=start      shared start-pose perturbation (see common/tmaze_trials.py);
                        results go to *_perturbed.csv
"""

import csv
import os
import sys

from controller import Keyboard, Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "common"))   # lab4/common
import tmaze_trials as tm  # noqa: E402

DEFAULT_REPEATS = int(os.environ.get("BBR_REPEATS", "5"))
QUIT_WHEN_DONE = os.environ.get("BBR_QUIT_WHEN_DONE", "0") == "1"
RESULTS_DIR = os.path.join(HERE, "results")
BEHAVIOURS = ["StopAtGoal", "AvoidCollision", "TurnAtJunction", "CueReflex",
              "TurnIntoOpening", "FollowWall", "Cruise"]


class BBRSupervisor:
    def __init__(self):
        self.supervisor = Supervisor()
        self.maze = tm.TMaze(self.supervisor, show_labels=not QUIT_WHEN_DONE)
        self.keyboard = Keyboard()
        self.keyboard.enable(50)
        self.trial_counter = 0

        os.makedirs(RESULTS_DIR, exist_ok=True)
        self.trials_path = os.path.join(RESULTS_DIR, "bbr_trials%s.csv" % tm.RESULT_SUFFIX)
        self.traj_path = os.path.join(RESULTS_DIR, "bbr_trajectories%s.csv" % tm.RESULT_SUFFIX)
        with open(self.trials_path, "w", newline="") as f:
            csv.writer(f).writerow(tm.TRIAL_FIELDS + ["first_cue_reflex_s", "first_junction_turn_s"]
                                   + ["steps_" + b for b in BEHAVIOURS])
        with open(self.traj_path, "w", newline="") as f:
            csv.writer(f).writerow(["trial", "maze", "t", "x", "z", "behaviour",
                                    "left_wheel", "right_wheel", "extra"])

    def run_trial(self, maze, demo=False):
        self.trial_counter += 1
        trial = self.trial_counter
        if demo:
            res = self.maze.run_trial(maze, stop_at_zone=False, stop_label="StopAtGoal",
                                      title="BBR")
        else:
            res = self.maze.run_trial(maze, log=True, title="BBR")
            first = res["label_first_s"]
            with open(self.traj_path, "a", newline="") as f:
                csv.writer(f).writerows([[trial, maze] + row for row in res["rows"]])
            with open(self.trials_path, "a", newline="") as f:
                csv.writer(f).writerow(
                    tm.trial_row(trial, res)
                    + ["%.2f" % first["CueReflex"] if "CueReflex" in first else "",
                       "%.2f" % first["TurnAtJunction"] if "TurnAtJunction" in first else ""]
                    + [res["label_steps"].get(b, 0) for b in BEHAVIOURS])
        print("Trial %2d  %-24s %-10s arm %-5s zone %5.2f s  path %.2f m  effort %5.1f rad  "
              "contacts %d  min clearance %.1f mm"
              % (trial, tm.MAZES[maze]["label"], res["outcome"], res["arm_reached"],
                 res["time_to_zone_s"], res["path_length_m"], res["wheel_effort_rad"],
                 res["wall_contacts"], res["min_clearance_mm"]), flush=True)
        self.maze.show("%s trial %d: %s (%s arm)" % (tm.MAZES[maze]["label"], trial,
                                                     res["outcome"], res["arm_reached"]), 2)
        return res

    def run_evaluation(self, repeats):
        print("=== BBR evaluation: %d trials per maze, %.0f s max each ==="
              % (repeats, tm.TRIAL_DURATION), flush=True)
        results = {"A": [], "B": []}
        for _ in range(repeats):
            for maze in ("A", "B"):
                results[maze].append(self.run_trial(maze))
        tm.summarise(results)
        print("Results written to", RESULTS_DIR, flush=True)

    def run(self):
        print("BBR supervisor: E = evaluation, A = T-Maze A demo, B = T-Maze B demo")
        self.run_evaluation(DEFAULT_REPEATS)
        if QUIT_WHEN_DONE:
            for _ in range(10):                  # let the console output flush
                self.maze.step()
            self.supervisor.simulationQuit(0)
            return
        while True:
            self.maze.step()
            key = self.keyboard.getKey()
            if key in (ord("E"), ord("e")):
                self.run_evaluation(DEFAULT_REPEATS)
            elif key in (ord("A"), ord("a")):
                self.run_trial("A", demo=True)
            elif key in (ord("B"), ord("b")):
                self.run_trial("B", demo=True)


if __name__ == "__main__":
    BBRSupervisor().run()

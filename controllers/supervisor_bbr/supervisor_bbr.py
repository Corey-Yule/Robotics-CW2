"""
supervisor_bbr.py -- Trial manager / evaluator for the BBR T-maze controller.

Runs repeated trials of T-Maze A (marker hidden -> correct arm LEFT) and
T-Maze B (marker visible -> correct arm RIGHT). It uses the same
initial pose, marker positions, time step and 60 s trial duration as the
supplied ER supervisor, so the three approaches can be compared fairly.

At the start of every trial:
  1. the robot controller is told to RESET (all internal state cleared, wheels
     stopped) and the supervisor waits for its READY reply,
  2. the robot pose, the black marker and the physics are reset,
  3. the robot is told to START, and the trial clock starts.

The supervisor only uses its own (privileged) knowledge of the robot position
to score the trial: which arm's reward zone the robot reaches first, and how
long it took. The robot itself never receives its position (no GPS).

Results are written next to this file in results/bbr_trials.csv (one row per
trial) and results/bbr_trajectories.csv (robot x/z and active behaviour every
step), for the poster figures.

Keyboard (click the 3D view first):
  E = run the full evaluation again   A = one T-Maze A trial   B = one T-Maze B trial

Environment variables (optional, used for batch testing):
  BBR_REPEATS=<n>       trials per maze in the evaluation (default 5)
  BBR_QUIT_WHEN_DONE=1  quit Webots when the first evaluation finishes
"""

import csv
import os
import sys

from controller import Keyboard, Supervisor

# Same parameters as the supplied ER supervisor ------------------------------
TIME_STEP = 32                       # ms
TRIAL_DURATION = 60.0                # s
INITIAL_TRANS = [0.007, 0, 0.35]
INITIAL_ROT = [-0.5, 0.5, 0.5, 2.09]
MARK_VISIBLE = [0.01, -0.0249, 0.193]   # T-Maze B (Webots 2023 height)
MARK_HIDDEN = [0.01, -0.1, 0.193]       # T-Maze A (marker below the floor)

MAZES = {
    "A": {"mark": MARK_HIDDEN, "correct": "LEFT", "label": "T-Maze A (no marker)"},
    "B": {"mark": MARK_VISIBLE, "correct": "RIGHT", "label": "T-Maze B (black marker)"},
}

# Reward zones: the outer part of each arm of the T (world x/z, metres).
# The robot faces -z at the start, so its LEFT is -x and its RIGHT is +x.
CROSSBAR_Z = (-0.212, -0.107)
LEFT_ZONE_X = -0.25                  # x < this  -> left reward zone
RIGHT_ZONE_X = 0.25                  # x > this  -> right reward zone

DEFAULT_REPEATS = int(os.environ.get("BBR_REPEATS", "5"))
QUIT_WHEN_DONE = os.environ.get("BBR_QUIT_WHEN_DONE", "0") == "1"
RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")


class BBRSupervisor:
    def __init__(self):
        self.supervisor = Supervisor()
        self.robot_node = self.supervisor.getFromDef("Controller")
        self.mark_node = self.supervisor.getFromDef("Mark")
        if self.robot_node is None or self.mark_node is None:
            sys.stderr.write("World must contain DEF Controller (e-puck) and DEF Mark nodes\n")
            sys.exit(1)
        self.trans_field = self.robot_node.getField("translation")
        self.rot_field = self.robot_node.getField("rotation")
        self.mark_trans_field = self.mark_node.getField("translation")

        self.emitter = self.supervisor.getDevice("emitter")
        self.receiver = self.supervisor.getDevice("receiver")
        self.receiver.enable(TIME_STEP)
        self.keyboard = Keyboard()
        self.keyboard.enable(50)

        self.robot_state = ("None", "WAIT", 0)   # behaviour, phase, cue memory
        self.events = []
        self.ready = False
        self.trial_counter = 0

        os.makedirs(RESULTS_DIR, exist_ok=True)
        self.trials_path = os.path.join(RESULTS_DIR, "bbr_trials.csv")
        self.traj_path = os.path.join(RESULTS_DIR, "bbr_trajectories.csv")
        with open(self.trials_path, "w", newline="") as f:
            csv.writer(f).writerow(["trial", "maze", "correct_arm", "arm_reached",
                                    "success", "time_to_zone_s", "trial_end_s",
                                    "path_length_m", "cue_memory", "events"])
        with open(self.traj_path, "w", newline="") as f:
            csv.writer(f).writerow(["trial", "maze", "t", "x", "z", "behaviour",
                                    "phase", "cue_memory"])

    # ------------------------------------------------------------------
    def step(self):
        if self.supervisor.step(TIME_STEP) == -1:
            sys.exit(0)
        self.read_messages()

    def read_messages(self):
        while self.receiver.getQueueLength() > 0:
            message = self.receiver.getString()
            self.receiver.nextPacket()
            if not message.startswith("BBR:"):
                continue
            body = message[4:]
            if body == "READY":
                self.ready = True
            elif body.startswith("S "):
                _, behaviour, phase, cue = body.split()
                self.robot_state = (behaviour, phase, int(cue))
            elif body.startswith("EVT "):
                self.events.append(body[4:])

    def send(self, text):
        self.emitter.send(("BBR:" + text).encode("utf-8"))

    def show(self, text, line=0):
        self.supervisor.setLabel(line, text, 0.01, 0.01 + 0.05 * line, 0.08, 0xFFFFFF, 0.0, "Arial")

    # ------------------------------------------------------------------
    def reset_trial(self, maze):
        """Same robot pose, marker position and controller state every trial."""
        self.ready = False
        self.send("RESET")
        for _ in range(50):                      # wait for READY (normally 2 steps)
            self.step()
            if self.ready:
                break
        else:
            print("Warning: robot controller did not acknowledge RESET")

        self.mark_trans_field.setSFVec3f(MAZES[maze]["mark"])
        self.mark_node.resetPhysics()
        self.trans_field.setSFVec3f(INITIAL_TRANS)
        self.rot_field.setSFRotation(INITIAL_ROT)
        self.robot_node.resetPhysics()
        for _ in range(3):                       # let the robot settle on the floor
            self.step()
        self.robot_state = ("None", "WAIT", 0)
        self.events = []

    @staticmethod
    def zone_of(x, z):
        if CROSSBAR_Z[0] <= z <= CROSSBAR_Z[1]:
            if x < LEFT_ZONE_X:
                return "LEFT"
            if x > RIGHT_ZONE_X:
                return "RIGHT"
        return None

    def run_trial(self, maze):
        self.trial_counter += 1
        trial = self.trial_counter
        cfg = MAZES[maze]
        self.reset_trial(maze)
        self.send("START")

        # The trial ends when the robot has stopped at the end of an arm, or at
        # the 60 s limit. The arm scored is the first reward zone entered.
        steps_max = int(TRIAL_DURATION * 1000 / TIME_STEP)
        arm, t, t_zone, path = "NONE", 0.0, float("nan"), 0.0
        prev = self.robot_node.getPosition()
        rows = []
        for i in range(1, steps_max + 1):
            self.step()
            t = i * TIME_STEP / 1000.0
            x, _, z = self.robot_node.getPosition()
            path += ((x - prev[0]) ** 2 + (z - prev[2]) ** 2) ** 0.5
            prev = (x, 0, z)
            behaviour, phase, cue = self.robot_state
            rows.append([trial, maze, "%.3f" % t, "%.4f" % x, "%.4f" % z, behaviour, phase, cue])
            self.show("%s  trial %d   t = %4.1f s" % (cfg["label"], trial, t), 0)
            self.show("behaviour: %s   phase: %s   cue memory: %s"
                      % (behaviour, phase, "BLACK MARK SEEN" if cue else "none"), 1)
            zone = self.zone_of(x, z)
            if zone is not None and arm == "NONE":
                arm, t_zone = zone, t
            if phase == "GOAL":
                break

        success = arm == cfg["correct"]
        with open(self.traj_path, "a", newline="") as f:
            csv.writer(f).writerows(rows)
        with open(self.trials_path, "a", newline="") as f:
            csv.writer(f).writerow([trial, maze, cfg["correct"], arm, int(success),
                                    "%.2f" % t_zone, "%.2f" % t, "%.3f" % path,
                                    self.robot_state[2], " | ".join(self.events)])
        print("Trial %2d  %-24s reached %-5s (correct %-5s) %s  zone at %5.2f s, "
              "stopped at %5.2f s, path %.2f m"
              % (trial, cfg["label"], arm, cfg["correct"],
                 "SUCCESS" if success else "FAIL   ", t_zone, t, path), flush=True)
        self.show("%s  trial %d: %s (%s arm, %.1f s)" % (
            cfg["label"], trial, "SUCCESS" if success else "FAIL", arm, t_zone), 2)
        return success, t_zone

    def run_evaluation(self, repeats):
        print("=== BBR evaluation: %d trials per maze, %.0f s max each ===" % (repeats, TRIAL_DURATION), flush=True)
        results = {"A": [], "B": []}
        for _ in range(repeats):
            for maze in ("A", "B"):
                results[maze].append(self.run_trial(maze))
        for maze in ("A", "B"):
            wins = [t for ok, t in results[maze] if ok]
            mean_t = sum(wins) / len(wins) if wins else float("nan")
            print("%-24s success %d/%d   mean time to reward zone %.2f s"
                  % (MAZES[maze]["label"], len(wins), repeats, mean_t), flush=True)
        print("Results written to", RESULTS_DIR, flush=True)
        # Park the robot (stopped) until the next command.
        self.send("RESET")

    def run(self):
        print("BBR supervisor: E = evaluation, A = T-Maze A trial, B = T-Maze B trial")
        self.run_evaluation(DEFAULT_REPEATS)
        if QUIT_WHEN_DONE:
            for _ in range(10):                  # let the console output flush
                self.step()
            self.supervisor.simulationQuit(0)
            return
        while True:
            self.step()
            key = self.keyboard.getKey()
            if key in (ord("E"), ord("e")):
                self.run_evaluation(DEFAULT_REPEATS)
            elif key in (ord("A"), ord("a")):
                self.run_trial("A")
                self.send("RESET")
            elif key in (ord("B"), ord("b")):
                self.run_trial("B")
                self.send("RESET")


if __name__ == "__main__":
    BBRSupervisor().run()

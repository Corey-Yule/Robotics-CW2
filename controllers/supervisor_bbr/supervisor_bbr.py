"""
supervisor_bbr.py -- Trial manager / evaluator for the BBR T-maze controller.

Runs repeated trials of T-Maze A (marker hidden -> correct arm LEFT) and
T-Maze B (marker visible -> correct arm RIGHT). It uses the same initial pose,
marker positions, time step and 60 s trial duration as the supplied ER
supervisor, so the three approaches can be compared fairly.

At the start of every trial:
  1. the robot controller is told to RESET (wheels stopped, waits) and the
     supervisor waits for its READY reply,
  2. the robot pose, the black marker and the physics are reset,
  3. the robot is told to START, and the trial clock starts.

The supervisor uses its own (privileged) knowledge of the robot position only
to score the trial. The robot never receives its position (no GPS).

Outcome of a trial (first event wins):
  SUCCESS     the robot centre enters the reward zone of the correct arm
  WRONG_TURN  the robot centre enters the reward zone of the wrong arm
  TIMEOUT     no reward zone within 60 s
The trial keeps running after a zone is entered until the robot reports
StopAtGoal for 5 steps (or 60 s), so the full behaviour is visible and logged.

Other measures per trial: time and steps to the zone, path length, wheel
effort (integral of |wL| + |wR|, in radians of wheel rotation), wall contacts
(robot body within CONTACT_DIST of a wall box, counted as separate events),
minimum wall clearance, and steps spent in each behaviour.

Results go next to this file: results/bbr_trials.csv (one row per trial) and
results/bbr_trajectories.csv (x, z, active behaviour every step).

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

ROBOT_RADIUS = 0.037                 # e-puck body radius (m)
CONTACT_DIST = 0.002                 # body closer than 2 mm to a wall = contact
GOAL_STOP_STEPS = 5                  # StopAtGoal held this long ends the trial

DEFAULT_REPEATS = int(os.environ.get("BBR_REPEATS", "5"))
QUIT_WHEN_DONE = os.environ.get("BBR_QUIT_WHEN_DONE", "0") == "1"
RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
BEHAVIOURS = ["StopAtGoal", "AvoidCollision", "TurnAtJunction", "CueReflex", "TurnIntoOpening",
              "FollowWall", "Cruise"]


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
        self.walls = self.read_walls()

        self.emitter = self.supervisor.getDevice("emitter")
        self.receiver = self.supervisor.getDevice("receiver")
        self.receiver.enable(TIME_STEP)
        self.keyboard = Keyboard()
        self.keyboard.enable(50)

        self.behaviour, self.wheels = "None", (0.0, 0.0)
        self.ready = False
        self.trial_counter = 0

        os.makedirs(RESULTS_DIR, exist_ok=True)
        self.trials_path = os.path.join(RESULTS_DIR, "bbr_trials.csv")
        self.traj_path = os.path.join(RESULTS_DIR, "bbr_trajectories.csv")
        with open(self.trials_path, "w", newline="") as f:
            csv.writer(f).writerow(
                ["trial", "maze", "correct_arm", "arm_reached", "outcome",
                 "time_to_zone_s", "steps_to_zone", "trial_end_s", "path_length_m",
                 "wheel_effort_rad", "wall_contacts", "contact_steps",
                 "min_clearance_mm", "first_cue_reflex_s", "first_junction_turn_s"]
                + ["steps_" + b for b in BEHAVIOURS])
        with open(self.traj_path, "w", newline="") as f:
            csv.writer(f).writerow(["trial", "maze", "t", "x", "z", "behaviour",
                                    "left_wheel", "right_wheel"])

    # ------------------------------------------------------------------
    def read_walls(self):
        """Axis-aligned wall boxes (xmin, xmax, zmin, zmax) read from the world."""
        walls = []
        children = self.supervisor.getRoot().getField("children")
        for i in range(children.getCount()):
            node = children.getMFNode(i)
            if node.getTypeName() != "Solid" or node.getId() == self.mark_node.getId():
                continue
            try:
                x, _, z = node.getField("translation").getSFVec3f()
                shape = node.getField("children").getMFNode(0)
                sx, _, sz = shape.getField("geometry").getSFNode().getField("size").getSFVec3f()
            except Exception:
                continue
            walls.append((x - sx / 2, x + sx / 2, z - sz / 2, z + sz / 2))
        return walls

    def clearance(self, x, z):
        """Distance (m) from the robot body to the nearest wall box."""
        best = float("inf")
        for xmin, xmax, zmin, zmax in self.walls:
            dx = max(xmin - x, 0.0, x - xmax)
            dz = max(zmin - z, 0.0, z - zmax)
            best = min(best, (dx * dx + dz * dz) ** 0.5)
        return best - ROBOT_RADIUS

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
                parts = body.split()
                self.behaviour = parts[1]
                if len(parts) >= 4:
                    self.wheels = (float(parts[2]), float(parts[3]))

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
        self.behaviour, self.wheels = "None", (0.0, 0.0)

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

        dt = TIME_STEP / 1000.0
        steps_max = int(TRIAL_DURATION / dt)
        arm, t, t_zone, step_zone = "NONE", 0.0, float("nan"), -1
        path = effort = 0.0
        contacts = contact_steps = 0
        in_contact = False
        min_clear = float("inf")
        counts = dict((b, 0) for b in BEHAVIOURS)
        first = {}
        goal_steps = 0
        prev = self.robot_node.getPosition()
        rows = []
        for i in range(1, steps_max + 1):
            self.step()
            t = i * dt
            x, _, z = self.robot_node.getPosition()
            path += ((x - prev[0]) ** 2 + (z - prev[2]) ** 2) ** 0.5
            prev = (x, 0, z)
            behaviour, (wl, wr) = self.behaviour, self.wheels
            effort += (abs(wl) + abs(wr)) * dt
            if behaviour in counts:
                counts[behaviour] += 1
                first.setdefault(behaviour, t)
            clear = self.clearance(x, z)
            min_clear = min(min_clear, clear)
            touching = clear < CONTACT_DIST
            if touching:
                contact_steps += 1
                if not in_contact:
                    contacts += 1
            in_contact = touching

            rows.append([trial, maze, "%.3f" % t, "%.4f" % x, "%.4f" % z, behaviour,
                         "%.2f" % wl, "%.2f" % wr])
            self.show("%s  trial %d   t = %4.1f s" % (cfg["label"], trial, t), 0)
            self.show("active behaviour: %s" % behaviour, 1)

            zone = self.zone_of(x, z)
            if zone is not None and arm == "NONE":
                arm, t_zone, step_zone = zone, t, i
            goal_steps = goal_steps + 1 if behaviour == "StopAtGoal" else 0
            if goal_steps >= GOAL_STOP_STEPS:
                break

        if arm == "NONE":
            outcome = "TIMEOUT"
        else:
            outcome = "SUCCESS" if arm == cfg["correct"] else "WRONG_TURN"

        def fmt(v):
            return "%.2f" % v if v == v else ""   # blank for NaN / missing
        with open(self.traj_path, "a", newline="") as f:
            csv.writer(f).writerows(rows)
        with open(self.trials_path, "a", newline="") as f:
            csv.writer(f).writerow(
                [trial, maze, cfg["correct"], arm, outcome, fmt(t_zone),
                 step_zone if step_zone > 0 else "", "%.2f" % t, "%.3f" % path,
                 "%.1f" % effort, contacts, contact_steps, "%.1f" % (1000 * min_clear),
                 fmt(first.get("CueReflex", float("nan"))),
                 fmt(first.get("TurnAtJunction", float("nan")))]
                + [counts[b] for b in BEHAVIOURS])
        print("Trial %2d  %-24s %-10s arm %-5s zone %5s s  path %.2f m  effort %5.1f rad  "
              "contacts %d  min clearance %.1f mm"
              % (trial, cfg["label"], outcome, arm, fmt(t_zone), path, effort,
                 contacts, 1000 * min_clear), flush=True)
        self.show("%s  trial %d: %s (%s arm)" % (cfg["label"], trial, outcome, arm), 2)
        return outcome, t_zone

    def run_evaluation(self, repeats):
        print("=== BBR evaluation: %d trials per maze, %.0f s max each ==="
              % (repeats, TRIAL_DURATION), flush=True)
        results = {"A": [], "B": []}
        for _ in range(repeats):
            for maze in ("A", "B"):
                results[maze].append(self.run_trial(maze))
        for maze in ("A", "B"):
            outcomes = [o for o, _ in results[maze]]
            wins = [t for o, t in results[maze] if o == "SUCCESS"]
            mean_t = sum(wins) / len(wins) if wins else float("nan")
            print("%-24s success %d/%d  wrong turn %d  timeout %d  mean time to zone %.2f s"
                  % (MAZES[maze]["label"], len(wins), repeats, outcomes.count("WRONG_TURN"),
                     outcomes.count("TIMEOUT"), mean_t), flush=True)
        print("Results written to", RESULTS_DIR, flush=True)
        self.send("RESET")                        # park the robot until the next command

    def run(self):
        print("BBR supervisor: E = evaluation, A = T-Maze A trial, B = T-Maze B trial")
        print("Wall boxes read from world: %d" % len(self.walls))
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

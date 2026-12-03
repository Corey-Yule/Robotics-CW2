"""
tmaze_trials.py -- shared T-maze trial protocol and metrics.

Used by every supervisor (BBR, ER, ...), so all approaches are run and scored
under identical conditions:

  * same start pose, marker positions, 32 ms time step and 60 s trial limit
    (the values of the supplied Lab 4 ER supervisor),
  * same reset of the robot controller state before every trial,
  * same definitions of success, wrong turn, timeout and wall contact.

Robot <-> supervisor messages (Emitter/Receiver, plain text, prefix "TM:"):
  supervisor -> robot   TM:RESET            stop the wheels, clear all controller state, reply TM:READY
                        TM:START            start controlling
                        TM:GENOME v1,v2,..  (ER only) parameters to use from the next RESET on
  robot -> supervisor   TM:READY
                        TM:S <label> <wl> <wr> [extra values...]   once per control step

The supervisor uses its privileged knowledge of the robot position only to
score trials; the robot never receives it.

Shared perturbation (robustness test): set the environment variable
TM_PERTURB=start before launching Webots. Trial k in each maze then starts from
START_PERTURBATIONS[k % 20] (lateral offset, heading change) instead of the
nominal pose, and supervisors write their results to *_perturbed files. The
list is fixed, so every controller and both mazes get exactly the same starts.

Only the Python standard library is used here.
"""

import math
import os
import sys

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
LEFT_ZONE_X = -0.25
RIGHT_ZONE_X = 0.25

ROBOT_RADIUS = 0.037                 # e-puck body radius (m)
CONTACT_DIST = 0.002                 # body closer than 2 mm to a wall = contact

# Shared perturbation: start-pose error, 5 lateral offsets x 4 heading changes.
# The stem's inner corridor is x in [-45, +62] mm, so the robot centre has about
# +-16 mm of room; +-8 mm keeps >= 8 mm clearance. Heading + = turned to the robot's left.
PERTURB = os.environ.get("TM_PERTURB", "")
if PERTURB not in ("", "start"):
    sys.stderr.write("TM_PERTURB must be empty or 'start'\n")
    sys.exit(1)
RESULT_SUFFIX = "_perturbed" if PERTURB else ""
START_PERTURBATIONS = [(dx, dh) for dh in (-15.0, -5.0, 5.0, 15.0) for dx in (-8.0, -4.0, 0.0, 4.0, 8.0)]


def quat_from_axis_angle(axis, angle):
    n = math.sqrt(sum(a * a for a in axis))
    s = math.sin(angle / 2) / n
    return (math.cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s)


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def rotated_start(heading_deg):
    """INITIAL_ROT turned by heading_deg about the world vertical (y, NUE world)."""
    q = quat_mul(quat_from_axis_angle((0, 1, 0), math.radians(heading_deg)),
                 quat_from_axis_angle(INITIAL_ROT[:3], INITIAL_ROT[3]))
    w = max(-1.0, min(1.0, q[0]))
    angle = 2 * math.acos(w)
    s = math.sqrt(max(1e-12, 1 - w * w))
    return [q[1] / s, q[2] / s, q[3] / s, angle]


# Path progress (used for ER fitness shaping and stall detection)
STEM_START_Z = 0.35
JUNCTION_Z = -0.16                   # crossbar centre line
ARM_END_X = 0.38                     # furthest reachable |x| of the robot centre


def zone_of(x, z):
    if CROSSBAR_Z[0] <= z <= CROSSBAR_Z[1]:
        if x < LEFT_ZONE_X:
            return "LEFT"
        if x > RIGHT_ZONE_X:
            return "RIGHT"
    return None


class TMaze:
    def __init__(self, supervisor, show_labels=True):
        self.supervisor = supervisor
        self.show_labels = show_labels
        self.robot_node = supervisor.getFromDef("Controller")
        self.mark_node = supervisor.getFromDef("Mark")
        if self.robot_node is None or self.mark_node is None:
            sys.stderr.write("World must contain DEF Controller (e-puck) and DEF Mark nodes\n")
            sys.exit(1)
        self.trans_field = self.robot_node.getField("translation")
        self.rot_field = self.robot_node.getField("rotation")
        self.mark_trans_field = self.mark_node.getField("translation")
        self.walls = self._read_walls()

        self.emitter = supervisor.getDevice("emitter")
        self.receiver = supervisor.getDevice("receiver")
        self.receiver.enable(TIME_STEP)

        self.label, self.wheels, self.extra = "None", (0.0, 0.0), []
        self.ready = False
        self.trials_in_maze = {"A": 0, "B": 0}
        self.start = (0.0, 0.0)                  # (lateral offset mm, heading deg) of this trial

    # ------------------------------------------------------------------
    def _read_walls(self):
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
            best = min(best, math.sqrt(dx * dx + dz * dz))
        return best - ROBOT_RADIUS

    # ------------------------------------------------------------------
    def step(self):
        if self.supervisor.step(TIME_STEP) == -1:
            sys.exit(0)
        self.read_messages()

    def read_messages(self):
        while self.receiver.getQueueLength() > 0:
            message = self.receiver.getString()
            self.receiver.nextPacket()
            if not message.startswith("TM:"):
                continue
            body = message[3:]
            if body == "READY":
                self.ready = True
            elif body.startswith("S "):
                parts = body.split()
                self.label = parts[1]
                if len(parts) >= 4:
                    self.wheels = (float(parts[2]), float(parts[3]))
                self.extra = parts[4:]

    def send(self, text):
        self.emitter.send(("TM:" + text).encode("utf-8"))

    def show(self, text, line=0):
        if self.show_labels:
            self.supervisor.setLabel(line, text, 0.01, 0.01 + 0.05 * line, 0.08, 0xFFFFFF, 0.0, "Arial")

    def send_genome(self, genome):
        self.send("GENOME " + ",".join("%.6g" % v for v in genome))

    # ------------------------------------------------------------------
    def reset(self, maze):
        """Same robot pose, marker position and controller state every trial."""
        self.ready = False
        self.send("RESET")
        for _ in range(50):                      # wait for READY (normally 2 steps)
            self.step()
            if self.ready:
                break
        else:
            print("Warning: robot controller did not acknowledge RESET", flush=True)

        self.mark_trans_field.setSFVec3f(MAZES[maze]["mark"])
        self.mark_node.resetPhysics()
        if PERTURB:
            k = self.trials_in_maze[maze]
            self.start = START_PERTURBATIONS[k % len(START_PERTURBATIONS)]
        else:
            self.start = (0.0, 0.0)
        self.trials_in_maze[maze] += 1
        dx, dh = self.start
        self.trans_field.setSFVec3f([INITIAL_TRANS[0] + dx / 1000.0, INITIAL_TRANS[1], INITIAL_TRANS[2]])
        self.rot_field.setSFRotation(rotated_start(dh) if dh else INITIAL_ROT)
        self.robot_node.resetPhysics()
        # Let the robot settle on the floor before the trial starts. A robot that
        # ended the previous trial spinning can still be rocking after 3 steps, and its
        # first ground reading then looks like the black marker (gs ~300).
        for k in range(30):
            self.step()
            if k >= 4 and max(abs(v) for v in self.robot_node.getVelocity()) < 1e-3:
                break
        self.label, self.wheels, self.extra = "None", (0.0, 0.0), []

    def run_trial(self, maze, stop_at_zone=True, stop_label=None, stall_time=None,
                  log=False, title="", label_every=5):
        """
        Run one trial and return its measurements.

        The outcome is decided by the first reward zone the robot centre enters:
        SUCCESS (correct arm), WRONG_TURN (other arm) or TIMEOUT (none in 60 s).
        Path length, wheel effort and contacts are measured up to the end of the
        trial, which is the zone entry when stop_at_zone is True.
          stop_label  -- also end the trial when the robot reports this label for
                         5 steps (e.g. BBR's StopAtGoal) [only if stop_at_zone=False]
          stall_time  -- (evolution only) end early if path progress has not
                         improved for this many seconds
        """
        cfg = MAZES[maze]
        self.reset(maze)
        self.send("START")

        dt = TIME_STEP / 1000.0
        steps_max = int(round(TRIAL_DURATION / dt))
        res = {
            "maze": maze, "correct_arm": cfg["correct"], "arm_reached": "NONE",
            "time_to_zone_s": float("nan"), "steps_to_zone": -1, "trial_end_s": 0.0,
            "path_length_m": 0.0, "wheel_effort_rad": 0.0, "wall_contacts": 0,
            "contact_steps": 0, "min_clearance_mm": float("inf"),
            "stem_progress": 0.0, "arm_progress_left": 0.0, "arm_progress_right": 0.0,
            "stalled": False, "label_steps": {}, "label_first_s": {}, "rows": [],
            "start_dx_mm": self.start[0], "start_heading_deg": self.start[1],
        }
        prev = self.robot_node.getPosition()
        in_contact = False
        stop_steps = 0
        best_progress, best_progress_t = -1.0, 0.0
        for i in range(1, steps_max + 1):
            self.step()
            t = i * dt
            x, _, z = self.robot_node.getPosition()
            res["path_length_m"] += math.hypot(x - prev[0], z - prev[2])
            prev = (x, 0, z)
            label, (wl, wr) = self.label, self.wheels
            res["wheel_effort_rad"] += (abs(wl) + abs(wr)) * dt
            res["label_steps"][label] = res["label_steps"].get(label, 0) + 1
            res["label_first_s"].setdefault(label, t)

            clear = self.clearance(x, z)
            res["min_clearance_mm"] = min(res["min_clearance_mm"], 1000 * clear)
            touching = clear < CONTACT_DIST
            if touching:
                res["contact_steps"] += 1
                if not in_contact:
                    res["wall_contacts"] += 1
            in_contact = touching

            stem = min(1.0, max(0.0, (STEM_START_Z - z) / (STEM_START_Z - JUNCTION_Z)))
            res["stem_progress"] = max(res["stem_progress"], stem)
            if z < CROSSBAR_Z[1]:
                res["arm_progress_left"] = max(res["arm_progress_left"], min(1.0, max(0.0, -x / ARM_END_X)))
                res["arm_progress_right"] = max(res["arm_progress_right"], min(1.0, max(0.0, x / ARM_END_X)))

            if log:
                res["rows"].append(["%.3f" % t, "%.4f" % x, "%.4f" % z, label,
                                    "%.2f" % wl, "%.2f" % wr, ";".join(self.extra)])
            if self.show_labels and i % label_every == 0:
                self.show("%s %s  t = %4.1f s" % (title, cfg["label"], t), 0)
                self.show("active: %s" % label, 1)

            zone = zone_of(x, z)
            if zone is not None and res["arm_reached"] == "NONE":
                res["arm_reached"], res["time_to_zone_s"], res["steps_to_zone"] = zone, t, i
                if stop_at_zone:
                    break
            if stop_label is not None:
                stop_steps = stop_steps + 1 if label == stop_label else 0
                if stop_steps >= 5:
                    break
            if stall_time is not None:
                progress = res["stem_progress"] + max(res["arm_progress_left"], res["arm_progress_right"])
                if progress > best_progress + 0.01:
                    best_progress, best_progress_t = progress, t
                elif t - best_progress_t > stall_time:
                    res["stalled"] = True
                    break

        res["trial_end_s"] = t
        if res["arm_reached"] == "NONE":
            res["outcome"] = "TIMEOUT"
        elif res["arm_reached"] == cfg["correct"]:
            res["outcome"] = "SUCCESS"
        else:
            res["outcome"] = "WRONG_TURN"
        res["arm_progress_correct"] = res["arm_progress_left" if cfg["correct"] == "LEFT" else "arm_progress_right"]
        res["arm_progress_wrong"] = res["arm_progress_right" if cfg["correct"] == "LEFT" else "arm_progress_left"]
        self.send("RESET")                       # stop the robot until the next trial
        return res


TRIAL_FIELDS = ["trial", "maze", "correct_arm", "arm_reached", "outcome", "time_to_zone_s",
                "steps_to_zone", "trial_end_s", "path_length_m", "wheel_effort_rad",
                "wall_contacts", "contact_steps", "min_clearance_mm", "start_dx_mm", "start_heading_deg"]


def trial_row(trial, res):
    """One CSV row (TRIAL_FIELDS order) from a run_trial() result."""
    def num(v, fmt):
        return "" if v != v else fmt % v       # blank for NaN
    return [trial, res["maze"], res["correct_arm"], res["arm_reached"], res["outcome"],
            num(res["time_to_zone_s"], "%.2f"),
            res["steps_to_zone"] if res["steps_to_zone"] > 0 else "",
            "%.2f" % res["trial_end_s"], "%.3f" % res["path_length_m"],
            "%.1f" % res["wheel_effort_rad"], res["wall_contacts"], res["contact_steps"],
            "%.1f" % res["min_clearance_mm"], "%g" % res.get("start_dx_mm", 0.0),
            "%g" % res.get("start_heading_deg", 0.0)]


def summarise(results_by_maze):
    """Print a per-maze summary of a list of run_trial() results."""
    for maze in ("A", "B"):
        rs = results_by_maze.get(maze, [])
        if not rs:
            continue
        outcomes = [r["outcome"] for r in rs]
        wins = [r["time_to_zone_s"] for r in rs if r["outcome"] == "SUCCESS"]
        mean_t = sum(wins) / len(wins) if wins else float("nan")
        print("%-24s success %d/%d  wrong turn %d  timeout %d  contacts %d  mean time to zone %.2f s"
              % (MAZES[maze]["label"], len(wins), len(rs), outcomes.count("WRONG_TURN"),
                 outcomes.count("TIMEOUT"), sum(r["wall_contacts"] for r in rs), mean_t), flush=True)

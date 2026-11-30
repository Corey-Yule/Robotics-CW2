"""
epuck_bbr.py -- Behaviour-Based Robotics (BBR) controller for the T-maze robot-rat.

Task
----
T-Maze A (no black marker in the first corridor)  -> turn LEFT  at the junction.
T-Maze B (black marker in the first corridor)     -> turn RIGHT at the junction.

The cue (the black marker) is only visible while the robot is in the first
corridor, but the decision has to be made later at the junction. A purely
reactive controller cannot solve this, so the robot carries one bit of
working memory (``cue_seen``) that a perceptual behaviour sets and the
junction behaviour reads.

Architecture: subsumption-style fixed-priority arbitration (Brooks, 1986).
Every control step each behaviour looks at the sensors (and the shared
memory). A behaviour whose releaser condition holds proposes a pair of wheel
velocities, and the highest-priority proposing behaviour wins (it subsumes
the ones below it).

  priority  behaviour        releaser (active when ...)              motor output
  --------  ---------------  --------------------------------------  ------------------------------
  1 (top)   HaltAtGoal       phase == GOAL                           stop
  2         ArriveAtGoal     phase == ARM and wall ahead             stop, phase -> GOAL
  3         TurnAtJunction   phase == STEM and wall ahead, or TURN   spin toward the remembered side
  4         AvoidCollision   a wall is dangerously close             veer away from it
  5 (base)  FollowCorridor   always                                  drive forward, keep centred

  (perceptual) DetectCue     phase == STEM                           no motor output: sets cue_seen

Sensors used: 8 proximity sensors ps0..ps7 (walls) and 3 ground sensors
gs0..gs2 (black marker). Actuators: left/right wheel velocities, bounded to
+-MAX_WHEEL_SPEED (the same bound the ER controller uses: tanh output * 3).
No GPS, compass, camera or wheel encoders are used.

Running with the BBR supervisor (supervisor_bbr) the robot also obeys two
messages so that every trial starts from the same initial controller state:
  "BBR:RESET" -> clear all internal state, stop the wheels, wait.
  "BBR:START" -> start the behaviours.
Without a supervisor the robot starts on its own straight away.

Only the Python standard library and the Webots ``controller`` module are used.
"""

import os
from controller import Robot

# --------------------------------------------------------------------------
# Parameters
# --------------------------------------------------------------------------
TIME_STEP = 32                # ms, same as the ER controller
MAX_WHEEL_SPEED = 3.0         # rad/s, same motor bound as the ER controller
CRUISE_SPEED = 2.6            # rad/s, forward speed in the corridors
TURN_SPEED = 2.0              # rad/s, wheel speed when spinning on the spot

# Proximity sensors (raw Webots values, see the E-puckDistanceSensor lookup
# table: ~67 when nothing is within 7 cm, 235 at 3 cm, 384 at 2 cm,
# 601 at 1.5 cm, 1466 at 1 cm).
PS_AMBIENT = 70.0             # reading with no wall in range
WALL_SEEN = 100.0             # side reading above this = a wall is beside us
JUNCTION_THR = 330.0          # front reading: far wall of the T-junction ahead
FRONT_CLEAR = 110.0           # front reading below this = the way ahead is open
GOAL_THR = 330.0              # front reading: end wall of the chosen arm
DANGER_THR = 1000.0           # any front/diagonal reading above this = about to hit

# Corridor-following gains (applied to readings scaled by PS_SCALE)
PS_SCALE = 300.0
K_CENTRE = 1.2                # balance the two side sensors (ps2 vs ps5)
K_ALIGN = 1.0                 # balance the two diagonal sensors (ps1 vs ps6)
SIDE_TARGET = None            # set from the first steps (centred side reading)

# Junction turn: a ballistic turn of at least MIN_TURN_STEPS (~70 degrees),
# finished once the front sensors see the open arm ahead.
MIN_TURN_STEPS = 22
MAX_TURN_STEPS = 60

# Ground sensors (black marker detection). The floor reference is calibrated
# on the first steps of each trial, so the threshold adapts to the lighting.
CALIB_STEPS = 5
CUE_RATIO = 0.6               # dark if mean(gs) < CUE_RATIO * floor reference
CUE_ABS_THR = 500.0           # fallback threshold if no calibration yet
CUE_CONFIRM_STEPS = 2         # consecutive dark readings needed (debounce)

DEBUG = os.environ.get("BBR_DEBUG", "0") == "1"

# Phases of the task (state of the augmented finite-state machine)
WAIT, STEM, TURN, ARM, GOAL = "WAIT", "STEM", "TURN", "ARM", "GOAL"
LEFT, RIGHT = "LEFT", "RIGHT"


def clip(value, bound=MAX_WHEEL_SPEED):
    return max(-bound, min(bound, value))


def nearness(raw):
    """Map a raw proximity reading to 0 (nothing in range) .. ~1+ (very close)."""
    return max(0.0, raw - PS_AMBIENT) / PS_SCALE


class Percept:
    """One snapshot of the sensors, shared by all behaviours in a step."""

    def __init__(self, ps, gs):
        self.ps = ps
        self.gs = gs
        self.front = max(ps[0], ps[7])
        self.left_side = ps[5]
        self.right_side = ps[2]
        self.left_diag = ps[6]
        self.right_diag = ps[1]
        self.ground = sum(gs) / 3.0


class BBRController:
    def __init__(self, robot):
        self.robot = robot

        self.left_motor = robot.getDevice("left wheel motor")
        self.right_motor = robot.getDevice("right wheel motor")
        for motor in (self.left_motor, self.right_motor):
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)

        self.ps = [robot.getDevice("ps%d" % i) for i in range(8)]
        for sensor in self.ps:
            sensor.enable(TIME_STEP)
        self.gs = [robot.getDevice("gs%d" % i) for i in range(3)]
        for sensor in self.gs:
            sensor.enable(TIME_STEP)

        self.emitter = robot.getDevice("emitter")
        self.receiver = robot.getDevice("receiver")
        self.receiver.enable(TIME_STEP)

        # Behaviours in priority order (highest first).
        self.behaviours = [
            ("HaltAtGoal", self.halt_at_goal),
            ("ArriveAtGoal", self.arrive_at_goal),
            ("TurnAtJunction", self.turn_at_junction),
            ("AvoidCollision", self.avoid_collision),
            ("FollowCorridor", self.follow_corridor),
        ]

        self.reset_state(phase=STEM)

    # ------------------------------------------------------------------
    # Internal state
    # ------------------------------------------------------------------
    def reset_state(self, phase):
        """Put the controller back to its initial state."""
        self.phase = phase
        self.cue_seen = False          # the one bit of working memory
        self.dark_steps = 0
        self.turn_dir = None
        self.turn_steps = 0
        self.run_steps = 0
        self.floor_samples = []
        self.floor_ref = None
        self.side_target = SIDE_TARGET
        self.side_samples = []
        self.active = "None"
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

    # ------------------------------------------------------------------
    # Perceptual behaviour (no motor output)
    # ------------------------------------------------------------------
    def calibrate(self, p):
        """Learn the white-floor and centred-corridor readings on the first steps."""
        if self.floor_ref is None:
            self.floor_samples.append(p.ground)
            if len(self.floor_samples) >= CALIB_STEPS:
                self.floor_ref = sum(self.floor_samples) / len(self.floor_samples)
        if self.side_target is None:
            self.side_samples.append(0.5 * (nearness(p.left_side) + nearness(p.right_side)))
            if len(self.side_samples) >= CALIB_STEPS:
                self.side_target = sum(self.side_samples) / len(self.side_samples)

    def detect_cue(self, p):
        """DetectCue: while in the first corridor, remember if the floor goes black."""
        if self.phase != STEM or self.cue_seen:
            return
        threshold = CUE_RATIO * self.floor_ref if self.floor_ref else CUE_ABS_THR
        if p.ground < threshold:
            self.dark_steps += 1
            if self.dark_steps >= CUE_CONFIRM_STEPS:
                self.cue_seen = True
                self.send("EVT cue_detected ground=%.0f thr=%.0f" % (p.ground, threshold))
        else:
            self.dark_steps = 0

    # ------------------------------------------------------------------
    # Motor behaviours: return (left, right) wheel speeds, or None if inactive
    # ------------------------------------------------------------------
    def halt_at_goal(self, p):
        if self.phase == GOAL:
            return 0.0, 0.0
        return None

    def arrive_at_goal(self, p):
        if self.phase == ARM and p.front > GOAL_THR:
            self.phase = GOAL
            self.send("EVT goal_reached front=%.0f" % p.front)
            return 0.0, 0.0
        return None

    def turn_at_junction(self, p):
        if self.phase == STEM and p.front > JUNCTION_THR:
            # Releaser: the far wall of the T-junction is ahead. Decide using memory.
            self.phase = TURN
            self.turn_dir = RIGHT if self.cue_seen else LEFT
            self.turn_steps = 0
            self.send("EVT junction turn=%s cue=%d" % (self.turn_dir, int(self.cue_seen)))
        if self.phase != TURN:
            return None

        self.turn_steps += 1
        done = (self.turn_steps >= MIN_TURN_STEPS and p.front < FRONT_CLEAR) \
            or self.turn_steps >= MAX_TURN_STEPS
        if done:
            self.phase = ARM
            self.send("EVT turn_done steps=%d" % self.turn_steps)
            return None  # hand over to the behaviours below in this same step
        if self.turn_dir == LEFT:
            return -TURN_SPEED, TURN_SPEED
        return TURN_SPEED, -TURN_SPEED

    def avoid_collision(self, p):
        left = max(p.ps[7], p.ps[6], p.ps[5])
        right = max(p.ps[0], p.ps[1], p.ps[2])
        if max(left, right) < DANGER_THR:
            return None
        # Back off slightly while turning away from the closer side.
        if left > right:
            return 0.3 * TURN_SPEED, -TURN_SPEED
        return -TURN_SPEED, 0.3 * TURN_SPEED

    def follow_corridor(self, p):
        """Drive forward and keep centred between the walls (one or two walls)."""
        n_left, n_right = nearness(p.left_side), nearness(p.right_side)
        left_seen, right_seen = p.left_side > WALL_SEEN, p.right_side > WALL_SEEN
        target = self.side_target if self.side_target is not None else 0.0

        # Positive error = too close to the LEFT wall -> steer right.
        if left_seen and right_seen:
            error = n_left - n_right
        elif left_seen:
            error = n_left - target
        elif right_seen:
            error = target - n_right
        else:
            error = 0.0
        # Diagonal sensors anticipate a misaligned heading.
        align = nearness(p.left_diag) - nearness(p.right_diag)

        steer = K_CENTRE * error + K_ALIGN * align
        steer = max(-0.6 * CRUISE_SPEED, min(0.6 * CRUISE_SPEED, steer))
        return CRUISE_SPEED + steer, CRUISE_SPEED - steer

    # ------------------------------------------------------------------
    # Arbitration and main loop
    # ------------------------------------------------------------------
    def arbitrate(self, p):
        for name, behaviour in self.behaviours:
            command = behaviour(p)
            if command is not None:
                return name, command
        return "None", (0.0, 0.0)

    def send(self, text):
        self.emitter.send(("BBR:" + text).encode("utf-8"))

    def handle_messages(self):
        while self.receiver.getQueueLength() > 0:
            message = self.receiver.getString()
            self.receiver.nextPacket()
            if message == "BBR:RESET":
                self.reset_state(phase=WAIT)
                self.send("READY")
            elif message == "BBR:START" and self.phase == WAIT:
                self.phase = STEM

    def read_sensors(self):
        return Percept([s.getValue() for s in self.ps], [s.getValue() for s in self.gs])

    def run(self):
        while self.robot.step(TIME_STEP) != -1:
            self.handle_messages()
            if self.phase == WAIT:
                self.left_motor.setVelocity(0.0)
                self.right_motor.setVelocity(0.0)
                continue

            p = self.read_sensors()
            self.run_steps += 1
            self.calibrate(p)
            self.detect_cue(p)
            name, (left, right) = self.arbitrate(p)
            self.active = name
            self.left_motor.setVelocity(clip(left))
            self.right_motor.setVelocity(clip(right))

            self.send("S %s %s %d" % (name, self.phase, int(self.cue_seen)))
            if DEBUG and self.run_steps % 5 == 0:
                print("[%4d] %-14s %-4s cue=%d ps=%s gs=%s" % (
                    self.run_steps, name, self.phase, self.cue_seen,
                    [int(v) for v in p.ps], [int(v) for v in p.gs]))


if __name__ == "__main__":
    BBRController(Robot()).run()

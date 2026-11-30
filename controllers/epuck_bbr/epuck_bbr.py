"""
epuck_bbr.py -- Behaviour-Based Robotics (BBR) controller for the T-maze robot-rat.

Task
----
T-Maze A (no black marker in the first corridor)  -> turn LEFT  at the junction.
T-Maze B (black marker in the first corridor)     -> turn RIGHT at the junction.

Subsumption architecture (Brooks, 1986), purely reactive
---------------------------------------------------------
Every 32 ms each behaviour checks its releaser on the *current* sensor
readings only. The highest-priority released behaviour drives the wheels and
suppresses all lower layers. There is no internal state: no marker flag, no
stored turning direction, no task phase, no timers.

  layer  behaviour        releaser (current sensors)                     motor output
  -----  ---------------  ---------------------------------------------  ------------------------------
  6 top  StopAtGoal       wall ahead AND walls on both sides             stop (dead end of an arm)
  5      AvoidCollision   a front/diagonal sensor dangerously close      veer away from that wall
  4      TurnAtJunction   wall ahead (or wall on a diagonal while        spin away from the more
                          not between two walls)                         blocked side
  3      CueReflex        ground black AND right wall not yet alongside  veer right
  2      TurnIntoOpening  nearer wall alongside but ended ahead          angle toward the gap
                          (its diagonal sensor sees nothing)             (never closer to the wall)
  1      FollowWall       nearer wall alongside                          hug it (left wall on a tie)
  0 base Cruise           always                                         drive straight

How the cue reaches the junction without memory
-----------------------------------------------
The information is carried by the robot's body in the environment
(situated / embodied memory), through behaviour interaction:
  * FollowWall hugs the LEFT wall by default, and keeps hugging whichever wall
    is clearly nearer. Hugging is bistable: once the robot is on one wall it
    stays there.
  * In T-Maze B, CueReflex fires while the robot is over the black marker and
    moves it across to the RIGHT wall. When the marker ends, FollowWall finds
    the right wall nearer and keeps it there (measured: x = 0.9 mm in Maze A,
    16.2 mm in Maze B).
  * At the end of the stem the hugged wall ends first in that side's diagonal
    sensor, which releases TurnIntoOpening: the robot leaves the stem angled
    ~7 degrees toward the side it was hugging. With no wall alongside, nothing
    straightens it (Cruise keeps the angle).
  * At the far wall of the T, TurnAtJunction spins away from the more blocked
    side. The angle makes the hugged side the less blocked one, and spinning
    that way only increases the asymmetry, so the turn completes into that arm.
  * In the arm, FollowWall drives to the end; walls ahead and on both sides
    release StopAtGoal.

Sensors: ps0..ps7 (walls), gs0..gs2 (black marker). Actuators: two wheel
velocities, bounded to +-MAX_WHEEL_SPEED (same bound as the ER controller:
tanh output * 3). No GPS, compass, camera or wheel encoders.

With the BBR supervisor the robot obeys "BBR:RESET" (stop and wait) and
"BBR:START" (go), so every trial starts from the same pose and state.
Without a supervisor it starts straight away.

Only the Python standard library and the Webots ``controller`` module are used.
"""

import os
from controller import Robot

# --------------------------------------------------------------------------
# Parameters
# --------------------------------------------------------------------------
TIME_STEP = 32                # ms, same as the ER controller
MAX_WHEEL_SPEED = 3.0         # rad/s, same motor bound as the ER controller
CRUISE_SPEED = 2.6            # rad/s forward speed
TURN_SPEED = 2.0              # rad/s wheel speed when spinning on the spot

# Proximity readings (raw). ~67 = nothing within 7 cm; centred in the stem the
# side sensors read ~230-290 and the diagonal sensors ~115-130.
WALL_SEEN = 150.0             # lateral reading above this = wall alongside
DIAG_OPEN = 90.0              # diagonal reading below this = no wall ahead on that side
FRONT_BLOCKED = 330.0         # max(ps0, ps7) above this = wall ~2 cm ahead
DIAG_BLOCKED = 320.0          # max(ps1, ps6) above this, outside a corridor = keep spinning
DANGER = 1300.0               # any front/diagonal reading above this = about to touch

# FollowWall: hug the nearer wall (left on a tie). Parallel to a wall with a
# ~9 mm body gap the side sensor reads ~410 and the diagonal sensor ~190.
# The diagonal reading reacts strongly to heading, so it gets the larger gain.
LAT_TARGET = 410.0
DIAG_TARGET = 190.0
K_LAT = 0.002                 # rad/s per reading unit (distance error)
K_DIAG = 0.006                # rad/s per reading unit (heading error)
MAX_STEER = 1.2               # rad/s
LAT_ERR_MAX = 150.0           # cap on the distance error so heading damping still acts
SWITCH_MARGIN = 150.0         # right wall must be this much nearer to be followed

# TurnIntoOpening: angle toward the gap, but never let the side reading exceed
# LAT_LIMIT, so the robot tilts without being dragged into the wall end.
LAT_LIMIT = 520.0
K_OPEN = 0.008
OPEN_MAX_STEER = 0.6

# CueReflex: veer right while the floor is black
GROUND_BLACK = 550.0          # white floor ~845, black marker ~310
CUE_STEER = 0.30              # rad/s

DEBUG = os.environ.get("BBR_DEBUG", "0") == "1"


def clip(value, bound=MAX_WHEEL_SPEED):
    return max(-bound, min(bound, value))


def cap(error, bound=None):
    bound = LAT_ERR_MAX if bound is None else bound
    return max(-bound, min(bound, error))


def nearer_side(ps):
    """LEFT unless the right wall is clearly nearer (fixed preference, not memory)."""
    return "RIGHT" if ps[2] > ps[5] + SWITCH_MARGIN else "LEFT"


class BBRController:
    def __init__(self, robot):
        self.robot = robot
        self.left_motor = robot.getDevice("left wheel motor")
        self.right_motor = robot.getDevice("right wheel motor")
        for motor in (self.left_motor, self.right_motor):
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)

        self.ps = [robot.getDevice("ps%d" % i) for i in range(8)]
        self.gs = [robot.getDevice("gs%d" % i) for i in range(3)]
        for sensor in self.ps + self.gs:
            sensor.enable(TIME_STEP)

        self.emitter = robot.getDevice("emitter")
        self.receiver = robot.getDevice("receiver")
        self.receiver.enable(TIME_STEP)

        # Layers, highest priority first.
        self.layers = [
            ("StopAtGoal", self.stop_at_goal),
            ("AvoidCollision", self.avoid_collision),
            ("TurnAtJunction", self.turn_at_junction),
            ("CueReflex", self.cue_reflex),
            ("TurnIntoOpening", self.turn_into_opening),
            ("FollowWall", self.follow_wall),
            ("Cruise", self.cruise),
        ]
        self.running = True   # only used for the supervisor's RESET/START handshake

    # ------------------------------------------------------------------
    # Behaviours: each returns (left, right) wheel speeds, or None if not released.
    # They read only the current readings: ps = proximity ps0..ps7, gs = ground gs0..gs2.
    # (self.running below is only the supervisor's trial start/stop switch; it
    # carries no task information.)
    # ------------------------------------------------------------------
    @staticmethod
    def stop_at_goal(ps, gs):
        """Dead end: wall ahead and walls on both sides (end of an arm)."""
        if max(ps[0], ps[7]) > FRONT_BLOCKED and ps[5] > WALL_SEEN and ps[2] > WALL_SEEN:
            return 0.0, 0.0
        return None

    @staticmethod
    def avoid_collision(ps, gs):
        left = max(ps[6], ps[7])
        right = max(ps[0], ps[1])
        if max(left, right) < DANGER:
            return None
        if left > right:                        # about to touch on the left -> veer right
            return TURN_SPEED, 0.3 * TURN_SPEED
        return 0.3 * TURN_SPEED, TURN_SPEED

    @staticmethod
    def turn_at_junction(ps, gs):
        """Wall ahead: spin away from whichever side is more blocked right now."""
        in_corridor = ps[5] > WALL_SEEN and ps[2] > WALL_SEEN
        diag_wall_ahead = max(ps[1], ps[6]) > DIAG_BLOCKED and not in_corridor
        if max(ps[0], ps[7]) <= FRONT_BLOCKED and not diag_wall_ahead:
            return None
        left_block = ps[7] + ps[6] + ps[5]
        right_block = ps[0] + ps[1] + ps[2]
        if right_block >= left_block:
            return -TURN_SPEED, TURN_SPEED      # spin left
        return TURN_SPEED, -TURN_SPEED          # spin right

    @staticmethod
    def cue_reflex(ps, gs):
        """Black floor: veer toward the right wall (until it runs alongside)."""
        if sum(gs) / 3.0 >= GROUND_BLACK or ps[2] > LAT_TARGET or ps[1] > DIAG_TARGET + 60:
            return None
        return CRUISE_SPEED + CUE_STEER, CRUISE_SPEED - CUE_STEER

    @staticmethod
    def turn_into_opening(ps, gs):
        """The nearer wall still runs alongside but has ended ahead: angle toward the gap."""
        if nearer_side(ps) == "LEFT":
            if ps[5] > WALL_SEEN and ps[6] < DIAG_OPEN:
                steer = max(0.0, min(OPEN_MAX_STEER, K_OPEN * (LAT_LIMIT - ps[5])))
                return CRUISE_SPEED - steer, CRUISE_SPEED + steer
        elif ps[2] > WALL_SEEN and ps[1] < DIAG_OPEN:
            steer = max(0.0, min(OPEN_MAX_STEER, K_OPEN * (LAT_LIMIT - ps[2])))
            return CRUISE_SPEED + steer, CRUISE_SPEED - steer
        return None

    @staticmethod
    def follow_wall(ps, gs):
        """Hug the nearer wall (bistable: whichever wall the robot is on, it stays on)."""
        if nearer_side(ps) == "LEFT":
            if ps[5] < WALL_SEEN:
                return None
            away = K_LAT * cap(ps[5] - LAT_TARGET) + K_DIAG * (ps[6] - DIAG_TARGET)
            steer = away                          # >0 = steer right, away from the left wall
        else:
            if ps[2] < WALL_SEEN:
                return None
            away = K_LAT * cap(ps[2] - LAT_TARGET) + K_DIAG * (ps[1] - DIAG_TARGET)
            steer = -away                         # <0 = steer left, away from the right wall
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        return CRUISE_SPEED + steer, CRUISE_SPEED - steer

    @staticmethod
    def cruise(ps, gs):
        return CRUISE_SPEED, CRUISE_SPEED

    # ------------------------------------------------------------------
    def arbitrate(self, ps, gs):
        for name, behaviour in self.layers:
            command = behaviour(ps, gs)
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
                self.running = False
                self.left_motor.setVelocity(0.0)
                self.right_motor.setVelocity(0.0)
                self.send("READY")
            elif message == "BBR:START":
                self.running = True

    def run(self):
        step = 0
        while self.robot.step(TIME_STEP) != -1:
            self.handle_messages()
            if not self.running:
                continue
            ps = [s.getValue() for s in self.ps]
            gs = [s.getValue() for s in self.gs]
            name, (left, right) = self.arbitrate(ps, gs)
            left, right = clip(left), clip(right)
            self.left_motor.setVelocity(left)
            self.right_motor.setVelocity(right)
            self.send("S %s %.3f %.3f" % (name, left, right))
            step += 1
            if DEBUG and step % 3 == 0:
                print("[%4d] %-14s ps=%s gs=%s" % (step, name, [int(v) for v in ps],
                                                   [int(v) for v in gs]))


if __name__ == "__main__":
    BBRController(Robot()).run()

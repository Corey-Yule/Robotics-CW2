# Report / poster sections

Copy-paste material, added after each task. Every section stands on its own.
Numbers come from `controllers/supervisor_bbr/results/` (the 20-per-maze run).
Figures are in `report_figures/`.

---

## Task 1 — Behaviour-Based Robotics (BBR) controller

### 1.1 T-maze problem and e-puck setup

The robot-rat is the standard Webots e-puck. It has eight infra-red proximity sensors (ps0–ps7) for walls, three downward ground sensors (gs0–gs2) for the floor marker, and two independently driven wheels. The T-maze is the supplied, unmodified world. A 10.7 cm wide stem runs from the start position (x = 0.007 m, z = 0.35 m, facing up the stem) to a 10.5 cm wide crossbar, and the reward zones are at the two ends of the crossbar. The e-puck is 7.4 cm wide, so it has only about 1.6 cm of free space on each side in the stem.

In T-Maze A the black marker is hidden below the floor and the correct arm is the left one. In T-Maze B the marker is visible on the stem floor (z ≈ 0.15–0.23 m) and the correct arm is the right one. The robot can sense the marker only in the stem, about 8 s before it reaches the junction. When it gets there, its sensor readings at the junction are the same in both mazes. The cue therefore has to influence an action it can no longer sense. No GPS is used, and the robot never receives its own position.

**Poster version:** E-puck, 8 proximity + 3 ground sensors, wheel speeds within ±3 rad/s. Black marker in the stem → turn right; no marker → turn left. The cue is out of sight long before the decision point.

### 1.2 Robot behaviours (1.B)

The controller has seven behaviours. Every 32 ms, each one checks its releaser condition against the **current** sensor readings only.

| Layer | Behaviour | Releaser (active when…) | Motor output | Why it is needed |
|---|---|---|---|---|
| 6 (top) | **StopAtGoal** | wall ahead (front > 330) and walls on both sides (side > 150) | stop | Only the end of an arm is a dead end, so stopping there marks the goal reached |
| 5 | **AvoidCollision** | a front or diagonal sensor > 1300 (wall under ~1 cm away) | veer away from that side | Safety layer; it must override everything that moves the robot |
| 4 | **TurnAtJunction** | wall ahead, or a diagonal sensor sees a wall while the robot is not between two walls | spin on the spot away from the more blocked side | Makes the 90° turn at the T. The direction is decided by the robot's current angle (see 1.3) |
| 3 | **CueReflex** | floor black (mean gs < 550) and the right wall is not yet alongside | veer right | The only behaviour that senses the cue. It moves the robot across to the right wall |
| 2 | **TurnIntoOpening** | the nearer wall is still alongside, but its diagonal sensor sees nothing (the wall ends ahead) | angle ~7° toward the gap, without getting closer to the wall | Turns "which wall am I on" into "which way am I angled" before the walls end |
| 1 | **FollowWall** | the nearer wall is alongside | hug it at a ~9 mm gap (left wall on a tie) | Keeps the robot on one wall. It is bistable: once on a wall, the robot stays on it |
| 0 (base) | **Cruise** | always | drive straight | Crosses open space without changing the robot's angle |

**Poster version:** Seven reactive behaviours. A reflex moves the robot to the right wall when it drives over black; wall-hugging keeps it there; the end of the hugged wall angles the robot toward that side; the junction spin follows the angle.

### 1.3 Subsumption diagram, priorities and dependencies (1.C)

**Figure:** `report_figures/bbr_subsumption.svg` (PNG version alongside).

**Priorities.** The layers use fixed-priority suppression, as in Brooks (1986). The highest released layer drives the wheels and its output replaces those of all layers below it.

- **StopAtGoal** is on top so that the robot rests once it reaches the end of an arm.
- **AvoidCollision** comes next so that no task behaviour can drive the robot into a wall.
- **TurnAtJunction** outranks the corridor behaviours, because a wall ahead overrides "keep going".
- **CueReflex** outranks wall-following, because it has to pull the robot off the left wall.
- **TurnIntoOpening** outranks **FollowWall,** which would otherwise straighten the angle it creates.
- **Cruise** is the default when no other behaviour is released.

**Dependencies between layers.** Layers do not pass data to each other. Each one depends on the others only through suppression and through the changes they make to the robot's position in the maze. The chain that solves the task:

1. **FollowWall** keeps the robot on the left wall by default. It continues to hug whichever wall is clearly nearer.
2. **CueReflex** (Maze B only) briefly suppresses FollowWall while the robot is over the marker, moving it to the right wall. When the marker ends, FollowWall takes over again, now on the right wall, and holds it there for the rest of the stem.
3. **TurnIntoOpening** is released by the end of whichever wall the robot is hugging. It angles the robot toward that side. Beyond the stem nothing is alongside, so only Cruise is released and the angle is kept.
4. **TurnAtJunction** is released by the far wall. It spins away from the more blocked side. Because of the angle, that is the side the robot was hugging. The spin only increases the asymmetry, so the turn completes into that arm.
5. **FollowWall** drives along the arm, and the dead end releases **StopAtGoal.**

**No memory variable.** The controller stores nothing between control steps. There is no marker flag, no turn-direction variable, no task phase and no timer. The only variable is a start/stop switch that the supervisor uses to begin and end trials, and it carries no task information. The cue is held by the robot's body in the environment. First it is held by which wall the robot hugs (lateral position), and then by which way the robot is angled at the junction (heading). This is situated, or embodied, memory: the environment acts as the storage medium.

**Poster version:** Higher layers suppress lower ones. The cue is never stored. It is held by which wall the robot hugs, then by its angle at the junction, and the turn follows from that.

### 1.4 Parameter choice

All thresholds come from measured readings in the supplied world:
- The sensor reads about 67 with no wall in range.
- In a centred position the side sensors read about 230–290.
- Hugging a wall at a 9 mm gap gives about 410 on that side and about 190 on the diagonal.
- The white floor reads about 845 on the ground sensors, and the marker about 310.

The specific settings:
- **Cue threshold:** 550, roughly midway between floor and marker.
- **Wall-switch margin:** 150. The left wall stays preferred unless the right side reading is 150 higher. The measured gap while hugging is about 220, so hugging is stable.
- **FollowWall gains:** the diagonal sensor (heading) gets three times the gain of the side sensor (distance). This damps oscillation in the narrow corridor.
- **TurnIntoOpening:** may steer only while the side reading stays below 520. The robot therefore tilts without being dragged into the end of the wall.
- **Wheel speeds:** clipped to ±3 rad/s, the same bound as the ER controller (tanh × 3).

### 1.5 Evaluation protocol (shared by all three approaches)

- **Identical starting conditions:** Before each trial the supervisor tells the controller to RESET, which stops the wheels, and waits for its READY reply. It then resets the robot pose to (0.007, 0, 0.35) with rotation (−0.5, 0.5, 0.5, 2.09), the marker height and the physics, and finally sends START. These are the pose and marker values of the supplied ER supervisor.
- **Limits:** 60 s per trial, a 32 ms time step, and wheel speeds within ±3 rad/s.
- **Reward zones:** The crossbar band z ∈ [−0.212, −0.107] m, with x < −0.25 m for the left zone and x > 0.25 m for the right zone. Zones are judged from the robot centre, using the supervisor's position, which is used only for scoring.
- **Outcomes:** *Success* = the first reward zone entered is the correct arm. *Wrong turn* = the first zone entered is the wrong arm. *Timeout* = no zone is entered within 60 s.
- **Wall contact:** The robot body (radius 37 mm) comes within 2 mm of a wall. Wall positions are read from the world file. Contacts are counted as separate events, and the minimum clearance is also recorded.
- **Wheel effort:** Σ(|ωL| + |ωR|)·Δt over the trial, in radians of wheel rotation.
- **Also logged:** time and steps to the reward zone, path length, and the steps spent in each behaviour. The trajectory log records x, z, the active behaviour and both wheel commands at every step.

### 1.6 BBR results (20 trials per maze, no perturbation)

| Metric | T-Maze A (no marker) | T-Maze B (marker) |
|---|---|---|
| Success (correct arm) | 20/20 (100%) | 20/20 (100%) |
| Wrong turns / timeouts | 0 / 0 | 0 / 0 |
| Wall contacts | 0 | 0 |
| Minimum wall clearance | 5.1 ± 0.2 mm (worst 4.9) | 5.1 ± 0.2 mm (worst 4.6) |
| Time to reward zone | 15.52 ± 0.03 s (15.49–15.55) | 15.42 ± 0.16 s (15.26–15.68) |
| Steps to reward zone (32 ms) | 485 ± 1 | 482 ± 5 |
| Stopped at arm end | 18.06 ± 0.08 s | 18.03 ± 0.20 s |
| Path length | 0.880 ± 0.001 m | 0.869 ± 0.001 m |
| Wheel effort | 91.4 ± 0.2 rad | 91.1 ± 0.9 rad |

Values are mean ± SD (range).

**Share of control steps won by each behaviour:**

| Behaviour | Maze A | Maze B |
|---|---|---|
| FollowWall | 83.5% | 74.4% |
| CueReflex | 0% | 8.1% |
| TurnIntoOpening | 5.4% | 6.2% |
| Cruise | 5.2% | 5.4% |
| TurnAtJunction | 4.7% | 4.7% |
| StopAtGoal | 1.2% | 1.1% |
| AvoidCollision | 0% | 0% |

AvoidCollision never had to fire.

**Variability:** Without perturbation, the only randomness is the built-in Webots sensor noise, so the spread is small. Maze B varies more (SD 0.16 s) because the robot crosses the corridor on the marker. The robustness test is still to be done (see the pending list).

**Poster version:** BBR: 100% correct in both mazes (20/20 each), 0 wrong turns, 0 wall contacts (≥ 4.6 mm clearance), reward zone in ~15.5 s, path ~0.87–0.88 m.

### 1.7 Evidence that the body carries the cue

| Measured over 20 trials per maze | Maze A | Maze B |
|---|---|---|
| Lateral position halfway up the stem (z = 0) | x = 0.9 ± 0.1 mm (left wall) | x = 16.2 ± 0.1 mm (right wall) |
| CueReflex first released | never | 1.79 s, every trial |
| Heading as TurnAtJunction is released | −7.0 ± 0.6° (angled left) | +6.3 ± 0.7° (angled right) |
| First spin direction at the junction | left, 20/20 | right, 20/20 |

The two mazes differ only in where the robot is in the corridor (1.5 cm apart) and how it is angled (about 13° apart). Nothing inside the controller differs. The cue's effect reaches the decision about 8.4 s (≈ 260 steps) after the marker was sensed, carried entirely through the robot–environment loop.

**Representative trajectories** (robot centre x, z in metres):

| Event | Maze A | Maze B |
|---|---|---|
| Start | 0.0 s, (0.007, 0.350) | 0.0 s, (0.007, 0.350) |
| On the left wall (FollowWall) | 2.0 s, (0.000, 0.248) | 0.0–1.8 s, (0.000, 0.261) |
| Marker: CueReflex released | — | 1.8 s, (0.000, 0.261) |
| Brief TurnIntoOpening while settling | — | 3.2–3.3 s, z ≈ 0.19 |
| On the right wall (FollowWall) | — | 6.0 s, (0.016, 0.046) |
| Hugged wall ends: TurnIntoOpening | 8.1 s, (0.001, −0.067) | 8.2 s, z ≈ −0.067 |
| Far wall: TurnAtJunction | 10.0 s, (−0.009, −0.164) | 10.1 s, (0.025, −0.165) |
| Stopped at end of arm (StopAtGoal) | 17.8 s, (−0.371, −0.167) | 17.8 s, (0.375, −0.167) |

These are trials 1 (Maze A) and 2 (Maze B) of the final run. In every Maze B trial TurnIntoOpening also fires for 4–7 steps in mid-stem, just after the reflex. FollowWall angles the robot slightly away from the right wall, the right diagonal sensor briefly sees nothing, and TurnIntoOpening steers it back. This damps the robot onto the right wall. It is the same releaser rule doing a second job, which is typical of how reactive behaviours interact.

### 1.8 BBR points for the critical comparison

- **How the cue influences later action:** Indirectly, through the environment. CueReflex changes where the robot is, wall-hugging preserves that, and the junction behaviours act on it. No part of the controller represents "marker seen".
- **Behaviour activation and persistence:** Persistence comes from the dynamics of the robot in the maze, not from internal state. Hugging is bistable (the robot stays on whichever wall it is on), and the junction spin is self-reinforcing (turning makes the turn side even less blocked). Each behaviour releases and suppresses step by step, and none latches on.
- **Interpretability:** High. Every step's active behaviour is logged, the chain of cause and effect can be measured directly (table 1.7), and each failure can be traced to a specific releaser or threshold.
- **Implementation effort:** Hand design, which needed detailed knowledge of the sensor responses and the maze geometry. The embodied-memory design took several measure-and-adjust iterations in simulation. There was no training.
- **Computational cost:** No training or evolution cost. At runtime each 32 ms step needs 11 sensor reads, 7 releaser checks and a few tens of arithmetic operations.
- **Limitations:**
  - The design depends on this maze's geometry. The narrow corridor makes wall-hugging bistable, and both stem walls end at the same point.
  - The decision rests on a small angle (about 6–7°). Perturbations that disturb the robot's angle or sensor readings near the junction are the expected failure mode, so the robustness test should probe exactly this.
  - The thresholds would need re-measuring on a real e-puck.

---

## Pending (to fill as tasks are completed)

- [ ] Task 2: ER controller, fitness and evolution (training cost vs runtime cost)
- [ ] Task 3: SNN model and neural memory
- [ ] Shared perturbation (e.g. sensor noise or small start-heading variation) and robustness results for all three
- [ ] Side-by-side comparison table and trajectory figure (BBR data ready in `bbr_trajectories.csv`)
- [x] Collision/wall-contact and wheel-effort metrics in the protocol (BBR measured)

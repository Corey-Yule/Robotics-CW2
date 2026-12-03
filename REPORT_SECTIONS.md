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
- **End of a trial:** The trial ends at the first reward-zone entry, or at 60 s. Path length, wheel effort and contacts are therefore measured over the same part of the task for every approach. The same code (`controllers/tmaze_common/tmaze_trials.py`) runs and scores the trials for BBR, ER and SNN.
- **Wall contact:** The robot body (radius 37 mm) comes within 2 mm of a wall. Wall positions are read from the world file. Contacts are counted as separate events, and the minimum clearance is also recorded.
- **Wheel effort:** Σ(|ωL| + |ωR|)·Δt over the trial, in radians of wheel rotation.
- **Also logged:** time and steps to the reward zone, path length, and the steps spent in each behaviour. The trajectory log records x, z, the active behaviour and both wheel commands at every step.

### 1.6 BBR results (20 trials per maze, no perturbation)

> ⚠ These numbers were measured before trials were made to end at reward-zone entry. Then, path, effort and time ran on to the robot's stop at the end of the arm. Outcomes and contacts are unaffected. The table will be refreshed under the shared protocol when the final comparison is run. Time to reward zone will stay about the same, while path length and effort will come out shorter (about 0.75 m and 79 rad).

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

## Task 2 — Evolutionary Robotics (ER) controller

Numbers come from `controllers/supervisor_er/runs/run1..3/` (evolution) and `controllers/supervisor_er/results/` (the final controller, 20 trials per maze). Figures: `er_fitness`, `er_outcomes`, `er_seeds`, `er_hidden` and `trajectories` in `report_figures/`.

### 2.1 Controller architecture, inputs, outputs and representation (2.A)

The evolved controller is a small **recurrent (Elman) neural network** that maps sensor readings to the two wheel speeds every 32 ms:

- h(t) = tanh(W_in·x(t) + W_rec·h(t−1) + b_h), with 5 hidden units
- y(t) = tanh(W_out·h(t) + W_dir·x(t) + b_o), with 2 outputs
- wheel speeds = 3 rad/s × y, so they are bounded to ±3 rad/s like every other approach

Design choices:

- **Why recurrent:** The marker is under the robot for only about 2.5 s, roughly 10 s before the junction, and at the junction the sensor readings are identical in both mazes. A feed-forward network maps identical inputs to identical outputs, so it could only solve the task through an embodied trick. Recurrent hidden units give evolution the option to keep the cue as internal state.
- **Direct input → output weights (W_dir):** These let evolution find reactive wall-avoidance quickly, which leaves the hidden units free for memory.
- **Inputs (7, each scaled to 0–1):**
  - Six proximity sensors: front ps0/ps7, diagonal ps1/ps6 and side ps2/ps5. Each is scaled as (reading − 70)/600, so 0 means nothing in range and 1 means about 1.5 cm or closer.
  - One ground input: the mean of gs0–gs2 as darkness, (850 − reading)/500, so 1 means black and 0 means the white floor.
  - The rear sensors ps3/ps4 are left out because they carry nothing useful for driving forward through the maze. The three ground sensors all see the same marker, so their mean loses nothing and saves two inputs.
- **Outputs:** left and right wheel speed, which is exactly the actuation available to BBR.
- **Representation:** The genome is a real-valued vector of all 91 weights and biases (35 W_in + 25 W_rec + 5 b_h + 10 W_out + 14 W_dir + 2 b_o). Genes start uniform in [−1, 1] and are clipped to [−5, 5]. Real values suit Gaussian mutation and avoid binary-encoding artefacts. The small network keeps the search space at 91 dimensions.
- **Initial state:** The hidden state is reset to zero at the start of every trial, as part of the shared RESET.

**Poster version:** Recurrent network, 7 inputs (6 proximity + ground darkness) → 5 recurrent hidden units → 2 wheel speeds (±3 rad/s), with direct input→output links. The genome is 91 real-valued weights.

### 2.2 Evaluating candidates by simulated navigation

Every genome is evaluated by actually driving the simulated e-puck: one trial in T-Maze A and one in T-Maze B, run by the same trial code and with the same reset, start pose, 60 s limit and scoring as the final evaluation.

To save time during evolution only, a trial also ends early when the robot's progress along the maze has not improved for 8 s. Such a robot is stuck or spinning, so it could not reach a zone anyway.

Evaluations are spread over 4 headless Webots instances running in parallel, at low priority (`evolve_parallel.py`). The GA itself is the same code as the in-Webots serial mode, which is kept so the run can be reproduced from the Webots GUI (key S).

### 2.3 The evolutionary algorithm (2.B)

The GA is adapted from the Lab 4 GA (tournament selection, elitism, crossover, mutation), with the changes noted below.

| Component | Choice | Why |
|---|---|---|
| Population initialisation | 40 random genomes, genes uniform in [−1, 1] | Small weights keep the network out of saturation at the start |
| Evaluation | 1 trial in Maze A + 1 in Maze B per genome per generation | Both mazes every time, so a controller that ignores the cue can never score highly |
| Parent selection | Tournament of 3 | Slightly lower selection pressure than Lab 4's 5, to keep diversity, because the "always turn left" plateau attracts the population strongly (seen in seed 1) |
| Crossover | Uniform, applied to 50% of children | The genome is laid out layer by layer, so a fixed single cut point has no meaning |
| Mutation | Gaussian, per-gene probability 0.1 (about 9 of 91 genes), σ = 0.3, clipped to ±5 | Refines good weight vectors instead of the uniform ±1 jumps of Lab 4, which scramble them |
| Survivor selection | Generational replacement with elitism: the 4 best survive unchanged | Never loses the current best; offspring fill the other 36 places |
| Re-evaluation | Every genome, elites included, is re-evaluated each generation | Sensor noise makes a single score unreliable, so an elite must keep earning its place |
| Stopping criteria | (1) the best genome reaches the correct zone in both mazes with no wall contact, 3 generations in a row; (2) no improvement for 30 generations; (3) 80 generations | Stop when the task is solved cleanly and stably, or when the search has stalled |
| Champion selection | The 6 best of the final generation plus the best-ever genome are re-tested 3× per maze; the highest mean wins | Protects against a lucky single evaluation |

### 2.4 Fitness function (2.B)

The score of one trial:

| Term | Value |
|---|---|
| Stem progress (0–1) | + 0.5 × progress |
| Correct-arm progress (0–1) | + 1.0 × progress |
| Correct reward zone reached | + 2.0 + 0.5 × (1 − t/60) |
| Wrong reward zone reached first (wrong turn) | − 1.0 |
| No reward zone within 60 s (timeout or stalled) | − 0.25 |
| Wall contact | − 1.0 × fraction of steps in contact, and − 0.1 per contact event (at most 5) |

The genome's fitness is the mean over its trials in both mazes.

- **Progress terms:** These give a gradient early in evolution, when no robot reaches a zone. Driving up the stem, then along the correct arm, already scores better than spinning.
- **Success bonus:** The large bonus makes reaching the correct zone dominate, and the time term prefers faster solutions.
- **Penalties:** Wrong turns, collisions and failing to finish within the limit are penalised explicitly, as the brief requires.

The values were chosen so the three typical strategies separate clearly:

| Strategy | Fitness |
|---|---|
| Solves both mazes cleanly | ≈ 3.9 |
| Always turns the same way | ≈ (3.9 + (−0.5)) / 2 ≈ 1.7 |
| Drives up the stem and stops | ≈ 0.25 |

"Always turn left" is an easy stepping stone, but only using the cue reaches the top. Unit tests (`tests/test_er_evolution.py`) check this ordering.

**Poster version:** Fitness = progress (stem + correct arm) + 2.0 for the correct reward zone (+ speed bonus) − 1.0 for a wrong turn − 0.25 for a timeout − a collision penalty, averaged over Maze A and Maze B. Using the cue scores ≈ 3.9; turning the same way every time scores ≈ 1.7.

### 2.5 Fitness progression and variation across evolution (2.C)

Three independent runs (seeds 1–3) used identical settings:

| Run | Generations | Evaluations | First genome solving both mazes | First clean (no contact) | Stop reason | Champion validation |
|---|---|---|---|---|---|---|
| Seed 1 | 52 | 2080 | gen 6 | never | stagnation (30 gens) | 6/6 correct, but touches walls (fitness 2.92) |
| Seed 2 | 42 | 1680 | gen 16 | gen 36 | solved cleanly | 6/6, fitness 3.44 |
| **Seed 3** | 25 | 1000 | gen 7 | gen 16 | solved cleanly | **6/6, fitness 3.48 (final controller)** |

**Seed 3** (`er_fitness`, `er_outcomes`):
- **Generations 0–6:** The best fitness starts at 0.56 (random networks) and stalls on the "always the same turn" plateau (about 1.4–1.7). Robots that drive up the stem and into one arm spread through the population.
- **Generation 7:** The first genome that uses the cue appears (2.99), and the best jumps to about 3.35 by generation 8.
- **Generations 8–24:** The rest of the run removes wall contacts and speeds the solution up, reaching 3.48.
- **Population mean:** It rises steadily from −0.77 to 2.28. By the last generation 18 of the 40 genomes solve both mazes, against 0 at the start.
- **Variation:** The interquartile range stays wide (roughly 1.4 to 3.4). The population keeps "always left", "always right" and cue-using genomes side by side, which is the diversity that lets evolution keep improving.

**Across runs** (`er_seeds`):
- All three seeds found a cue-using solution within 6–16 generations, and two of the three found a contact-free one.
- Seed 1 shows the main risk of the method. Its only cue-using genome (present from generation 7, and always scraping a wall) took one wrong turn in Maze B at generation 23. With one trial per maze, that single noisy failure dropped it from the elite, and it was lost. The population had converged on "always turn left" (about 1.8) and never recovered, so the run stopped on stagnation at generation 52.
- Re-evaluating elites protects against lucky scores but makes a lone, fragile solution vulnerable. More trials per evaluation, or averaging an elite's scores across generations, would reduce this.

**Poster version:** Cue use evolved in all 3 runs (first at generations 6–16); 2 of 3 runs evolved a contact-free solution (stopped at generations 25 and 42). Final population: 18/40 genomes solve both mazes.

### 2.6 Final ER controller results (seed 3 champion, 20 trials per maze, no perturbation)

| Metric | T-Maze A (no marker) | T-Maze B (marker) |
|---|---|---|
| Success (correct arm) | 20/20 (100%) | 20/20 (100%) |
| Wrong turns / timeouts | 0 / 0 | 0 / 0 |
| Wall contacts | 0 | 0 |
| Minimum wall clearance | 8.2 ± 0.1 mm (worst 8.0) | 3.0 ± 0.2 mm (worst 2.7) |
| Time to reward zone | 21.33 ± 0.02 s (21.31–21.34) | 21.48 ± 0.14 s (21.31–22.02) |
| Steps to reward zone (32 ms) | 667 ± 1 | 671 ± 4 |
| Path length (to zone) | 0.764 ± 0.001 m | 0.720 ± 0.000 m |
| Wheel effort (to zone) | 77.6 ± 0.0 rad | 72.6 ± 0.2 rad |

Values are mean ± SD (range).

In Maze B the robot passes within 3 mm of a wall, close to the 2 mm contact threshold, so Maze B is where a perturbation is most likely to cause contacts. The controller is about 6 s slower than BBR, because the fitness rewards speed only weakly compared with success.

**Poster version:** ER: 100% correct in both mazes (20/20 each), 0 wrong turns, 0 contacts, reward zone in ~21.4 s, path 0.72–0.76 m.

### 2.7 How the evolved controller carries the cue

Mean hidden-unit activity over the 20 trials per maze (figure `er_hidden`):

| | h1 | h3 | h4 | Lateral offset |
|---|---|---|---|---|
| Before the marker (A and B identical) | −0.5 | +1.0 | +0.5 | 8 mm |
| After the marker, Maze A | −0.54 | +0.98 | +0.50 | 7.9 mm |
| After the marker, Maze B | **+0.77** | **−0.90** | **−0.58** | 15.5 mm |
| At the stem end, Maze B | +0.77 | −0.89 | −0.57 | 15.3 mm |

Lateral offset is the robot's x position, in mm toward the right wall.

The robot drives over the marker at about 2.5–5 s. During that time three hidden units switch state: h1 goes from −0.5 to +0.8, h3 from +1.0 to −0.9 and h4 from +0.5 to −0.6. They hold their new values for the rest of the stem, about 9 s with no cue in view, and switch back only after the robot has turned into the right arm (about 17 s). Evolution found a **recurrent latch**: the self-connections keep a saturated pattern that the ground input set once. Units h2 and h5 barely change and play no part in the memory.

The robot also drifts about 7 mm further to the right in Maze B, so the cue is carried by both internal state and body position. This analysis shows correlation. A clamping or ablation test would be needed to show how much each part contributes to the turn.

**Poster version:** Evolution discovered memory: three recurrent hidden units flip when the robot crosses the marker and hold that state for ~9 s until the turn is made.

### 2.8 Training cost vs runtime cost

- **Evolution, final run (seed 3):** 1000 genome evaluations; 12.0 h of simulated driving; 5.9 min wall-clock on 4 parallel headless Webots instances; plus 9 s for champion validation.
- **Evolution, all three runs:** 4760 evaluations; 64.2 h simulated; about 40 min wall-clock.
- **Runtime of the final controller:** per 32 ms step, about 91 multiply-adds and 7 tanh evaluations, which is negligible. Once evolved, it is as cheap to run as BBR. Its cost lies entirely in training.

### 2.9 ER points for the critical comparison

- **How the cue influences later action:** Through internal recurrent state, the latch in h1/h3/h4, plus a small embodied shift. Nobody designed this; evolution found it, and it had to be measured afterwards to be understood.
- **State vs BBR persistence:** BBR stores nothing and persistence comes from the robot–environment loop. The evolved network has genuine internal state carried across time steps (h(t−1)). It is distributed over several continuous units rather than a named flag.
- **Interpretability:** Lower than BBR. The 91 weights don't explain the behaviour directly, and the memory became visible only by recording and comparing hidden activity.
- **Implementation effort:** The controller itself is tiny, but the infrastructure is substantial: the GA, fitness shaping, parallel evaluation, checkpoints and champion validation. Fitness design needed care, both to escape the "always turn left" plateau and to discourage contacts.
- **Computational cost:** It is front-loaded: 12 h of simulated driving for the final run, and 64 h over three runs. Runtime cost is negligible.
- **Reliability of the process:** Every run evolved cue use, but only 2 of 3 found a clean solution, so results depend on the seed.

---

## Pending (to fill as tasks are completed)

- [x] Task 2: ER controller, fitness and evolution (training cost vs runtime cost)
- [ ] Task 3: SNN model and neural memory
- [ ] Shared perturbation (e.g. sensor noise or small start-heading variation) and robustness results for all three
- [ ] Side-by-side comparison table and trajectory figure (BBR data ready in `bbr_trajectories.csv`)
- [x] Collision/wall-contact and wheel-effort metrics in the protocol (BBR measured)

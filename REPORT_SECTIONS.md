# Report / poster sections

Copy-paste material, added after each task. Every section stands on its own.
Each task is its own Webots project folder (`Task1_BBR/`, `Task2_ER/`, …) with its `worlds/`, `controllers/` and `figures/`.
Cross-task figures (e.g. trajectories) are in `report_figures/`; the shared trial protocol is `common/tmaze_trials.py`.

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

**Figure:** `Task1_BBR/figures/bbr_subsumption.svg` (PNG version alongside).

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

- **Identical starting conditions:** Before each trial the supervisor tells the controller to RESET, which stops the wheels, and waits for its READY reply. It then resets the robot pose to (0.007, 0, 0.35) with rotation (−0.5, 0.5, 0.5, 2.09), the marker height and the physics. It then waits until the robot is at rest (at least 5 steps), and finally sends START. These are the pose and marker values of the supplied ER supervisor. The wait matters: a robot that ended the previous trial spinning is still rocking a few steps after the reset, and its first ground reading can look like the black marker.
- **Limits:** 60 s per trial, a 32 ms time step, and wheel speeds within ±3 rad/s.
- **Reward zones:** The crossbar band z ∈ [−0.212, −0.107] m, with x < −0.25 m for the left zone and x > 0.25 m for the right zone. Zones are judged from the robot centre, using the supervisor's position, which is used only for scoring.
- **Outcomes:** *Success* = the first reward zone entered is the correct arm. *Wrong turn* = the first zone entered is the wrong arm. *Timeout* = no zone is entered within 60 s.
- **End of a trial:** The trial ends at the first reward-zone entry, or at 60 s. Path length, wheel effort and contacts are therefore measured over the same part of the task for every approach. The same code (`common/tmaze_trials.py`) runs and scores the trials for BBR, ER and SNN.
- **Wall contact:** The robot body (radius 37 mm) comes within 2 mm of a wall. Wall positions are read from the world file. Contacts are counted as separate events, and the minimum clearance is also recorded.
- **Wheel effort:** Σ(|ωL| + |ωR|)·Δt over the trial, in radians of wheel rotation.
- **Also logged:** time and steps to the reward zone, path length, and the steps spent in each behaviour. The trajectory log records x, z, the active behaviour and both wheel commands at every step.

### 1.6 BBR results (20 trials per maze, no perturbation)

Measured under the shared protocol: every trial ends at reward-zone entry, so path, effort and time cover the same part of the task as for ER and SNN.

| Metric | T-Maze A (no marker) | T-Maze B (marker) |
|---|---|---|
| Success (correct arm) | 20/20 (100%) | 20/20 (100%) |
| Wrong turns / timeouts | 0 / 0 | 0 / 0 |
| Wall contacts | 0 | 0 |
| Minimum wall clearance | 5.1 ± 0.2 mm (worst 4.7) | 5.1 ± 0.2 mm (worst 4.6) |
| Time to reward zone | 15.50 ± 0.03 s (15.42–15.55) | 15.44 ± 0.13 s (15.23–15.62) |
| Steps to reward zone (32 ms) | 484 ± 1 | 482 ± 4 |
| Path length (to zone) | 0.758 ± 0.001 m | 0.744 ± 0.001 m |
| Wheel effort (to zone) | 79.2 ± 0.2 rad | 78.7 ± 0.6 rad |

Values are mean ± SD (range).

**Share of control steps won by each behaviour (up to zone entry):**

| Behaviour | Maze A | Maze B |
|---|---|---|
| FollowWall | 82.2% | 71.1% |
| CueReflex | 0% | 9.6% |
| TurnIntoOpening | 6.4% | 7.5% |
| Cruise | 6.1% | 6.3% |
| TurnAtJunction | 5.4% | 5.6% |
| AvoidCollision | 0% | 0% |

AvoidCollision never had to fire. StopAtGoal fires only at the end of the arm, after the trial has ended, so it does not appear here (it is seen in the A/B demo runs).

**Variability:** Without perturbation, the only randomness is the built-in Webots sensor noise, so the spread is small. Maze B varies more (SD 0.13 s) because the robot crosses the corridor on the marker. The shared robustness test is in section 4.3.

**Poster version:** BBR: 100% correct in both mazes (20/20 each), 0 wrong turns, 0 wall contacts (≥ 4.6 mm clearance), reward zone in ~15.5 s (fastest of the three), path 0.74–0.76 m.

### 1.7 Evidence that the body carries the cue

| Measured over 20 trials per maze | Maze A | Maze B |
|---|---|---|
| Lateral position halfway up the stem (z = 0) | x = 0.9 ± 0.1 mm (left wall) | x = 16.2 ± 0.1 mm (right wall) |
| CueReflex first released | never | 1.76 s, every trial |
| Heading as TurnAtJunction is released at the junction | −6.9 ± 0.9° (angled left) | +6.4 ± 0.8° (angled right) |
| First spin direction at the junction | left, 20/20 | right, 20/20 |

In 2 of the 20 Maze B trials TurnAtJunction also wins a single 32 ms step mid-stem (z ≈ 0.15 m), as the robot crosses the corridor at an angle just after the marker. This has no effect on the outcome.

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
  - The decision rests on a small angle (about 6–7°) and a 1.5 cm lateral position. Anything that moves the body also moves the "memory". The shared robustness test (section 4.3) confirms this: a start shifted 8 mm to the right puts the robot on the right wall in Maze A, where it "remembers" a marker it never saw.
  - The thresholds would need re-measuring on a real e-puck.

---

## Task 2 — Evolutionary Robotics (ER) controller

Numbers come from `Task2_ER/controllers/supervisor_er/runs/run1..3/` (evolution) and `Task2_ER/controllers/supervisor_er/results/` (the final controller, 20 trials per maze). Figures: `er_fitness`, `er_outcomes`, `er_seeds` and `er_hidden` in `Task2_ER/figures/`; `trajectories` in `report_figures/`.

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
| Minimum wall clearance | 8.3 ± 0.1 mm (worst 8.1) | 2.9 ± 0.2 mm (worst 2.7) |
| Time to reward zone | 21.33 ± 0.02 s (21.31–21.34) | 21.42 ± 0.18 s (21.18–22.05) |
| Steps to reward zone (32 ms) | 667 ± 1 | 669 ± 6 |
| Path length (to zone) | 0.764 ± 0.001 m | 0.719 ± 0.001 m |
| Wheel effort (to zone) | 77.6 ± 0.1 rad | 72.5 ± 0.3 rad |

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

The shared perturbation (section 4.3) adds a causal test. In every ER wrong turn from a shifted start, the latch was already set (h1 ≈ +0.77) before the robot reached the marker, because the right wall was close early in the stem. The latch therefore responds to the marker *or* to right-wall proximity. From the single training start the two never conflicted, so evolution had no reason to separate them.

**Poster version:** Evolution discovered memory: three recurrent hidden units flip when the robot crosses the marker and hold that state for ~9 s until the turn is made.

### 2.8 Training cost vs runtime cost

- **Evolution, final run (seed 3):** 1000 genome evaluations; 12.0 h of simulated driving; 5.9 min wall-clock on 4 parallel headless Webots instances; plus 9 s for champion validation.
- **Evolution, all three runs:** 4760 evaluations; 64.2 h simulated; about 40 min wall-clock.
- **Runtime of the final controller:** per 32 ms step, about 91 multiply-adds and 7 tanh evaluations: 26 µs per step measured in Python (0.08% of the 32 ms control period; `report_figures/controller_cost.py`). Once evolved, it is almost as cheap to run as BBR (2.4 µs). Its cost lies entirely in training.

### 2.9 ER points for the critical comparison

- **How the cue influences later action:** Through internal recurrent state, the latch in h1/h3/h4, plus a small embodied shift. Nobody designed this; evolution found it, and it had to be measured afterwards to be understood.
- **State vs BBR persistence:** BBR stores nothing and persistence comes from the robot–environment loop. The evolved network has genuine internal state carried across time steps (h(t−1)). It is distributed over several continuous units rather than a named flag.
- **Interpretability:** Lower than BBR. The 91 weights don't explain the behaviour directly, and the memory became visible only by recording and comparing hidden activity.
- **Implementation effort:** The controller itself is tiny, but the infrastructure is substantial: the GA, fitness shaping, parallel evaluation, checkpoints and champion validation. Fitness design needed care, both to escape the "always turn left" plateau and to discourage contacts.
- **Computational cost:** It is front-loaded: 12 h of simulated driving for the final run, and 64 h over three runs. Runtime cost is negligible.
- **Reliability of the process:** Every run evolved cue use, but only 2 of 3 found a clean solution, so results depend on the seed.

---

## Task 3 — Spiking neural network (SNN) controller

Code: `Task3_SNN/controllers/epuck_snn/snn_model.py` (network), `epuck_snn.py` (robot), `supervisor_snn/` (trials, sweep, recordings), `Task3_SNN/analysis/snn_analysis.py` (figures, replay). Figures in `Task3_SNN/figures/`.

### 3.A The LIF network: encoding, memory and decoding

Every neuron is a leaky integrate-and-fire unit with an explicit membrane potential, simulated with 1 ms Euler steps:

- **Leak and integration:** τ_m · dV/dt = −(V − V_rest) + I(t), with τ_m = 20 ms and V_rest = 0.
- **Spike and reset:** when V ≥ V_th = 1 the neuron spikes, V is reset to 0, and it is refractory for 2 ms.
- **Input current I:** the sensory current, plus a bias, plus synaptic currents. Synaptic currents jump by the synaptic weight at each presynaptic spike, then decay. Fast synapses decay with τ = 5 ms; slow, NMDA-like synapses decay with τ = 60 ms.

The 14 neurons:

| Group | Neurons | Role |
|---|---|---|
| Sensory encoding | G; FL/FR; DL/DR; SL/SR | Input current = gain × sensor feature: ground darkness (1 = black) for G; proximity (0 = nothing within 7 cm, 1 = about 1.5 cm) for front ps7/ps0, diagonal ps6/ps1 and side ps5/ps2 |
| Junction | J | Excited by FL/FR, and weakly by DL/DR: fires when a wall is close ahead |
| Memory | ML, MR1, MR2 | ML ("no marker") fires tonically from a bias current. G excites MR1/MR2 ("marker seen"), which excite each other through slow synapses and inhibit ML |
| Decision | TL, TR | Both excited by J. TL also gets ML, TR also gets MR. They inhibit each other (winner-take-all), and memory alone stays below threshold |
| Motor | GO | Forward drive from a bias current; inhibited by J, TL and TR, so the robot stops and spins at the junction |

**Directional memory through neural dynamics.**
- **Off state (Maze A):** MR1 and MR2 stay silent, and ML fires at about 42 Hz.
- **Switching on:** in Maze B the ground neuron fires while the robot is on the marker and pushes MR1/MR2 over threshold.
- **Holding the state:** after that their mutual slow excitation keeps them firing at about 200 Hz *without any further input*, while their inhibition keeps ML silent.

This bistable flip-flop is the only place the cue is held. There is no turn-direction variable anywhere: the network's whole state is its membrane potentials, synaptic currents and refractory counters, which a unit test checks. The turn direction exists only as *which population is spiking* when the junction neuron fires.

**Decoding spikes into motor commands.** Each neuron's spikes are low-pass filtered (τ = 30 ms) into a rate r in Hz. The wheel speeds are then:

- left = clip(K × [r_GO + 1.5·(r_TR − r_TL) + 0.35·(left obstacle rates − right obstacle rates)], ±3 rad/s)
- right = the mirror image

where:
- **K** = 0.03 rad/s per Hz, the spike-to-motor gain
- **left obstacle rates** = r_FL + r_DL + r_SL
- **right obstacle rates** = r_FR + r_DR + r_SR

**Poster version:** 14 LIF neurons: 7 sensory → junction detector + memory flip-flop (tonic "no marker" vs self-sustaining "marker" pair) → winner-take-all turn neurons → filtered spike rates → wheel speeds (±3 rad/s). The cue is held only as persistent spiking.

### 3.B Closed-loop navigation and results

**The loop.** Every 32 ms:

1. The robot reads ps0–ps7 and gs0–gs2.
2. The readings are encoded as input currents.
3. The network is integrated for 32 × 1 ms.
4. The spike rates are decoded into wheel speeds.
5. The wheels move the robot, which changes what it senses next.

The network is rebuilt in its initial state at every RESET.

**Results (20 trials per maze, default parameters, shared protocol):**

| Metric | T-Maze A (no marker) | T-Maze B (marker) |
|---|---|---|
| Success (correct arm) | 20/20 (100%) | 20/20 (100%) |
| Wrong turns / timeouts | 0 / 0 | 0 / 0 |
| Wall contacts | 0 | 0 |
| Minimum wall clearance | 5.0 ± 0.2 mm (worst 4.6) | 4.9 ± 0.3 mm (worst 4.4) |
| Time to reward zone | 18.02 ± 0.15 s (17.70–18.27) | 17.49 ± 0.11 s (17.28–17.70) |
| Steps to reward zone | 563 ± 5 | 547 ± 4 |
| Path length (to zone) | 0.787 ± 0.004 m | 0.760 ± 0.002 m |
| Wheel effort (to zone) | 81.4 ± 0.6 rad | 78.7 ± 0.4 rad |
| Firing in the 2nd half of the stem | ML 42 Hz, MR1 0 Hz | ML 0 Hz, MR1 200 Hz |

**Neural traces** (figure `snn_traces`, one trial per maze, 1 ms resolution). The figure shows the sensors, a raster of 12 neurons, the membrane potentials of ML/MR1 and TL/TR, and the wheel speeds.

- **Maze B, on the marker (2.0–3.7 s):** G fires and MR1/MR2 jump to their persistent state, while ML's membrane potential is driven below rest and stays there.
- **Maze B, in the stem:** for the next ~7 s, all the way to the junction, MR1/MR2 keep firing at 200 Hz with no cue in view. Meanwhile TR's membrane potential sits just below threshold (memory input alone is not enough).
- **At the junction (~11 s):** J fires. Its input adds to the memory input, so TR crosses threshold, wins against TL, silences GO, and the wheels reverse to spin the robot right.
- **Maze A:** ML stays tonically active, so TL is the one held just below threshold, and TL wins at the junction.

The traces in the figure are recomputed from the recorded sensor stream, and they match the logged spikes of the real run exactly (0 mismatches).

**Poster version:** SNN: 100% correct in both mazes (20/20 each), 0 contacts, ≥ 4.4 mm clearance, ~17.5–18 s to the reward zone. The marker switches a self-sustaining 200 Hz neural state that holds the cue for ~7 s until the junction.

### 3.C Predictions (written before the parameter experiments were run)

The two parameters, each changed one at a time with everything else at its default:

| Parameter | Values tested | Default |
|---|---|---|
| Membrane time constant τ_m (all neurons) | 5, 10, 20, 40, 80 ms | 20 ms |
| Sensor gain (multiplies every sensory input current) | ×0.25, ×0.5, ×1, ×2, ×4 | ×1 |

Two facts about a LIF neuron drive the predictions:

- A constant input current I makes the membrane potential settle at I, so the neuron fires only if I > threshold (1).
- When it does fire, its rate is f = 1 / (t_ref + τ_m·ln(I/(I−1))).

**Membrane time constant τ_m** does not change *whether* a steady input crosses threshold. It scales *how fast* neurons fire (rates roughly ∝ 1/τ_m) and how quickly V follows its input.

- **Neural activity:** Shorter τ_m gives higher rates everywhere (the forward neuron fires at about 77 Hz at 20 ms and more than 150 Hz at 5 ms); longer τ_m gives lower, slower rates.
- **Memory retention:** The "marker" memory survives only if the two marker neurons keep each other above threshold through the slow synapses (w_MM · τ_slow · rate > 1 at a self-consistent rate). At 20 ms this gives a stable state of about 200 Hz. Longer τ_m lowers the rate each neuron can reach for the same current. By my calculation the persistent state disappears at about 40 ms: the marker still switches the memory on, but the activity dies away after the marker is passed. Shorter τ_m makes the memory even more stable.
- **Navigation and turning:**
  - At 5–10 ms, firing rates are higher, so the decoded wheel commands are larger. The robot should drive faster and steer more sharply, with a possible overshoot at the junction, and should still turn correctly.
  - At 40 ms and above, the memory is lost before the junction, so Maze B should give **wrong turns to the left**. The left turn comes from the tonically active "no marker" neuron, which recovers once the marker neurons stop firing. Maze A should stay correct.
  - At 80 ms, rates are also so low that forward speed and the junction and turn signals become weak, so **timeouts or wall contacts** are likely in both mazes.

**Sensor gain** sets how strongly each reading drives its sensory neuron, so it decides *whether* features are detected at all.

- **Memory (ground):** The ground neuron gets 2.5 × gain on black. Below ×0.4 it never reaches threshold, and at ×0.5 it fires too weakly (about 30 Hz) to push the marker neurons over threshold. So at ×0.25 and ×0.5 the memory is **never set**, and Maze B should give **wrong (left) turns** while Maze A stays correct. On the white floor the input is about 0 at any gain, so high gain should **not** create false memories.
- **Walls (proximity):** A wall is detected only once proximity > 1/(4 × gain).
  - At low gain (×0.25–0.5) walls are seen only at about 1–2 cm. Centring becomes weak and the far wall is detected late, so **wall contacts** should appear, mainly at the junction.
  - At high gain (×2–4) walls are seen from further away. Steering becomes stiffer (more zig-zag), and at ×4 even the stem walls drive the diagonal neurons hard enough to excite the junction neuron. That should cause **premature turns inside the stem**, with contacts or failures in **both** mazes.

**Prediction summary for correct turning:**

| | τ_m 5–20 ms | τ_m 40–80 ms | gain ×0.25–0.5 | gain ×1–2 | gain ×4 |
|---|---|---|---|---|---|
| Maze A | correct | correct (80 ms: timeouts/contacts likely) | correct (contacts likely) | correct | failures likely (premature turns) |
| Maze B | correct | **wrong turns** (memory not retained) | **wrong turns** (memory never set) | correct | failures likely |

### 3.C Results: one parameter at a time (5 trials per maze per value)

Figure `snn_sweep`; data in `Task3_SNN/controllers/supervisor_snn/results/sweep.csv` and `sweep_summary.json`. Every other parameter stayed at its default, and the protocol was the same as in 3.B.

**Closed-loop outcomes (correct of 5; W = wrong turn, T = timeout):**

| Value | Maze A | Maze B | Contacts (A+B) | MR1 in late stem, A / B | What happened |
|---|---|---|---|---|---|
| τ_m 5 ms | 0 (5T) | 0 (5T) | 0 | – / – | Spins on the spot at the start (path ≈ 1 mm) |
| τ_m 10 ms | 0 (5T) | 0 (5T) | 0 | – / – | Same |
| **τ_m 20 ms (default)** | **5** | **5** | 0 | 0 / 200 Hz | Correct turns, 17.5–18 s |
| τ_m 40 ms | 0 (5W) | 5 | 10 | 0 / 0 Hz | Turns **right in both mazes**, 32 s, hits the far wall |
| τ_m 80 ms | 0 (4W 1T) | 4 (1T) | 10 | 0 / 0 Hz | Same, ~59 s |
| gain ×0.25 | 0 (5T) | 0 (5T) | 15 | 0 / 0 Hz | Drives into the crossbar wall and stays pressed against it |
| gain ×0.5 | 5 | 5 | 14 | 0 / 167 Hz | Correct, but scrapes the walls |
| **gain ×1 (default)** | **5** | **5** | 0 | 0 / 200 Hz | Correct |
| gain ×2 | 5 | 5 | 0 | 0 / 200 Hz | Correct, wider clearance (8.3–8.9 mm instead of 4.6) |
| gain ×4 | 0 (5T) | 0 (5T) | 0 | 0 / 200 Hz | Reaches the junction but jitters there until timeout (path 1.2–1.4 m) |

**Finding the neural cause: same input, different parameter.** A closed-loop failure mixes two things: what the network does, and what the robot then senses. To separate them I fed the *recorded* sensor stream of a successful default run (one per maze) to the network with each parameter value. The input is identical in every row, so any difference is caused by the parameter alone. Data: `results/sweep_openloop.json`.

| Value | Forward speed (rad/s) | GO (Hz) | Marker → MR1 (Hz, B) | MR1 2 s before junction (Hz, B) | Turn neurons firing in the stem (Hz, A / B) | TR − TL at junction (Hz, A / B) |
|---|---|---|---|---|---|---|
| τ_m 5 ms | 0.0 | 1 | 333 | 333 | 143 / 94 | −288 / +261 |
| τ_m 10 ms | 0.04 | 2 | 328 | 334 | 77 / 48 | −123 / +120 |
| τ_m 20 ms | 2.33 | 77 | 208 | 200 | 0 / 0 | −21 / +16 |
| τ_m 40 ms | 1.31 | 41 | 40 | **0** | 0 / 0 | 0 / 0 |
| τ_m 80 ms | 0.68 | 22 | **0** | 0 | 0 / 0 | 0 / 0 |
| gain ×0.25 | 2.33 | 77 | **0** | 0 | 0 / 0 | 0 / 0 |
| gain ×0.5 | 2.33 | 77 | 153 | 166 | 0 / 0 | 0 / 0 |
| gain ×2 | 2.32 | 77 | 242 | 200 | 0 / 0 | −49 / +54 |
| gain ×4 | 1.84 | 61 | 246 | 200 | 4 / 6 (J also fires in the stem, 4–7 Hz) | −76 / +81 |

**Membrane time constant: interpretation.**

- **Prediction partly wrong at 5–10 ms.** I predicted faster driving and correct turns. In fact the robot never leaves the start. The memory is fine, and even stronger than at the default (MR1 latches at its 333 Hz refractory ceiling). What fails is the decision layer. With τ_m 20 ms, TL integrates ML's 42 Hz input into a steady sub-threshold potential. With τ_m 5 ms, the membrane forgets within a few ms, so each incoming synaptic pulse (5 ms decay) produces a sharp spike in V that crosses threshold. TL then fires all the time in the stem, inhibits GO, and the wheels spin the robot in place. My prediction treated inputs as steady currents. **A short τ_m turns a neuron from an integrator into a coincidence/pulse detector**, and the "memory alone stays below threshold" rule of the design no longer holds.
- **Prediction confirmed at 40 ms: memory lost.** The marker still switches MR1 on (40 Hz while on the marker), but its last spike comes on the last marker step (3.71 s), as calculated: longer τ_m lowers the rates, and the slow recurrent loop's gain falls below what self-sustained firing needs. At 80 ms the marker no longer even switches the memory on.
- **Prediction wrong about the turn direction.** I predicted correct A and wrong-left B. Instead the robot turns **right in both mazes**. Lower rates propagate down the 2–3-synapse chain FL → J → TL/TR, and each stage loses drive, so **J and the turn neurons never fire at all**. Without them GO is never suppressed. The robot drives slowly into the crossbar wall, and the obstacle-avoidance term in the decoder (a reflex, not a decision) steers it away; in every run that was to the right. The 5/5 "successes" in Maze B at 40 ms are therefore **not memory**: MR1 is 0 Hz in the late stem in both mazes, and the behaviour is identical in A and B. A success rate alone would hide this. The neural recording shows it.
- **Turning conclusion:** correct turning needs τ_m to be long enough that the decision neurons integrate (above ~10 ms here), and short enough that rates stay high enough for the memory loop to sustain itself and for J to fire (below ~40 ms). The default of 20 ms sits inside a narrow working band.

**Sensor gain: interpretation.**

- **×0.25, as predicted, the memory is never set** (G receives 0.6 of threshold on black and never fires). The failure is not a wrong turn, though: the front sensors drive FL/FR only 25% as hard, so J never fires. The robot does not slow at the junction, hits the crossbar wall at full forward speed and stays pressed against it until timeout. **Without a junction signal, no decision is ever read out**, so the memory content is irrelevant.
- **×0.5, prediction wrong: the memory is still set.** G fires at only 27 Hz on the marker, but that is enough to push MR1/MR2 across into their self-sustaining state (153–167 Hz), so all 10 turns are correct. The bistable memory is an **all-or-nothing threshold**: a weak cue sets it fully, as long as it reaches threshold once. The predicted wall contacts did happen (14, from late wall detection).
- **×2: better than the default** (same turns, nearly double the clearance). This suggests the default gain was set conservatively.
- **×4, as predicted, the junction detector fires too early.** The stem walls alone now excite J (4–7 Hz in the stem) and the turn neurons. The memory is perfect (B: 200 Hz; A: 0 Hz), and the network chooses the correct direction at the junction (TR − TL = +81 / −76 Hz). But J, TL/TR and the much stronger avoidance term keep suppressing GO and flipping the wheels. The robot jitters near the junction centre (1.2–1.4 m of path) and never reaches a zone. So these are timeouts, not wrong turns.

**Overall:** six of the eight non-default settings failed. In three of them (τ_m 5 and 10 ms, gain ×4) the memory was correct and the failure was elsewhere. In the other three (τ_m 40 and 80 ms, gain ×0.25) the memory was lost or never set, but the junction detector never fired either. Those robots would have failed even with a perfect memory. The memory is the most robust part of this network. **Its weak points are the stages that convert memory into action:** a decision neuron that must stay below threshold until J fires, and a junction detector that must fire at the right distance. Turning correctly depends on the balance between them, not on the memory alone.

**Poster version:** 3.C: τ_m changes *how neurons compute*. Too short and neurons react to single pulses: the turn neuron fires in the stem and the robot spins at the start. Too long and rates fall: the memory decays (as predicted at 40 ms), but J also never fires, so the robot turns right in both mazes on reflexes alone. Sensor gain changes *what is detected*: ×0.25 misses the marker and the junction; ×0.5 still sets the all-or-nothing memory; ×4 detects "junctions" in the stem. Correct turning needs the memory, the junction detector and the decision threshold to stay in balance.

### 3.D Replay: open loop vs closed loop

**The experiment** (`analysis/snn_analysis.py`, figure `snn_replay`, data in `results/replay_summary.json`):

1. **Record** a closed-loop trial in Maze B with the intact network: every sensor reading (exact values) and every spike, membrane potential and wheel command, at each 32 ms step.
2. **Replay** that sensor sequence, step by step, into a fresh network with *no robot attached* (open loop). The network's outputs are recorded but sent nowhere, so they cannot change its next input.
3. **Lesion and replay.** Remove the slow recurrent synapses between MR1 and MR2 (w_MM = 0), so the memory can be switched on but cannot hold itself, and replay the *same* intact-run inputs.
4. **Lesion in closed loop.** Run the lesioned network on the robot in Maze B, so its outputs do drive the wheels.

**Results:**

| | Closed loop, intact | Replay, intact | Replay, lesioned | Closed loop, lesioned |
|---|---|---|---|---|
| Input | its own | recorded intact input | recorded intact input | its own |
| MR1 last spike | 17.7 s (held to the end) | identical | 3.74 s (marker ends 3.71 s) | 3.74 s |
| J first fires | 11.07 s | identical | 11.07 s | 11.10 s |
| Turn-neuron spikes TL / TR | 0 / 20 | identical | **25 / 0** | 22 / 0 |
| Arm reached | RIGHT (correct) | – | – (no body) | **LEFT (wrong)** |

- **Open-loop replay of the intact network reproduces the closed-loop run exactly:** 0 of 553 × 14 spike counts differ; the largest difference is 5 × 10⁻⁶ in membrane potential and 5 × 10⁻⁵ rad/s in wheel command (the rounding of the log). The network is deterministic given its input, so **in closed loop everything the network does is fully determined by the sensor stream**, and the replay is a valid way to hold that stream fixed.
- **The lesion is invisible at the wheels until the junction.** With identical input, the lesioned network's wheel commands match the intact one's *exactly* up to 11.07 s, the step at which J first fires. The memory has been gone since 3.74 s, yet for 7.3 s nothing in the motor output shows it. Then TL instead of TR wins, and the commanded turn is left.
- **After the junction, the replay stops making sense.** The lesioned network commands a left spin, but the input keeps telling it that the robot turned right (the input is the intact run's). From about 12.2 s its wheel commands simply follow that recorded right-turn input through the obstacle-avoidance term. In other words, an open-loop network is not "doing" anything: its outputs have no consequences, so it cannot correct, confirm or follow through on a decision.
- **Closed loop, the same lesion produces a different input stream.** The lesioned robot spins left, so its side sensors see the mirror image of the intact run (figure, top panel, after 11 s). It then enters the left arm: a behavioural wrong turn. Before the junction the two closed-loop runs already differ (up to 80 proximity counts before the marker ends, up to 0.9 rad/s in wheel command) because of sensor noise and the small path differences it causes. **Comparing two closed-loop runs therefore cannot isolate the network's contribution:** every difference in neural activity could be caused by the network or by the different input it created.

**The causal distinction.**
- **Open loop (replay)** cuts the arrow from motor output back to sensory input. Input is the independent variable, so differences in neural activity and motor commands are caused by the network alone. That makes it the right tool to show *which neural state causes which command* (here: the persistent MR state, and nothing else, decides the turn, and it only matters once J fires).
- **Closed loop** keeps both arrows: sensing → network → wheels → robot pose → sensing. The network's past outputs shape its future inputs, so neural activity is partly a *consequence* of the robot's own behaviour. Only closed loop shows what the behaviour *achieves* (reaching the correct arm), but it confounds network effects with their sensory consequences.

The replay therefore shows that the neural memory is **causally necessary for the correct turn and has no other effect**. This could not be shown from the closed-loop runs alone, where the lesioned and intact robots never receive the same input.

**Poster version:** 3.D: replaying a recorded sensor stream reproduces the closed-loop network exactly (0 spike mismatches). With identical input, removing the memory's recurrent synapses kills the memory at 3.7 s, but the wheel commands stay identical until the junction neuron fires at 11.1 s, then flip to a left turn. In closed loop the same lesion causes a wrong turn and different sensory input: closed loop shows *what behaviour results*, open loop shows *what the network causes*.

### 3.E SNN points for the critical comparison

- **Where the cue lives:** the SNN holds it as **persistent spiking in a bistable neural population**, a true internal state that is independent of body position. BBR holds it in the **body** (which wall it hugs, then its heading), with no internal state at all. The evolved ER network holds it in **recurrent hidden activations** (a latch in h1/h3/h4) that evolution found without being asked to.
- **Interpretability:** each SNN neuron has a designed role, so a failure can be traced to a specific stage (memory, junction detector, decision) by looking at spikes. The 3.C sweep and the 3.D lesion did exactly that. The ER latch had to be found afterwards by reading the hidden activations. BBR is the most transparent, because the state is visible in the robot's position.
- **Robustness of the memory itself:** the SNN memory is all-or-nothing and survived half the sensor gain and a 4× shorter time constant. Its fragile parts were the conversion stages, not the store.
- **Design cost vs runtime cost:** the SNN was hand-designed (no training). It is the most expensive at runtime: 14 neurons × 32 Euler sub-steps every 32 ms, about 450 neuron updates per control step, compared with one 7-5-2 network pass for ER and a few comparisons for BBR. All three still run far faster than real time.
- **Behaviour:** SNN and BBR are both 40/40 with 0 contacts. The SNN reached the zone fastest of the three (17.5–18.0 s vs ~21.4 s for ER), with the smallest spread (s.d. ≤ 0.15 s).

---

## 4 — Evaluation across the three controllers

Figures in `report_figures/`: `trajectories` (nominal paths), `robustness`, `trajectories_perturbed`. Tables: `comparison.md` / `comparison.csv`, statistics in `comparison_stats.json`, runtime cost in `controller_cost.json`. Regenerate with `python report_figures/make_figures.py --run run3 --png`, `python report_figures/compare.py --png` and `python report_figures/controller_cost.py`.

### 4.1 One protocol for all three

All three controllers were run by the same trial code (`common/tmaze_trials.py`, protocol in section 1.5):
- same start pose, marker positions, 32 ms step, 60 s limit and ±3 rad/s wheel bound;
- controller state reset and robot brought to rest before every trial;
- identical scoring: outcome = first reward zone entered; path, effort, contacts and time measured up to that zone entry.

Each controller was evaluated with 20 trials per maze at the nominal start, then 60 trials per maze under the shared perturbation (4.3). Every number in this section comes from runs made after the final reset fix.

### 4.2 Side-by-side results, nominal start (20 trials per maze)

| Metric | BBR | ER | SNN |
|---|---|---|---|
| Success, Maze A / Maze B | 20/20 / 20/20 | 20/20 / 20/20 | 20/20 / 20/20 |
| Success, both mazes (95% CI) | 100% (91–100%) | 100% (91–100%) | 100% (91–100%) |
| Wrong turns / timeouts | 0 / 0 | 0 / 0 | 0 / 0 |
| Wall contacts | 0 | 0 | 0 |
| Worst wall clearance, A / B | 4.7 / 4.6 mm | 8.1 / 2.7 mm | 4.6 / 4.4 mm |
| Time to reward zone, A | 15.50 ± 0.03 s | 21.33 ± 0.02 s | 18.02 ± 0.15 s |
| Time to reward zone, B | 15.44 ± 0.13 s | 21.42 ± 0.18 s | 17.49 ± 0.11 s |
| Steps to zone, A / B | 484 / 482 | 667 / 669 | 563 / 547 |
| Path length to zone, A / B | 0.758 / 0.744 m | 0.764 / 0.719 m | 0.787 / 0.760 m |
| Wheel effort to zone, A / B | 79.2 / 78.7 rad | 77.6 / 72.5 rad | 81.4 / 78.7 rad |

Mean ± SD. Trajectories: figure `trajectories`.

- **At the nominal start the three controllers cannot be separated by success:** all are 40/40 with no contacts.
- **They differ in how they drive.** BBR is fastest (it cruises at 2.6 rad/s along a wall). ER is slowest (its fitness rewarded speed only weakly) but uses the least wheel effort, and it passes within 2.7 mm of a wall in Maze B. The SNN drives a slightly longer, gently weaving path (the spike-rate decoder steers continuously), and stops briefly at the junction to spin.
- **Variability is small for all three** (SD ≤ 0.18 s), because the only randomness is Webots' sensor noise. A perturbation is needed to tell them apart.

### 4.3 Shared perturbation: shifted and rotated start

**What and why.**
- **Perturbation:** the robot starts displaced sideways by −8, −4, 0, +4 or +8 mm, and rotated by −15, −5, +5 or +15° (+ = turned left), which gives 20 combinations. The same 20 starts are used in both mazes and for every controller (paired design). Each start was run 3 times, giving 60 trials per maze per controller.
- **Why this perturbation:**
  - A real robot is never placed in exactly the same pose. Placement error of a few millimetres and degrees is the most common real-world difference between trials.
  - It is applied in the same way to all three controllers without touching any of them (the supervisor sets the pose), and it does not change the maze, marker or sensors.
  - It directly tests each memory mechanism: BBR stores the cue in the robot's body position, ER was evolved from one fixed start, and the SNN stores the cue internally.
- **Size:** the stem's free corridor leaves the robot centre about ±16 mm of room, so ±8 mm keeps at least 8 mm clearance. ±15° is a clearly visible misalignment, yet small enough that no controller hit the stem wall (0 contacts in all 360 perturbed trials). All 20 starts pass over the marker.

**Results (60 trials per maze; figure `robustness`):**

| | BBR | ER | SNN |
|---|---|---|---|
| Maze A correct | 48/60 (80%, CI 68–88%) | 39/60 (65%, CI 52–76%) | **60/60 (100%, CI 94–100%)** |
| Maze B correct | 53/60 (88%, CI 78–94%) | 60/60 (100%, CI 94–100%) | **60/60 (100%, CI 94–100%)** |
| Both mazes | 101/120 (84%, CI 77–90%) | 99/120 (83%, CI 75–88%) | **120/120 (100%, CI 97–100%)** |
| Failure type | 19 wrong turns, 0 timeouts | 21 wrong turns, 0 timeouts | none |
| Wall contacts | 0 | 0 | 0 |
| Time to zone, A / B | 15.47 ± 0.13 / 15.43 ± 0.16 s | 21.48 ± 0.14 / 21.53 ± 0.24 s | 18.12 ± 0.32 / 18.00 ± 0.37 s |
| Starts that always fail | 6 of 40 | 7 of 40 | 0 of 40 |

CI = 95% Wilson interval. Times are for trials that reached a zone (mean ± SD).

**Variability and repeatability.**
- **Failures are systematic, not random.** Across the 3 repeats, every start gave the same outcome every time, with one exception (BBR, Maze B, −8 mm / −15°: 2 correct, 1 wrong). What decides the outcome is the start pose, not sensor noise.
- **Paired comparison.** Every controller faced the same 40 starts, so they can be compared start by start (exact two-sided sign test on starts where one controller did better):
  - SNN better than BBR on 7 starts, worse on 0 (p = 0.016).
  - SNN better than ER on 7 starts, worse on 0 (p = 0.016).
  - BBR vs ER: 3 starts each way (p = 1.0), so they are equally robust overall, but they fail in different places.
- **Time and path barely change** when a controller succeeds (SD up by ≤ 0.26 s). The perturbation changes *which arm* is chosen, not how well the robot drives. No perturbed trial touched a wall.

**Why each controller fails where it does.** The decisive measurement is where the robot is in the corridor at the end of the stem (x averaged over z = −0.06…0 m, all 120 perturbed trials per controller):

| | Ends the stem at (→ turns) | Late-stem x in failures |
|---|---|---|
| BBR | x = 1.0–1.3 mm (→ left) or 15.9–16.0 mm (→ right), nothing in between | Maze A wrong turns all at 16 mm; Maze B wrong turns all at 1 mm |
| ER | x = 7.8–8.0 mm (→ left) or 15.4–15.5 mm (→ right) | Maze A wrong turns all at 15.4 mm |
| SNN | x anywhere from 3.7 to 13.5 mm, unrelated to the maze | – |

- **BBR: the body is the memory, so moving the body corrupts the memory.** BBR has exactly two body states, "on the left wall" and "on the right wall", and its turn follows whichever one it is in.
  - Started 8 mm to the right (or 4 mm right and turned right), the robot settles onto the *right* wall in Maze A, the state that normally means "marker seen", and turns right.
  - Started turned 15° right in Maze B, it is still correcting its heading when it crosses the marker. The marker reflex then moves it only part way (to x ≤ 7 mm), and wall-following pulls it back to the left wall.
  - Some Maze B starts that were already on the right "succeed" without using the cue at all (CueReflex active for only 1–11 steps), so not every BBR success shows that the cue was used.
- **ER: an evolved latch that also reacts to the right wall.**
  - In all 21 ER wrong turns, the hidden latch was already in its "marker" state (h1 = +0.76 to +0.79) *before the robot reached the marker*. It is set when the right wall is close early in the stem (starts 4–8 mm to the right).
  - Evolution only ever saw one start, from which the right wall is never close before the marker. So "marker" and "right wall close" never had to be told apart, and the latch learned a shortcut that only works from the training start.
  - Maze B is unaffected because the latch ends up set either way. This is overfitting to the training conditions. Evolving with randomised starts would fix it, but would multiply the training cost.
- **SNN: the cue is held away from the body.**
  - The memory neurons are driven only by the ground sensors, and the turn is read out only when J fires. Body position affects only the obstacle-avoidance term of the decoder, never the memory.
  - So the late-stem position varies by 10 mm across starts, yet all 120 turns are correct.
  - This is robustness to *body* disturbances only. Section 3.C shows the SNN is sensitive to its own internal parameters (τ_m, sensor gain) in ways the other two are not.

**Poster version:** Shared perturbation: 20 shifted/rotated starts (±8 mm, ±15°), the same for every controller, each run 3×. SNN 120/120 correct. BBR 84% and ER 83%, all failures wrong turns. Failures are systematic (same start → same result). BBR fails because its memory *is* its position in the corridor; ER fails because its evolved latch is also set by the right wall being close, a shortcut learned from a single training start. The SNN's internal memory is unaffected by where the body is.

### 4.4 Cost: design, training and runtime

| | BBR | ER | SNN |
|---|---|---|---|
| How the controller was obtained | Hand design: 7 behaviours, ~19 thresholds and gains | Evolution: 91 weights (7-5-2 Elman network) | Hand design: 14 LIF neurons, 30 parameters |
| Training cost | none | Final run: 1000 evaluations, 12.0 h simulated, 5.9 min wall (4 parallel instances). All three seeds: 4760 evaluations, 64.2 h simulated, ~40 min wall | none |
| Design effort | Several measure-and-adjust iterations against sensor readings | GA, fitness shaping, parallel evaluation, checkpoints; seed-dependent (2 of 3 runs clean) | Several iterations of weight tuning; network diagram and unit tests |
| Internal state carried between steps | none | 5 hidden activations | 14 × (V, fast and slow synaptic current, refractory counter, rate trace) |
| Runtime per 32 ms control step (Python, measured) | 2.4 µs (0.008% of the step) | 26 µs (0.08%) | 1.34 ms (4.2%): 448 neuron updates |

Runtime is from `report_figures/controller_cost.py`: the decision step only, on the same recorded sensor stream, on the development laptop.

- ER moves its cost to training: thousands of simulated trials before it can drive, then almost nothing to run.
- The SNN has no training cost but the highest runtime cost, over 500× BBR. That is still only 4% of the control period, and it would fall further on neuromorphic hardware, where neurons update in parallel.
- BBR is cheapest on every count, but its design is tied to this maze's geometry.

### 4.5 Critical comparison

| | BBR (subsumption) | ER (evolved Elman network) | SNN (LIF network) |
|---|---|---|---|
| Success, nominal | 40/40 | 40/40 | 40/40 |
| Robustness to start-pose error | 84% (memory = body position) | 83% (latch also triggered by wall proximity) | 100% |
| How the cue reaches the later action | **Embodied persistence:** the reflex moves the body to the other wall, wall-following keeps it there, the junction turn follows the body's angle | **Internal state + body:** a recurrent latch (h1/h3/h4) plus a 7 mm lateral shift, both found by evolution | **Neural memory:** a bistable population fires at 200 Hz for ~7 s; the turn is read out when J fires |
| Where a disturbance hits | Anything that moves the body moves the memory | Inputs evolution never saw can set the latch | Internal parameters (τ_m, gains) break the memory-to-action stages |
| Interpretability | Highest: the active behaviour and the body state can be measured directly | Lowest: the memory had to be found by recording hidden units; the latch's dependence on the right wall appeared only under perturbation | High: every neuron has a designed role; failures were traced to a specific stage (3.C) and the memory was proven causal by lesion + replay (3.D) |
| Speed / effort | Fastest (15.5 s) | Slowest (21.4 s), least effort | Middle (17.5–18 s) |
| Compute | Negligible | Expensive training, negligible runtime | No training, highest runtime (4% of the step) |

**Discussion points.**
- **Persistence vs state vs neural memory.**
  - BBR shows that a task "requiring memory" can be solved with none: the environment holds the information, because the corridor makes wall-hugging bistable. The cost is that the memory is exposed. Whatever moves the robot also rewrites what it "remembers".
  - ER's recurrent network has real internal state, but evolution is free to use any signal that predicts reward. It tied the state to the body as well, and used a cue (right-wall proximity) that was only valid from the training start. Its memory is internal but not *specific*.
  - The SNN's memory is internal *and* specific: only the ground neuron can set it, it is held by recurrent neural dynamics, and the replay experiment showed it has no effect on behaviour until the junction. That makes it robust to how the body got there. It is only as good as the hand design of the stages that read it out, however (3.C).
- **Same success, different reasons.** All three are 100% at the nominal start. Only the perturbation, and the recordings of body position and internal state, reveal what each controller is actually doing. Success rate alone hides the cases that "work by accident": BBR and ER Maze B starts that were already on the right, and the SNN's τ_m = 40 ms runs that turned right in both mazes.
- **What each approach would need next.** BBR: a cue-holding mechanism that does not depend on lateral position. ER: evolution from randomised starts (domain randomisation), at several times the training cost. SNN: wider operating margins in the junction-and-decision stages, or learning those weights instead of hand-tuning them.

**Poster version:** Three routes to the same 100%: BBR remembers with its *body*, ER with an *evolved latch*, the SNN with *persistent spiking*. A shifted, rotated start exposes the difference. BBR (84%) and ER (83%) make systematic wrong turns because their memory depends on body position; the SNN stays at 100% because its memory is internal and specific to the marker. The SNN pays for this with the highest runtime cost and a hand-tuned readout that is sensitive to its own parameters; ER pays up front with 12–64 h of simulated training.


---

## Pending (to fill as tasks are completed)

- [x] Task 1: BBR controller, re-evaluated under the shared protocol (1.6, 1.7)
- [x] Task 2: ER controller, fitness and evolution (training cost vs runtime cost), re-evaluated after the reset fix (2.6)
- [x] Task 3: SNN model, neural memory, parameter experiments (3.C) and replay (3.D)
- [x] Shared perturbation (shifted/rotated start, 20 starts × 3 repeats per maze) and robustness results for all three (4.3)
- [x] Side-by-side comparison table, trajectory figures, cost table and critical comparison (4.2–4.5)
- [x] Collision/wall-contact and wheel-effort metrics in the protocol
- [ ] Assemble the A0 poster and record the video (group work)

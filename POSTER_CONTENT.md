# A0 poster: content plan

What goes on the poster, panel by panel, following the coursework poster guide. Each panel lists the **text to place** (already cut to poster length), the **figure or table**, and its **caption**. All numbers come from `REPORT_SECTIONS.md` and the result files.

Items marked **[TO MAKE]** do not exist yet. Items marked **[FILL IN]** need your group's details.

---

## 0. Format rules (from the guide)

| Item | Setting |
|---|---|
| Size / file | A0, one page, PDF. Landscape (1189 × 841 mm) suits 4 columns of about 270 mm each |
| Font | Arial throughout |
| Text sizes | Title 100–120 pt · section headings 48–56 pt · body **≥ 28 pt** · captions **≥ 22 pt** · references **≥ 18 pt** |
| Reading order | 4 columns, left → right, top → bottom; number the panels 1–13 |
| Text budget | About 800–1000 words in total. Bullets, not paragraphs. Every panel should have a visual |
| References | IEEE style, cited as [1], [2] … |

**Consistent labels and colours (already used in every figure; keep them in any new figure):**

| Meaning | Colour |
|---|---|
| T-Maze A (no marker, correct = left) | blue `#257de0` |
| T-Maze B (marker, correct = right) | orange `#f47230` |
| Correct arm | aqua `#00b894` |
| Wrong arm | red `#d64550` |
| Timeout / neutral | grey `#a0a0a0` |

- **Controller names:** always "BBR", "ER" and "NR (SNN)". The figures say "SNN", so write "NR = spiking neural network (SNN)" once, in panel 2.
- **Units:** s, mm, m, rad, rad/s, Hz, every time.

---

## Layout

```
┌───────────────────────────────────────────────────────────────────────────────────────┐
│ TITLE BAR: title · group members + H numbers · module · university logo              │
├────────────────────┬────────────────────┬────────────────────┬────────────────────────┤
│ 1 Aim              │ 5 BBR design       │ 7 NR (SNN) design  │ 10 Discussion          │
│ 2 Task & system    │   subsumption fig  │   LIF eq, encoding │   key findings         │
│   overview fig     │                    │   network fig      │   memory & state table │
│ 3 Robot (e-puck)   │ 6 ER design        │   cue retention    │   strengths/weaknesses │
│ 4 Evaluation       │   network fig      │   traces fig       │ 11 Conclusion          │
│   metrics &        │   genome, params,  │ 8 Results          │ 12 Master's: CW1 link  │
│   protocol         │   fitness, plot    │ 9 Robustness       │ 13 References          │
└────────────────────┴────────────────────┴────────────────────┴────────────────────────┘
```

---

## Title bar

- **Title:** *Remembering a cue in a T-maze: behaviour-based, evolutionary and spiking-neural controllers for an e-puck robot-rat*
- **Members:** [FILL IN: names and H numbers of all group members]
- **Module / course:** [FILL IN] · **University logo** [FILL IN]

---

## Column 1

### 1. Aim (≈ 40 words)

- Build three bio-inspired controllers for a simulated e-puck "robot-rat":
  - behaviour-based robotics (BBR)
  - evolutionary robotics (ER)
  - neurorobotics with a spiking neural network (NR, SNN)
- Each must turn **left in T-Maze A** (no marker) and **right in T-Maze B** (black marker).
- Compare *how* each remembers the cue.

### 2. Task and system overview

**Figure [TO MAKE]: system overview diagram.**
- **Left:** a top-down T-maze showing the start, the black marker in the stem, the junction, and the left/right reward zones (maze A blue, maze B orange).
- **Right:** three boxes, "BBR: 7 behaviour layers", "ER: evolved recurrent network" and "NR: 14 LIF neurons". All three share sensors → controller → wheels, inside one shared trial supervisor.
- `report_figures/trajectories.png` can supply the maze drawing.

**Optional Webots screenshot [TO MAKE]:** the robot in the maze, B with the marker visible (take it in Webots: File → Take Screenshot).

**Bullets:**
- The marker is under the robot for only ~2 s, about **8 s before** the junction.
- At the junction the sensors read the **same in A and B**, so the controller must carry the cue forward in time.
- One shared supervisor runs every trial: same start, reset and scoring for all three controllers. No GPS.

**Caption (22 pt):** *Fig. 1. The T-maze task and the three controller approaches. Only the presence of the black marker distinguishes the two mazes.*

### 3. Robot information

**Table (or [TO MAKE] a labelled e-puck top-view diagram):**

| Device | Used for | Range / setting |
|---|---|---|
| 8 IR proximity sensors ps0–ps7 | Walls: front (ps0, ps7), diagonal (ps1, ps6), side (ps2, ps5) | ~67 (nothing) to >1000 (touching) |
| 3 ground IR sensors gs0–gs2 | Black marker vs white floor | white ≈ 845, black ≈ 310 |
| 2 wheel motors | Differential drive | ±3 rad/s (same bound for all three) |
| Emitter / receiver | Trial reset and logging only (no task information) | – |
| Control step | – | 32 ms |

**Caption:** *Table 1. e-puck sensors and actuators used by all three controllers [5], simulated in Webots [6].*

### 4. Evaluation metrics and protocol

**Bullets:**
- **Same for all three controllers:**
  - start pose
  - 60 s limit
  - ±3 rad/s wheel bound
  - controller reset and robot at rest before every trial
- **Outcome** = the first reward zone entered: *correct*, *wrong turn* or *timeout*.
- **Metrics:**
  - success rate and wrong-turn rate (95% Wilson CI [9])
  - wall contacts (body within 2 mm of a wall)
  - minimum clearance
  - time and steps to the zone
  - path length
  - wheel effort Σ(|ωL| + |ωR|)Δt
  - trajectories
- **Nominal test:** 20 trials per maze per controller.
- **Shared perturbation:** start shifted ±8 mm and rotated ±15°, giving 20 fixed starts. The same starts are used for every controller, each run 3× (60 trials per maze).

**Caption (if shown as a small graphic of the 5 × 4 start grid):** *Fig. 2. The 20 perturbed starts: lateral offset −8 … +8 mm × heading −15 … +15°.*

---

## Column 2

### 5. BBR design: subsumption architecture

**Figure:** `Task1_BBR/figures/bbr_subsumption.png`

**Bullets:**
- **Seven reactive layers:** StopAtGoal > AvoidCollision > TurnAtJunction > CueReflex > TurnIntoOpening > FollowWall > Cruise.
- **How the layers communicate:** a higher layer that is released **suppresses** all lower layers' wheel commands [1]. Layers exchange no data. They interact only through suppression and through the robot's position in the maze.
- **No memory variable:** the cue is held by the robot's **body** (situated memory [8]):
  - over the marker, CueReflex pushes the robot to the right wall;
  - FollowWall keeps it there;
  - the end of the wall angles the robot about 7° toward that side;
  - the junction spin follows that angle.

**Caption:** *Fig. 3. BBR subsumption architecture. Higher layers suppress lower ones; the cue is carried by which wall the robot hugs, then by its heading.*

### 6. ER design: evolved recurrent network

**Figure [TO MAKE]: diagram of the best evolved network.**
- 7 input nodes → 5 recurrent hidden nodes, each with a self-loop → 2 outputs, plus the direct input → output links.
- Mark h1, h3 and h4 as the "memory latch".
- Option: weight thickness from `best_genome.npy`.

**Inputs (genome input format):**
- 6 proximity inputs: (reading − 70)/600 for front, diagonal and side pairs.
- 1 ground input: darkness, (850 − mean gs)/500.

**Network:**
- h(t) = tanh(W_in·x(t) + W_rec·h(t−1) + b)
- y = tanh(W_out·h + W_dir·x + b)
- Elman network [3]

**Output:** 2 wheel speeds = 3 rad/s × y, so they stay within ±3 rad/s.

**Genetic encoding:** a real-valued genome of **91 genes** (35 W_in + 25 W_rec + 5 b_h + 10 W_out + 14 W_dir + 2 b_o), initialised in [−1, 1] and clipped to ±5.

**Table: key hyperparameters**

| Hyperparameter | Value |
|---|---|
| Layers / neurons | 7 inputs → 5 recurrent hidden → 2 outputs |
| Activation | tanh (hidden and output) |
| Population | 40 |
| Max generations | 80 (also stops on 30 generations without improvement, or when solved cleanly 3 generations in a row) |
| Selection | tournament, k = 3; elitism 4 |
| Crossover | uniform, rate 0.5 |
| Mutation | Gaussian, per-gene rate 0.1, σ = 0.3 |
| Evaluation | 1 trial in Maze A + 1 in Maze B per genome per generation |

**Fitness (one line):** progress (0.5 × stem + 1.0 × correct arm) + 2.0 for the correct zone (+ speed bonus) − 1.0 for a wrong turn − 0.25 for a timeout − a contact penalty, averaged over A and B.

**Plot:** `Task2_ER/figures/er_fitness.png` (best and mean fitness with spread, seed 3).
- Optional small inset: `er_seeds.png` (3 seeds).

**Caption:** *Fig. 4. Best evolved network (seed 3). Fig. 5. Fitness over generations: a plateau at "always turn the same way" (≈ 1.7) until the cue is used at gen 7; solved cleanly at gen 16 (fitness 3.48).*

---

## Column 3

### 7. NR (SNN) design: leaky integrate-and-fire network

**LIF dynamics (equation box):**

> τ_m dV/dt = −(V − V_rest) + I(t), τ_m = 20 ms
> if V ≥ V_th = 1: spike, then V ← 0 and 2 ms refractory
> I(t) = sensor current + bias + Σ synaptic currents (fast τ = 5 ms, slow τ = 60 ms)
> Euler integration, 1 ms × 32 sub-steps per control step [4]

**Figure:** `Task3_SNN/figures/snn_network.png` (14-neuron network diagram).

**Bullets:**
- **Sensor encoding:** each sensory neuron gets input current = gain × feature (proximity 0–1, ground darkness 0–1). A stronger reading gives a higher firing rate.
- **Spike decoding:** spikes are low-pass filtered (30 ms) into rates r, then:
  - left = clip(0.03·[r_GO + 1.5(r_TR − r_TL) + 0.35·avoid], ±3 rad/s)
  - right = the mirror image
- **Neural retention of the cue:**
  - The marker switches on a self-exciting pair (MR1/MR2), which keep each other firing at **200 Hz** through slow synapses [7] and silence the "no marker" neuron ML.
  - There is no turn flag. The cue exists only as which population is spiking.

**Figure:** `Task3_SNN/figures/snn_traces.png` (sensors, spike raster, membrane potentials and wheels; A vs B).

**Caption:** *Fig. 6. NR network. Fig. 7. Neural traces: in Maze B the marker (shaded) switches MR1 on, it fires for ~7 s with no cue in view, and at the junction (dashed) the turn neuron TR wins.*

**Optional small inset:** `Task3_SNN/figures/snn_replay.png`.
- Caption: *Replay: with identical input, removing the memory synapses changes nothing until the junction, then flips the turn: the neural state causes the decision.*

### 8. Results: nominal start (20 trials per maze)

**Table:**

| | BBR | ER | NR (SNN) |
|---|---|---|---|
| Correct, A / B | 20/20 / 20/20 | 20/20 / 20/20 | 20/20 / 20/20 |
| Wrong turns / timeouts | 0 / 0 | 0 / 0 | 0 / 0 |
| Wall contacts | 0 | 0 | 0 |
| Time to zone (s), A / B | 15.5 / 15.4 | 21.3 / 21.4 | 18.0 / 17.5 |
| Path to zone (m), A / B | 0.76 / 0.74 | 0.76 / 0.72 | 0.79 / 0.76 |
| Wheel effort (rad), A / B | 79 / 79 | 78 / 72 | 81 / 79 |
| Worst clearance (mm) | 4.6 | 2.7 | 4.4 |
| Training cost | none | 1000 evaluations, 12 h simulated (final run) | none |
| Runtime per 32 ms step | 2.4 µs | 26 µs | 1.34 ms |

**Figure:** `report_figures/trajectories.png` (all paths, three panels).

**Caption:** *Table 2 / Fig. 8. All three controllers solve both mazes at the nominal start (40/40, 0 contacts). They differ in speed, clearance and cost.*

### 9. Robustness: shared perturbation

**Figure:** `report_figures/robustness.png` (success bars plus an outcome grid for every start).

**Bullets:**
- **NR 120/120 (100%)**, BBR **101/120 (84%)**, ER **99/120 (83%)**.
- All failures are **wrong turns**: no timeouts, no wall contacts.
- Failures are **systematic**: the same start gives the same result on every repeat.
- NR is better than BBR and ER on the same starts (paired sign test, p = 0.016).

**Caption:** *Fig. 9. Shifted and rotated starts (same 20 for all controllers, 3 repeats each). BBR fails when the start pushes it onto the "wrong" wall; ER fails in Maze A from starts shifted right; NR never fails.*

**Optional:** `report_figures/trajectories_perturbed.png` (wrong turns in red).

---

## Column 4

### 10. Discussion

**Key findings (3–5 bullets):**
1. **Same success, different reasons.** All three are 100% at the nominal start. Only the perturbation and the internal recordings reveal how each one remembers.
2. **Where the memory lives decides how robust it is.** Memory tied to the body (BBR) or learned from one start (ER) breaks when the start changes. Memory held internally and driven only by the marker (NR) does not.
3. **ER found memory without being told to,** but it also learned a shortcut: its latch is set by the right wall being close, which works only from the training start.
4. **NR is robust to the body but sensitive to its own parameters.** τ_m = 5–10 ms makes the robot spin at the start; τ_m = 40 ms loses the memory and the junction signal.
5. **Costs move around.** ER pays in training (12–64 h simulated); NR pays at runtime (~500× BBR); BBR pays in hand design tied to this maze.

**Table: memory and state analysis (guide items 8.b i–v)**

| | BBR | ER | NR (SNN) |
|---|---|---|---|
| **Where the cue is represented** | The robot's body: which wall it hugs (x ≈ 1 vs 16 mm), then its heading (≈ 7° left/right) | 3 recurrent hidden units h1/h3/h4 (a latch) plus a 7 mm shift to the right | Persistent spiking of MR1/MR2 (200 Hz) vs the tonic "no marker" neuron ML (42 Hz) |
| **How it persists after the marker** | Wall-following is bistable: the robot stays on whichever wall it is on | Saturated recurrent weights hold the pattern for ~9 s | Mutual excitation through slow (60 ms) synapses keeps MR1/MR2 above threshold; their inhibition keeps ML silent |
| **How it drives the turn** | The wall ends → the robot angles toward its side → the junction spin follows the angle | The hidden state and position bias the wheel outputs at the junction | Junction neuron J + memory input → TR (or TL) crosses threshold, wins over the other, spins the robot |
| **Main limitation / failure mode** | Moving the body rewrites the memory: start 8 mm right → wrong turn in A (80% in A) | Latch also set by right-wall proximity → 21 wrong turns in A from right-shifted starts (65% in A) | Works only within a narrow parameter band; with the slow synapses removed the memory dies at 3.7 s → wrong turn |

**Table: strengths and weaknesses**

| | Strengths | Weaknesses |
|---|---|---|
| BBR | Fastest, cheapest; fully transparent (active behaviour logged every step) | Tied to this maze's geometry; memory exposed to any body disturbance |
| ER | Memory discovered automatically; cheap to run | Training cost; seed-dependent (1 of 3 runs failed); overfits the training start; opaque weights |
| NR (SNN) | Robust internal, cue-specific memory; every neuron's role is interpretable and was causally tested | Highest runtime cost; hand-tuned; narrow parameter range (τ_m, gains) |

**Caption:** *Table 3. How each controller represents, holds and uses the marker information.*

### 11. Conclusion (≈ 60 words)

- **Why performance differs:** each controller stores the cue in a different place: the body, an evolved state, or a neural attractor. A disturbance hits only the controllers whose memory it can reach.
- **Worked:** all three solved the task; NR held up to every perturbation; evolution discovered memory by itself.
- **Didn't work:** BBR and ER generalised poorly to new starts.
- **Learned:** a memory task can be solved with no memory variable at all (the body can hold state), but *where* the state lives determines robustness. Success rate alone hides this.

### 12. Master's extension: link to Coursework 1

[FILL IN: adapt the first bullet to your CW1 arm and network (inputs, outputs, number of joints).]

- **Why the CW1 inverse-kinematics network needs no memory:**
  - It maps the *current* target position to joint angles. For a given arm, the correct output is fully determined by the current input, whatever happened before (a static, Markovian mapping).
  - Its training pairs are independent of time, so a feed-forward network y = f(x) is enough.
- **Why the same mapping fails in the T-maze:**
  - At the junction the inputs are **the same in both mazes**. In our logs, the 11 sensor readings in the last 0.5 s before the junction differ by only ~8 counts on average, and the ground sensors read 846 (white) in both.
  - The required outputs are opposite (left vs right). No function f(x_t) of the current input can produce both: the task is only *partially observable*.
- **What adds the missing state:**
  - **Internal state:** ER's h(t−1), or NR's persistent spiking.
  - **External state:** BBR writes the cue into its own pose, so that the junction input *does* differ (heading ±7°), and a reactive mapping works there.
  - A feed-forward network could also be given a time window of past inputs, but it would need ≥ 8 s of history (about 250 steps × 11 sensors).
- **Takeaway:** CW1 is a mapping problem; the T-maze is a memory problem. The controller needs state, either in itself or in its body.

### 13. References (IEEE, 18 pt)

[1] R. A. Brooks, "A robust layered control system for a mobile robot," *IEEE J. Robot. Autom.*, vol. 2, no. 1, pp. 14–23, Mar. 1986.
[2] S. Nolfi and D. Floreano, *Evolutionary Robotics: The Biology, Intelligence, and Technology of Self-Organizing Machines*. Cambridge, MA, USA: MIT Press, 2000.
[3] J. L. Elman, "Finding structure in time," *Cogn. Sci.*, vol. 14, no. 2, pp. 179–211, 1990.
[4] W. Gerstner, W. M. Kistler, R. Naud, and L. Paninski, *Neuronal Dynamics: From Single Neurons to Networks and Models of Cognition*. Cambridge, U.K.: Cambridge Univ. Press, 2014.
[5] F. Mondada *et al.*, "The e-puck, a robot designed for education in engineering," in *Proc. 9th Conf. Auton. Robot Syst. Competitions*, 2009, vol. 1, no. 1, pp. 59–65.
[6] O. Michel, "Cyberbotics Ltd. Webots™: Professional mobile robot simulation," *Int. J. Adv. Robot. Syst.*, vol. 1, no. 1, pp. 39–42, 2004.
[7] X.-J. Wang, "Synaptic reverberation underlying mnemonic persistent activity," *Trends Neurosci.*, vol. 24, no. 8, pp. 455–463, 2001.
[8] R. Pfeifer and J. Bongard, *How the Body Shapes the Way We Think: A New View of Intelligence*. Cambridge, MA, USA: MIT Press, 2006.
[9] E. B. Wilson, "Probable inference, the law of succession, and statistical inference," *J. Amer. Statist. Assoc.*, vol. 22, no. 158, pp. 209–212, 1927.
[10] D. Floreano and C. Mattiussi, *Bio-Inspired Artificial Intelligence: Theories, Methods, and Technologies*. Cambridge, MA, USA: MIT Press, 2008.

[FILL IN: add the module's Lab 4 materials and Coursework 1 brief in your department's required IEEE form. Check every reference against your library before submitting.]

---

## Figure checklist

| # | Figure | File | Status |
|---|---|---|---|
| 1 | System overview (task + 3 approaches) | – | **[TO MAKE]** |
| – | Webots screenshot, maze B with marker | – | **[TO MAKE]** in Webots |
| – | e-puck labelled sensor diagram (or use Table 1) | – | **[TO MAKE]** (optional) |
| 3 | BBR subsumption | `Task1_BBR/figures/bbr_subsumption.png` | ready |
| 4 | Best evolved network | – | **[TO MAKE]** |
| 5 | ER fitness progression | `Task2_ER/figures/er_fitness.png` (+ `er_seeds.png`) | ready |
| 6 | NR network | `Task3_SNN/figures/snn_network.png` | ready |
| 7 | NR neural traces (cue retention) | `Task3_SNN/figures/snn_traces.png` | ready |
| – | NR replay (optional) | `Task3_SNN/figures/snn_replay.png` | ready |
| 8 | Trajectories, nominal | `report_figures/trajectories.png` | ready |
| 9 | Robustness | `report_figures/robustness.png` | ready |
| – | Perturbed trajectories (optional) | `report_figures/trajectories_perturbed.png` | ready |

**Leave for the video, not the poster:**
- BBR thresholds and the parameter derivations.
- ER: the seed-1 failure story, and the stall rule used during evolution.
- NR: the parameter sweep (3.C) details, apart from one bullet.
- The reset bug and its fix.
- The step-by-step replay method.

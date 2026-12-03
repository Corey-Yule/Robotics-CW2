# T-maze robot-rat (Webots R2023b, e-puck)

T-Maze A (no black marker) → turn left; T-Maze B (black marker) → turn right.
Three controllers solve it, each in its own Webots project folder.

| Folder | What it is | Open in Webots |
|---|---|---|
| `Task1_BBR/` | Behaviour-based (subsumption) controller, purely reactive | `Task1_BBR/worlds/e-puck_Robotics_TMaze_BBR.wbt` |
| `Task2_ER/` | Evolved recurrent neural network + the genetic algorithm | `Task2_ER/worlds/e-puck_Robotics_TMaze_ER.wbt` |
| `Task3_SNN/` | Spiking (LIF) network with neural memory; `analysis/` holds the 3.B–3.D analysis | `Task3_SNN/worlds/e-puck_Robotics_TMaze_SNN.wbt` |
| `common/` | Shared trial protocol and scoring used by every task (`tmaze_trials.py`) | – |
| `Lab4_template/` | The supplied Lab 4 world and ER template, unchanged | – |
| `report_figures/` | Figure scripts (`make_figures.py`, `compare.py`, `controller_cost.py`) and cross-task figures and tables | – |
| `tests/` | Unit tests (`python -m unittest discover -s tests`) | – |

Each task world is a copy of the supplied world with only the two `controller` names changed
(maze, walls, marker and robot are identical). Each task folder has `worlds/`, `controllers/`
and `figures/`; result CSVs are written to `controllers/<supervisor>/results/`.

## Running

Open a task world in Webots. The supervisor runs an evaluation automatically
(5 trials per maze; results printed in the console and saved as CSV).
Click the 3D view, then:

- **Task 1 (BBR):** `E` evaluation again, `A` / `B` single demo trial in Maze A / B.
- **Task 2 (ER):** `R` demo the evolved controller in both mazes, `E` evaluation,
  `S` run the evolution inside Webots (serial, slow).
- **Task 3 (SNN):** `R` demo both mazes, `E` evaluation. Batch modes via `SNN_MODE`
  (`evaluate`, `sweep` for 3.C, `replay` for 3.D recordings); then
  `python Task3_SNN/analysis/snn_analysis.py --png` (no Webots needed).

Headless batch runs (one at a time), e.g. from a task's `worlds/` folder:

```
SNN_MODE=evaluate SNN_REPEATS=20 webots --batch --mode=fast --no-rendering --stdout --minimize e-puck_Robotics_TMaze_SNN.wbt
ER_MODE=evaluate ER_REPEATS=20 webots ... e-puck_Robotics_TMaze_ER.wbt
BBR_REPEATS=20 BBR_QUIT_WHEN_DONE=1 webots ... e-puck_Robotics_TMaze_BBR.wbt
```

**Shared robustness test:** set `TM_PERTURB=start` as well. Trial k in each maze then starts from
the k-th of 20 fixed shifted/rotated poses (±8 mm, ±15°; see `common/tmaze_trials.py`), the same
for every controller, and results go to `*_perturbed.csv`. Use 60 repeats to run each start 3 times.
Then `python report_figures/compare.py --png` builds the comparison tables and the robustness figures.

Faster evolution with several headless Webots instances (Python with numpy):

```
cd Task2_ER/controllers/supervisor_er
python evolve_parallel.py --workers 4 --run run1 --seed 1      # add --resume to continue
```

The champion is copied to `best_genome.npy`, which the ER world uses.

## Libraries

Controllers use only the Python standard library, numpy and the Webots `controller` module.

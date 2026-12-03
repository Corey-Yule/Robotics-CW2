"""
supervisor_er.py -- Evolutionary Robotics (ER) supervisor for the T-maze.

Evolves the recurrent-network controller in epuck_er (er_network.py) with the
GA in evolution.py, evaluating every candidate by actual simulated e-puck
navigation in BOTH T-maze configurations, and evaluates the final controller
with the shared protocol (common/tmaze_trials.py), exactly
as for the BBR controller.

Modes (environment variable ER_MODE):
  gui       (default) GUI use. On start, evaluates best_genome.npy if present. Keys
            (click the 3D view first): S = evolve here (serial, Lab 4 style),
            R = demo the best genome in both mazes, E = run the evaluation.
  evolve    run the serial evolution headless, then quit.
  evaluate  run the evaluation of the best genome headless, then quit.
  worker    evaluate genomes posted by evolve_parallel.py (several Webots
            instances in parallel), then quit when told to stop.

Other environment variables:
  ER_RUN=<name>      evolution run folder under runs/ (default "serial")
  ER_SEED=<n>        random seed for a new run (default 1)
  ER_RESUME=1        continue a run from its checkpoint
  ER_REPEATS=<n>     evaluation trials per maze (default 5)
  ER_GENOME=<path>   genome to evaluate (default best_genome.npy next to this file)
  ER_JOB_DIR, ER_WORKER_ID   (worker mode, set by evolve_parallel.py)

Outputs: runs/<name>/ (generations.csv, individuals.csv, checkpoint, champion),
best_genome.npy, results/er_trials.csv and results/er_trajectories.csv.
"""

import csv
import glob
import json
import os
import shutil
import sys
import time

import numpy as np
from controller import Keyboard, Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "common"))   # lab4/common
sys.path.insert(0, os.path.join(HERE, "..", "epuck_er"))
import tmaze_trials as tm  # noqa: E402
import er_network  # noqa: E402
import evolution as ev  # noqa: E402

MODE = os.environ.get("ER_MODE", "gui")
RUN_NAME = os.environ.get("ER_RUN", "serial")
SEED = int(os.environ.get("ER_SEED", "1"))
RESUME = os.environ.get("ER_RESUME", "0") == "1"
REPEATS = int(os.environ.get("ER_REPEATS", "5"))
BEST_GENOME = os.path.join(HERE, "best_genome.npy")
GENOME_PATH = os.environ.get("ER_GENOME", BEST_GENOME)
RESULTS_DIR = os.path.join(HERE, "results")

TRIAL_KEYS = ["maze", "outcome", "arm_reached", "time_to_zone_s", "trial_end_s",
              "path_length_m", "wheel_effort_rad", "wall_contacts", "contact_steps",
              "min_clearance_mm", "stem_progress", "arm_progress_correct",
              "arm_progress_wrong", "stalled"]


def compact(res):
    """Keep the fields needed for fitness and logs, and add the trial score."""
    d = dict((k, res[k]) for k in TRIAL_KEYS)
    d["score"] = ev.trial_score(res)
    return d


class ERSupervisor:
    def __init__(self):
        self.supervisor = Supervisor()
        self.maze = tm.TMaze(self.supervisor, show_labels=(MODE == "gui"))
        self.cfg = ev.GAConfig()
        self.heartbeat = None                    # worker mode: file touched to show we are alive

    def beat(self):
        if self.heartbeat:
            with open(self.heartbeat, "w") as f:
                f.write("%.1f" % time.time())

    # ------------------------------------------------------------------
    def evaluate_genome(self, genome, repeats=1, stall_time=None):
        """Run one genome in both mazes (repeats x [A, B]) and return compact trial results."""
        self.maze.send_genome(genome)
        trials = []
        for _ in range(repeats):
            for maze in ("A", "B"):
                self.beat()
                trials.append(compact(self.maze.run_trial(maze, stall_time=stall_time, title="ER")))
        return trials

    def evaluate_population(self, population, generation, repeats=1):
        out = []
        for i, genome in enumerate(population):
            self.maze.show("Generation %s  individual %d/%d" % (generation, i + 1, len(population)), 2)
            out.append(self.evaluate_genome(genome, repeats, self.cfg.stall_time))
        return out

    def evolve_serial(self):
        run_dir = os.path.join(HERE, "runs", RUN_NAME)
        print("=== ER evolution (serial) -> %s ===" % run_dir, flush=True)
        run = ev.EvolutionRun(run_dir, er_network.GENOME_LENGTH, self.evaluate_population,
                              self.cfg, seed=SEED, log=lambda s: print(s, flush=True))
        summary = run.run(resume=RESUME)
        shutil.copyfile(os.path.join(run_dir, "champion.npy"), BEST_GENOME)
        print("Champion copied to", BEST_GENOME, flush=True)
        return summary

    # ------------------------------------------------------------------
    def evaluate_best(self, repeats, path=GENOME_PATH):
        if not os.path.exists(path):
            print("No genome at %s - press S to evolve one first." % path, flush=True)
            return
        genome = np.load(path)
        self.maze.send_genome(genome)
        os.makedirs(RESULTS_DIR, exist_ok=True)
        trials_path = os.path.join(RESULTS_DIR, "er_trials%s.csv" % tm.RESULT_SUFFIX)
        traj_path = os.path.join(RESULTS_DIR, "er_trajectories%s.csv" % tm.RESULT_SUFFIX)
        with open(trials_path, "w", newline="") as f:
            csv.writer(f).writerow(tm.TRIAL_FIELDS + ["score"])
        with open(traj_path, "w", newline="") as f:
            csv.writer(f).writerow(["trial", "maze", "t", "x", "z", "behaviour",
                                    "left_wheel", "right_wheel", "hidden"])
        print("=== ER evaluation of %s: %d trials per maze, %.0f s max each ==="
              % (os.path.basename(path), repeats, tm.TRIAL_DURATION), flush=True)
        results = {"A": [], "B": []}
        trial = 0
        for _ in range(repeats):
            for maze in ("A", "B"):
                trial += 1
                res = self.maze.run_trial(maze, log=True, title="ER")
                results[maze].append(res)
                with open(traj_path, "a", newline="") as f:
                    csv.writer(f).writerows([[trial, maze] + row for row in res["rows"]])
                with open(trials_path, "a", newline="") as f:
                    csv.writer(f).writerow(tm.trial_row(trial, res) + ["%.3f" % ev.trial_score(res)])
                print("Trial %2d  %-24s %-10s arm %-5s zone %5.2f s  path %.2f m  effort %5.1f rad  "
                      "contacts %d  min clearance %.1f mm"
                      % (trial, tm.MAZES[maze]["label"], res["outcome"], res["arm_reached"],
                         res["time_to_zone_s"], res["path_length_m"], res["wheel_effort_rad"],
                         res["wall_contacts"], res["min_clearance_mm"]), flush=True)
        tm.summarise(results)
        print("Results written to", RESULTS_DIR, flush=True)

    def demo(self):
        if not os.path.exists(GENOME_PATH):
            print("No genome to demo - press S to evolve one first.", flush=True)
            return
        self.maze.send_genome(np.load(GENOME_PATH))
        for maze in ("A", "B"):
            res = self.maze.run_trial(maze, title="ER demo")
            self.maze.show("%s: %s (%s arm, %.1f s)" % (tm.MAZES[maze]["label"], res["outcome"],
                                                        res["arm_reached"], res["time_to_zone_s"]), 2)

    # ------------------------------------------------------------------
    def worker(self):
        """Evaluate job files posted by evolve_parallel.py until a STOP file appears.

        Output goes to jobs/worker_<id>.log (Webots does not pass a batch worker's
        console on), and a heartbeat file lets the launcher restart a dead worker.
        """
        job_dir = os.environ["ER_JOB_DIR"]
        wid = os.environ.get("ER_WORKER_ID", "0")
        log = open(os.path.join(job_dir, "worker_%s.log" % wid), "a", buffering=1)
        sys.stdout = sys.stderr = log
        self.heartbeat = os.path.join(job_dir, "heartbeat_%s" % wid)
        print("ER worker %s started (pid %d)" % (wid, os.getpid()))
        try:
            self._worker_loop(job_dir, wid)
        except Exception:
            import traceback
            traceback.print_exc()
            raise
        finally:
            log.flush()
        self.supervisor.simulationQuit(0)

    def _claim(self, job_dir, wid):
        """Claim one queued job by creating its .claim file exclusively (atomic on every OS)."""
        for path in sorted(glob.glob(os.path.join(job_dir, "*.job"))):
            claim = path[:-4] + ".claim"
            try:
                fd = os.open(claim, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
            except OSError:
                continue                         # another worker has it
            os.write(fd, wid.encode())
            os.close(fd)
            try:
                with open(path) as f:
                    return path, claim, json.load(f)
            except (OSError, ValueError):        # finished meanwhile: release and move on
                os.remove(claim)
        return None

    def _worker_loop(self, job_dir, wid):
        last_beat = 0.0
        while not os.path.exists(os.path.join(job_dir, "STOP")):
            if time.time() - last_beat > 1.0:
                self.beat()
                last_beat = time.time()
            got = self._claim(job_dir, wid)
            if got is None:
                self.maze.step()
                time.sleep(0.05)
                continue
            path, claim, job = got
            trials = self.evaluate_genome(np.array(job["genome"]), job.get("repeats", 1),
                                          job.get("stall_time"))
            base = path[:-4]
            with open(base + ".tmp", "w") as f:
                json.dump({"key": job["key"], "trials": trials}, f)
            os.replace(base + ".tmp", base + ".result")
            for done in (path, claim):            # job first, so nobody re-claims it
                try:
                    os.remove(done)
                except OSError:
                    pass
            print("%s done" % job["key"])

    def run(self):
        if MODE == "worker":
            self.worker()
            return
        if MODE == "evolve":
            self.evolve_serial()
        elif MODE == "evaluate":
            self.evaluate_best(REPEATS)
        if MODE in ("evolve", "evaluate"):
            for _ in range(10):
                self.maze.step()
            self.supervisor.simulationQuit(0)
            return

        keyboard = Keyboard()
        keyboard.enable(50)
        print("ER supervisor: S = evolve (serial), R = demo best genome, E = evaluate best genome",
              flush=True)
        self.evaluate_best(REPEATS)
        while True:
            self.maze.step()
            key = keyboard.getKey()
            if key in (ord("S"), ord("s")):
                self.evolve_serial()
            elif key in (ord("R"), ord("r")):
                self.demo()
            elif key in (ord("E"), ord("e")):
                self.evaluate_best(REPEATS)


if __name__ == "__main__":
    ERSupervisor().run()

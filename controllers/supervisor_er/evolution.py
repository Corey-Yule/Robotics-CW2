"""
evolution.py -- the genetic algorithm used to evolve the ER controller.

Adapted from the Lab 4 GA (tournament selection, elitism, crossover,
mutation), with these changes:
  * Gaussian mutation of real-valued genes instead of uniform +-1 jumps, so
    good weight vectors are refined rather than scrambled;
  * uniform crossover instead of a single centre cut, because the genome
    layout (layer by layer) gives no reason for one fixed cut point;
  * every individual, elites included, is re-evaluated each generation, so a
    lucky evaluation cannot keep a weak elite alive;
  * explicit stopping criteria (solved / stagnation / generation limit),
    a champion-validation stage and per-generation logs + checkpoints.

Everything here is pure numpy / standard library, independent of Webots, so
it can be unit-tested (tests/test_er_evolution.py) and shared by the
in-Webots serial evolution and the parallel launcher.
"""

import csv
import json
import os
import time

import numpy as np


class GAConfig:
    pop_size = 40              # population size
    elite = 4                  # best individuals copied unchanged (survivor selection)
    tournament = 3             # tournament size for parent selection
    crossover_rate = 0.5       # probability a child is made by crossover (else a copy)
    mutation_rate = 0.1        # per-gene mutation probability (~9 of 91 genes)
    mutation_sigma = 0.3       # std. dev. of the Gaussian mutation
    gene_limit = 5.0           # genes are clipped to [-5, 5]
    init_range = 1.0           # initial genes uniform in [-1, 1]
    max_generations = 80       # stopping criterion 1: generation limit
    stagnation = 30            # stopping criterion 2: generations without improvement
    solved_generations = 3     # stopping criterion 3: best solves both mazes cleanly this many gens in a row
    stall_time = 8.0           # s: end an evaluation trial early if no path progress
    champion_candidates = 6    # genomes re-tested at the end to pick the champion
    champion_trials = 3        # trials per maze for each candidate

    def as_dict(self):
        return dict((k, getattr(self, k)) for k in dir(self)
                    if not k.startswith("_") and not callable(getattr(self, k)))


# ---------------------------------------------------------------------------
# Fitness
# ---------------------------------------------------------------------------
def trial_score(res):
    """
    Score of one evaluation trial (a run_trial() result from tmaze_trials).

      + 0.5 * stem progress        (0..1: how far up the stem the robot got)
      + 1.0 * correct-arm progress (0..1: how far along the CORRECT arm)
      + 2.0 + 0.5 * (1 - t/60)     if the correct reward zone was reached (faster = better)
      - 1.0                         if the wrong reward zone was reached first (wrong turn)
      - 0.25                        if no reward zone was reached (timeout / stalled)
      - 1.0 * fraction of steps in wall contact, - 0.1 per contact event (max 5)

    The progress terms give a gradient early in evolution (driving up the stem
    and into the right arm is better than spinning); the large success bonus
    and the wrong-turn penalty make solving the task dominate everything else.
    A perfect trial scores ~3.9; a wrong turn after a clean run ~ -0.5.
    """
    s = 0.5 * res["stem_progress"] + 1.0 * res["arm_progress_correct"]
    if res["outcome"] == "SUCCESS":
        s += 2.0 + 0.5 * (1.0 - res["time_to_zone_s"] / 60.0)
    elif res["outcome"] == "WRONG_TURN":
        s -= 1.0
    else:
        s -= 0.25
    steps = max(1.0, res["trial_end_s"] / 0.032)
    s -= 1.0 * res["contact_steps"] / steps
    s -= 0.1 * min(res["wall_contacts"], 5)
    return s


def genome_fitness(trials):
    """Fitness of a genome = mean trial score over its trials in BOTH mazes.

    A controller that always turns the same way gets ~3.9 in one maze and
    ~-0.5 in the other (mean ~1.7); only one that uses the cue reaches ~3.9.
    """
    return float(np.mean([t["score"] for t in trials]))


def solved(trials):
    """Correct reward zone reached in every trial (both mazes)."""
    return all(t["outcome"] == "SUCCESS" for t in trials)


def solved_cleanly(trials):
    """Solved AND no wall contact in any trial - the stopping condition."""
    return solved(trials) and all(t["wall_contacts"] == 0 for t in trials)


# ---------------------------------------------------------------------------
# Genetic operators
# ---------------------------------------------------------------------------
def init_population(rng, cfg, genome_length):
    return rng.uniform(-cfg.init_range, cfg.init_range, size=(cfg.pop_size, genome_length))


def tournament_select(rng, fitness, k):
    """Index of the fittest of k individuals drawn at random (with replacement)."""
    idx = rng.integers(0, len(fitness), size=k)
    return int(idx[np.argmax(np.asarray(fitness)[idx])])


def uniform_crossover(rng, a, b):
    mask = rng.random(a.shape) < 0.5
    return np.where(mask, a, b)


def gaussian_mutation(rng, genome, rate, sigma, limit):
    mask = rng.random(genome.shape) < rate
    child = genome + mask * rng.normal(0.0, sigma, genome.shape)
    return np.clip(child, -limit, limit)


def next_generation(rng, population, fitness, cfg):
    """Elites survive unchanged; the rest are offspring of tournament-selected parents."""
    order = np.argsort(fitness)[::-1]
    new = [population[i].copy() for i in order[:cfg.elite]]
    while len(new) < len(population):
        p1 = population[tournament_select(rng, fitness, cfg.tournament)]
        if rng.random() < cfg.crossover_rate:
            p2 = population[tournament_select(rng, fitness, cfg.tournament)]
            child = uniform_crossover(rng, p1, p2)
        else:
            child = p1.copy()
        new.append(gaussian_mutation(rng, child, cfg.mutation_rate, cfg.mutation_sigma,
                                     cfg.gene_limit))
    return np.array(new)


# ---------------------------------------------------------------------------
# A complete evolutionary run with logging and checkpoints
# ---------------------------------------------------------------------------
GEN_FIELDS = ["generation", "best", "mean", "std", "min", "q1", "median", "q3", "best_ever",
              "n_solved", "best_solved_clean", "success_A", "success_B", "wrong_A", "wrong_B",
              "timeout_A", "timeout_B", "contacts", "evaluations", "sim_time_s", "wall_time_s"]
IND_FIELDS = ["generation", "index", "elite", "fitness", "score_A", "score_B", "outcome_A",
              "outcome_B", "time_A", "time_B", "contacts_A", "contacts_B", "sim_time_s"]


class EvolutionRun:
    """
    evaluate(population, generation) must return, for each genome, a list of
    trial dicts with at least: maze, outcome, score, time_to_zone_s,
    wall_contacts, trial_end_s.
    """

    def __init__(self, run_dir, genome_length, evaluate, cfg=None, seed=1, log=print):
        self.run_dir = run_dir
        self.genome_length = genome_length
        self.evaluate = evaluate
        self.cfg = cfg or GAConfig()
        self.seed = seed
        self.log = log
        os.makedirs(run_dir, exist_ok=True)
        self.ckpt_path = os.path.join(run_dir, "checkpoint.npz")
        self.gen_path = os.path.join(run_dir, "generations.csv")
        self.ind_path = os.path.join(run_dir, "individuals.csv")

    # -- persistence -----------------------------------------------------
    def _save_checkpoint(self, state):
        tmp = self.ckpt_path + ".tmp.npz"
        np.savez(tmp, population=state["population"], generation=state["generation"],
                 best_ever=state["best_ever"], best_ever_fitness=state["best_ever_fitness"],
                 since_improve=state["since_improve"], solved_streak=state["solved_streak"],
                 evaluations=state["evaluations"], sim_time=state["sim_time"],
                 wall_time=state["wall_time"],
                 rng_state=json.dumps(state["rng"].bit_generator.state))
        os.replace(tmp, self.ckpt_path)

    def _load_checkpoint(self):
        d = np.load(self.ckpt_path)
        rng = np.random.default_rng()
        rng.bit_generator.state = json.loads(str(d["rng_state"]))
        return {"population": d["population"], "generation": int(d["generation"]),
                "best_ever": d["best_ever"], "best_ever_fitness": float(d["best_ever_fitness"]),
                "since_improve": int(d["since_improve"]), "solved_streak": int(d["solved_streak"]),
                "evaluations": int(d["evaluations"]), "sim_time": float(d["sim_time"]),
                "wall_time": float(d["wall_time"]), "rng": rng}

    # -- main loop -------------------------------------------------------
    def run(self, resume=False):
        cfg = self.cfg
        if resume and os.path.exists(self.ckpt_path):
            state = self._load_checkpoint()
            self.log("Resuming from generation %d" % state["generation"])
        else:
            rng = np.random.default_rng(self.seed)
            state = {"population": init_population(rng, cfg, self.genome_length), "generation": 0,
                     "best_ever": None, "best_ever_fitness": -np.inf, "since_improve": 0,
                     "solved_streak": 0, "evaluations": 0, "sim_time": 0.0, "wall_time": 0.0,
                     "rng": rng}
            with open(self.gen_path, "w", newline="") as f:
                csv.writer(f).writerow(GEN_FIELDS)
            with open(self.ind_path, "w", newline="") as f:
                csv.writer(f).writerow(IND_FIELDS)
            with open(os.path.join(self.run_dir, "config.json"), "w") as f:
                json.dump({"seed": self.seed, "genome_length": self.genome_length,
                           "ga": cfg.as_dict()}, f, indent=2)

        stop_reason = "generation limit"
        fitness = np.zeros(len(state["population"]))
        while state["generation"] < cfg.max_generations:
            gen = state["generation"]
            pop = state["population"]
            t0 = time.time()
            trials = self.evaluate(pop, gen)
            wall = time.time() - t0
            fitness = np.array([genome_fitness(t) for t in trials])
            sim = sum(sum(tr["trial_end_s"] for tr in t) for t in trials)
            state["evaluations"] += len(pop)
            state["sim_time"] += sim
            state["wall_time"] += wall

            best_i = int(np.argmax(fitness))
            if fitness[best_i] > state["best_ever_fitness"] + 0.01:
                state["best_ever_fitness"] = float(fitness[best_i])
                state["best_ever"] = pop[best_i].copy()
                state["since_improve"] = 0
            else:
                state["since_improve"] += 1
            best_solved = solved_cleanly(trials[best_i])
            state["solved_streak"] = state["solved_streak"] + 1 if best_solved else 0
            self._write_logs(gen, pop, fitness, trials, state, sim, wall, best_solved)
            np.save(os.path.join(self.run_dir, "best_gen%03d.npy" % gen), pop[best_i])

            state["generation"] = gen + 1
            if state["solved_streak"] >= cfg.solved_generations:
                stop_reason = ("solved (best genome reached the correct zone in both mazes without "
                               "wall contact, %d generations in a row)" % cfg.solved_generations)
            elif state["since_improve"] >= cfg.stagnation:
                stop_reason = "stagnation (%d generations without improvement)" % cfg.stagnation
            else:
                stop_reason = None
            if stop_reason is None:
                state["population"] = next_generation(state["rng"], pop, fitness, cfg)
            self._save_checkpoint(state)
            if stop_reason is not None:
                break
        else:
            stop_reason = "generation limit (%d)" % cfg.max_generations

        self.log("Evolution stopped: %s" % stop_reason)
        champion = self._pick_champion(state, fitness)
        summary = {"stop_reason": stop_reason, "generations": state["generation"],
                   "evaluations": state["evaluations"], "evolution_sim_time_s": state["sim_time"],
                   "evolution_wall_time_s": state["wall_time"],
                   "best_ever_fitness": state["best_ever_fitness"]}
        summary.update(champion)
        with open(os.path.join(self.run_dir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2)
        return summary

    def _pick_champion(self, state, fitness):
        """Re-test the best few genomes (plus the best-ever) and keep the most reliable one."""
        cfg = self.cfg
        pop = state["population"]
        order = np.argsort(fitness)[::-1][:cfg.champion_candidates]
        candidates = [pop[i] for i in order]
        if state["best_ever"] is not None:
            candidates.append(state["best_ever"])
        self.log("Champion validation: %d candidates x %d trials per maze"
                 % (len(candidates), cfg.champion_trials))
        t0 = time.time()
        results = self.evaluate(np.array(candidates), "champion", repeats=cfg.champion_trials)
        scores = [genome_fitness(r) for r in results]
        best = int(np.argmax(scores))
        champ = candidates[best]
        np.save(os.path.join(self.run_dir, "champion.npy"), champ)
        with open(os.path.join(self.run_dir, "champion.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["candidate", "validation_fitness", "successes", "trials"])
            for i, r in enumerate(results):
                w.writerow([i, "%.4f" % scores[i], sum(t["outcome"] == "SUCCESS" for t in r), len(r)])
        n_ok = sum(t["outcome"] == "SUCCESS" for t in results[best])
        self.log("Champion: candidate %d, validation fitness %.3f, %d/%d successes"
                 % (best, scores[best], n_ok, len(results[best])))
        return {"champion_candidate": best, "champion_validation_fitness": scores[best],
                "champion_validation_successes": n_ok,
                "champion_validation_trials": len(results[best]),
                "champion_validation_wall_time_s": time.time() - t0}

    def _write_logs(self, gen, pop, fitness, trials, state, sim, wall, best_solved):
        def count(maze, outcome):
            return sum(1 for t in trials for tr in t if tr["maze"] == maze and tr["outcome"] == outcome)
        q1, med, q3 = np.percentile(fitness, [25, 50, 75])
        row = [gen, "%.4f" % fitness.max(), "%.4f" % fitness.mean(), "%.4f" % fitness.std(),
               "%.4f" % fitness.min(), "%.4f" % q1, "%.4f" % med, "%.4f" % q3,
               "%.4f" % state["best_ever_fitness"], sum(solved(t) for t in trials), int(best_solved),
               count("A", "SUCCESS"), count("B", "SUCCESS"), count("A", "WRONG_TURN"),
               count("B", "WRONG_TURN"), count("A", "TIMEOUT"), count("B", "TIMEOUT"),
               sum(tr["wall_contacts"] for t in trials for tr in t), state["evaluations"],
               "%.1f" % state["sim_time"], "%.1f" % state["wall_time"]]
        with open(self.gen_path, "a", newline="") as f:
            csv.writer(f).writerow(row)
        elite_idx = set(range(self.cfg.elite)) if gen > 0 else set()
        with open(self.ind_path, "a", newline="") as f:
            w = csv.writer(f)
            for i, t in enumerate(trials):
                by = dict((tr["maze"], tr) for tr in t)
                a, b = by.get("A", {}), by.get("B", {})
                w.writerow([gen, i, int(i in elite_idx), "%.4f" % fitness[i],
                            "%.4f" % a.get("score", float("nan")), "%.4f" % b.get("score", float("nan")),
                            a.get("outcome", ""), b.get("outcome", ""),
                            "%.2f" % a.get("time_to_zone_s", float("nan")),
                            "%.2f" % b.get("time_to_zone_s", float("nan")),
                            a.get("wall_contacts", ""), b.get("wall_contacts", ""),
                            "%.1f" % sum(tr["trial_end_s"] for tr in t)])
        self.log("Gen %3d  best %.3f  mean %.3f  std %.3f  solved %2d/%d  A ok %2d  B ok %2d  "
                 "best-ever %.3f  (%.0f s)"
                 % (gen, fitness.max(), fitness.mean(), fitness.std(), sum(solved(t) for t in trials),
                    len(pop), count("A", "SUCCESS"), count("B", "SUCCESS"),
                    state["best_ever_fitness"], wall))

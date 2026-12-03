"""Unit tests for the ER genetic algorithm, fitness function and network (no Webots needed)."""

import os
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "Task2_ER", "controllers", "supervisor_er"))
sys.path.insert(0, os.path.join(ROOT, "Task2_ER", "controllers", "epuck_er"))
import evolution as ev  # noqa: E402
import er_network  # noqa: E402


def trial(outcome, maze="A", t=16.0, stem=1.0, arm=1.0, contacts=0, contact_steps=0, end=16.0):
    return {"maze": maze, "outcome": outcome, "time_to_zone_s": t, "stem_progress": stem,
            "arm_progress_correct": arm, "wall_contacts": contacts,
            "contact_steps": contact_steps, "trial_end_s": end}


class FitnessTests(unittest.TestCase):
    def test_success_beats_wrong_turn_beats_nothing_ordering(self):
        success = ev.trial_score(trial("SUCCESS"))
        wrong = ev.trial_score(trial("WRONG_TURN", arm=0.0))
        stuck = ev.trial_score(trial("TIMEOUT", stem=0.0, arm=0.0, end=60.0))
        self.assertGreater(success, 3.5)
        self.assertLess(wrong, stuck + 0.6)   # a wrong turn is barely better than not moving

    def test_cue_use_beats_always_turning_one_way(self):
        always_left = [dict(trial("SUCCESS"), score=ev.trial_score(trial("SUCCESS"))),
                       dict(trial("WRONG_TURN", maze="B", arm=0.0),
                            score=ev.trial_score(trial("WRONG_TURN", maze="B", arm=0.0)))]
        both = [dict(trial("SUCCESS"), score=ev.trial_score(trial("SUCCESS"))),
                dict(trial("SUCCESS", maze="B"), score=ev.trial_score(trial("SUCCESS", maze="B")))]
        self.assertGreater(ev.genome_fitness(both), ev.genome_fitness(always_left) + 1.5)

    def test_contacts_are_penalised(self):
        clean = ev.trial_score(trial("SUCCESS"))
        scraped = ev.trial_score(trial("SUCCESS", contacts=3, contact_steps=100))
        self.assertLess(scraped, clean - 0.5)

    def test_faster_success_scores_higher(self):
        self.assertGreater(ev.trial_score(trial("SUCCESS", t=15)), ev.trial_score(trial("SUCCESS", t=40)))


class OperatorTests(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(0)
        self.cfg = ev.GAConfig()

    def test_tournament_returns_best_of_drawn(self):
        fitness = [0.0, 5.0, 1.0]
        picks = [ev.tournament_select(self.rng, fitness, 50) for _ in range(20)]
        self.assertTrue(all(p == 1 for p in picks))

    def test_mutation_respects_limits_and_rate(self):
        g = np.full(10000, 4.9)
        m = ev.gaussian_mutation(self.rng, g, rate=0.1, sigma=1.0, limit=5.0)
        self.assertLessEqual(m.max(), 5.0)
        self.assertAlmostEqual(np.mean(m != g), 0.1, delta=0.02)

    def test_uniform_crossover_takes_genes_from_both_parents(self):
        a, b = np.zeros(1000), np.ones(1000)
        c = ev.uniform_crossover(self.rng, a, b)
        self.assertTrue(np.all((c == 0) | (c == 1)))
        self.assertAlmostEqual(c.mean(), 0.5, delta=0.06)

    def test_next_generation_keeps_elites_first_and_size(self):
        pop = self.rng.uniform(-1, 1, (self.cfg.pop_size, 7))
        fit = self.rng.random(self.cfg.pop_size)
        new = ev.next_generation(self.rng, pop, fit, self.cfg)
        self.assertEqual(new.shape, pop.shape)
        for k, i in enumerate(np.argsort(fit)[::-1][:self.cfg.elite]):
            np.testing.assert_array_equal(new[k], pop[i])


class RunTests(unittest.TestCase):
    def test_run_stops_when_solved_and_resumes(self):
        cfg = ev.GAConfig()
        cfg.pop_size, cfg.elite, cfg.max_generations, cfg.solved_generations = 6, 1, 10, 2

        def evaluate(pop, gen, repeats=1):
            out = []
            for g in pop:
                ok = g[0] > 0
                trials = []
                for maze in ("A", "B") * repeats:
                    t = trial("SUCCESS" if ok else "TIMEOUT", maze=maze)
                    t["score"] = ev.trial_score(t)
                    trials.append(t)
                out.append(trials)
            return out

        with tempfile.TemporaryDirectory() as d:
            summary = ev.EvolutionRun(d, 3, evaluate, cfg, seed=0, log=lambda s: None).run()
            self.assertTrue(summary["stop_reason"].startswith("solved"))
            self.assertEqual(summary["generations"], 2)
            self.assertTrue(os.path.exists(os.path.join(d, "champion.npy")))
            with open(os.path.join(d, "generations.csv")) as f:
                self.assertEqual(len(f.readlines()), 1 + 2)


class NetworkTests(unittest.TestCase):
    def test_genome_length_and_bounded_outputs(self):
        self.assertEqual(er_network.GENOME_LENGTH, 91)
        net = er_network.ElmanNet(np.full(er_network.GENOME_LENGTH, 5.0))
        left, right = net.step(np.ones(er_network.N_IN))
        self.assertLessEqual(abs(left), er_network.MAX_WHEEL_SPEED)
        self.assertLessEqual(abs(right), er_network.MAX_WHEEL_SPEED)

    def test_reset_clears_hidden_state(self):
        net = er_network.ElmanNet(np.random.default_rng(1).uniform(-1, 1, er_network.GENOME_LENGTH))
        net.step(np.ones(er_network.N_IN))
        net.reset()
        self.assertTrue(np.all(net.h == 0))

    def test_sensor_scaling(self):
        x = er_network.sensor_inputs([70] * 8, [850, 850, 850])
        self.assertTrue(np.all(x == 0))
        x = er_network.sensor_inputs([2000] * 8, [300, 300, 300])
        self.assertTrue(np.all(x == 1))


if __name__ == "__main__":
    unittest.main()

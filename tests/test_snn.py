"""Unit tests for the LIF spiking network (no Webots needed)."""

import os
import sys
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "Task3_SNN", "controllers", "epuck_snn"))
import snn_model as snn  # noqa: E402

STEM = [67, 125, 250, 67, 67, 250, 125, 67]      # side walls on both sides, nothing ahead
JUNCTION = [400, 150, 67, 67, 67, 67, 150, 400]  # wall ahead, sides open
WHITE, BLACK = [845] * 3, [310] * 3


def drive(net, marker, steps=400):
    """Stem (marker at steps 50-89 if requested), then the junction from step 300."""
    out = []
    for k in range(steps):
        ps = JUNCTION if k >= 300 else STEM
        gs = BLACK if marker and 50 <= k < 90 else WHITE
        out.append(net.step(ps, gs))
    return out


def rate(out, name, a, b):
    return sum(o[2][snn.IDX[name]] for o in out[a:b]) / ((b - a) * 0.032)


class MemoryTests(unittest.TestCase):
    def test_marker_switches_memory_and_it_persists_to_the_junction(self):
        out = drive(snn.LIFNetwork(), marker=True)
        self.assertGreater(rate(out, "MR1", 250, 300), 50)     # 5+ s after the marker
        self.assertLess(rate(out, "ML", 250, 300), 1)

    def test_no_marker_keeps_default_state(self):
        out = drive(snn.LIFNetwork(), marker=False)
        self.assertEqual(rate(out, "MR1", 0, 400), 0)
        self.assertGreater(rate(out, "ML", 250, 300), 20)

    def test_turn_direction_follows_memory(self):
        left = drive(snn.LIFNetwork(), marker=False)[320]
        right = drive(snn.LIFNetwork(), marker=True)[320]
        self.assertLess(left[0], left[1])      # left wheel slower -> turning left
        self.assertGreater(right[0], right[1])

    def test_without_recurrent_synapses_memory_is_lost(self):
        out = drive(snn.LIFNetwork({"w_MM": 0.0}), marker=True)
        self.assertGreater(rate(out, "MR1", 50, 90), 20)        # switched on by the marker...
        self.assertEqual(rate(out, "MR1", 250, 300), 0)         # ...but not retained

    def test_no_turning_in_the_stem(self):
        for marker in (False, True):
            out = drive(snn.LIFNetwork(), marker)
            self.assertEqual(rate(out, "TL", 100, 290) + rate(out, "TR", 100, 290), 0)


class ModelTests(unittest.TestCase):
    def test_state_is_purely_neural(self):
        net = snn.LIFNetwork()
        state = dict((k, v) for k, v in vars(net).items() if isinstance(v, np.ndarray) and v.shape == (snn.N,))
        self.assertEqual(set(state), {"v", "i_fast", "i_slow", "ref", "rate", "bias"})

    def test_deterministic_given_the_same_input(self):
        a = [o[:2] for o in drive(snn.LIFNetwork(), True, 350)]
        b = [o[:2] for o in drive(snn.LIFNetwork(), True, 350)]
        self.assertEqual(a, b)

    def test_wheels_bounded(self):
        net = snn.LIFNetwork({"motor_gain": 10.0})
        for o in drive(net, True, 350):
            self.assertLessEqual(max(abs(o[0]), abs(o[1])), snn.MAX_WHEEL_SPEED)

    def test_reset_returns_to_initial_state(self):
        net = snn.LIFNetwork()
        drive(net, True, 120)
        net.reset()
        self.assertTrue(np.all(net.v == 0) and np.all(net.i_slow == 0) and np.all(net.rate == 0))

    def test_unknown_parameter_rejected(self):
        with self.assertRaises(ValueError):
            snn.LIFNetwork({"turn_direction": 1})


if __name__ == "__main__":
    unittest.main()

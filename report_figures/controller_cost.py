"""
controller_cost.py -- runtime cost of one 32 ms control step for each controller.

Feeds the same recorded sensor stream (the SNN's closed-loop logs, Maze A and B)
to the BBR arbitration, the evolved ER network and the LIF network, outside
Webots, and times the decision step only (no sensor or motor I/O).

    python report_figures/controller_cost.py      -> report_figures/controller_cost.json
"""

import csv
import json
import os
import sys
import time
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
LOGS = os.path.join(ROOT, "Task3_SNN", "controllers", "supervisor_snn", "results", "logs")


class _Device:
    def __getattr__(self, name):
        return lambda *a, **k: None


class _Robot:
    def getDevice(self, name):
        return _Device()


sys.modules["controller"] = types.SimpleNamespace(Robot=_Robot)     # stub: no Webots needed
for sub in (("Task1_BBR", "epuck_bbr"), ("Task2_ER", "epuck_er"), ("Task3_SNN", "epuck_snn")):
    sys.path.insert(0, os.path.join(ROOT, sub[0], "controllers", sub[1]))
import epuck_bbr  # noqa: E402
import er_network  # noqa: E402
import snn_model  # noqa: E402


def stream():
    out = []
    for m in "AB":
        with open(os.path.join(LOGS, "closed_%s.csv" % m), newline="") as f:
            for r in csv.DictReader(f):
                out.append(([float(r["ps%d" % i]) for i in range(8)], [float(r["gs%d" % i]) for i in range(3)]))
    return out


def per_step_us(fn, data, repeats=3):
    best = float("inf")
    for _ in range(repeats):
        t0 = time.perf_counter()
        for ps, gs in data:
            fn(ps, gs)
        best = min(best, (time.perf_counter() - t0) / len(data))
    return best * 1e6


def main():
    data = stream()
    bbr = epuck_bbr.BBRController(_Robot())
    genome = np.load(os.path.join(ROOT, "Task2_ER", "controllers", "supervisor_er", "best_genome.npy"))
    er = er_network.ElmanNet(genome)
    snn = snn_model.LIFNetwork()
    res = {
        "steps_timed": len(data),
        "BBR_us_per_step": per_step_us(lambda ps, gs: bbr.arbitrate(ps, gs), data),
        "ER_us_per_step": per_step_us(lambda ps, gs: er.step(er_network.sensor_inputs(ps, gs)), data),
        "SNN_us_per_step": per_step_us(lambda ps, gs: snn.step(ps, gs), data),
        "control_period_us": 32000,
        "ER_parameters": int(genome.size),
        "SNN_neuron_updates_per_step": snn_model.N * int(snn.p["substeps"]),
    }
    for k in ("BBR", "ER", "SNN"):
        res[k + "_percent_of_period"] = 100 * res[k + "_us_per_step"] / 32000
    with open(os.path.join(HERE, "controller_cost.json"), "w") as f:
        json.dump(res, f, indent=2)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()

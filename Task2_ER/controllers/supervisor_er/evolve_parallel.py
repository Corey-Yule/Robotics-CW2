"""
evolve_parallel.py -- run the ER evolution with several Webots instances in parallel.

The GA (evolution.py) is exactly the one used by the in-Webots serial mode;
only the evaluation is spread over N headless Webots workers, each running
worlds/e-puck_Robotics_TMaze_ER.wbt with supervisor_er in worker mode.
Genomes are exchanged through job/result files in runs/<name>/jobs/.

Usage (from any folder; Python with numpy):
    python evolve_parallel.py --workers 8 --run run1 --seed 1
    python evolve_parallel.py --run run1 --resume          # continue after an interruption
Webots is found via --webots, the WEBOTS_HOME environment variable, or the
standard install location for the operating system.

At the end the champion genome is copied to best_genome.npy, which the
ER world evaluates and demos.

Only numpy and the standard library are used.
"""

import argparse
import glob
import json
import os
import platform
import shutil
import subprocess
import sys
import time


HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "epuck_er"))
import er_network  # noqa: E402
import evolution as ev  # noqa: E402

WORLD = os.path.normpath(os.path.join(HERE, "..", "..", "worlds", "e-puck_Robotics_TMaze_ER.wbt"))


def find_webots(arg):
    candidates = []
    if arg:
        candidates.append(arg)
    home = os.environ.get("WEBOTS_HOME")
    system = platform.system()
    if home:
        candidates += [os.path.join(home, "msys64", "mingw64", "bin", "webots.exe"),
                       os.path.join(home, "webots"), os.path.join(home, "Contents", "MacOS", "webots")]
    if system == "Windows":
        candidates.append(r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe")
    elif system == "Darwin":
        candidates.append("/Applications/Webots.app/Contents/MacOS/webots")
    else:
        candidates += ["/usr/local/webots/webots", "/usr/bin/webots", "/snap/bin/webots"]
    found = shutil.which("webots")
    if found:
        candidates.append(found)
    for c in candidates:
        if c and os.path.isfile(c):
            return c
    sys.exit("Webots not found: pass --webots <path to the webots executable> or set WEBOTS_HOME")


def kill_tree(proc):
    """Stop a Webots worker and its controller processes."""
    if proc.poll() is not None:
        return
    if platform.system() == "Windows":
        subprocess.run(["taskkill", "/T", "/F", "/PID", str(proc.pid)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    else:
        proc.kill()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass


class ParallelEvaluator:
    """Spreads genome evaluations over N headless Webots instances (worker mode).

    A worker that dies (e.g. out of memory) is restarted and the jobs it had
    claimed are put back in the queue, so a long run survives crashes.
    """

    MAX_RESTARTS = 20
    HEARTBEAT_TIMEOUT = 120.0   # s without a heartbeat (or since start) -> worker is dead

    def __init__(self, webots, n_workers, run_dir, base_port, stall_time):
        self.webots, self.base_port, self.stall_time = webots, base_port, stall_time
        self.job_dir = os.path.join(run_dir, "jobs")
        if os.path.isdir(self.job_dir):
            shutil.rmtree(self.job_dir)
        os.makedirs(self.job_dir)
        self.log_dir = os.path.join(run_dir, "worker_logs")
        os.makedirs(self.log_dir, exist_ok=True)
        self.procs = [None] * n_workers
        self.started = [0.0] * n_workers
        self.restarts = 0
        for k in range(n_workers):
            self._start(k)

    def _start(self, k):
        env = dict(os.environ, ER_MODE="worker", ER_JOB_DIR=self.job_dir, ER_WORKER_ID=str(k))
        log = open(os.path.join(self.log_dir, "worker_%d.log" % k), "a")
        cmd = [self.webots, "--batch", "--mode=fast", "--no-rendering", "--minimize", "--stdout",
               "--stderr", "--port=%d" % (self.base_port + k), WORLD]
        hb = os.path.join(self.job_dir, "heartbeat_%d" % k)
        if os.path.exists(hb):
            os.remove(hb)
        self.started[k] = time.time()
        extra = {}
        if platform.system() == "Windows":        # keep the computer responsive
            extra["creationflags"] = subprocess.BELOW_NORMAL_PRIORITY_CLASS
        else:
            extra["preexec_fn"] = lambda: os.nice(10)
        self.procs[k] = (subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, **extra),
                         log)

    def _alive(self, k):
        """Process running AND its supervisor controller still sending heartbeats."""
        proc = self.procs[k][0]
        if proc.poll() is not None:
            return False, "process exited"
        hb = os.path.join(self.job_dir, "heartbeat_%d" % k)
        last = os.path.getmtime(hb) if os.path.exists(hb) else self.started[k]
        if time.time() - last > self.HEARTBEAT_TIMEOUT:
            return False, "no heartbeat for %.0f s" % (time.time() - last)
        return True, ""

    def _check_workers(self):
        for k, (proc, log) in enumerate(self.procs):
            alive, why = self._alive(k)
            if alive:
                continue
            kill_tree(proc)
            for claim in glob.glob(os.path.join(self.job_dir, "*.claim")):
                try:
                    with open(claim) as f:
                        owner = f.read().strip()
                    if owner == str(k):
                        os.remove(claim)          # its job file is still queued -> re-claimable
                except OSError:
                    pass
            log.close()
            self.restarts += 1
            if self.restarts > self.MAX_RESTARTS:
                sys.exit("Webots workers keep exiting - see worker_logs/ (too many workers for the RAM?)")
            print("Worker %d %s; restarting it (restart %d)" % (k, why, self.restarts), flush=True)
            self._start(k)

    def __call__(self, population, generation, repeats=1):
        keys = []
        for i, genome in enumerate(population):
            key = "g%s_i%03d" % (generation, i)
            keys.append(key)
            tmp = os.path.join(self.job_dir, key + ".tmp")
            with open(tmp, "w") as f:
                json.dump({"key": key, "genome": [float(v) for v in genome], "repeats": repeats,
                           "stall_time": self.stall_time}, f)
            os.replace(tmp, os.path.join(self.job_dir, key + ".job"))
        results = {}
        last_check = 0.0
        while len(results) < len(keys):
            for key in keys:
                path = os.path.join(self.job_dir, key + ".result")
                if key not in results and os.path.exists(path):
                    with open(path) as f:
                        results[key] = json.load(f)["trials"]
                    os.remove(path)
            if time.time() - last_check > 2.0:
                self._check_workers()
                last_check = time.time()
            time.sleep(0.05)
        return [results[k] for k in keys]

    def close(self):
        open(os.path.join(self.job_dir, "STOP"), "w").close()
        deadline = time.time() + 20
        for proc, log in self.procs:
            try:
                proc.wait(timeout=max(0.1, deadline - time.time()))
            except subprocess.TimeoutExpired:
                pass
            kill_tree(proc)
            log.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=4,
                    help="parallel Webots instances (each needs ~0.8 GB RAM)")
    ap.add_argument("--run", default="parallel")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--generations", type=int, default=None, help="override the generation limit")
    ap.add_argument("--pop", type=int, default=None, help="override the population size")
    ap.add_argument("--webots", default=None)
    ap.add_argument("--port", type=int, default=1250, help="first TCP port for the workers")
    args = ap.parse_args()

    cfg = ev.GAConfig()
    if args.generations:
        cfg.max_generations = args.generations
    if args.pop:
        cfg.pop_size = args.pop
    run_dir = os.path.join(HERE, "runs", args.run)
    webots = find_webots(args.webots)
    print("Webots:", webots, "| workers:", args.workers, "| run:", run_dir, flush=True)

    evaluator = ParallelEvaluator(webots, args.workers, run_dir, args.port, cfg.stall_time)
    try:
        run = ev.EvolutionRun(run_dir, er_network.GENOME_LENGTH, evaluator, cfg, seed=args.seed,
                              log=lambda s: print(s, flush=True))
        summary = run.run(resume=args.resume)
    finally:
        evaluator.close()
    with open(os.path.join(run_dir, "summary.json")) as f:
        summary = json.load(f)
    summary["workers"] = args.workers
    with open(os.path.join(run_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    shutil.copyfile(os.path.join(run_dir, "champion.npy"), os.path.join(HERE, "best_genome.npy"))
    print("Champion copied to best_genome.npy", flush=True)
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()

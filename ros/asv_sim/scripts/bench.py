#!/usr/bin/env python3
"""Finds how many runs this PC can do at the same time, and how fast.

  python3 bench.py --jobs 1 4 8 16 24 --speed 1 2

Look for the largest "total" that still says kept up. The results of these runs are thrown away.
"""
import argparse
import tempfile
import threading

import run_one
import settings as cfg

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--jobs", type=int, nargs="+", default=[1, 2, 4])
parser.add_argument("--speed", type=float, nargs="+", default=[1.0])
parser.add_argument("--wall-s", type=float, default=20.0, help="how long each measurement lasts")
args = parser.parse_args()

print("jobs  speed  total(x real time)  slowest pwm_hz  kept up")
for speed in args.speed:
    for jobs in args.jobs:
        settings = cfg.load(["real.yaml"], [f"run.speed={speed}", "run.arm_at_s=5",
                                                    f"run.duration_s={args.wall_s * speed}"])
        results = [None] * jobs
        with tempfile.TemporaryDirectory() as folder:
            def one(slot):
                results[slot] = run_one.run(settings, f"{folder}/{slot}", slot)
            threads = [threading.Thread(target=one, args=(slot,)) for slot in range(jobs)]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
        good = [r for r in results if r["ok"]]
        if len(good) < jobs:
            print(f"{jobs:4d}  {speed:5.1f}  {jobs - len(good)} did not run: {next(r['error'] for r in results if not r['ok'])}")
            continue
        total, pwm = sum(r["times_real_time"] for r in good), min(r["pwm_hz"] for r in good)
        print(f"{jobs:4d}  {speed:5.1f}  {total:18.1f}  {pwm:14.1f}  {'yes' if all(r['kept_up'] for r in good) else 'NO'}", flush=True)

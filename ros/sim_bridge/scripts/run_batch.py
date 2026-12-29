#!/usr/bin/env python3
"""Runs every condition of a plan with every seed, several at a time.

  python3 run_batch.py --plan ../config/plan_example.yaml --out results/first --jobs 8

Runs that already finished are skipped, so the same command continues after an interruption.
To see how far it is, type `ros2 run sim_bridge progress.py` in any other terminal.
"""
import argparse
import json
import pathlib
import queue
import sys
import threading
import time

import yaml

import progress
import run_one
import settings as cfg

MAX_JOBS = 33       # three ROS_DOMAIN_IDs each, and Linux has 101 that are safe to use


def finished(out):
    path = out / "run.json"
    if not path.exists():
        return False
    result = json.loads(path.read_text())
    return result["ok"] and result["kept_up"] and "tries" in result     # without "tries" it is from before 12/29, when nobody checked the links


def same_settings(settings, out):
    return yaml.safe_load((out / "settings.yaml").read_text()) == yaml.safe_load(yaml.safe_dump(settings))


def seeds_of(plan):
    seeds = plan["seeds"]       # a list, or {from: 1, to: 50}
    return range(seeds["from"], seeds["to"] + 1) if isinstance(seeds, dict) else seeds


def jobs_of(plan, out):
    for name, condition in plan["conditions"].items():
        condition = condition or {}
        for seed in seeds_of(condition if "seeds" in condition else plan):
            settings = cfg.load(plan.get("config", []) + condition.get("config", []))
            for change in (plan.get("set") or {}, condition.get("set") or {}, {"run": {"seed": seed}}):
                settings = cfg.merge(settings, change)
            yield name, seed, settings, out / name / f"seed_{seed:04d}"


def share_done(settings, out):
    """How much of a run is over, from the time in the last line that its recorder wrote."""
    try:
        with open(out / "boat1.csv", "rb") as file:
            file.seek(max(0, out.joinpath("boat1.csv").stat().st_size - 1000))
            t = float(file.read().decode().splitlines()[-2].split(",")[0])
        return t / (settings["run"]["arm_at_s"] + settings["run"]["duration_s"])
    except (OSError, ValueError, IndexError):
        return 0.0


def cost(settings):
    """Seconds that a run takes when the PC keeps up. Only used to guess the time left."""
    return (settings["run"]["arm_at_s"] + settings["run"]["duration_s"]) / settings["run"]["speed"] + 15


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--plan", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--jobs", type=int, default=4, help="how many at the same time; see bench.py")
    parser.add_argument("--dry-run", action="store_true", help="only show what would run")
    args = parser.parse_args()
    if not 1 <= args.jobs <= MAX_JOBS:
        parser.error(f"--jobs must be 1 to {MAX_JOBS}")

    out = pathlib.Path(args.out).resolve()
    plan = yaml.safe_load(pathlib.Path(args.plan).read_text())
    every = list(jobs_of(plan, out))
    todo = [job for job in every if not finished(job[3])]
    if any(finished(job[3]) and not same_settings(job[2], job[3]) for job in every):
        sys.exit(f"{out} already holds runs with other settings, and the two would get mixed. Give another --out")
    print(f"{len(every)} runs in the plan, {len(every) - len(todo)} already done, {len(todo)} to go")
    if args.dry_run or not todo:
        return
    run_one.check_build()
    out.mkdir(parents=True, exist_ok=True)
    (out / "plan.yaml").write_text(pathlib.Path(args.plan).read_text())

    waiting, lock, active = queue.Queue(), threading.Lock(), {}
    for job in todo:
        waiting.put(job)
    begin, skipped = time.time(), len(every) - len(todo)
    count = {"done": 0, "again": 0, "failed": 0, "broken": 0, "cost": 0.0}
    whole = sum(cost(settings) for _, _, settings, _ in todo)

    def report(finished_all=False):
        with lock:
            jobs = [{"slot": slot, "name": f"{name} seed {seed}", "share": share_done(settings, folder)}
                    for slot, (name, seed, settings, folder) in sorted(active.items())]
            spent = count["cost"] + sum(job["share"] * cost(active[job["slot"]][2]) for job in jobs)
            left_s = (time.time() - begin) * (whole / spent - 1) if spent > 0.02 * whole or spent > 60 else None
            progress.write({"out": str(out), "total": len(every), "done": skipped + count["done"],
                            "left_s": left_s, "failed": count["failed"], "began_at": begin, "finished": finished_all, "jobs": jobs})

    def worker(slot):
        time.sleep(slot * 0.5)      # starting everything in the same instant only makes them all slow
        while True:
            if run_one.CANCEL.is_set():
                return
            try:
                job = waiting.get_nowait()
            except queue.Empty:
                return
            name, seed, settings, folder = job
            for old in folder.glob("boat*.csv"):        # or the bar would start where the last try ended
                old.unlink()
            with lock:
                active[slot] = job
            result = run_one.run(settings, folder, slot)
            with lock:
                del active[slot]
                if run_one.CANCEL.is_set():
                    return
                good = result["ok"] and result["kept_up"]
                count["done"] += 1
                count["cost"] += cost(settings)
                count["failed"] += not good
                count["broken"] += not result["ok"]
                again = f" (try {result['tries']}; before that: {'; '.join(result['earlier_tries'])})" if result["earlier_tries"] and result["ok"] else ""
                count["again"] += bool(again)
                state = "ok" + again if good else "PC TOO SLOW" if result["ok"] else "FAILED " + result["error"]
                if count["done"] == count["broken"] >= 3 and not run_one.CANCEL.is_set():
                    run_one.CANCEL.set()
                    print("the first three runs all failed, so the rest would too; stopping")
                print(f"[{skipped + count['done']}/{len(every)}] {name} seed {seed}: {state}", flush=True)

    try:
        run_one.run_threads([threading.Thread(target=worker, args=(slot,)) for slot in range(args.jobs)], report)
    finally:
        report(finished_all=True)
    if run_one.CANCEL.is_set():
        print("the same command continues from here")
        return
    print(f"{len(every) - count['failed']} of {len(every)} good; {count['again']} of them needed more than one try")
    if count["failed"]:
        sys.exit(f"{count['failed']} failed; the same command tries only those again")
    print("next: python3 summarize.py", args.out)


if __name__ == "__main__":
    main()

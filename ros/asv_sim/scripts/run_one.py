#!/usr/bin/env python3
"""Runs one simulation: Gazebo once, and the boats' own nodes three times.

  python3 run_one.py --out results/test
  python3 run_one.py --out results/drift --config real.yaml --set gps.own_drift_m=2.0
  python3 run_one.py --out results/look --gui
"""
import argparse
import json
import os
import pathlib
import signal
import subprocess
import threading
import time

import yaml

import settings as cfg

START_TIMEOUT_S = 90
KEPT_UP_HZ = 48.0       # engineer answers every IMU message, 50 a second. Fewer means the PC was too slow.

CANCEL = threading.Event()      # set when the person presses Ctrl-C: every run ends and cleans up after itself


def stop(process, first=signal.SIGINT, patience_s=10):
    """Asks the whole process group to end, then insists."""
    if process is None:
        return
    for sig, wait_s in ((first, patience_s), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(wait_s)
            break
        except subprocess.TimeoutExpired:
            continue
    try:
        os.killpg(process.pid, signal.SIGKILL)      # now and then a node hangs inside the ROS middleware while it closes
    except ProcessLookupError:
        pass


def run(settings, out, slot=0, gui=False):
    """slot: which of the parallel runs this is. It decides the ROS_DOMAIN_IDs and the Gazebo partition,
    so that runs going on at the same time never hear each other."""
    out = pathlib.Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    for old in [*out.glob("ready_*"), *out.glob("timing_*"), *out.glob("run.json")]:
        old.unlink()
    (out / "settings.yaml").write_text(yaml.safe_dump(settings, allow_unicode=True, sort_keys=False))
    (out / "world.sdf").write_text(cfg.world(settings))

    env = dict(os.environ, GZ_PARTITION=f"asv_{os.getpid()}_{slot}", GZ_IP="127.0.0.1",
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=str(out / "ros_log"))
    log = open(out / "log.txt", "w")
    gazebo, boats = None, []
    begin = time.time()
    try:
        gazebo = subprocess.Popen(["gz", "sim", "-v", "1"] + ([] if gui else ["-s"]) + [str(out / "world.sdf")],
                                  env=env, stdout=log, stderr=log, start_new_session=True)
        for i, name in enumerate(cfg.BOATS):
            params = out / f"params_{name}.yaml"
            params.write_text(yaml.safe_dump(cfg.ros_params(settings, name)))
            boat_env = dict(env, BOAT_ID=str(i + 1), ROS_DOMAIN_ID=str(1 + slot * 3 + i))
            boats.append(subprocess.Popen(
                ["ros2", "launch", "asv_sim", "sim_boat.launch.xml", f"params:={params}", f"out_dir:={out}"],
                env=boat_env, stdout=log, stderr=log, start_new_session=True))

        # Gazebo starts paused. Time begins only when every node of every boat is up.
        while len(list(out.glob("ready_*"))) < len(boats):
            if CANCEL.is_set():
                raise RuntimeError("cancelled")
            if time.time() - begin > START_TIMEOUT_S or gazebo.poll() is not None:
                raise RuntimeError("the nodes did not all start; see log.txt")
            time.sleep(0.2)
        time.sleep(1.0)
        ready = time.time()
        subprocess.run(["gz", "service", "-s", "/world/pond/control", "--reqtype", "gz.msgs.WorldControl",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", "pause: false"],
                       env=env, check=True, stdout=log, stderr=log)

        simulated = settings["run"]["arm_at_s"] + settings["run"]["duration_s"]
        limit = ready + 60 + 20 * simulated / settings["run"]["speed"]
        while any(b.poll() is None for b in boats):     # each launch ends by itself when its recorder is done
            if CANCEL.is_set():
                raise RuntimeError("cancelled")
            if time.time() > limit or gazebo.poll() is not None:
                raise RuntimeError("the simulation stopped or was far too slow; see log.txt")
            time.sleep(0.2)
        wall = time.time() - ready
        timing = [json.loads(p.read_text()) for p in sorted(out.glob("timing_*"))]
        slowest = min(t["pwm_hz"] for t in timing)
        result = {"ok": True, "startup_s": round(ready - begin, 1), "wall_s": round(wall, 1),
                  "times_real_time": round(simulated / wall, 2),
                  "pwm_hz": round(slowest, 1),      # 50 when nothing was dropped
                  "desired_hz": round(min(t["desired_hz"] for t in timing), 1),
                  "estimate_hz": round(min(t["estimate_hz"] for t in timing), 1),
                  "estimate_age_ms": round(max(t["estimate_age_ms"] for t in timing)),
                  "kept_up": slowest >= KEPT_UP_HZ}
    except RuntimeError as error:
        result = {"ok": False, "error": str(error)}
    finally:
        for b in boats:
            stop(b)
        stop(gazebo)
        log.close()
    (out / "run.json").write_text(json.dumps(result, indent=1))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--config", nargs="*", default=[], help="files that overwrite default.yaml, in order")
    parser.add_argument("--set", nargs="*", default=[], dest="sets", help="single values, e.g. run.seed=3")
    parser.add_argument("--slot", type=int, default=0)
    parser.add_argument("--gui", action="store_true", help="show the Gazebo window")
    args = parser.parse_args()
    print(json.dumps(run(cfg.load(args.config, args.sets), args.out, args.slot, args.gui)))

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


def ask_to_stop(*_):
    raise KeyboardInterrupt


def run_threads(workers, meanwhile=lambda: None):
    """Waits for the workers. Ctrl-C and `kill` both end every run cleanly, also when started in the background."""
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, ask_to_stop)
    for w in workers:
        w.start()
    try:
        while any(w.is_alive() for w in workers):
            meanwhile()
            time.sleep(1.0)
    except KeyboardInterrupt:
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
        print("stopping Gazebo and the nodes, about 10 s")
        CANCEL.set()
        for w in workers:
            w.join()


def check_build():
    """Settings that an old sim_bridge does not know would be ignored without a word, so refuse to start with one."""
    from ament_index_python.packages import get_package_prefix
    package = pathlib.Path(__file__).resolve().parent.parent
    built = pathlib.Path(get_package_prefix("sim_bridge"), "lib", "sim_bridge", "sim_bridge").stat().st_mtime
    if any(p.stat().st_mtime > built for p in [*package.glob("src/*.cpp"), *package.glob("include/**/*.hpp")]):
        raise SystemExit("the C++ code is newer than what was built; in the workspace, run:\n"
                         "  colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash")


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


def unpause(env):
    """`gz service` ends with success even when nobody answered, so read what it printed."""
    for _ in range(5):
        answer = subprocess.run(["gz", "service", "-s", "/world/pond/control", "--reqtype", "gz.msgs.WorldControl",
                                 "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", "pause: false"],
                                env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT).stdout
        if "data: true" in answer:
            return
    raise RuntimeError(f"Gazebo did not start its clock when asked: {answer.strip()}")


def last_error(out):
    lines = [line.strip() for line in (out / "log.txt").read_text(errors="replace").splitlines() if "error" in line.lower()]
    return lines[-1].split(", searching: [")[0] if lines else "nothing in the log says why"      # ROS adds a very long list


def run(settings, out, slot=0, gui=False):
    """slot: which of the parallel runs this is. It decides the ROS_DOMAIN_IDs and the Gazebo partition,
    so that runs going on at the same time never hear each other."""
    out = pathlib.Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    for old in [*out.glob("ready_*"), *out.glob("timing_*"), *out.glob("run.json")]:
        old.unlink()
    (out / "settings.yaml").write_text(yaml.safe_dump(settings, allow_unicode=True, sort_keys=False))
    (out / "world.sdf").write_text(cfg.world(settings))

    env = dict(os.environ, GZ_PARTITION=f"sim_bridge_{os.getpid()}_{slot}", GZ_IP="127.0.0.1",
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
                ["ros2", "launch", "sim_bridge", "sim_boat.launch.xml", f"params:={params}", f"out_dir:={out}"],
                env=boat_env, stdout=log, stderr=log, start_new_session=True))

        # Gazebo starts paused. Time begins only when every node of every boat is up.
        while len(list(out.glob("ready_*"))) < len(boats):
            if CANCEL.is_set():
                raise RuntimeError("cancelled")
            if gazebo.poll() is not None or any(b.poll() is not None for b in boats):
                raise RuntimeError(f"{'Gazebo' if gazebo.poll() is not None else 'a boat'} ended before it was ready: {last_error(out)}")
            if time.time() - begin > START_TIMEOUT_S:
                raise RuntimeError(f"not every node started within {START_TIMEOUT_S} s: {last_error(out)}")
            time.sleep(0.2)
        time.sleep(1.0)
        ready = time.time()
        unpause(env)

        simulated = settings["run"]["arm_at_s"] + settings["run"]["duration_s"]
        limit = ready + 60 + 20 * simulated / settings["run"]["speed"]
        while any(b.poll() is None for b in boats):     # each launch ends by itself when its recorder is done
            if CANCEL.is_set():
                raise RuntimeError("cancelled")
            if time.time() > limit or gazebo.poll() is not None:
                raise RuntimeError(f"the simulation stopped or was far too slow: {last_error(out)}")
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
    check_build()
    print(json.dumps(run(cfg.load(args.config, args.sets), args.out, args.slot, args.gui)))

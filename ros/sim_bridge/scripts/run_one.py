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
import shutil
import signal
import subprocess
import threading
import time

import yaml

import motors
import settings as cfg
import settled

START_TIMEOUT_S = 90
LINK_TIMEOUT_S = 60     # from the moment the clock starts until every link has shown that it works
STALL_S = 60
TRIES = 3
KEPT_UP_HZ = 48.0       # engineer answers every IMU message, 50 a second. Fewer means the PC was too slow.

STARTING = threading.Semaphore(max(1, os.cpu_count() // 8))     # starting a run is heavy, and links break when too many start at once
CANCEL = threading.Event()      # set when the person presses Ctrl-C: every run ends and cleans up after itself


class BrokenLink(RuntimeError):
    """The run is worthless, but the same run will probably work if it is started again."""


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
    # A build only touches the programs whose source changed, so the newest one tells when that was.
    built = max(pathlib.Path(get_package_prefix("sim_bridge"), "lib", "sim_bridge", name).stat().st_mtime for name in ("sim_bridge", "sim_recorder"))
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


def wait_for_links(out, boats, speed):
    """Each sim_bridge tests its motors and LoRa in the first seconds (link_check.hpp) and writes links_N."""
    end = time.time() + LINK_TIMEOUT_S / min(speed, 1.0)
    while True:
        check_links(out)
        if CANCEL.is_set():
            raise RuntimeError("cancelled")
        silent = [i for i in range(1, len(boats) + 1) if not (out / f"links_{i}").exists() or not (out / f"recording_{i}").exists()]
        if not silent:
            return
        if time.time() > end:
            i = silent[0]
            raise BrokenLink(f"boat{i}: " + ("its recorder gets no position from Gazebo" if (out / f"links_{i}").exists()
                                             else "no position arrives from Gazebo" if not (out / f"recording_{i}").exists()
                                             else "sim_bridge did not finish its link check"))
        time.sleep(0.2)


def check_links(out):
    problems = [text for path in sorted(out.glob("links_?")) if (text := path.read_text()) != "ok"]
    if problems:
        raise BrokenLink("; ".join(problems))


def last_error(out):
    lines = [line.strip() for line in (out / "log.txt").read_text(errors="replace").splitlines() if "error" in line.lower()]
    return lines[-1].split(", searching: [")[0] if lines else "nothing in the log says why"      # ROS adds a very long list


def run(settings, out, slot=0, gui=False):
    """One finished run. If a link to Gazebo breaks, it starts the very same run again, with the same seed and settings,
    so a bad start never changes which boats were drawn. run.json says how many tries it took, and why."""
    out = pathlib.Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "run.json").unlink(missing_ok=True)
    for old in out.glob("failed_try_*"):
        shutil.rmtree(old)
    failed = []
    while True:
        try:
            result = {"ok": True, **attempt(settings, out, slot, gui)}
        except BrokenLink as error:
            failed.append(str(error))
            keep = out / f"failed_try_{len(failed)}"        # to be able to look at it later
            shutil.rmtree(keep, ignore_errors=True)
            keep.mkdir()
            for path in [*out.glob("boat*.csv"), *out.glob("links_*"), out / "log.txt"]:
                shutil.copy(path, keep)
            if len(failed) < TRIES and not CANCEL.is_set():
                continue
            result = {"ok": False, "error": f"{failed[-1]} (tried {len(failed)} times)"}
        except RuntimeError as error:
            result = {"ok": False, "error": str(error)}
        break
    result |= {"tries": len(failed) + result["ok"], "earlier_tries": failed[:TRIES - 1] if not result["ok"] else failed, "commit": cfg.commit()}
    (out / "run.json").write_text(json.dumps(result, indent=1))
    return result


def attempt(settings, out, slot, gui):
    """slot: which of the parallel runs this is. It decides the ROS_DOMAIN_IDs, the Gazebo partition and its ports,
    so that runs going on at the same time never hear each other."""
    for old in [p for name in ("ready_*", "timing_*", "links_*", "recording_*", "stop_at*", "boat*.csv") for p in out.glob(name)]:
        old.unlink()
    (out / "settings.yaml").write_text(yaml.safe_dump(settings, allow_unicode=True, sort_keys=False))
    (out / "world.sdf").write_text(cfg.world(settings))

    domain = 1 + slot * 3
    # Gazebo announces every connection once, in a UDP packet. If all runs share the usual port, each program also gets
    # the packets of every other run, some are thrown away, and that connection is then missing for good.
    port = 7400 + 250 * domain + 200        # inside the ports that belong to our ROS domain, above those that ROS uses
    env = dict(os.environ, GZ_PARTITION=f"sim_bridge_{os.getpid()}_{slot}", GZ_IP="127.0.0.1",
               GZ_DISCOVERY_MSG_PORT=str(port), GZ_DISCOVERY_SRV_PORT=str(port + 1),
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=str(out / "ros_log"))
    while not STARTING.acquire(timeout=0.5):
        if CANCEL.is_set():
            raise RuntimeError("cancelled")
    starting = True
    log = open(out / "log.txt", "w")
    gazebo, boats = None, []
    begin = time.time()
    try:
        gazebo = subprocess.Popen(["gz", "sim", "-v", "1"] + ([] if gui else ["-s"]) + [str(out / "world.sdf")],
                                  env=env, stdout=log, stderr=log, start_new_session=True)
        for i, name in enumerate(cfg.BOATS):
            params = out / f"params_{name}.yaml"
            params.write_text(yaml.safe_dump(cfg.ros_params(settings, name)))
            boat_env = dict(env, BOAT_ID=str(i + 1), ROS_DOMAIN_ID=str(domain + i))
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
                raise BrokenLink(f"not every node started within {START_TIMEOUT_S} s: {last_error(out)}")
            time.sleep(0.2)
        time.sleep(1.0)
        ready = time.time()
        unpause(env)
        STARTING.release()
        starting = False
        wait_for_links(out, boats, settings["run"]["speed"])

        arm, limit = settings["run"]["arm_at_s"], settings["run"]["duration_s"]
        watch = settled.Watch([out / f"{name}.csv" for name in cfg.BOATS], arm) if settings["run"].get("until_settled") else None
        end_s, next_look = limit, 0.0       # seconds of autonomy

        grown = {name: (0, time.time()) for name in cfg.BOATS}      # size of its recording, and when that last changed
        while any(b.poll() is None for b in boats):     # each launch ends by itself when its recorder is done
            if CANCEL.is_set():
                raise RuntimeError("cancelled")
            if gazebo.poll() is not None:
                raise RuntimeError(f"Gazebo ended in the middle: {last_error(out)}")
            check_links(out)
            for name, boat in zip(cfg.BOATS, boats):
                size = (out / f"{name}.csv").stat().st_size
                if size != grown[name][0] or boat.poll() is not None:
                    grown[name] = (size, time.time())
                elif time.time() - grown[name][1] > STALL_S:
                    raise BrokenLink(f"{name}: its recording stopped in the middle")
            if watch and watch.settled_at_s is None and time.time() > next_look:
                next_look = time.time() + 2.0
                if watch.look() is not None:        # a little later than now, so that all three recorders end together
                    end_s = min(limit, max(watch.t) - arm + 15.0 * max(1.0, settings["run"]["speed"]))
                    (out / "stop_at.tmp").write_text(f"{arm + end_s}\n")
                    (out / "stop_at.tmp").rename(out / "stop_at")
            time.sleep(0.2)
        wall = time.time() - ready
        dead = [f"{name}: {problem}" for name in cfg.BOATS for problem in motors.dead(out / f"{name}.csv", settings)]
        if dead:
            raise BrokenLink("; ".join(dead))

        simulated = arm + end_s
        lora = settings["lora"]
        expected_hz = (2 + bool(lora["ground_station"])) * (1.0 - lora["loss"]) / lora["period_s"]      # swarm_captain answers every packet
        timing = [json.loads(p.read_text()) for p in sorted(out.glob("timing_*"))]
        slowest, desired = min(t["pwm_hz"] for t in timing), min(t["desired_hz"] for t in timing)
        ending = {"settled": watch.settled_at_s is not None, "settled_at_s": watch.settled_at_s} if watch else {}
        return {**ending, "end_s": round(end_s, 1), "startup_s": round(ready - begin, 1), "wall_s": round(wall, 1),
                "times_real_time": round(simulated / wall, 2),
                "pwm_hz": round(slowest, 1),      # 50 when nothing was dropped
                "desired_hz": round(desired, 1),
                "estimate_hz": round(min(t["estimate_hz"] for t in timing), 1),
                "estimate_age_ms": round(max(t["estimate_age_ms"] for t in timing)),
                "kept_up": slowest >= KEPT_UP_HZ and desired >= 0.9 * expected_hz}
    finally:
        if starting:
            STARTING.release()
        for b in boats:
            stop(b)
        stop(gazebo)
        log.close()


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

"""Reads config/default.yaml, applies the changes for one run, and turns the result into
the two things a run needs: a Gazebo world and the ROS parameters.

  python3 settings.py --config real.yaml --set run.seed=3     shows the three boats that seed 3 builds
"""
import argparse
import copy
import json
import math
import pathlib
import random
import subprocess

import yaml

HERE = pathlib.Path(__file__).resolve().parent
PACKAGE = HERE.parent
BOATS = ("boat1", "boat2", "boat3")
COLORS = {"boat1": "0.37 0.70 0.90 1", "boat2": "0.93 0.58 0.25 1", "boat3": "0.71 0.47 0.89 1"}  # as in the base station


def merge(base, change):
    """Overwrites only the values that `change` mentions. A name that is not in `base` is a typo."""
    out = copy.deepcopy(base)
    for key, value in change.items():
        if key not in out:
            raise KeyError(f"unknown setting: {key}")
        out[key] = merge(out[key], value) if isinstance(out[key], dict) and isinstance(value, dict) else value
    return out


def load(files=(), sets=()):
    settings = yaml.safe_load((PACKAGE / "config" / "default.yaml").read_text())
    for name in files:
        path = pathlib.Path(name)
        if not path.exists():
            path = PACKAGE / "config" / name
        settings = merge(settings, yaml.safe_load(path.read_text()) or {})
    for item in sets:                      # "gps.own_drift_m=2.0"
        key, value = item.split("=", 1)
        change = yaml.safe_load(value)
        for part in reversed(key.split(".")):
            change = {part: change}
        settings = merge(settings, change)
    return settings


def commit():
    """Which version of the code this is; "+" at the end means that something was changed after it."""
    git = lambda *a: subprocess.run(["git", "-C", str(PACKAGE), *a], capture_output=True, text=True).stdout.strip()
    return git("rev-parse", "--short", "HEAD") + ("+" if git("status", "--porcelain", "--untracked-files=no", ".") else "") or "unknown"


def bringup_dir():
    """The site config lives in bringup: next to us in the source tree, or wherever ROS installed it."""
    source = PACKAGE.parent / "bringup"
    if source.exists():
        return source
    from ament_index_python.packages import get_package_share_directory
    return pathlib.Path(get_package_share_directory("bringup"))


def site(settings):
    path = bringup_dir() / "config" / "cites" / (settings["field"]["site"] + ".yaml")
    return yaml.safe_load(path.read_text())


def random_field(seed):
    """Twenty hills and valleys, made like Field in uuv_sim but twice as wide, which gives the ranges of the November field."""
    rng = random.Random(f"field {seed}")
    peaks = [(rng.uniform(-100, 100), rng.uniform(-100, 100), rng.uniform(-100, 100), rng.uniform(10, 50)) for _ in range(20)]
    return dict(zip(("field_x", "field_y", "field_amp", "field_sigma"), map(list, zip(*peaks))))


def field(settings):
    """The site's field or a random one, shrunk by field.scale. The depths stay the same, so slopes get steeper."""
    number = settings["field"].get("seed")      # results from before 12/29 19:00 do not have it
    raw = site(settings)["scalar_source"]["ros__parameters"] if number is None else random_field(number)
    s = float(settings["field"]["scale"])
    return {
        "field_x": [v * s for v in raw["field_x"]],
        "field_y": [v * s for v in raw["field_y"]],
        "field_amp": list(raw["field_amp"]),
        "field_sigma": [v * s for v in raw["field_sigma"]],
    }


def starts(settings):
    """Where each boat begins: x, y, heading. Shrinks with the field."""
    start, s = settings["start"], float(settings["field"]["scale"])
    chosen = {b: tuple(start[b]) for b in BOATS}
    if settings["replay"]:
        recorded = json.loads(pathlib.Path(settings["replay"]).read_text())
        return {b: tuple(recorded[b]["start"]) for b in BOATS}
    if start["random_box"]:
        west, east, south, north = start["random_box"]
        rng = random.Random(settings["run"]["seed"])     # same seed, same starts, whatever the condition
        while True:
            chosen = {b: (rng.uniform(west, east), rng.uniform(south, north), rng.uniform(-180, 180)) for b in BOATS}
            points = [chosen[b][:2] for b in BOATS]
            if min(math.dist(p, q) for i, p in enumerate(points) for q in points[:i]) >= start["random_gap_m"]:
                break
    elif start["random_yaw"]:
        rng = random.Random(f"yaw {settings['run']['seed']}")
        chosen = {b: (x, y, rng.uniform(-180, 180)) for b, (x, y, _) in chosen.items()}
    return {b: (x * s, y * s, yaw) for b, (x, y, yaw) in chosen.items()}


def traits(settings):
    """What makes each boat a little different from the drawing. Drawn from the seed and the widths in `spread`,
    so every method that is tried with the same seed gets the same three boats."""
    spread, out = settings["spread"], {}
    for boat in BOATS:
        rng = random.Random(f"traits {settings['run']['seed']} {boat}")
        unit = lambda: max(-2.0, min(2.0, rng.gauss(0.0, 1.0)))     # nothing beyond two standard deviations
        # Every number is drawn even when its width is 0, so changing one width never moves the others.
        port, starboard, deadband, mass, drag, yaw, gps = (unit(), unit(), unit(), unit(), unit(), unit(), rng.random())
        low, high = spread["gps_drift_m"] or (settings["gps"]["own_drift_m"],) * 2
        out[boat] = {
            "port_gain": 1.0 + spread["thrust"] * port,
            "starboard_gain": 1.0 + spread["thrust"] * starboard,
            "deadband": max(0.0, settings["thruster"]["deadband"] + spread["deadband"] * deadband),
            "mass": settings["boat"]["mass"] * (1.0 + spread["mass"] * mass),
            "drag": 1.0 + spread["drag"] * drag,
            "yaw_offset_deg": spread["yaw_offset_deg"] * yaw,
            "own_drift_m": low * (high / low) ** gps if low > 0.0 else 0.0,      # as likely 0.3 to 1 as 1 to 3.3
        }
    return out


def replay(settings, boat):
    """A recorded manual drive, or nothing: {"boat1": {"start": [x, y, yaw], "commands": [[t, lin, ang], ...]}, ...}"""
    if not settings["replay"]:
        return {}
    rows = json.loads(pathlib.Path(settings["replay"]).read_text())[boat]["commands"]
    return {f"replay.{name}": [float(row[i]) for row in rows] for i, name in enumerate(("t", "lin", "ang"))}


def swarm(settings):
    """Distances shrink with the field. k_descent shrinks too: slopes are 1/scale steeper,
    and this keeps the commanded speed the same."""
    s = float(settings["field"]["scale"])
    out = {k: float(v) for k, v in settings["swarm"].items()}
    for key in ("avoidance_radius", "cohesion_saturation_distance", "k_descent"):
        out[key] *= s
    return out


def flatten(prefix, values):
    return {f"{prefix}.{k}": (float(v) if not isinstance(v, bool) else v) for k, v in values.items()}


def ros_params(settings, boat):
    run, number = settings["run"], BOATS.index(boat) + 1
    datum = site(settings)["lookout"]["ros__parameters"]
    truth = settings["field"]["measured_at"] == "truth"
    mine = traits(settings)[boat]
    thruster = dict(settings["thruster"], **{k: mine[k] for k in ("port_gain", "starboard_gain", "deadband")})
    imu = dict(settings["imu"], yaw_offset_deg=mine["yaw_offset_deg"])
    gps = dict(settings["gps"], own_drift_m=mine["own_drift_m"])

    bridge = {"seed": int(run["seed"]), "arm_at_s": float(run["arm_at_s"]),
              "origin_lat": datum["origin_lat"], "origin_lon": datum["origin_lon"],
              "probe.period_s": float(settings["field"]["probe_period_s"]) if truth else 0.0}
    for name, values in (("thruster", thruster), ("imu", imu), ("gps", gps), ("lora", settings["lora"])):
        bridge.update(flatten(name, values))
    bridge.update(field(settings))
    bridge.update(replay(settings, boat))
    # How fast the test push of link_check.hpp (0.05 N for 0.4 s) turns this boat.
    bridge["links.push_turns_radps"] = 0.05 * 0.4 * settings["boat"]["prop_spacing"] / 2.0 / (settings["boat"]["izz"] * mine["mass"] / settings["boat"]["mass"])

    nodes = {
        "sim_bridge": bridge,
        "scalar_source": dict(field(settings), use_simulated_scalar=not truth),
        "swarm_captain": swarm(settings),
        "sim_recorder": {
            "record_hz": float(run["record_hz"]),
            "stop_at_s": float(run["arm_at_s"] + run["duration_s"]),
            "expected_nodes": ["sim_bridge", "gz_bridge", "mode_manager", "engineer", "ekf", "navsat_transform",
                               "scalar_source", "lookout", "helmsman", "swarm_captain"],
        },
    }
    assert 1 <= number <= 3
    return {node: {"ros__parameters": params} for node, params in nodes.items()}


def world(settings):
    b, run = settings["boat"], settings["run"]
    boat_text = (PACKAGE / "worlds" / "boat.sdf.in").read_text()
    world_text = (PACKAGE / "worlds" / "pond.sdf.in").read_text()
    volume = 2.0 * math.pi * b["hull_radius"] ** 2 * b["hull_length"]
    boats = []
    for name, (x, y, yaw) in starts(settings).items():
        mine = traits(settings)[name]
        heavier = mine["mass"] / b["mass"]
        if mine["mass"] + 0.1 >= 1000.0 * volume:
            raise ValueError(f"{name} sinks: {mine['mass']:.1f} kg on hulls that carry {1000 * volume:.1f} kg")
        boats.append(boat_text.format(
            name=name, color=COLORS[name], x=x, y=y, z=0.0, yaw=math.radians(yaw),
            half_spacing=b["hull_spacing"] / 2.0, prop_half=b["prop_spacing"] / 2.0,
            current_x=settings["current"][0], current_y=settings["current"][1], truth_hz=run["truth_hz"],
            **{k: b[k] for k in ("hull_radius", "hull_length", "prop_back", "prop_down")},
            **{k: b[k] * heavier for k in ("mass", "ixx", "iyy", "izz")},
            **{k: b[k] * mine["drag"] for k in ("drag_x", "drag_xx", "drag_y", "drag_yy", "drag_r", "drag_rr")}))
    return world_text.format(step_s=run["step_s"], speed=run["speed"], boats="\n".join(boats))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", nargs="*", default=[])
    parser.add_argument("--set", nargs="*", default=[], dest="sets")
    args = parser.parse_args()
    for boat, mine in traits(load(args.config, args.sets)).items():
        print(boat, ", ".join(f"{k} {v:.2f}" for k, v in mine.items()))

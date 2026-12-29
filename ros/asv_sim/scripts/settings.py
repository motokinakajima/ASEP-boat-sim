"""Reads config/default.yaml, applies the changes for one run, and turns the result into
the two things a run needs: a Gazebo world and the ROS parameters."""
import copy
import math
import pathlib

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


def field(settings):
    """The site's field, shrunk by field.scale. The depths stay the same, so slopes get steeper."""
    raw = site(settings)["scalar_source"]["ros__parameters"]
    s = float(settings["field"]["scale"])
    return {
        "field_x": [v * s for v in raw["field_x"]],
        "field_y": [v * s for v in raw["field_y"]],
        "field_amp": list(raw["field_amp"]),
        "field_sigma": [v * s for v in raw["field_sigma"]],
    }


def starts(settings):
    s = float(settings["field"]["scale"])
    return {b: (settings["start"][b][0] * s, settings["start"][b][1] * s, settings["start"][b][2]) for b in BOATS}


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
    imu = dict(settings["imu"], yaw_bias_deg=settings["imu"]["yaw_bias_deg"][boat])
    thruster = {k: (v[boat] if isinstance(v, dict) else v) for k, v in settings["thruster"].items()}

    bridge = {"seed": int(run["seed"]), "arm_at_s": float(run["arm_at_s"]),
              "origin_lat": datum["origin_lat"], "origin_lon": datum["origin_lon"],
              "probe.period_s": float(settings["field"]["probe_period_s"]) if truth else 0.0}
    for name, values in (("thruster", thruster), ("imu", imu), ("gps", settings["gps"]), ("lora", settings["lora"])):
        bridge.update(flatten(name, values))
    bridge.update(field(settings))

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
    if b["mass"] + 0.1 >= 1000.0 * volume:
        raise ValueError(f"the boat sinks: {b['mass']} kg on hulls that carry {1000 * volume:.1f} kg")
    boats = []
    for name, (x, y, yaw) in starts(settings).items():
        boats.append(boat_text.format(
            name=name, color=COLORS[name], x=x, y=y, z=0.0, yaw=math.radians(yaw),
            half_spacing=b["hull_spacing"] / 2.0, prop_half=b["prop_spacing"] / 2.0,
            current_x=settings["current"][0], current_y=settings["current"][1], truth_hz=run["truth_hz"],
            **{k: b[k] for k in ("mass", "hull_radius", "hull_length", "prop_back", "prop_down", "ixx", "iyy", "izz",
                                 "drag_x", "drag_xx", "drag_y", "drag_yy", "drag_r", "drag_rr")}))
    return world_text.format(step_s=run["step_s"], speed=run["speed"], boats="\n".join(boats))

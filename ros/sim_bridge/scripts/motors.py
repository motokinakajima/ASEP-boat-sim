"""Did both motors of a boat really push during a run? Read from how the boat moved, not from what it was told.

A dead motor changes nothing in what the nodes compute, so the frequencies in run.json look perfect without it."""
import numpy as np

WINDOW_S = 40.0
SOME_USE = 0.05     # a motor that was used less than this (1 = full ahead) tells nothing
CLEAR_USE = 0.2     # used this much, working motors gave 0.3 to 1.1 of the expected effect in 448 windows, dead ones about 0
DEAD, WORKS = 0.15, 0.3

# Used less than CLEAR_USE, a motor can seem dead and be fine. A boat that hardly moves is steered by small, quick commands,
# and the recording has only one in five of them: the same 10 s gave 0.08 from the recording and 0.67 from all commands.
# A link to Gazebo that breaks does not come back. So such a motor is forgiven if it is used more and works in a later window.


def strength(pwm, thruster):
    """The thrust curve of sim_bridge.cpp, 1 = full ahead."""
    u = np.clip((pwm - 1500.0) / 400.0, -1.0, 1.0)
    s = (np.maximum(np.abs(u) - thruster["deadband"], 0.0) / (1.0 - thruster["deadband"])) ** thruster["power"]
    return np.where(u > 0.0, s, -thruster["reverse"] * s)


def dead(csv_path, settings):
    """[] or what is wrong, for example ["the port motor stopped working at 80 s"]"""
    rows = np.genfromtxt(csv_path, delimiter=",", names=True)
    rows = rows[rows["t"] > settings["run"]["arm_at_s"] + 1.0]
    if len(rows) < 2 or rows["t"][-1] - rows["t"][0] < 30.0:       # too short to tell
        return []
    boat = settings["boat"]
    full = settings["thruster"]["max_n"] * boat["prop_spacing"] / 2.0 / boat["izz"]      # [rad/s2] from one motor at full thrust
    middle = lambda name_or_values: (name_or_values[1:] + name_or_values[:-1]) / 2.0
    port, starboard = (middle(strength(rows[f"pwm_{side}"], settings["thruster"])) for side in ("port", "starboard"))
    turning, faster, t = middle(rows["w"]), np.diff(rows["w"]) / np.diff(rows["t"]), rows["t"][1:]
    starts = np.arange(t[0], max(t[-1] - 0.5 * WINDOW_S, t[0] + 0.1), WINDOW_S)
    suspect, sure = {}, False       # motor: when it began to seem dead
    for start in starts:
        now = (t >= start) & (t < start + WINDOW_S)
        push = np.maximum(np.abs(port[now]), np.abs(starboard[now]))
        if np.median(push) > 0.1 and np.abs(turning[now]).max() < 1e-3 and np.abs(middle(rows["v"])[now]).max() < 5e-3:
            return [f"neither motor moves the boat at {start:.0f} s"]
        inputs = np.stack([-port[now], starboard[now], turning[now], np.ones(now.sum())], 1)
        for i, side in enumerate(("port", "starboard")):
            # Only what this motor did differently from everything else can tell something. Straight ahead, both do the same.
            others = np.delete(inputs, i, axis=1)
            alone = inputs[:, i] - others @ np.linalg.lstsq(others, inputs[:, i], rcond=None)[0]
            if alone.std() <= SOME_USE:
                continue
            effect = alone @ faster[now] / (alone @ alone) / full
            if effect < DEAD:
                suspect.setdefault(side, start)
                sure = sure or alone.std() >= CLEAR_USE
            elif effect >= WORKS and alone.std() >= CLEAR_USE:
                suspect.pop(side, None)
        if sure:
            break
    return [f"the {side} motor does not work at {start:.0f} s" for side, start in suspect.items()]

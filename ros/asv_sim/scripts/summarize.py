#!/usr/bin/env python3
"""Turns the runs of one batch into two tables.

  python3 summarize.py results/first

summary.csv has one line per boat per run. The table on the screen has one line per condition.
Nothing here decides what counts as a success; it only lists how deep each boat ended up."""
import csv
import json
import math
import pathlib
import statistics
import sys

import yaml

import settings as cfg

LAST_S = 10.0       # "at the end" means the average of the last 10 s


def value_at(field, x, y):
    return sum(a * math.exp(-((x - fx) ** 2 + (y - fy) ** 2) / (2 * s * s))
               for fx, fy, a, s in zip(field["field_x"], field["field_y"], field["field_amp"], field["field_sigma"]))


def read(path):
    with open(path) as file:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(file)]


def one_run(folder):
    settings = yaml.safe_load((folder / "settings.yaml").read_text())
    field, arm, traits = cfg.field(settings), settings["run"]["arm_at_s"], cfg.traits(settings)
    tracks = {b: [r for r in read(folder / f"{b}.csv") if r["t"] >= arm] for b in cfg.BOATS}
    closest = min(math.dist((a["x"], a["y"]), (b["x"], b["y"]))
                  for i, p in enumerate(cfg.BOATS) for q in cfg.BOATS[:i] for a, b in zip(tracks[p], tracks[q]))
    for boat, rows in tracks.items():
        end = [r for r in rows if r["t"] >= rows[-1]["t"] - LAST_S]
        yield {
            "boat": boat,
            "value_start": value_at(field, rows[0]["x"], rows[0]["y"]),
            "value_end": statistics.fmean(value_at(field, r["x"], r["y"]) for r in end),
            "value_lowest": min(value_at(field, r["x"], r["y"]) for r in rows),
            "x_end": end[-1]["x"], "y_end": end[-1]["y"],
            "path_m": sum(math.dist((a["x"], a["y"]), (b["x"], b["y"])) for a, b in zip(rows, rows[1:])),
            "estimate_error_m": math.sqrt(statistics.fmean((r["x"] - r["est_x"]) ** 2 + (r["y"] - r["est_y"]) ** 2 for r in rows)),
            "closest_pair_m": closest,
            **traits[boat],
        }


def main():
    top = pathlib.Path(sys.argv[1])
    rows, bad = [], []
    for path in sorted(top.glob("*/seed_*/run.json")):
        condition, seed = path.parts[-3], int(path.parts[-2].split("_")[1])
        result = json.loads(path.read_text())
        if not (result["ok"] and result["kept_up"]):
            bad.append(f"{condition} seed {seed}")
            continue
        rows += [{"condition": condition, "seed": seed, **row} for row in one_run(path.parent)]
    if not rows:
        sys.exit("no finished runs here")

    with open(top / "summary.csv", "w", newline="") as file:
        writer = csv.DictWriter(file, rows[0].keys())
        writer.writeheader()
        writer.writerows({k: round(v, 3) if isinstance(v, float) else v for k, v in row.items()} for row in rows)

    print("field value at the end, middle of all runs (lower is deeper)")
    print(f"{'condition':24s} runs  deepest boat  middle boat  highest boat  closest pair[m]")
    for condition in dict.fromkeys(r["condition"] for r in rows):
        runs = {}
        for r in rows:
            if r["condition"] == condition:
                runs.setdefault(r["seed"], []).append(r)
        ranked = [sorted(r["value_end"] for r in boats) for boats in runs.values()]
        deep = [statistics.median(r[i] for r in ranked) for i in range(3)]
        gap = statistics.median(boats[0]["closest_pair_m"] for boats in runs.values())
        print(f"{condition:24s} {len(runs):4d}  {deep[0]:12.1f} {deep[1]:12.1f} {deep[2]:13.1f}  {gap:15.1f}")
    print(f"\n{top / 'summary.csv'}")
    if bad:
        print("left out, run the batch again for these:", ", ".join(bad))


if __name__ == "__main__":
    main()

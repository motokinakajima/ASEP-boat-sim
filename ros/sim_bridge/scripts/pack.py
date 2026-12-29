#!/usr/bin/env python3
"""Puts what matters of one batch into a single small zip, to hand to someone or to compare_real.py.

  python3 pack.py ~/asep_sim_results/november        writes ~/asep_sim_results/november.zip
  python3 pack.py ~/asep_sim_results/fields 5        only every fifth second, for long runs

Inside: tracks.csv (every boat once a second, t = 0 when the autonomy starts), runs.csv (one line per run),
plan.yaml, all the settings of the first run of every condition, and the end of the log of every run that failed."""
import csv
import io
import json
import pathlib
import sys
import zipfile

import yaml

import settings as cfg

KEEP = ["x", "y", "yaw", "est_x", "est_y", "scalar", "desired_x", "desired_y"]


def table(rows):
    text = io.StringIO()
    writer = csv.DictWriter(text, rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
    return text.getvalue()


def main():
    top = pathlib.Path(sys.argv[1]).expanduser().resolve()
    every = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    tracks, runs, logs, settings = [], [], {}, {}
    for path in sorted(top.glob("*/seed_*/run.json")):
        folder, result = path.parent, json.loads(path.read_text())
        name = {"condition": path.parts[-3], "seed": int(path.parts[-2].split("_")[1])}
        good = result["ok"] and result["kept_up"]
        settings.setdefault(name["condition"], (folder / "settings.yaml").read_text())
        runs.append({**name, "good": good, **{k: result.get(k) for k in ("settled", "settled_at_s", "end_s", "times_real_time", "pwm_hz", "desired_hz", "tries", "commit", "error")},
                     "earlier_tries": " | ".join(result.get("earlier_tries", []))})
        if not good:
            logs["_".join(map(str, name.values())) + ".log"] = "\n".join((folder / "log.txt").read_text(errors="replace").splitlines()[-60:])
            continue
        arm = yaml.safe_load((folder / "settings.yaml").read_text())["run"]["arm_at_s"]
        for boat in cfg.BOATS:
            second = 0
            with open(folder / f"{boat}.csv") as file:
                for row in csv.DictReader(file):
                    if float(row["t"]) >= arm + second:
                        tracks.append({**name, "boat": boat, "t": second, **{k: f"{float(row[k]):.2f}" for k in KEEP}})
                        second += every
    if not tracks:
        sys.exit("no finished runs here")

    out = top.with_suffix(".zip")
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as pack:
        pack.writestr("tracks.csv", table(tracks))
        pack.writestr("runs.csv", table(runs))
        pack.write(top / "plan.yaml", "plan.yaml")
        for name, text in settings.items():
            pack.writestr(f"settings/{name}.yaml", text)
        for name, text in logs.items():
            pack.writestr(f"failed/{name}", text)
    print(f"{sum(r['good'] for r in runs)} good runs, {len(logs)} failed, {sum((r['tries'] or 1) > 1 for r in runs)} needed more than one try")
    print(f"{out}  {out.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()

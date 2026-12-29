#!/usr/bin/env python3
"""Draws one real drive on top of the many simulated ones, and says whether it could have been one of them.

  python3 compare_real.py november.zip --real real_november.csv --out november.png

real_november.csv has the columns condition, boat, t, x, y, value: the position that each boat believed in and the
field value that it used there. The simulated boats are judged by the same two things, never by their true position.
In November the calibration of the real compasses was not fixed yet. The simulated ones are fixed, so a gap can come from that too.

How the verdict works, for each curve below:
  1. At every second, take the middle of the simulated runs and the band that holds 90% of them.
  2. A run's distance = how far it is from the middle, in half-widths of that band, averaged over the drive.
  3. Do this for the real drive and for every simulated one. The real one belongs to them if at most 95% of the
     simulated runs are nearer to the middle than it is."""
import argparse
import csv
import io
import itertools
import pathlib
import zipfile

import numpy as np

import settings as cfg

CURVES = ["一番深い船の場の値", "2番目の船の場の値", "一番浅い船の場の値", "船どうしの間隔の平均 [m]"]
REAL, SIM = "#257de0", "#f47230"


def group(rows, keys):
    """{key: array[boat][second] of x, y, value}"""
    out = {}
    for row in rows:
        run = out.setdefault(tuple(row[k] for k in keys), {b: {} for b in cfg.BOATS})
        run[row["boat"]][round(float(row["t"]))] = [float(row[k]) for k in ("x", "y", "value")]
    return {key: np.array([[seconds[t] for t in range(min(max(s) for s in boats.values()) + 1)] for seconds in boats.values()])
            for key, boats in out.items()}


def curves(run):
    """array[curve][second]. The boats are sorted by depth at every second, so it does not matter which one is which."""
    depth = np.sort(run[:, :, 2], axis=0)
    gaps = [np.hypot(*(run[i, :, :2] - run[j, :, :2]).T) for i, j in itertools.combinations(range(3), 2)]
    return np.vstack([depth, np.mean(gaps, axis=0)])


def distance(run, others):
    low, middle, high = np.percentile(others, [5, 50, 95], axis=0)
    return np.mean(np.abs(run - middle) / np.maximum((high - low) / 2, 1e-6), axis=1)


def judge(real, sims):
    low, middle, high = np.percentile(sims, [5, 50, 95], axis=0)
    # Each simulated run is measured against the others only. Otherwise it would look nearer than it is.
    far_real = distance(real, sims)
    far_sims = np.array([distance(run, np.delete(sims, i, axis=0)) for i, run in enumerate(sims)])
    return {
        "band": (low, middle, high),
        "in_band": np.mean((real >= low) & (real <= high), axis=1),
        "nearer": np.mean(far_sims < far_real, axis=0),
        "nearer_all": np.mean(far_sims.mean(axis=1) < far_real.mean()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("pack")
    parser.add_argument("--real", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--font", default="", help="a font with Japanese characters, if the labels turn into boxes")
    args = parser.parse_args()

    with zipfile.ZipFile(pathlib.Path(args.pack).expanduser()) as pack:
        rows = list(csv.DictReader(io.TextIOWrapper(pack.open("tracks.csv"))))
    for row in rows:
        row.update(x=row["est_x"], y=row["est_y"], value=row["scalar"])
    sims = group(rows, ("condition", "seed"))
    reals = group(csv.DictReader(open(args.real)), ("condition",))
    names = [n for n in dict.fromkeys(key[0] for key in sims) if (n,) in reals]

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    known = {f.name for f in font_manager.fontManager.ttflist}
    fonts = [f for f in (args.font, "Noto Sans CJK JP", "IPAPGothic", "IPAGothic", "TakaoGothic", "VL Gothic") if f in known]
    plt.rcParams.update({"font.family": fonts + ["DejaVu Sans"], "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#cccccc", "xtick.color": "#666666", "ytick.color": "#666666",
                         "axes.titlelocation": "left", "axes.titlesize": 11})
    figure, axes = plt.subplots(len(names), 5, figsize=(21, 4.4 * len(names)), squeeze=False, constrained_layout=True,
                                gridspec_kw={"width_ratios": [1.25, 1, 1, 1, 1]})
    field = {k: np.array(v) for k, v in cfg.field(cfg.load()).items()}

    for row_axes, name in zip(axes, names):
        runs, real = [run for key, run in sims.items() if key[0] == name], reals[(name,)]
        n = min([real.shape[1]] + [run.shape[1] for run in runs])
        runs, real = [run[:, :n] for run in runs], real[:, :n]
        result = judge(curves(real), np.array([curves(run) for run in runs]))

        nearer = result["nearer_all"]
        print(f"\n{name}: シム{len(runs)}本、{n}秒")
        if len(runs) < 20:
            print("  本数が20本より少ないので、判定はしません。下の○×も当てになりません")
        else:
            print("  " + ("実機はシムのばらつきの中に入っています" if nearer <= 0.95 else "実機はシムのばらつきの外です")
                  + f" (真ん中に実機より近いシムが{nearer * 100:.0f}%)")
        for i, label in enumerate(CURVES):
            print(f"    {'○' if result['nearer'][i] <= 0.95 else '×'} {label}: 90%の幅の中にいた時間 {result['in_band'][i] * 100:.0f}%、"
                  f"実機より真ん中に近いシム {result['nearer'][i] * 100:.0f}%、最後の値 実機 {curves(real)[i, -1]:.0f} シム "
                  + "/".join(f"{band[i, -1]:.0f}" for band in result["band"]))

        a = row_axes[0]
        everything = np.concatenate([run.reshape(-1, 3) for run in runs + [real]])[:, :2]
        (west, south), (east, north) = np.percentile(everything, [1, 99], axis=0) + [[-12, -12], [12, 12]]
        gx, gy = np.meshgrid(np.linspace(west, east, 120), np.linspace(south, north, 120))
        depth = sum(amp * np.exp(-((gx - x) ** 2 + (gy - y) ** 2) / (2 * s * s)) for x, y, amp, s in
                    zip(field["field_x"], field["field_y"], field["field_amp"], field["field_sigma"]))
        a.contour(gx, gy, depth, levels=12, colors="#cfcfcf", linewidths=0.8, linestyles="solid")
        for k, run in enumerate(runs):
            for j, boat in enumerate(run):
                a.plot(boat[:, 0], boat[:, 1], color=SIM, lw=0.6, alpha=max(0.12, min(0.8, 8 / len(runs))),
                       label=f"シム {len(runs)}本" if k == j == 0 else None)
        for k, boat in enumerate(real):
            a.plot(boat[:, 0], boat[:, 1], color=REAL, lw=1.8, label="実機" if k == 0 else None)
            a.plot(*boat[0, :2], "o", color=REAL, ms=7, mec="white")
        a.set_xlim(west, east), a.set_ylim(south, north), a.set_aspect("equal", "box")
        a.set_title(f"{name}: 船が思っていた位置"), a.set_xlabel("東 [m]"), a.set_ylabel("北 [m]")
        a.legend(frameon=False, loc="lower left")

        t, low, middle, high = np.arange(n), *result["band"]
        for i, a in enumerate(row_axes[1:]):
            a.fill_between(t, low[i], high[i], color=SIM, alpha=0.22, lw=0, label="シムの90%が入る幅")
            a.plot(t, middle[i], color=SIM, lw=1.4, label="シムの真ん中")
            a.plot(t, curves(real)[i], color=REAL, lw=1.8, label="実機")
            a.set_title(CURVES[i]), a.set_xlabel("自律に切り替えてからの秒"), a.grid(color="#ececec"), a.set_axisbelow(True)
        row_axes[1].legend(frameon=False)
    for i in range(3):
        limits = [a.get_ylim() for a in axes[:, i + 1]]
        for a in axes[:, i + 1]:
            a.set_ylim(min(l[0] for l in limits), max(l[1] for l in limits))
    figure.savefig(args.out, dpi=100, facecolor="white")
    print(f"\n{args.out}")


if __name__ == "__main__":
    main()

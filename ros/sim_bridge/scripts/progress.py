#!/usr/bin/env python3
"""Shows how far run_batch.py is. Open any terminal and type

  ros2 run sim_bridge progress.py          Ctrl-C closes this view; the runs go on

run_batch.py writes its state to one file every second, and this only reads that file."""
import argparse
import json
import pathlib
import time
import unicodedata

STATE = pathlib.Path.home() / ".sim_bridge" / "progress.json"
SILENT_AFTER_S = 15     # run_batch.py writes every second


def write(state):
    """Called by run_batch.py. The rename makes sure that nobody ever reads half a file."""
    STATE.parent.mkdir(exist_ok=True)
    draft = STATE.with_suffix(".tmp")
    draft.write_text(json.dumps(dict(state, written_at=time.time())))
    draft.replace(STATE)


def bar(share, width=24):
    full = round(width * max(0.0, min(1.0, share)))
    return "█" * full + "░" * (width - full)


def pad(text, width):
    """Japanese characters are two columns wide in a terminal."""
    return text + " " * max(0, width - sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in text))


def span(seconds):
    minutes = int(seconds // 60)
    return f"{minutes // 60}時間{minutes % 60:02d}分" if minutes >= 60 else f"{minutes}分" if minutes else "1分未満"


def lines(state, now):
    if state is None:
        return ["いま回っているものはありません。(記録もまだありません)"]
    done, total, failed = state["done"], state["total"], state["failed"]
    trouble = f"  うまくいかなかったもの {failed}本" if failed else ""
    if state["finished"]:
        word = "全部終わりました" if done == total else "途中で止められました"
        return [f"いま回っているものはありません。前回は{word}: {done}/{total}本{trouble}",
                f"終わった時刻 {time.strftime('%m/%d %H:%M', time.localtime(state['written_at']))}   結果 {state['out']}"]

    out = []
    silent = now - state["written_at"]
    if silent > SILENT_AFTER_S:
        out += [f"!! {span(silent)}ほど更新がありません。run_batch.pyが止まっているかもしれません。",
                "   同じコマンドをもう一度打つと、終わった分を飛ばして続きから始まります。", ""]
    running = sum(job["share"] for job in state["jobs"])
    out.append(f"全体  {bar((done + running) / total, 40)} {done}/{total}本{trouble}")
    spent, left = state["written_at"] - state["began_at"], state["left_s"]
    out.append(f"経過 {span(spent)}   残り " + (f"およそ{span(left)}" if left is not None else "まだ分かりません"))
    out.append("")
    for job in state["jobs"]:
        doing = "準備中" if job["share"] <= 0 else f"{job['minutes']:.0f}分" if job.get("minutes") is not None else f"{job['share'] * 100:3.0f}%"
        out.append(f"{job['slot'] + 1:3d}  {bar(job['share'])} {pad(doing, 6)}  {job['name']}")
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--once", action="store_true", help="show it once and end")
    args = parser.parse_args()
    try:
        while True:
            state = json.loads(STATE.read_text()) if STATE.exists() else None
            text = "\n".join(lines(state, time.time()))
            if args.once or state is None or state["finished"]:
                print(text)
                return
            print("\033[H\033[J" + text + "\n\nCtrl-Cで閉じても、実験は止まりません。", flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()

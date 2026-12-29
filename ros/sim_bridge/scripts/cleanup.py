#!/usr/bin/env python3
"""Ends whatever an interrupted run_one.py, run_batch.py or bench.py left running.

  python3 cleanup.py            shows what it found and asks first
  python3 cleanup.py --yes      does not ask

It only touches your own processes that belong to this simulation: the ones that carry its GZ_PARTITION name, which
run_one.py gives to Gazebo and to every node, and the three scripts themselves. Other ROS or Gazebo programs stay."""
import argparse
import collections
import os
import pathlib
import signal
import sys
import time

PARTITION = (b"GZ_PARTITION=sim_bridge_", b"GZ_PARTITION=asv_")     # see run_one.py; the second is the name used before 12/29
SCRIPTS = ("run_one.py", "run_batch.py", "bench.py")


def ours():
    """{pid: name}"""
    found = {}
    for folder in pathlib.Path("/proc").iterdir():
        if not folder.name.isdigit() or int(folder.name) == os.getpid():
            continue
        try:
            if folder.stat().st_uid != os.getuid():
                continue
            arguments = (folder / "cmdline").read_bytes().split(b"\0")
            names = [pathlib.Path(a.decode(errors="replace")) for a in arguments if a]
            script = next((n for n in names[:3] if n.name in SCRIPTS), None)
            if script and (pathlib.Path(os.readlink(folder / "cwd")) / script).with_name("cleanup.py").exists():
                found[int(folder.name)] = script.name
            elif any(v.startswith(PARTITION) for v in (folder / "environ").read_bytes().split(b"\0")):
                found[int(folder.name)] = pathlib.Path(str(names[0]).split()[0]).name if names else "?"
        except (OSError, ProcessLookupError):       # it ended while we were looking, or is not ours to read
            continue
    return found


def send(sig):
    for pid in ours():
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--yes", action="store_true")
    args = parser.parse_args()

    found = ours()
    if not found:
        print("残っているものはありません。")
        return
    print(f"このシミュの処理が{len(found)}個残っています:")
    for name, count in collections.Counter(found.values()).most_common():
        print(f"  {count:4d}  {name}")
    if not args.yes:
        if not sys.stdin.isatty():
            sys.exit("答える人のいない端末なので、何も止めていません。止めるなら --yes を付けてください。")
        if input("全部止めますか？ [y/N] ").strip().lower() != "y":
            return
    for sig, wait_s in ((signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        send(sig)
        end = time.time() + wait_s
        while ours() and time.time() < end:
            time.sleep(0.3)
    print("止めました。" if not ours() else f"まだ{len(ours())}個残っています。")


if __name__ == "__main__":
    main()

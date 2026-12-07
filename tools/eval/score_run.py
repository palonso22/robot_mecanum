#!/usr/bin/env python3
"""Stage 8: one mission run -> one row of metrics (appended to a CSV).

    python3 tools/eval/score_run.py bags/<run> --world <path>.world --reference <map>.yaml
        [--log build/explore_<name>.log] [--csv build/stage8/results.csv] [--tag text]

Runs tools/exploration/explore_eval.py (map, clearance, collisions, SLAM error, lost time)
and scores the victims the robot reported (<run>/victims_live.json) against the world
(victims.py). Columns:

- run, world, odometry (motion profile, "+bias"), tag (e.g. the parameter set);
- victims: present, found, missed, false on a distractor, false on nothing, duplicates,
  median position error (cm);
- mission: home (reached the start), mapping done (s), back home (s), distance driven (m);
- safety: closest approach (cm), time under 2 / 5 cm (s), collisions, time in contact (s);
- SLAM: mean (ATE) and max pose error (cm), lost time (s, error > 0.2 m), wall precision,
  coverage;
- **score** = found - false - 0.5 x collisions - 0.05 x (s under 2 cm); `failed` when the
  robot didn't get home (ranked below every run that did).
"""
import argparse
import csv
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)

from bag_reader import run_info  # noqa: E402
from victims import score, world_boxes  # noqa: E402

COLLISION_COST = 0.5
NEAR_MISS_COST = 0.05          # per second under 2 cm

COLUMNS = ["run", "world", "odometry", "tag", "victims", "found", "missed", "false_distractor",
           "false_nothing", "duplicates", "victim_error_cm", "home", "mapping_s", "back_s",
           "driven_m", "min_clearance_cm", "below_2cm_s", "below_5cm_s", "collisions",
           "contact_s", "slam_mean_cm", "slam_max_cm", "lost_s", "wall_precision", "coverage",
           "score", "failed"]


def row(run, world, reference, log=None, tag=""):
    info = run_info(run)
    cmd = [sys.executable, os.path.join(REPO, "tools", "exploration", "explore_eval.py"), run,
           "--reference", reference, "--world", world]
    if log:
        cmd += ["--log", log]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    ev = json.load(open(os.path.join(run, "explore_eval.json")))
    reported = json.load(open(os.path.join(run, "victims_live.json")))["victims"]
    v = score(reported, world_boxes(world))
    errs = sorted(h[2] for h in v["hits"])
    false_d = sum(1 for f in v["false"] if f[1] != "nothing")
    false_n = len(v["false"]) - false_d
    text = open(log, errors="replace").read() if log and os.path.exists(log) else ""
    m = re.search(r"Back at the start: (\d+) s, ([\d.]+) m driven", text)
    home = m is not None
    found, false = len(v["hits"]), len(v["false"])
    sc = (found - false - COLLISION_COST * ev["collisions"]
          - NEAR_MISS_COST * ev["time_below_2cm_s"])
    odometry = (info.get("motion_profile", "?") + ("+bias" if info.get("motion_bias") else "")
                + (f"+drift{info['odom_drift']}" if info.get("odom_drift") else ""))
    r = {
        "run": info.get("name", os.path.basename(os.path.normpath(run))),
        "world": os.path.splitext(os.path.basename(world))[0],
        "odometry": odometry, "tag": tag,
        "victims": found + len(v["missed"]), "found": found, "missed": len(v["missed"]),
        "false_distractor": false_d, "false_nothing": false_n,
        "duplicates": len(v["duplicates"]),
        "victim_error_cm": round(100 * errs[len(errs) // 2], 1) if errs else "",
        "home": home, "mapping_s": ev.get("complete_s", ""),
        "back_s": int(m[1]) if m else "", "driven_m": float(m[2]) if m else "",
        "min_clearance_cm": round(100 * ev["min_clearance_m"], 1),
        "below_2cm_s": round(ev["time_below_2cm_s"], 1),
        "below_5cm_s": round(ev["time_below_5cm_s"], 1),
        "collisions": ev["collisions"], "contact_s": round(ev["time_in_contact_s"], 1),
        "slam_mean_cm": round(100 * ev["ate_first_m"], 1),
        "slam_max_cm": round(100 * ev["slam_max_error_m"], 1),
        "lost_s": round(ev["lost_s"], 1),
        "wall_precision": round(ev["wall_precision"], 3), "coverage": round(ev["coverage"], 3),
        "score": round(sc, 2), "failed": not home,
    }
    return r, v


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--world", required=True)
    ap.add_argument("--reference", required=True)
    ap.add_argument("--log")
    ap.add_argument("--csv", default=os.path.join(REPO, "build", "stage8", "results.csv"))
    ap.add_argument("--tag", default="")
    args = ap.parse_args(argv)
    r, v = row(args.run, args.world, args.reference, args.log, args.tag)
    os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
    new = not os.path.exists(args.csv)
    with open(args.csv, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        if new:
            w.writeheader()
        w.writerow(r)
    for k in COLUMNS:
        print(f"{k:>17}: {r[k]}")
    for f in v["false"]:
        print(f"  false victim at ({f[0][0]:.2f}, {f[0][1]:.2f}): {f[1]}")
    print(f"row appended to {args.csv}")


if __name__ == "__main__":
    main()

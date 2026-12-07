"""Record a run: what the robot senses plus the ground truth, for offline replay.

    ros2 run sar_bringup record_run --name maze1_stress --world maze_1_6x5 \\
        --motion-profile stress [--bias] [--odom-drift 2 --odom-drift-seed 1] [--camera]

Creates `<bags-dir>/<YYYYmmdd_HHMMSS>_<name>/` with:

- `run.yaml`: what was recorded and under which conditions (world, motion profile, bias,
  git commit), so a bag never loses its context.
- `bag/`: the rosbag (sqlite3) written by `ros2 bag record`.

Every later stage replays these bags, so the robot's inputs are recorded in full:
`/scan`, `/odom`, `/imu/data`, `/joint_states`, `/tf`, `/tf_static`, `/clock`, and
`/ground_truth/odom` (for evaluation only). `--camera` adds the RGB-D images (needed for
victim detection, Stage 6); they are about 8 MB/s, so they are off by default.

`ros2 bag record` matches each publisher's QoS, so the best-effort sensor topics are
captured without overrides. Stop with Ctrl+C: the bag is closed cleanly.
"""
import argparse
import datetime
import os
import subprocess
import sys

TOPICS = [
    "/scan", "/odom", "/imu/data", "/joint_states",
    "/tf", "/tf_static", "/clock", "/ground_truth/odom",
    "/plan",                       # the planner's path (Stage 6: to debug navigation)
]
CAMERA_TOPICS = [
    "/cam_1/color/image_raw", "/cam_1/color/camera_info",
    "/cam_1/depth/image_raw", "/cam_1/depth/camera_info",
]


def git_commit(path):
    """Short commit of the repo containing `path`, with '-dirty' if it has changes."""
    try:
        commit = subprocess.run(["git", "-C", path, "rev-parse", "--short", "HEAD"],
                                capture_output=True, text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", path, "status", "--porcelain"],
                               capture_output=True, text=True, check=True).stdout.strip()
        return commit + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--name", required=True, help="short run name, e.g. maze1_stress")
    parser.add_argument("--world", default="unknown", help="world the run was recorded in")
    parser.add_argument("--motion-profile", default="unknown")
    parser.add_argument("--bias", action="store_true", help="motion_bias was enabled")
    parser.add_argument("--odom-drift", type=int, default=0, help="odometry error level 0-3")
    parser.add_argument("--odom-drift-seed", type=int, default=1)
    parser.add_argument("--camera", action="store_true", help="also record the RGB-D camera")
    parser.add_argument("--bags-dir", default="bags", help="parent folder (default ./bags)")
    parser.add_argument("--notes", default="", help="free text stored in run.yaml")
    # `ros2 run`/launch append ROS arguments; ignore them.
    args, _ = parser.parse_known_args(argv)

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = os.path.abspath(os.path.join(args.bags_dir, f"{stamp}_{args.name}"))
    os.makedirs(run_dir)
    topics = TOPICS + (CAMERA_TOPICS if args.camera else [])
    with open(os.path.join(run_dir, "run.yaml"), "w", encoding="utf-8") as f:
        f.write(f"name: {args.name}\n")
        f.write(f"recorded: '{datetime.datetime.now().isoformat(timespec='seconds')}'\n")
        f.write(f"world: {args.world}\n")
        f.write(f"motion_profile: {args.motion_profile}\n")
        f.write(f"motion_bias: {'true' if args.bias else 'false'}\n")
        f.write(f"odom_drift: {args.odom_drift}\n")
        f.write(f"odom_drift_seed: {args.odom_drift_seed}\n")
        f.write(f"camera: {'true' if args.camera else 'false'}\n")
        f.write(f"git_commit: {git_commit(os.path.dirname(run_dir))}\n")
        f.write(f"notes: '{args.notes}'\n")
        f.write("topics:\n" + "".join(f"  - {t}\n" for t in topics))
    print(f"Recording {len(topics)} topics into {run_dir}/bag (Ctrl+C to stop)", flush=True)
    cmd = ["ros2", "bag", "record", "--output", os.path.join(run_dir, "bag")] + topics
    # Replace this process, so Ctrl+C / launch shutdown reaches `ros2 bag record` directly.
    os.execvp(cmd[0], cmd)


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""
Append new ROS2 bags into an existing LeRobot dataset.

This script reuses conversion utilities from convert_bags_to_lerobot.py and appends
new episodes using LeRobotDataset.resume(...), preserving the existing dataset schema.

Example:
 Dry-run (validate without writing): to check if new bags are compatible and schema is same as existing dataset.
  pixi run python aic_utils/aic_data_collection/append_bags_to_lerobot.py \
    --bags-dir /path/to/new_bags \
    --dataset-root /home/ashwin/datasets/CC_sc_port_trial_00 \
    --repo-id Ashwin-s-n/aic_cable_insert_trial_0 \
    --dry-run
    
  pixi run python aic_utils/aic_data_collection/append_bags_to_lerobot.py \
    --bags-dir ~/bags/new_trials \
    --dataset-root ~/datasets/aic_cable \
    --repo-id Ashwin-s-n/aic_cable_insert_trial_0
"""

import argparse
import sys
from pathlib import Path

from tqdm import tqdm

from convert_bags_to_lerobot import (
    DEFAULT_JOINT_NAMES,
    check_insertion_success,
    extract_episode,
    insertion_event_count_from_metadata,
    read_all_messages,
)


def collect_bag_paths(single_bag: str | None, bags_dir: str | None) -> list[str]:
    if single_bag:
        return [str(Path(single_bag).expanduser())]

    if not bags_dir:
        sys.exit("[ERROR] Provide --bag or --bags-dir")

    root = Path(bags_dir).expanduser()
    if not root.exists():
        sys.exit(f"[ERROR] --bags-dir not found: {root}")

    bag_paths = sorted(
        [
            str(p)
            for p in root.iterdir()
            if p.suffix in (".db3", ".mcap") or (p.is_dir() and (p / "metadata.yaml").exists())
        ]
    )

    if not bag_paths:
        sys.exit(f"[ERROR] No bag files found in {root}")

    return bag_paths


def infer_schema_from_dataset(dataset) -> tuple[list[str], list[str], tuple[int, int], bool]:
    features = dataset.features

    if "observation.state" not in features:
        sys.exit("[ERROR] Existing dataset missing observation.state feature")
    if "action" not in features:
        sys.exit("[ERROR] Existing dataset missing action feature")

    state_feature = features["observation.state"]
    state_names = state_feature.get("names") or []

    joint_order = [name[:-4] for name in state_names if name.endswith("/pos")]
    if not joint_order:
        joint_order = DEFAULT_JOINT_NAMES.copy()

    include_wrench = any(name.startswith("wrench/") for name in state_names)

    camera_features = [
        key
        for key in features
        if key.startswith("observation.images.")
    ]
    cameras = [key.split("observation.images.", 1)[1] for key in camera_features]

    image_hw: tuple[int, int] | None = None
    for key in camera_features:
        shape = features[key].get("shape")
        if not shape or len(shape) != 3:
            sys.exit(f"[ERROR] Unexpected shape for {key}: {shape}")
        h, w, c = int(shape[0]), int(shape[1]), int(shape[2])
        if c != 3:
            sys.exit(f"[ERROR] Expected RGB channels=3 for {key}, got {shape}")
        if image_hw is None:
            image_hw = (h, w)
        elif image_hw != (h, w):
            sys.exit(
                "[ERROR] Existing dataset has inconsistent image shapes across cameras: "
                f"{image_hw} vs {(h, w)}"
            )

    if image_hw is None:
        # State-only dataset; value unused because no cameras are requested.
        image_hw = (224, 224)

    action_shape = features["action"].get("shape")
    if not action_shape or len(action_shape) != 1:
        sys.exit(f"[ERROR] Unexpected action shape: {action_shape}")

    action_dim = int(action_shape[0])
    if action_dim != len(joint_order):
        sys.exit(
            "[ERROR] Dataset action dimension does not match inferred joint count: "
            f"action_dim={action_dim}, joints={len(joint_order)} ({joint_order})"
        )

    return joint_order, cameras, image_hw, include_wrench


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Append new ROS2 bags to an existing LeRobot dataset",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--bag", metavar="PATH", help="Path to one ROS2 bag")
    src.add_argument("--bags-dir", metavar="DIR", help="Directory containing ROS2 bags")

    parser.add_argument(
        "--dataset-root",
        required=True,
        help="Path to existing LeRobot dataset root (contains meta/info.json)",
    )
    parser.add_argument(
        "--repo-id",
        required=True,
        help="Repo id used by the existing LeRobot dataset (e.g. user/dataset)",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=None,
        help="Override fps used for resampling. Default: existing dataset fps.",
    )
    parser.add_argument(
        "--action-mode",
        choices=["auto", "next_state", "commanded"],
        default="auto",
        help=(
            "How to generate action: auto (commanded if non-empty command topic exists, else next_state), "
            "next_state (from joint_states), commanded (from /aic_controller/joint_commands)."
        ),
    )
    parser.add_argument(
        "--success-only",
        action="store_true",
        help="Only append bags where /scoring/insertion_event indicates success",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Validate and report, but do not write episodes",
    )

    return parser.parse_args()


def main() -> None:
    args = parse_args()

    dataset_root = Path(args.dataset_root).expanduser()
    if not (dataset_root / "meta" / "info.json").exists():
        sys.exit(f"[ERROR] Not a LeRobot dataset root: {dataset_root}")

    bag_paths = collect_bag_paths(args.bag, args.bags_dir)

    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError:
        sys.exit("[ERROR] lerobot not installed. pip install lerobot")

    if args.dry_run:
        dataset = LeRobotDataset(repo_id=args.repo_id, root=dataset_root)
    else:
        dataset = LeRobotDataset.resume(repo_id=args.repo_id, root=dataset_root)

    joint_order, cameras, image_hw, include_wrench = infer_schema_from_dataset(dataset)
    fps = args.fps if args.fps is not None else dataset.fps

    print("Append-to-LeRobot")
    print(f"  Dataset root   : {dataset_root}")
    print(f"  Repo id        : {args.repo_id}")
    print(f"  Existing eps   : {dataset.num_episodes}")
    print(f"  Existing frames: {dataset.num_frames}")
    print(f"  New bag count  : {len(bag_paths)}")
    print(f"  FPS            : {fps}")
    print(f"  Joint order    : {joint_order}")
    print(f"  Cameras        : {cameras if cameras else 'none'}")
    print(f"  Include wrench : {include_wrench}")
    if args.dry_run:
        print("  [DRY RUN MODE]")

    added = 0
    skipped = 0

    for bag_path in tqdm(bag_paths, desc="Appending bags", unit="bag"):
        print(f"\n  Processing: {Path(bag_path).name}")

        if args.success_only:
            event_count = insertion_event_count_from_metadata(bag_path)
            if event_count == 0:
                print("  [SKIP] No success event found (metadata: insertion_event_count=0)")
                skipped += 1
                continue

        try:
            messages = read_all_messages(bag_path)
        except Exception as exc:
            print(f"  [ERROR] Could not read bag: {exc}")
            skipped += 1
            continue

        if args.success_only:
            ok, reason = check_insertion_success(messages)
            if not ok:
                print(f"  [SKIP] No success event found ({reason})")
                skipped += 1
                continue

        chosen_action_mode = args.action_mode
        if chosen_action_mode == "auto":
            cmd_msgs = messages.get("/aic_controller/joint_commands", [])
            chosen_action_mode = "commanded" if len(cmd_msgs) > 0 else "next_state"

        wrench_topic = None
        if include_wrench:
            if "/fts_broadcaster/wrench_filtered" in messages and messages["/fts_broadcaster/wrench_filtered"]:
                wrench_topic = "/fts_broadcaster/wrench_filtered"
            elif "/fts_broadcaster/wrench" in messages and messages["/fts_broadcaster/wrench"]:
                wrench_topic = "/fts_broadcaster/wrench"

        frames = extract_episode(
            messages=messages,
            joint_order=joint_order,
            fps=fps,
            image_hw=image_hw,
            cameras=cameras,
            include_wrench=include_wrench,
            wrench_topic=wrench_topic,
            action_mode=chosen_action_mode,
        )

        if not frames or len(frames) < 5:
            print(f"  [SKIP] Episode too short ({len(frames) if frames else 0} frames)")
            skipped += 1
            continue

        print(f"  action_mode={chosen_action_mode} frames={len(frames)}")

        if not args.dry_run:
            for frame in frames:
                dataset.add_frame(frame)
            dataset.save_episode()

        added += 1

    if args.dry_run:
        print(f"\nDry-run complete. {added} episodes would be added, {skipped} skipped.")
    else:
        print(f"\nDone. {added} episodes added, {skipped} skipped.")

    if not args.dry_run and added > 0:
        print("Finalizing dataset...")
        dataset.finalize()

    print(f"Dataset root: {dataset_root}")


if __name__ == "__main__":
    main()

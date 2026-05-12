#!/usr/bin/env python3

import argparse
import json
import subprocess
import sys
from pathlib import Path

import cv2


def extract_frame(video_path: Path, frame_index: int, output_path: Path) -> None:
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
      raise RuntimeError(f"Failed to open video: {video_path}")

    cap.set(cv2.CAP_PROP_POS_FRAMES, frame_index)
    ok, frame = cap.read()
    cap.release()

    if not ok:
      raise RuntimeError(f"Failed to read frame {frame_index} from {video_path}")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output_path), frame):
      raise RuntimeError(f"Failed to save extracted frame to {output_path}")


def run_pose_estimator(script_path: Path, obj_path: Path, image_path: Path) -> Path:
    cmd = [
      sys.executable,
      str(script_path),
      "--obj",
      str(obj_path),
      "--image",
      str(image_path),
    ]
    subprocess.run(cmd, check=True)
    return image_path.with_name(f"{image_path.stem}_pose_result.json")


def build_pose_args(pose_json_path: Path):
    payload = json.loads(pose_json_path.read_text())
    tx, ty, tz = payload["tvec"]
    tux, tuy, tuz = payload["rvec"]
    # vpJsonArgumentParser expects vectors as a single JSON array argument.
    return json.dumps([tx, ty, tz, tux, tuy, tuz])


def main():
    parser = argparse.ArgumentParser(
      description="Estimate a pose from a video frame using the old CAD-image matcher and launch ViSP RBT without clicks."
    )
    parser.add_argument("--video", type=Path, required=True, help="Input video path")
    parser.add_argument("--obj", type=Path, required=True, help="OBJ mesh path")
    parser.add_argument("--tracker", type=Path, required=True, help="RBT tracker JSON config path")
    parser.add_argument(
      "--frame",
      type=int,
      default=232,
      help="Frame index to use for automatic pose initialization. Default matches the current aic.webm setup.",
    )
    parser.add_argument(
      "--match-script",
      type=Path,
      default=Path(__file__).with_name("match_cad_image_pose.py"),
      help="Path to the one-shot CAD/image pose estimator.",
    )
    parser.add_argument(
      "--tracker-bin",
      type=Path,
      default=Path("/home/deepak/visp/build/tutorial/tracking/render-based/tutorial-rbt-sequence"),
      help="Path to the ViSP render-based tracker binary.",
    )
    parser.add_argument(
      "--frame-image",
      type=Path,
      default=None,
      help="Optional output path for the extracted frame image.",
    )
    parser.add_argument(
      "--print-only",
      action="store_true",
      help="Only print the tracker command after auto pose estimation.",
    )
    args = parser.parse_args()

    frame_image = args.frame_image
    if frame_image is None:
      frame_image = args.video.parent / f"{args.video.stem}_frame_{args.frame}.png"

    extract_frame(args.video, args.frame, frame_image)
    pose_json_path = run_pose_estimator(args.match_script, args.obj, frame_image)
    pose_arg = build_pose_args(pose_json_path)

    tracker_cmd = [
      str(args.tracker_bin),
      "--tracker",
      str(args.tracker),
      "--color",
      str(args.video),
      "--start",
      str(args.frame),
      "--pose",
      pose_arg,
    ]

    print("Auto pose JSON:", pose_json_path)
    print("Tracker command:")
    print(" ".join(tracker_cmd))

    if not args.print_only:
      subprocess.run(tracker_cmd, check=True)


if __name__ == "__main__":
    main()

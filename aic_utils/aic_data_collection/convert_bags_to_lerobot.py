#!/usr/bin/env python3
"""
AIC ROS2 Bag → LeRobot v2.1 Dataset Converter
==============================================
Converts ROS2 bag files recorded during AIC CheatCode (or teleoperation)
episodes into the LeRobot v2.1 dataset format (Parquet + MP4) ready for
training ACT, Diffusion Policy, or 3D-DFA.

Topics consumed
---------------
  /joint_states                     sensor_msgs/JointState       (state)
    /aic_controller/joint_commands    aic_control_interfaces/JointMotionUpdate (action)
  /center_camera/image              sensor_msgs/Image
  /left_camera/image                sensor_msgs/Image
  /right_camera/image               sensor_msgs/Image
  /fts_broadcaster/wrench_filtered  geometry_msgs/WrenchStamped  (optional)
  /scoring/insertion_event          std_msgs/String              (success filter)

Usage
-----
  # Single bag:
  python convert_bags_to_lerobot.py \\
      --bag /path/to/episode_000.db3 \\
      --output-dir ~/datasets/aic_cable \\
      --repo-id yourname/aic_cable_insert

  # Directory of bags (batch):
  python convert_bags_to_lerobot.py \\
      --bags-dir ~/bags/ \\
      --output-dir ~/datasets/aic_cable \\
      --repo-id yourname/aic_cable_insert \\
      --success-only

  # Just inspect a bag without converting:
  python convert_bags_to_lerobot.py --bag /path/to/episode.db3 --inspect

Requirements
------------
  pip install lerobot opencv-python numpy tqdm
  (rosbag2_py + rclpy come with your ROS2 install)
"""

import argparse
import bisect
import os
import re
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from tqdm import tqdm

# ---------------------------------------------------------------------------
# CONFIG — tweak these to match your robot
# ---------------------------------------------------------------------------

# Exact arm joint order used by the robot URDF/controller.
DEFAULT_JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Camera topics → LeRobot key suffix
CAMERA_TOPICS = {
    "/center_camera/image": "center_camera",
    "/left_camera/image":   "left_camera",
    "/right_camera/image":  "right_camera",
}

WRENCH_TOPICS = ["/fts_broadcaster/wrench_filtered", "/fts_broadcaster/wrench"]

# Native simulated camera resolution from Basler camera macro:
# width=1152, height=1024, format=R8G8B8.
# Output images are resized from this native resolution to DEFAULT_IMAGE_HW.

# Default output image resolution (H, W) — 224 is standard for ViT backbones
DEFAULT_IMAGE_HW = "224x224"

# Policy frequency in Hz — bags are resampled to this rate
DEFAULT_FPS = 30

# Task description stored in the dataset metadata
TASK_DESCRIPTION = "Insert cable connector into socket"

# ---------------------------------------------------------------------------
# ROS2 BAG READING
# ---------------------------------------------------------------------------

def _get_rosbag2():
    try:
        import rosbag2_py
        return rosbag2_py
    except ImportError:
        sys.exit(
            "[ERROR] rosbag2_py not found. Make sure you are running inside "
            "your ROS2 environment: source /opt/ros/<distro>/setup.bash"
        )


def _get_deserializer():
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        return deserialize_message, get_message
    except ImportError:
        sys.exit(
            "[ERROR] rclpy not found. Source your ROS2 workspace first."
        )


def open_bag_reader(bag_path: str):
    """Return an open SequentialReader for the given bag (sqlite3 or mcap)."""
    rosbag2_py = _get_rosbag2()
    reader = rosbag2_py.SequentialReader()
    storage_id = "mcap" if bag_path.endswith(".mcap") else "sqlite3"
    # For a directory-style bag (common in ROS2), detect the storage inside
    if os.path.isdir(bag_path):
        # Detect storage format from metadata.yaml
        metadata_path = os.path.join(bag_path, "metadata.yaml")
        if os.path.exists(metadata_path):
            with open(metadata_path) as f:
                content = f.read()
            storage_id = "mcap" if "mcap" in content else "sqlite3"
        bag_path_str = bag_path
    else:
        bag_path_str = bag_path

    storage_options = rosbag2_py.StorageOptions(
        uri=bag_path_str, storage_id=storage_id
    )
    converter_options = rosbag2_py.ConverterOptions("", "")
    reader.open(storage_options, converter_options)
    return reader


def read_all_messages(bag_path: str) -> dict[str, list[tuple[int, Any]]]:
    """
    Read entire bag into memory as:
        { topic: [(timestamp_ns, msg), ...], ... }
    Timestamps are in nanoseconds.
    """
    rosbag2_py = _get_rosbag2()
    deserialize_message, get_message = _get_deserializer()

    reader = open_bag_reader(bag_path)
    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}

    messages: dict[str, list[tuple[int, Any]]] = defaultdict(list)

    while reader.has_next():
        topic, data, timestamp_ns = reader.read_next()
        if topic not in type_map:
            continue
        try:
            msg_type = get_message(type_map[topic])
            msg = deserialize_message(data, msg_type)
            messages[topic].append((timestamp_ns, msg))
        except Exception as e:
            print(f"  [WARN] Could not deserialize {topic}: {e}")

    return dict(messages)


def inspect_bag(bag_path: str) -> None:
    """Print a summary of all topics + message counts + first message."""
    print(f"\n=== Inspecting bag: {bag_path} ===")
    messages = read_all_messages(bag_path)

    if not messages:
        print("  (empty bag)")
        return

    # Time span
    all_ts = [ts for msgs in messages.values() for ts, _ in msgs]
    t0, t1 = min(all_ts), max(all_ts)
    duration_s = (t1 - t0) / 1e9
    print(f"  Duration: {duration_s:.2f}s  |  Topics: {len(messages)}\n")

    for topic, msgs in sorted(messages.items()):
        msg_type = type(msgs[0][1]).__name__
        print(f"  {topic}")
        print(f"    type={msg_type}  count={len(msgs)}")
        # Show first message structure (top-level fields)
        first_msg = msgs[0][1]
        fields = [f for f in dir(first_msg) if not f.startswith("_")]
        # Filter to non-callable, non-trivial attributes
        shown = []
        for f in fields[:15]:
            try:
                v = getattr(first_msg, f)
                if callable(v):
                    continue
                shown.append(f"{f}={repr(v)[:60]}")
            except Exception:
                pass
        if shown:
            print("    " + "  ".join(shown[:6]))
    print()

# ---------------------------------------------------------------------------
# MESSAGE DECODERS
# ---------------------------------------------------------------------------

def decode_image(msg) -> np.ndarray:
    """Convert sensor_msgs/Image to HxWx3 uint8 RGB numpy array."""
    enc = msg.encoding.lower()
    h, w = msg.height, msg.width
    data = bytes(msg.data)

    if enc in ("rgb8", "rgb", "r8g8b8"):
        arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)
    elif enc in ("bgr8", "bgr"):
        arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)
        arr = arr[:, :, ::-1].copy()
    elif enc in ("rgba8",):
        arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 4)[:, :, :3]
    elif enc in ("bgra8",):
        arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 4)[:, :, ::-1][:, :, :3]
    elif enc in ("mono8",):
        gray = np.frombuffer(data, dtype=np.uint8).reshape(h, w)
        arr = np.stack([gray, gray, gray], axis=-1)
    elif enc in ("16uc1",):
        depth = np.frombuffer(data, dtype=np.uint16).reshape(h, w)
        norm = (depth / depth.max() * 255).astype(np.uint8)
        arr = np.stack([norm, norm, norm], axis=-1)
    elif enc.startswith("bayer"):
        raw = np.frombuffer(data, dtype=np.uint8).reshape(h, w)
        arr = cv2.cvtColor(raw, cv2.COLOR_BayerBG2RGB)
    else:
        assert False, f"Unrecognized image encoding in decode_image(): {enc!r}"

    return arr


def decode_joint_state(msg) -> tuple[list[str], np.ndarray, np.ndarray]:
    """Returns (names, positions, velocities) from sensor_msgs/JointState."""
    names = list(msg.name)
    pos = np.array(msg.position, dtype=np.float64)
    vel = np.array(msg.velocity, dtype=np.float64) if msg.velocity else np.zeros_like(pos)
    return names, pos, vel


def decode_joint_trajectory(msg) -> np.ndarray | None:
    """Extract first point positions from trajectory_msgs/JointTrajectory."""
    if not msg.points:
        return None
    return np.array(msg.points[0].positions, dtype=np.float64)


def decode_joint_motion_update(msg, n_dof: int) -> np.ndarray | None:
    """Extract commanded joint positions from aic_control_interfaces/JointMotionUpdate."""
    if not hasattr(msg, "target_state"):
        return None
    target_state = msg.target_state
    if not hasattr(target_state, "positions"):
        return None
    if not target_state.positions:
        return None

    positions = np.array(target_state.positions, dtype=np.float64)
    if positions.size < n_dof:
        padded = np.zeros(n_dof, dtype=np.float64)
        padded[: positions.size] = positions
        return padded
    if positions.size > n_dof:
        return positions[:n_dof]
    return positions


def decode_wrench(msg) -> np.ndarray:
    """Returns 6-vector [fx, fy, fz, tx, ty, tz] from WrenchStamped."""
    w = msg.wrench
    return np.array([
        w.force.x, w.force.y, w.force.z,
        w.torque.x, w.torque.y, w.torque.z,
    ], dtype=np.float64)


def check_insertion_success(messages: dict) -> tuple[bool, str]:
    """Return (is_success, reason) from /scoring/insertion_event messages."""
    event_msgs = messages.get("/scoring/insertion_event", [])
    if not event_msgs:
        return False, "no /scoring/insertion_event messages"

    failure_tokens = (
        "fail",
        "failed",
        "timeout",
        "abort",
        "canceled",
        "cancelled",
        "error",
        "not inserted",
    )
    success_tokens = ("success", "inserted", "complete")

    observed_values: list[str] = []
    for _, msg in event_msgs:
        raw = msg.data if hasattr(msg, "data") else str(msg)
        data = str(raw).strip()
        data_l = data.lower()
        observed_values.append(data)

        if any(tok in data_l for tok in success_tokens):
            return True, f"matched success keyword in event: {data!r}"

        if any(tok in data_l for tok in failure_tokens):
            continue

        # In AIC engine bags, successful insertion events are often published
        # as a target frame/path string (e.g. "/nic_card_mount_0/sfp_port_0").
        if data.startswith("/") and "port" in data_l:
            return True, f"matched target path style event: {data!r}"

        if data:
            return True, f"accepted non-empty insertion event: {data!r}"

    sample = observed_values[:3]
    return False, f"only failure-like insertion events found: {sample!r}"


def insertion_event_count_from_metadata(bag_path: str) -> int | None:
    """
    Return /scoring/insertion_event message_count from metadata.yaml if available.
    Returns None when unavailable/unparseable.
    """
    bag_dir = Path(bag_path)
    if bag_dir.is_file():
        bag_dir = bag_dir.parent

    metadata_path = bag_dir / "metadata.yaml"
    if not metadata_path.exists():
        return None

    try:
        text = metadata_path.read_text(errors="ignore")
    except Exception:
        return None

    match = re.search(
        r"name:\s*/scoring/insertion_event[\s\S]*?message_count:\s*(\d+)",
        text,
    )
    if not match:
        return 0
    return int(match.group(1))


def detect_available_cameras_from_metadata(bag_paths: list[str]) -> list[str]:
    """Return camera keys present in any bag metadata, preserving requested order."""
    available_keys: set[str] = set()
    for bag_path in bag_paths:
        bag_dir = Path(bag_path)
        if bag_dir.is_file():
            bag_dir = bag_dir.parent
        metadata_path = bag_dir / "metadata.yaml"
        if not metadata_path.exists():
            continue

        try:
            text = metadata_path.read_text(errors="ignore")
        except Exception:
            continue

        for topic, key in CAMERA_TOPICS.items():
            if topic in text:
                available_keys.add(key)

    return [key for key in CAMERA_TOPICS.values() if key in available_keys]


def detect_available_wrench_topic_from_metadata(bag_paths: list[str]) -> str | None:
    """Return the first wrench topic found in any bag metadata."""
    for bag_path in bag_paths:
        bag_dir = Path(bag_path)
        if bag_dir.is_file():
            bag_dir = bag_dir.parent
        metadata_path = bag_dir / "metadata.yaml"
        if not metadata_path.exists():
            continue

        try:
            text = metadata_path.read_text(errors="ignore")
        except Exception:
            continue

        for topic in WRENCH_TOPICS:
            if topic in text:
                return topic

    return None

# ---------------------------------------------------------------------------
# TEMPORAL ALIGNMENT
# ---------------------------------------------------------------------------

def nearest_message(sorted_timestamps: list[int], query_ns: int) -> int:
    """Return index of the message with timestamp nearest to query_ns."""
    if not sorted_timestamps:
        return -1
    idx = bisect.bisect_left(sorted_timestamps, query_ns)
    if idx == 0:
        return 0
    if idx >= len(sorted_timestamps):
        return len(sorted_timestamps) - 1
    before = sorted_timestamps[idx - 1]
    after = sorted_timestamps[idx]
    return idx - 1 if abs(query_ns - before) <= abs(query_ns - after) else idx


def resample_to_fps(
    joint_state_msgs: list[tuple[int, Any]],
    fps: int,
) -> list[int]:
    """
    Given all (timestamp_ns, msg) for /joint_states, return a list of
    nanosecond timestamps spaced at 1/fps intervals covering the episode.
    """
    if not joint_state_msgs:
        return []
    t0 = joint_state_msgs[0][0]
    t1 = joint_state_msgs[-1][0]
    dt_ns = int(1e9 / fps)
    return list(range(t0, t1 + dt_ns, dt_ns))

# ---------------------------------------------------------------------------
# JOINT ORDERING HELPER
# ---------------------------------------------------------------------------

def ordered_positions(
    names: list[str],
    positions: np.ndarray,
    joint_order: list[str],
) -> np.ndarray:
    """Reorder joint positions to match joint_order. Fills 0 for missing joints."""
    name_to_pos = dict(zip(names, positions))
    return np.array(
        [name_to_pos.get(j, 0.0) for j in joint_order], dtype=np.float32
    )

# ---------------------------------------------------------------------------
# MAIN CONVERSION LOGIC
# ---------------------------------------------------------------------------

def extract_episode(
    messages: dict,
    joint_order: list[str],
    fps: int,
    image_hw: tuple[int, int],
    cameras: list[str],
    include_wrench: bool,
    wrench_topic: str | None,
    action_mode: str,  # "next_state" or "commanded"
) -> list[dict] | None:
    """
    Convert raw bag messages into a list of frame dicts compatible with
    LeRobotDataset.add_frame().

    Returns None if the episode has no usable data.
    """
    js_msgs = messages.get("/joint_states", [])
    if len(js_msgs) < 2:
        print("  [SKIP] Not enough /joint_states messages")
        return None

    # Build per-topic sorted timestamp lists for fast lookup
    ts_maps: dict[str, list[int]] = {}
    for topic, msgs in messages.items():
        ts_maps[topic] = [ts for ts, _ in msgs]

    # Resample timeline to target FPS
    frame_times_ns = resample_to_fps(js_msgs, fps)
    if not frame_times_ns:
        return None

    n_dof = len(joint_order)
    try:
        from aic_control_interfaces.msg import JointMotionUpdate
    except Exception:
        JointMotionUpdate = None

    frames = []

    for frame_ts_ns in frame_times_ns:
        frame: dict[str, np.ndarray] = {}
        frame["task"] = TASK_DESCRIPTION

        # ── STATE: current joint positions + velocities ─────────────────
        js_ts = ts_maps["/joint_states"]
        js_idx = nearest_message(js_ts, frame_ts_ns)
        _, js_msg = js_msgs[js_idx]
        js_names, js_pos, js_vel = decode_joint_state(js_msg)

        pos_ordered = ordered_positions(js_names, js_pos, joint_order)
        vel_ordered = ordered_positions(js_names, js_vel, joint_order)

        if include_wrench:
            # Keep state shape stable across all episodes even when a bag has no wrench samples.
            if wrench_topic and wrench_topic in messages:
                wrench_msgs = messages[wrench_topic]
                w_idx = nearest_message(ts_maps[wrench_topic], frame_ts_ns)
                wrench = decode_wrench(wrench_msgs[w_idx][1])
            else:
                wrench = np.zeros(6, dtype=np.float64)
            state_vec = np.concatenate([pos_ordered, vel_ordered, wrench]).astype(np.float32)
        else:
            state_vec = np.concatenate([pos_ordered, vel_ordered]).astype(np.float32)

        frame["observation.state"] = state_vec

        # ── ACTION ───────────────────────────────────────────────────────
        if action_mode == "commanded" and "/aic_controller/joint_commands" in messages:
            cmd_msgs = messages["/aic_controller/joint_commands"]
            cmd_ts = ts_maps["/aic_controller/joint_commands"]
            cmd_idx = nearest_message(cmd_ts, frame_ts_ns)
            cmd_msg = cmd_msgs[cmd_idx][1]
            msg_type = type(cmd_msg).__name__

            is_joint_motion_update = (
                (JointMotionUpdate is not None and isinstance(cmd_msg, JointMotionUpdate))
                or hasattr(cmd_msg, "target_state")
            )

            if is_joint_motion_update:
                cmd_pos = decode_joint_motion_update(cmd_msg, n_dof)
                action = cmd_pos.astype(np.float32) if cmd_pos is not None else pos_ordered.copy()
            elif "JointState" in msg_type:
                cmd_names, cmd_pos, _ = decode_joint_state(cmd_msg)
                action = ordered_positions(cmd_names, cmd_pos, joint_order)
            elif "JointTrajectory" in msg_type:
                pts = decode_joint_trajectory(cmd_msg)
                cmd_names = list(cmd_msg.joint_names)
                action = ordered_positions(cmd_names, pts, joint_order) if pts is not None else pos_ordered.copy()
            else:
                # Unknown command type — fall back to current position
                action = pos_ordered.copy()
        else:
            # next_state mode: action = joint positions one policy step ahead
            dt_ns = int(1e9 / fps)
            next_ts = frame_ts_ns + dt_ns
            next_idx = nearest_message(js_ts, next_ts)
            _, next_js_msg = js_msgs[min(next_idx, len(js_msgs) - 1)]
            n_names, n_pos, _ = decode_joint_state(next_js_msg)
            action = ordered_positions(n_names, n_pos, joint_order)

        frame["action"] = action.astype(np.float32)

        # ── IMAGES ───────────────────────────────────────────────────────
        H, W = image_hw
        for topic, key in CAMERA_TOPICS.items():
            if key not in cameras:
                continue
            if topic not in messages:
                frame[f"observation.images.{key}"] = np.zeros((H, W, 3), dtype=np.uint8)
                continue

            cam_ts = ts_maps[topic]
            cam_idx = nearest_message(cam_ts, frame_ts_ns)
            try:
                img = decode_image(messages[topic][cam_idx][1])
                if img.shape[:2] != (H, W):
                    img = cv2.resize(img, (W, H), interpolation=cv2.INTER_LINEAR)
                frame[f"observation.images.{key}"] = img  # HxWx3 uint8 RGB
            except Exception as e:
                print(f"  [WARN] Camera {topic} frame decode error: {e}")
                frame[f"observation.images.{key}"] = np.zeros((H, W, 3), dtype=np.uint8)

        frames.append(frame)

    return frames if frames else None


def build_features(
    joint_order: list[str],
    cameras: list[str],
    image_hw: tuple[int, int],
    include_wrench: bool,
) -> dict:
    """Build the LeRobot features dict."""
    n_dof = len(joint_order)
    state_dim = n_dof * 2 + (6 if include_wrench else 0)
    H, W = image_hw

    pos_names = [f"{j}/pos" for j in joint_order]
    vel_names = [f"{j}/vel" for j in joint_order]
    state_names = pos_names + vel_names
    if include_wrench:
        state_names += ["wrench/fx", "wrench/fy", "wrench/fz",
                        "wrench/tx", "wrench/ty", "wrench/tz"]

    features = {
        "observation.state": {
            "dtype": "float32",
            "shape": (state_dim,),
            "names": state_names,
        },
        "action": {
            "dtype": "float32",
            "shape": (n_dof,),
            "names": [f"{j}/pos" for j in joint_order],
        },
    }

    for cam_key in cameras:
        topic = next(
            (t for t, k in CAMERA_TOPICS.items() if k == cam_key), None
        )
        if topic is not None:
            features[f"observation.images.{cam_key}"] = {
                "dtype": "video",
                "shape": (H, W, 3),
                "names": ["height", "width", "rgb"],
            }

    return features


def convert_bag(
    bag_path: str,
    dataset,
    joint_order: list[str],
    fps: int,
    image_hw: tuple[int, int],
    cameras: list[str],
    include_wrench: bool,
    wrench_topic: str | None,
    action_mode: str,
    success_only: bool,
) -> bool:
    """
    Convert one bag file, appending its episode to the dataset.
    Returns True if the episode was added, False if skipped.
    """
    print(f"\n  Processing: {Path(bag_path).name}")

    if success_only:
        event_count = insertion_event_count_from_metadata(bag_path)
        if event_count == 0:
            print("  [SKIP] No success event found (metadata: insertion_event_count=0)")
            return False

    try:
        messages = read_all_messages(bag_path)
    except Exception as e:
        print(f"  [ERROR] Could not read bag: {e}")
        return False

    if success_only:
        is_success, success_reason = check_insertion_success(messages)
        if not is_success:
            print(f"  [SKIP] No success event found ({success_reason})")
            return False

    frames = extract_episode(
        messages=messages,
        joint_order=joint_order,
        fps=fps,
        image_hw=image_hw,
        cameras=cameras,
        include_wrench=include_wrench,
        wrench_topic=wrench_topic,
        action_mode=action_mode,
    )

    if frames is None or len(frames) < 5:
        print(f"  [SKIP] Episode too short ({len(frames) if frames else 0} frames)")
        return False

    for frame in frames:
        dataset.add_frame(frame)

    dataset.save_episode()
    print(f"  [OK] {len(frames)} frames saved")
    return True


def validate_bag(
    bag_path: str,
    joint_order: list[str],
    fps: int,
    image_hw: tuple[int, int],
    include_wrench: bool,
    wrench_topic: str | None,
    action_mode: str,
) -> bool:
    """Validate one bag by extracting frames and printing a detailed dry-run report."""
    print(f"\n=== Validation Report: {Path(bag_path).name} ===")

    try:
        messages = read_all_messages(bag_path)
    except Exception as e:
        print(f"[ERROR] Could not read bag for validation: {e}")
        return False

    frames = extract_episode(
        messages=messages,
        joint_order=joint_order,
        fps=fps,
        image_hw=image_hw,
        cameras=list(CAMERA_TOPICS.values()),
        include_wrench=include_wrench,
        wrench_topic=wrench_topic,
        action_mode=action_mode,
    )

    if not frames:
        print("[FAIL] No frames could be extracted from this bag.")
        return False

    sampled_frames = frames[:10]
    n_dof = len(joint_order)

    state_matrix = np.stack([f["observation.state"] for f in sampled_frames], axis=0)
    action_matrix = np.stack([f["action"] for f in sampled_frames], axis=0)

    joint_positions = state_matrix[:, :n_dof]
    joint_min = joint_positions.min(axis=0)
    joint_max = joint_positions.max(axis=0)

    action_differs_from_state = bool(
        np.any(np.abs(action_matrix - joint_positions) > 1e-6)
    )

    camera_status: dict[str, bool] = {}
    for cam_key in CAMERA_TOPICS.values():
        cam_field = f"observation.images.{cam_key}"
        available = all(cam_field in f for f in sampled_frames)
        non_black = False
        if available:
            non_black = any(np.any(f[cam_field] > 0) for f in sampled_frames)
        camera_status[cam_key] = available and non_black

    wrench_non_zero = False
    wrench_msgs = messages.get("/fts_broadcaster/wrench_filtered", [])
    for _, wrench_msg in wrench_msgs:
        if np.any(np.abs(decode_wrench(wrench_msg)) > 1e-9):
            wrench_non_zero = True
            break

    insertion_msgs = messages.get("/scoring/insertion_event", [])
    insertion_values = []
    for _, msg in insertion_msgs:
        insertion_values.append(str(getattr(msg, "data", msg)))

    print(f"Frames that would be generated at {fps} FPS: {len(frames)}")
    print(f"State vector shape: {state_matrix.shape[1:]}")
    for i, joint_name in enumerate(joint_order):
        print(
            f"  {joint_name}: min={joint_min[i]:.6f}, max={joint_max[i]:.6f}"
        )
    print(f"Action vector shape: {action_matrix.shape[1:]}")
    print(f"Action differs from state joint positions: {action_differs_from_state}")

    print("Camera frame validity (non-black):")
    for cam_key in CAMERA_TOPICS.values():
        print(f"  {cam_key}: {camera_status[cam_key]}")

    print(f"Wrench values non-zero: {wrench_non_zero}")
    print(f"/scoring/insertion_event found: {bool(insertion_values)}")
    if insertion_values:
        unique_values = sorted(set(insertion_values))
        print(f"/scoring/insertion_event value(s): {unique_values}")

    print("Validation processed first 10 extracted frames and did not write dataset output.")
    return True

# ---------------------------------------------------------------------------
# CLI ENTRY POINT
# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Convert AIC ROS2 bags to LeRobot v2.1 dataset format",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    src = p.add_mutually_exclusive_group()
    src.add_argument(
        "--bag", metavar="PATH",
        help="Path to a single ROS2 bag file or directory",
    )
    src.add_argument(
        "--bags-dir", metavar="DIR",
        help="Directory containing multiple bags (one per episode)",
    )

    p.add_argument(
        "--output-dir", default="~/datasets/aic_cable",
        help="Local path for the LeRobot dataset (default: ~/datasets/aic_cable)",
    )
    p.add_argument(
        "--repo-id", default="yourname/aic_cable_insert",
        help="HuggingFace repo id (user/dataset-name)",
    )
    p.add_argument(
        "--fps", type=int, default=DEFAULT_FPS,
        help=f"Target policy frequency in Hz (default: {DEFAULT_FPS})",
    )
    p.add_argument(
        "--image-size", default=DEFAULT_IMAGE_HW,
        help="Output image size as HxW (default: DEFAULT_IMAGE_HW)",
    )
    p.add_argument(
        "--cameras", nargs="+",
        default=list(CAMERA_TOPICS.values()),
        help="Camera keys to include (default: all three)",
    )
    p.add_argument(
        "--no-wrench", action="store_true",
        help="Exclude force/torque from observation state",
    )
    p.add_argument(
        "--action-mode", choices=["next_state", "commanded"],
        default="commanded",
        help=(
            "next_state: action = next joint positions from /joint_states. "
            "commanded: action = /aic_controller/joint_commands. "
            "(default: commanded)"
        ),
    )
    p.add_argument(
        "--success-only", action="store_true",
        help="Only convert bags where /scoring/insertion_event reports success",
    )
    p.add_argument(
        "--joint-names", nargs="+", default=None,
        help="Explicit joint names in order (auto-detected from bag if omitted)",
    )
    p.add_argument(
        "--push-to-hub", action="store_true",
        help="Upload the finished dataset to HuggingFace Hub",
    )
    p.add_argument(
        "--inspect", action="store_true",
        help="Print bag contents and exit without converting",
    )
    p.add_argument(
        "--validate", action="store_true",
        help="Validate first bag only and print a detailed dry-run report without writing a dataset",
    )

    return p.parse_args()


def main() -> None:
    args = parse_args()

    # Resolve image size
    try:
        h_str, w_str = args.image_size.lower().replace("x", " ").split()
        image_hw = (int(h_str), int(w_str))
    except Exception:
        sys.exit(f"[ERROR] Invalid --image-size: {args.image_size!r}. Use format HxW e.g. 224x224")

    # Collect bag paths
    if args.bag:
        bag_paths = [args.bag]
    elif args.bags_dir:
        bags_dir = Path(args.bags_dir).expanduser()
        # Support both directory-style bags and .db3/.mcap files
        bag_paths = sorted([
            str(p) for p in bags_dir.iterdir()
            if p.suffix in (".db3", ".mcap") or (p.is_dir() and (p / "metadata.yaml").exists())
        ])
        if not bag_paths:
            sys.exit(f"[ERROR] No bag files found in {bags_dir}")
        print(f"Found {len(bag_paths)} bag(s) in {bags_dir}")
    else:
        sys.exit("[ERROR] Provide --bag or --bags-dir")

    available_cameras = detect_available_cameras_from_metadata(bag_paths)
    available_wrench_topic = None if args.no_wrench else detect_available_wrench_topic_from_metadata(bag_paths)
    if args.cameras:
        cameras = [camera for camera in args.cameras if camera in available_cameras]
    else:
        cameras = available_cameras

    if not cameras:
        print("[INFO] No camera topics found in bag metadata; exporting state/action only.")
    elif cameras != args.cameras:
        print(f"[INFO] Using camera topics found in bags: {cameras}")

    include_wrench = available_wrench_topic is not None and not args.no_wrench
    if not args.no_wrench and available_wrench_topic is None:
        print("[INFO] No wrench topic found in bag metadata; exporting state/action only.")
    elif available_wrench_topic is not None:
        print(f"[INFO] Using wrench topic found in bags: {available_wrench_topic}")

    # Inspect mode
    if args.inspect:
        for bp in bag_paths:
            inspect_bag(bp)
        return

    # Joint order
    joint_order = args.joint_names or DEFAULT_JOINT_NAMES

    if args.validate:
        if len(bag_paths) > 1:
            print(f"[INFO] --validate set: using first bag only: {bag_paths[0]}")
        validate_bag(
            bag_path=bag_paths[0],
            joint_order=joint_order,
            fps=args.fps,
            image_hw=image_hw,
            include_wrench=include_wrench,
            wrench_topic=available_wrench_topic,
            action_mode=args.action_mode,
        )
        return

    # Build dataset
    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError:
        sys.exit("[ERROR] lerobot not installed. pip install lerobot")

    output_dir = Path(args.output_dir).expanduser()
    features = build_features(
        joint_order=joint_order,
        cameras=cameras,
        image_hw=image_hw,
        include_wrench=include_wrench,
    )

    print(f"\nCreating dataset at: {output_dir}")
    print(f"  repo_id  : {args.repo_id}")
    print(f"  fps      : {args.fps}")
    print(f"  features : {list(features.keys())}")
    print(f"  cameras  : {cameras}")
    print(f"  wrench_topic : {available_wrench_topic if include_wrench else 'no'}")
    print(f"  wrench   : {'yes' if include_wrench else 'no'}")
    print(f"  action   : {args.action_mode}")

    dataset = LeRobotDataset.create(
        repo_id=args.repo_id,
        fps=args.fps,
        root=output_dir,
        features=features,
        image_writer_threads=4,
        image_writer_processes=0,
    )

    # Convert bags
    added = 0
    skipped = 0

    for bag_path in tqdm(bag_paths, desc="Converting bags", unit="bag"):
        ok = convert_bag(
            bag_path=bag_path,
            dataset=dataset,
            joint_order=joint_order,
            fps=args.fps,
            image_hw=image_hw,
            cameras=cameras,
            include_wrench=include_wrench,
            wrench_topic=available_wrench_topic,
            action_mode=args.action_mode,
            success_only=args.success_only,
        )
        if ok:
            added += 1
        else:
            skipped += 1

    print(f"\nDone. {added} episodes added, {skipped} skipped.")

    if added == 0:
        print("[WARN] No episodes were added. Check --success-only or bag contents.")
        return

    # Finalize parquet and metadata writers for this LeRobot version.
    print("Finalizing dataset...")
    dataset.finalize()

    print(f"\nDataset saved to: {output_dir}")
    print(f"  Total episodes : {dataset.num_episodes}")
    print(f"  Total frames   : {dataset.num_frames}")

    if args.push_to_hub:
        print("\nPushing to HuggingFace Hub...")
        dataset.push_to_hub()
        print(f"Uploaded: https://huggingface.co/datasets/{args.repo_id}")


# ---------------------------------------------------------------------------
# STANDALONE HELPERS (run directly for quick checks)
# ---------------------------------------------------------------------------

def print_joint_names_in_bag(bag_path: str) -> None:
    """Quick helper to print joint names from a single bag."""
    messages = read_all_messages(bag_path)
    js_msgs = messages.get("/joint_states", [])
    if js_msgs:
        names, pos, _ = decode_joint_state(js_msgs[0][1])
        print("Joint names :", names)
        print("Positions[0]:", pos)
    else:
        print("No /joint_states topic found")


if __name__ == "__main__":
    main()

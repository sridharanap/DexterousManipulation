#!/usr/bin/env python3
"""
AIC Episode Recorder (Engine-Orchestrated)
==========================================
Records one ROS2 bag per trial while AIC engine handles trial orchestration.

This script does NOT trigger /insert_cable and does NOT call reset services.
It only records data and segments episodes using /scoring/insertion_event
(or timeout fallback when no event arrives).

Expected workflow
-----------------
1) Launch simulation + engine in container:
   ros2 launch aic_bringup aic_gz_bringup.launch.py ground_truth:=true start_aic_engine:=true

2) Launch policy node in pixi env:
   pixi run ros2 run aic_model aic_model --ros-args -p use_sim_time:=true -p policy:=aic_example_policies.ros.CheatCode

3) Run this recorder in pixi env:
   pixi run python aic_utils/aic_data_collection/record_episodes.py --n-success 10 --min-score-threshold 85 --output-dir ~/bags/aic_engine_trials
"""

import argparse
import csv
import json
import re
import signal
import shutil
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path

DEFAULT_RECORD_TOPICS = [
    "/joint_states",
    "/aic_controller/joint_commands",
    "/aic_controller/pose_commands",
    "/aic_controller/controller_state",
    "/center_camera/image",
    "/left_camera/image",
    "/right_camera/image",
    "/fts_broadcaster/wrench_filtered",
    "/fts_broadcaster/wrench",
    "/scoring/insertion_event",
    "/scoring/tf",
    "/aic/gazebo/contacts/off_limit",
    "/tf",
    "/tf_static",
    "/clock",
]

DEFAULT_TIMEOUT_S = 3600
DEFAULT_STARTUP_TIMEOUT_S = 30
DEFAULT_INTER_EPISODE_DELAY_S = 0.5
DEFAULT_SCORE_WAIT_TIMEOUT_S = 120
POLL_INTERVAL_S = 0.2
RECORD_START_GRACE_S = 1.5

SUCCESS_TOKENS = ("success", "inserted", "complete")
FAILURE_TOKENS = (
    "fail",
    "failed",
    "timeout",
    "abort",
    "canceled",
    "cancelled",
    "error",
    "not inserted",
)


@dataclass
class EpisodeResult:
    status: str
    event_payload: str
    duration_s: float
    bag_path: Path
    score: float | None = None


def classify_insertion_event(payload: str | None) -> str:
    if payload is None:
        return "timeout"

    data = payload.strip()
    data_l = data.lower()

    if any(token in data_l for token in FAILURE_TOKENS):
        return "failure"
    if any(token in data_l for token in SUCCESS_TOKENS):
        return "success"

    # AIC often publishes successful insertion as a target path string
    # like '/nic_card_mount_0/sfp_port_0' on /scoring/insertion_event.
    if data.startswith("/") and "port" in data_l:
        return "success"

    # Non-empty insertion event with no failure token: treat as success.
    if data:
        return "success"

    return "failure"


_ROSBAG2_PY_RECORD_SCRIPT = r"""
import json
import signal
import sys
import os
import tempfile

import rosbag2_py

uri = sys.argv[1]
storage_id = sys.argv[2]
topics = json.loads(sys.argv[3])

uri = sys.argv[1]
storage_id = sys.argv[2]
topics = json.loads(sys.argv[3])

MCAP_CONFIG_PATH = "aic_utils/aic_data_collection/rosbag_mcap_config.yaml"

recorder = rosbag2_py.Recorder()

storage_options = rosbag2_py.StorageOptions(
    uri=uri, 
    storage_id=storage_id,
    storage_preset_profile="zstd_fast"
)
record_options = rosbag2_py.RecordOptions()
record_options.use_sim_time = True
record_options.topics = topics
record_options.all_topics = False

def _sigint_handler(_sig, _frame):
    try:
        recorder.cancel()
    except Exception:
        pass


signal.signal(signal.SIGINT, _sigint_handler)
recorder.record(storage_options, record_options, "aic_episode_recorder")
"""


def rosbag2_py_record_cmd(
    output_path: Path, topics: list[str], storage_id: str
) -> list[str]:
    return [
        "python",
        "-u",
        "-c",
        _ROSBAG2_PY_RECORD_SCRIPT,
        str(output_path),
        storage_id,
        json.dumps(topics),
    ]

class TrialEventMonitor:
    SCORE_RE = re.compile(
        r"Finished scoring trial, total score is:\s*([0-9]+(?:\.[0-9]+)?)"
    )

    def __init__(self) -> None:
        import rclpy
        from aic_control_interfaces.msg import JointMotionUpdate, MotionUpdate
        from rcl_interfaces.msg import Log
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._did_init = False
        if not rclpy.ok():
            rclpy.init(args=None)
            self._did_init = True

        self._node = Node("aic_episode_recorder_monitor")
        self._events: list[str] = []
        self._scores: list[float] = []
        self._completed_count = 0
        self._last_joint_msg_wall_t: float | None = None
        self._joint_cmd_count = 0
        self._pose_cmd_count = 0

        def _joint_cb(_: JointState) -> None:
            self._last_joint_msg_wall_t = time.monotonic()

        def _event_cb(msg: String) -> None:
            self._events.append(str(msg.data))

        def _joint_cmd_cb(_: JointMotionUpdate) -> None:
            self._joint_cmd_count += 1

        def _pose_cmd_cb(_: MotionUpdate) -> None:
            self._pose_cmd_count += 1

        def _rosout_cb(msg: Log) -> None:
            # Keep callback work minimal to handle high-volume /rosout safely.
            text = str(msg.msg)
            if "Cable transitioning to COMPLETED state" in text:
                self._completed_count += 1

            if "Finished scoring trial, total score is:" not in text:
                return

            match = self.SCORE_RE.search(text)
            if not match:
                return

            try:
                self._scores.append(float(match.group(1)))
            except ValueError:
                pass

        self._node.create_subscription(JointState, "/joint_states", _joint_cb, 10)
        self._node.create_subscription(
            String, "/scoring/insertion_event", _event_cb, 50
        )
        self._node.create_subscription(
            JointMotionUpdate, "/aic_controller/joint_commands", _joint_cmd_cb, 50
        )
        self._node.create_subscription(
            MotionUpdate, "/aic_controller/pose_commands", _pose_cmd_cb, 50
        )

        rosout_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2000,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._node.create_subscription(Log, "/rosout", _rosout_cb, rosout_qos)

    @property
    def event_count(self) -> int:
        return len(self._events)

    @property
    def command_count(self) -> int:
        return self._joint_cmd_count + self._pose_cmd_count

    @property
    def score_count(self) -> int:
        return len(self._scores)

    @property
    def completed_count(self) -> int:
        return self._completed_count

    def poll_once(self) -> None:
        # rosout data is consumed by existing spin_once calls in this monitor.
        return

    def wait_for_new_completed(
        self, completed_count_before: int, timeout_s: float
    ) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._rclpy.spin_once(self._node, timeout_sec=POLL_INTERVAL_S)
            if self.completed_count > completed_count_before:
                return True
        return False

    def wait_for_new_score(
        self, score_count_before: int, timeout_s: float
    ) -> float | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._rclpy.spin_once(self._node, timeout_sec=POLL_INTERVAL_S)
            if self.score_count > score_count_before:
                return self._scores[score_count_before]
        return None

    def score_at(self, index: int) -> float | None:
        if 0 <= index < len(self._scores):
            return self._scores[index]
        return None

    def close(self) -> None:
        # No standalone resources; lifecycle managed by shutdown().
        return

    def wait_for_joint_stream(self, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._rclpy.spin_once(self._node, timeout_sec=POLL_INTERVAL_S)
            if self._last_joint_msg_wall_t is not None:
                return True
        return False

    def wait_for_new_insertion_event(
        self, event_count_before: int, timeout_s: float
    ) -> str | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._rclpy.spin_once(self._node, timeout_sec=POLL_INTERVAL_S)
            if len(self._events) > event_count_before:
                return self._events[event_count_before]
        return None

    def poll_new_insertion_event(self, event_count_before: int) -> str | None:
        self._rclpy.spin_once(self._node, timeout_sec=POLL_INTERVAL_S)
        if len(self._events) > event_count_before:
            return self._events[event_count_before]
        return None

    def wait_for_new_command(self, command_count_before: int, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._rclpy.spin_once(self._node, timeout_sec=POLL_INTERVAL_S)
            if self.command_count > command_count_before:
                return True
        return False

    def wait_for_trial_activity(
        self,
        command_count_before: int,
        event_count_before: int,
        timeout_s: float,
    ) -> str:
        """Wait for either new controller command traffic or a new insertion event."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._rclpy.spin_once(self._node, timeout_sec=POLL_INTERVAL_S)
            if self.command_count > command_count_before:
                return "command"
            if self.event_count > event_count_before:
                return "event"
        return "timeout"

    def shutdown(self) -> None:
        self._node.destroy_node()
        if self._did_init:
            self._rclpy.shutdown()


def record_episode(
    episode_idx: int,
    output_dir: Path,
    monitor: TrialEventMonitor,
    topics: list[str],
    storage_id: str,
    timeout_s: float,
    score_wait_timeout_s: float,
    min_score_threshold: float | None,
    dry_run: bool,
) -> EpisodeResult:
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    bag_path = output_dir / f"bag_trial_{episode_idx:04d}_{timestamp}"
    cmd = rosbag2_py_record_cmd(bag_path, topics, storage_id)

    print(f"\n  Episode {episode_idx:04d}: recording -> {bag_path}")
    print(
        "    cmd: rosbag2_py recorder"
        f" (storage={storage_id}, use_sim_time=true, topics={len(topics)})"
    )

    if dry_run:
        time.sleep(0.2)
        return EpisodeResult("success", "dry_run", 0.2, bag_path)

    start_event_count = monitor.event_count
    start_completed_count = monitor.completed_count
    start_score_count = monitor.score_count
    t_start = time.monotonic()
    print(f"    recording process starting at {time.strftime('%H:%M:%S')}")

    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )

    # Fail fast if ros2 bag exits immediately (e.g. missing storage plugin).
    time.sleep(RECORD_START_GRACE_S)
    if proc.poll() is not None:
        stderr_text = ""
        if proc.stderr is not None:
            try:
                stderr_text = proc.stderr.read().decode(errors="ignore").strip()
            except Exception:
                stderr_text = ""

        msg = (
            stderr_text.splitlines()[-1]
            if stderr_text
            else "ros2 bag exited immediately"
        )
        print(f"    -> failure (record start failed: {msg})")
        return EpisodeResult(
            "failure", f"record_start_failed: {msg}", RECORD_START_GRACE_S, bag_path
        )

    deadline = time.monotonic() + timeout_s
    event_payload: str | None = None
    observed_score: float | None = None
    status = "timeout"
    while time.monotonic() < deadline:
        event_payload = monitor.poll_new_insertion_event(start_event_count)
        if event_payload is not None:
            status = classify_insertion_event(event_payload)
            break

        if monitor.completed_count > start_completed_count:
            event_payload = "engine_cable_completed"
            status = "success"
            break

        if monitor.score_count > start_score_count:
            observed_score = monitor.score_at(start_score_count)
            event_payload = "engine_score_reported"
            status = "success"
            break

    # Give rosbag writer a moment to flush before stopping.
    time.sleep(0.5)
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()

    stderr_text = ""
    if proc.stderr is not None:
        try:
            stderr_text = proc.stderr.read().decode(errors="ignore").strip()
        except Exception:
            stderr_text = ""

    bag_written = bag_path.exists() and any(bag_path.iterdir())
    if not bag_written:
        # If ros2 bag did not create output files, mark as recorder failure regardless of insertion status.
        tail = (
            stderr_text.splitlines()[-1]
            if stderr_text
            else "no rosbag output files were created"
        )
        print(f"    -> failure (bag write failed: {tail})")
        return EpisodeResult(
            "failure", f"bag_write_failed: {tail}", time.monotonic() - t_start, bag_path
        )

    duration_s = time.monotonic() - t_start
    payload_txt = "" if event_payload is None else event_payload
    print(f"    -> {status} ({duration_s:.1f}s)")
    if payload_txt:
        print(f"       insertion_event: {payload_txt}")
    if stderr_text:
        # Keep this concise; ros2 bag warnings are useful for diagnosing dropped plugins/topics.
        print(f"       ros2 bag stderr: {stderr_text.splitlines()[-1]}")

    score_value: float | None = None
    if observed_score is not None:
        score_value = observed_score
    else:
        score_value = monitor.wait_for_new_score(
            start_score_count, score_wait_timeout_s
        )

    if score_value is not None:
        print(f"       score: {score_value:.6f}")

    if (
        min_score_threshold is not None
        and score_value is not None
        and score_value < min_score_threshold
    ):
        # Drop low-quality episodes after score is known.
        try:
            shutil.rmtree(bag_path)
            print(
                "       [DROP] score below threshold "
                f"({score_value:.3f} < {min_score_threshold:.3f}), deleted bag"
            )
        except Exception as exc:
            print(f"       [WARN] Failed to delete low-score bag: {exc}")
        return EpisodeResult(
            "low_score_discarded", payload_txt, duration_s, bag_path, score=score_value
        )

    return EpisodeResult(status, payload_txt, duration_s, bag_path, score=score_value)


def append_summary(summary_csv: Path, episode_idx: int, result: EpisodeResult) -> None:
    header = [
        "episode_idx",
        "bag_path",
        "status",
        "duration_s",
        "score",
        "insertion_event",
    ]
    write_header = not summary_csv.exists()

    with summary_csv.open("a", newline="") as f:
        writer = csv.writer(f)
        if write_header:
            writer.writerow(header)
        writer.writerow(
            [
                episode_idx,
                str(result.bag_path),
                result.status,
                f"{result.duration_s:.3f}",
                "" if result.score is None else f"{result.score:.6f}",
                result.event_payload,
            ]
        )


def unique_preserve_order(items: list[str]) -> list[str]:
    seen: set[str] = set()
    result: list[str] = []
    for item in items:
        if item not in seen:
            result.append(item)
            seen.add(item)
    return result


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Record one bag per AIC engine trial (engine orchestrated)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    p.add_argument(
        "--output-dir",
        default="~/bags/aic_engine_trials",
        help="Directory to save per-trial bags (default: ~/bags/aic_engine_trials)",
    )

    count_group = p.add_mutually_exclusive_group()
    count_group.add_argument(
        "--n",
        type=int,
        default=50,
        help="Total number of episodes to record (default: 50)",
    )
    count_group.add_argument(
        "--n-success",
        type=int,
        help="Stop after this many successful episodes",
    )

    p.add_argument(
        "--start-idx",
        type=int,
        default=1,
        help="Starting episode index for file naming (default: 1)",
    )
    p.add_argument(
        "--timeout",
        type=float,
        default=DEFAULT_TIMEOUT_S,
        help=f"Max seconds to wait for insertion_event per episode (default: {DEFAULT_TIMEOUT_S})",
    )
    p.add_argument(
        "--startup-timeout",
        type=float,
        default=DEFAULT_STARTUP_TIMEOUT_S,
        help=f"Seconds to wait for /joint_states before starting (default: {DEFAULT_STARTUP_TIMEOUT_S})",
    )
    p.add_argument(
        "--inter-episode-delay",
        type=float,
        default=DEFAULT_INTER_EPISODE_DELAY_S,
        help=(
            "Seconds to wait between episodes after stopping a bag "
            f"(default: {DEFAULT_INTER_EPISODE_DELAY_S})"
        ),
    )
    p.add_argument(
        "--storage-id",
        choices=["mcap", "sqlite3"],
        default="mcap",
        help="ros2 bag storage backend (default: mcap)",
    )
    p.add_argument(
        "--topics",
        nargs="+",
        default=DEFAULT_RECORD_TOPICS,
        help="Topics to record (default: curated AIC set)",
    )
    p.add_argument(
        "--dry-run",
        action="store_true",
        help="Print planned commands without actually recording",
    )
    p.add_argument(
        "--min-score-threshold",
        type=float,
        default=None,
        help="If set and score is below threshold, delete the recorded bag and mark episode unsuccessful.",
    )
    p.add_argument(
        "--score-wait-timeout",
        type=float,
        default=DEFAULT_SCORE_WAIT_TIMEOUT_S,
        help=(
            "Seconds to wait for score line in engine log after trial ends "
            f"(default: {DEFAULT_SCORE_WAIT_TIMEOUT_S})"
        ),
    )
    return p.parse_args()


def main() -> None:
    args = parse_args()

    output_dir = Path(args.output_dir).expanduser()
    output_dir.mkdir(parents=True, exist_ok=True)
    summary_csv = output_dir / "recording_summary.csv"

    topics = unique_preserve_order(args.topics)

    print("AIC Episode Recorder (engine orchestrated)")
    print(f"  Output dir        : {output_dir}")
    print(f"  Storage           : {args.storage_id}")
    print(f"  Timeout           : {args.timeout}s")
    print(f"  Startup timeout   : {args.startup_timeout}s")
    print(f"  Inter-episode gap : {args.inter_episode_delay}s")
    print(f"  Score wait timeout: {args.score_wait_timeout}s")
    print(
        f"  Min score keep    : {args.min_score_threshold if args.min_score_threshold is not None else 'disabled'}"
    )
    print(f"  Topics            : {len(topics)}")
    print("  Score source      : rosout")
    if args.dry_run:
        print("  [DRY RUN MODE]")

    monitor = None
    if not args.dry_run:
        monitor = TrialEventMonitor()
        if not monitor.wait_for_joint_stream(args.startup_timeout):
            monitor.shutdown()
            raise SystemExit(
                "[ERROR] Did not receive /joint_states in time. "
                "Is bringup running and ROS domain configured?"
            )

    successes = 0
    failures = 0
    timeouts = 0
    episode_idx = args.start_idx

    target_successes = args.n_success
    max_episodes = args.n if target_successes is None else 10_000

    try:
        while (
            target_successes is None and episode_idx - args.start_idx < max_episodes
        ) or (target_successes is not None and successes < target_successes):
            result = record_episode(
                episode_idx=episode_idx,
                output_dir=output_dir,
                monitor=monitor,
                topics=topics,
                storage_id=args.storage_id,
                timeout_s=args.timeout,
                score_wait_timeout_s=args.score_wait_timeout,
                min_score_threshold=args.min_score_threshold,
                dry_run=args.dry_run,
            )

            append_summary(summary_csv, episode_idx, result)

            if result.status == "success":
                successes += 1
            elif result.status == "failure":
                failures += 1
            elif result.status == "low_score_discarded":
                failures += 1
            else:
                timeouts += 1

            episode_idx += 1

            if not args.dry_run:
                time.sleep(args.inter_episode_delay)

    except KeyboardInterrupt:
        print("\n\nInterrupted by user.")
    finally:
        if monitor is not None:
            monitor.shutdown()

    print("\n=== Recording complete ===")
    print(f"  Episodes attempted : {episode_idx - args.start_idx}")
    print(f"  Successes          : {successes}")
    print(f"  Failures           : {failures}")
    print(f"  Timeouts           : {timeouts}")
    print(f"  Bags saved in      : {output_dir}")
    print(f"  Summary CSV        : {summary_csv}")

    print("\nNext step:")
    print(
        "  pixi run python aic_utils/aic_data_collection/convert_bags_to_lerobot.py \\"
    )
    print(f"    --bags-dir {output_dir} \\")
    print("    --output-dir ~/datasets/aic_cable \\")
    print("    --repo-id yourname/aic_cable_insert")


if __name__ == "__main__":
    main()

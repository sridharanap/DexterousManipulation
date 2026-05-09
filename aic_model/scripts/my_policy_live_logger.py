#!/usr/bin/env python3

import csv
import json
import math
import os
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node

from aic_control_interfaces.msg import ControllerState
from sensor_msgs.msg import JointState


def finite_difference(t: np.ndarray, x: np.ndarray) -> np.ndarray:
    dx = np.zeros_like(x)
    if len(x) < 2:
        return dx
    if len(x) == 2:
        dt = max(t[1] - t[0], 1e-9)
        dx[:] = (x[1] - x[0]) / dt
        return dx

    dx[1:-1] = (x[2:] - x[:-2]) / np.maximum(t[2:] - t[:-2], 1e-9)
    dx[0] = (x[1] - x[0]) / max(t[1] - t[0], 1e-9)
    dx[-1] = (x[-1] - x[-2]) / max(t[-1] - t[-2], 1e-9)
    return dx


def quat_normalize(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    return q / n


def quat_conjugate(q):
    q = quat_normalize(q)
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def quat_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return quat_normalize(np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ], dtype=float))


def quat_log_map(q):
    q = quat_normalize(q)
    if q[0] < 0.0:
        q = -q
    v = np.array([q[1], q[2], q[3]], dtype=float)
    v_norm = np.linalg.norm(v)
    if v_norm < 1e-12:
        return np.zeros(3, dtype=float)
    angle = 2.0 * math.atan2(v_norm, q[0])
    return angle * v / v_norm

def quat_to_rpy_wxyz(q):
    q = quat_normalize(q)
    w, x, y, z = q

    # roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def quat_array_to_rpy(quats_wxyz: np.ndarray) -> np.ndarray:
    rpy = np.zeros((len(quats_wxyz), 3), dtype=float)
    for i in range(len(quats_wxyz)):
        rpy[i] = quat_to_rpy_wxyz(quats_wxyz[i])
    return rpy


def estimate_angular_velocity_from_quaternion(times: np.ndarray, quats_wxyz: np.ndarray) -> np.ndarray:
    n = len(times)
    omega = np.zeros((n, 3), dtype=float)
    if n < 2:
        return omega

    for i in range(1, n - 1):
        dt = max(times[i + 1] - times[i - 1], 1e-9)
        dq = quat_multiply(quats_wxyz[i + 1], quat_conjugate(quats_wxyz[i - 1]))
        omega[i] = quat_log_map(dq) / dt

    dt0 = max(times[1] - times[0], 1e-9)
    omega[0] = quat_log_map(quat_multiply(quats_wxyz[1], quat_conjugate(quats_wxyz[0]))) / dt0

    dtn = max(times[-1] - times[-2], 1e-9)
    omega[-1] = quat_log_map(quat_multiply(quats_wxyz[-1], quat_conjugate(quats_wxyz[-2]))) / dtn

    return omega


def score_style_jerk_from_linear_velocity(
    t: np.ndarray,
    vx: np.ndarray,
    vy: np.ndarray,
    vz: np.ndarray,
    window: int = 15,
):
    n = len(t)
    jerk_xyz = np.zeros((n, 3), dtype=float)
    half = window // 2
    if n < window:
        return jerk_xyz, np.linalg.norm(jerk_xyz, axis=1)

    for i in range(half, n - half):
        idx = slice(i - half, i + half + 1)
        tw = t[idx] - t[i]

        # Drop duplicate timestamps inside the local fitting window.
        unique_tw, unique_idx = np.unique(tw, return_index=True)

        # Need at least 3 unique time points for a quadratic fit.
        if len(unique_tw) < 3:
            continue

        vx_u = vx[idx][unique_idx]
        vy_u = vy[idx][unique_idx]
        vz_u = vz[idx][unique_idx]

        try:
            coeff_x = np.polyfit(unique_tw, vx_u, 2)
            coeff_y = np.polyfit(unique_tw, vy_u, 2)
            coeff_z = np.polyfit(unique_tw, vz_u, 2)
        except np.linalg.LinAlgError:
            continue

        jerk_xyz[i, 0] = 2.0 * coeff_x[0]
        jerk_xyz[i, 1] = 2.0 * coeff_y[0]
        jerk_xyz[i, 2] = 2.0 * coeff_z[0]

    return jerk_xyz, np.linalg.norm(jerk_xyz, axis=1)

class MyPolicyLiveLogger(Node):
    def __init__(self):
        super().__init__("my_policy_live_logger")

        self._artifacts_root = Path(
            os.path.expanduser(
                self.declare_parameter(
                    "artifacts_root",
                    "~/aic_results/my_policy_diagnostics",
                ).value
            )
        )
        self._artifacts_root.mkdir(parents=True, exist_ok=True)

        self._run_id = None
        self._run_dir = None
        self._controller_fp = None
        self._controller_writer = None
        self._joint_fp = None
        self._joint_writer = None

        self.create_timer(0.5, self._poll_active_run)

        self.create_subscription(
            ControllerState,
            "/aic_controller/controller_state",
            self.controller_cb,
            100,
        )
        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_cb,
            100,
        )

    def _poll_active_run(self):
        active_path = self._artifacts_root / "active_run.json"
        if not active_path.exists():
            return

        try:
            with open(active_path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception:
            return

        run_id = data.get("run_id")
        run_dir = data.get("run_dir")
        if not run_id or not run_dir:
            return

        run_dir = Path(run_dir)

        # Nothing changed: keep current attachment.
        if self._run_id == run_id and self._run_dir == run_dir:
            return

        # We are switching to a new trial/run.
        # Close any previous files before attaching to the new one.
        self.close_files()

        self._run_id = run_id
        self._run_dir = run_dir
        self._run_dir.mkdir(parents=True, exist_ok=True)

        self._controller_fp = open(
            self._run_dir / "controller_state.csv",
            "w",
            newline="",
            encoding="utf-8",
        )
        self._controller_writer = csv.writer(self._controller_fp)
        self._controller_writer.writerow([
            "stamp_sec",
            "tcp_px", "tcp_py", "tcp_pz",
            "tcp_qx", "tcp_qy", "tcp_qz", "tcp_qw",
            "tcp_vx", "tcp_vy", "tcp_vz",
            "tcp_wx", "tcp_wy", "tcp_wz",
            "ref_px", "ref_py", "ref_pz",
            "ref_qx", "ref_qy", "ref_qz", "ref_qw",
            "err_0", "err_1", "err_2", "err_3", "err_4", "err_5",
        ])

        self._joint_fp = open(
            self._run_dir / "joint_states.csv",
            "w",
            newline="",
            encoding="utf-8",
        )
        self._joint_writer = csv.writer(self._joint_fp)
        self._joint_writer.writerow([
            "stamp_sec", "names", "positions", "velocities", "effort"
        ])

        self.get_logger().info(f"Attached to run directory {self._run_dir}")

    def controller_cb(self, msg: ControllerState):
        if self._controller_writer is None:
            return

        stamp_sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        self._controller_writer.writerow([
            stamp_sec,
            msg.tcp_pose.position.x, msg.tcp_pose.position.y, msg.tcp_pose.position.z,
            msg.tcp_pose.orientation.x, msg.tcp_pose.orientation.y, msg.tcp_pose.orientation.z, msg.tcp_pose.orientation.w,
            msg.tcp_velocity.linear.x, msg.tcp_velocity.linear.y, msg.tcp_velocity.linear.z,
            msg.tcp_velocity.angular.x, msg.tcp_velocity.angular.y, msg.tcp_velocity.angular.z,
            msg.reference_tcp_pose.position.x, msg.reference_tcp_pose.position.y, msg.reference_tcp_pose.position.z,
            msg.reference_tcp_pose.orientation.x, msg.reference_tcp_pose.orientation.y, msg.reference_tcp_pose.orientation.z, msg.reference_tcp_pose.orientation.w,
            *msg.tcp_error,
        ])

    def joint_cb(self, msg: JointState):
        if self._joint_writer is None:
            return

        stamp_sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        self._joint_writer.writerow([
            stamp_sec,
            ";".join(msg.name),
            ";".join(str(v) for v in msg.position),
            ";".join(str(v) for v in msg.velocity),
            ";".join(str(v) for v in msg.effort),
        ])

    def close_files(self):
        if self._controller_fp is not None:
            self._controller_fp.close()
            self._controller_fp = None
            self._controller_writer = None

        if self._joint_fp is not None:
            self._joint_fp.close()
            self._joint_fp = None
            self._joint_writer = None


    def postprocess(self):
        if self._run_dir is None:
            return

        ruckig_path = self._run_dir / "ruckig_samples.csv"
        controller_path = self._run_dir / "controller_state.csv"
        if not ruckig_path.exists() or not controller_path.exists():
            self.get_logger().warn("Skipping postprocess: missing CSV files.")
            return

        cmd = np.genfromtxt(ruckig_path, delimiter=",", names=True, dtype=None, encoding="utf-8")
        ctl = np.genfromtxt(controller_path, delimiter=",", names=True, dtype=None, encoding="utf-8")

        if len(cmd) < 2 or len(ctl) < 2:
            self.get_logger().warn("Skipping postprocess: insufficient data.")
            return

        t_cmd = cmd["stamp_sec"].astype(float)
        t_ctl = ctl["stamp_sec"].astype(float)

        ref_px = ctl["ref_px"].astype(float)
        ref_py = ctl["ref_py"].astype(float)
        ref_pz = ctl["ref_pz"].astype(float)
        ref_quat_wxyz = np.column_stack([
            ctl["ref_qw"].astype(float),
            ctl["ref_qx"].astype(float),
            ctl["ref_qy"].astype(float),
            ctl["ref_qz"].astype(float),
        ])
        tcp_quat_wxyz = np.column_stack([
            ctl["tcp_qw"].astype(float),
            ctl["tcp_qx"].astype(float),
            ctl["tcp_qy"].astype(float),
            ctl["tcp_qz"].astype(float),
        ])

        cmd_quat_wxyz = np.column_stack([
            cmd["pose_qw"].astype(float),
            cmd["pose_qx"].astype(float),
            cmd["pose_qy"].astype(float),
            cmd["pose_qz"].astype(float),
        ])
        ref_rpy = quat_array_to_rpy(ref_quat_wxyz)
        tcp_rpy = quat_array_to_rpy(tcp_quat_wxyz)
        cmd_rpy = quat_array_to_rpy(cmd_quat_wxyz)

        ref_vx = finite_difference(t_ctl, ref_px)
        ref_vy = finite_difference(t_ctl, ref_py)
        ref_vz = finite_difference(t_ctl, ref_pz)
        ref_w = estimate_angular_velocity_from_quaternion(t_ctl, ref_quat_wxyz)

        ref_ax = finite_difference(t_ctl, ref_vx)
        ref_ay = finite_difference(t_ctl, ref_vy)
        ref_az = finite_difference(t_ctl, ref_vz)
        ref_awx = finite_difference(t_ctl, ref_w[:, 0])
        ref_awy = finite_difference(t_ctl, ref_w[:, 1])
        ref_awz = finite_difference(t_ctl, ref_w[:, 2])

        ref_jx = finite_difference(t_ctl, ref_ax)
        ref_jy = finite_difference(t_ctl, ref_ay)
        ref_jz = finite_difference(t_ctl, ref_az)
        ref_jwx = finite_difference(t_ctl, ref_awx)
        ref_jwy = finite_difference(t_ctl, ref_awy)
        ref_jwz = finite_difference(t_ctl, ref_awz)

        tcp_vx = ctl["tcp_vx"].astype(float)
        tcp_vy = ctl["tcp_vy"].astype(float)
        tcp_vz = ctl["tcp_vz"].astype(float)
        tcp_wx = ctl["tcp_wx"].astype(float)
        tcp_wy = ctl["tcp_wy"].astype(float)
        tcp_wz = ctl["tcp_wz"].astype(float)

        tcp_ax = finite_difference(t_ctl, tcp_vx)
        tcp_ay = finite_difference(t_ctl, tcp_vy)
        tcp_az = finite_difference(t_ctl, tcp_vz)
        tcp_awx = finite_difference(t_ctl, tcp_wx)
        tcp_awy = finite_difference(t_ctl, tcp_wy)
        tcp_awz = finite_difference(t_ctl, tcp_wz)

        tcp_jx = finite_difference(t_ctl, tcp_ax)
        tcp_jy = finite_difference(t_ctl, tcp_ay)
        tcp_jz = finite_difference(t_ctl, tcp_az)
        tcp_jwx = finite_difference(t_ctl, tcp_awx)
        tcp_jwy = finite_difference(t_ctl, tcp_awy)
        tcp_jwz = finite_difference(t_ctl, tcp_awz)

        _, ref_score_jmag = score_style_jerk_from_linear_velocity(t_ctl, ref_vx, ref_vy, ref_vz, window=15)
        _, tcp_score_jmag = score_style_jerk_from_linear_velocity(t_ctl, tcp_vx, tcp_vy, tcp_vz, window=15)

        merged_path = self._run_dir / "tracking_merged.csv"
        with open(merged_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "stamp_sec", "phase_name",
                "cmd_px", "cmd_py", "cmd_pz",
                "cmd_roll", "cmd_pitch", "cmd_yaw",
                "cmd_vx", "cmd_vy", "cmd_vz",
                "cmd_wx", "cmd_wy", "cmd_wz",
                "cmd_ax", "cmd_ay", "cmd_az",
                "cmd_awx", "cmd_awy", "cmd_awz",
                "cmd_jx", "cmd_jy", "cmd_jz",
                "cmd_jwx", "cmd_jwy", "cmd_jwz",
                "cmd_jmag_xyz", "cmd_jmag_6d",
                "cmd_jmax_x", "cmd_jmax_y", "cmd_jmax_z",
                "ref_px", "ref_py", "ref_pz",
                "ref_roll", "ref_pitch", "ref_yaw",
                "ref_vx", "ref_vy", "ref_vz",
                "ref_wx", "ref_wy", "ref_wz",
                "ref_ax", "ref_ay", "ref_az",
                "ref_awx", "ref_awy", "ref_awz",
                "ref_jx", "ref_jy", "ref_jz",
                "ref_jwx", "ref_jwy", "ref_jwz",
                "ref_score_jmag",
                "tcp_px", "tcp_py", "tcp_pz",
                "tcp_roll", "tcp_pitch", "tcp_yaw",
                "tcp_vx", "tcp_vy", "tcp_vz",
                "tcp_wx", "tcp_wy", "tcp_wz",
                "tcp_ax", "tcp_ay", "tcp_az",
                "tcp_awx", "tcp_awy", "tcp_awz",
                "tcp_jx", "tcp_jy", "tcp_jz",
                "tcp_jwx", "tcp_jwy", "tcp_jwz",
                "tcp_score_jmag",
                "err_0", "err_1", "err_2", "err_3", "err_4", "err_5",
            ])

            for i, t in enumerate(t_ctl):
                j = int(np.argmin(np.abs(t_cmd - t)))

                cmd_jmag_xyz = float(np.linalg.norm([
                    cmd["jerk_0"][j], cmd["jerk_1"][j], cmd["jerk_2"][j]
                ]))
                cmd_jmag_6d = float(np.linalg.norm([
                    cmd["jerk_0"][j], cmd["jerk_1"][j], cmd["jerk_2"][j],
                    cmd["jerk_3"][j], cmd["jerk_4"][j], cmd["jerk_5"][j]
                ]))

                writer.writerow([
                    t,
                    cmd["phase_name"][j],
                    cmd["pose_px"][j], cmd["pose_py"][j], cmd["pose_pz"][j],
                    cmd_rpy[j, 0], cmd_rpy[j, 1], cmd_rpy[j, 2],
                    cmd["vel_vx"][j], cmd["vel_vy"][j], cmd["vel_vz"][j],
                    cmd["vel_wx"][j], cmd["vel_wy"][j], cmd["vel_wz"][j],
                    cmd["acc_ax"][j], cmd["acc_ay"][j], cmd["acc_az"][j],
                    cmd["acc_awx"][j], cmd["acc_awy"][j], cmd["acc_awz"][j],
                    cmd["jerk_0"][j], cmd["jerk_1"][j], cmd["jerk_2"][j],
                    cmd["jerk_3"][j], cmd["jerk_4"][j], cmd["jerk_5"][j],
                    cmd_jmag_xyz, cmd_jmag_6d,
                    cmd["jmax_0"][j], cmd["jmax_1"][j], cmd["jmax_2"][j],
                    ref_px[i], ref_py[i], ref_pz[i],
                    ref_rpy[i, 0], ref_rpy[i, 1], ref_rpy[i, 2],
                    ref_vx[i], ref_vy[i], ref_vz[i],
                    ref_w[i, 0], ref_w[i, 1], ref_w[i, 2],
                    ref_ax[i], ref_ay[i], ref_az[i],
                    ref_awx[i], ref_awy[i], ref_awz[i],
                    ref_jx[i], ref_jy[i], ref_jz[i],
                    ref_jwx[i], ref_jwy[i], ref_jwz[i],
                    ref_score_jmag[i],
                    ctl["tcp_px"][i], ctl["tcp_py"][i], ctl["tcp_pz"][i],
                    tcp_rpy[i, 0], tcp_rpy[i, 1], tcp_rpy[i, 2],
                    tcp_vx[i], tcp_vy[i], tcp_vz[i],
                    tcp_wx[i], tcp_wy[i], tcp_wz[i],
                    tcp_ax[i], tcp_ay[i], tcp_az[i],
                    tcp_awx[i], tcp_awy[i], tcp_awz[i],
                    tcp_jx[i], tcp_jy[i], tcp_jz[i],
                    tcp_jwx[i], tcp_jwy[i], tcp_jwz[i],
                    tcp_score_jmag[i],
                    ctl["err_0"][i], ctl["err_1"][i], ctl["err_2"][i],
                    ctl["err_3"][i], ctl["err_4"][i], ctl["err_5"][i],
                ])

        merged = np.genfromtxt(merged_path, delimiter=",", names=True, dtype=None, encoding="utf-8")
        for phase in ["clearance", "staging", "insertion"]:
            rows = [row for row in merged if row["phase_name"] == phase]
            if not rows:
                continue
            phase_path = self._run_dir / f"{phase}_tracking.csv"
            with open(phase_path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(merged.dtype.names)
                for row in rows:
                    writer.writerow([row[name] for name in merged.dtype.names])

        self.get_logger().info(f"Postprocessed diagnostics at {self._run_dir}")


def main():
    rclpy.init()
    node = MyPolicyLiveLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_files()
        node.postprocess()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

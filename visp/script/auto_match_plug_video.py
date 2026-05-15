#!/usr/bin/env python3

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from match_cad_image_pose import edge_distance_score, parse_obj, project_edges, select_model_edges


def default_output_paths(video_path: Path):
    stem = video_path.stem
    parent = video_path.parent
    return {
        "video": parent / f"{stem}_auto_cad_match.mp4",
        "report": parent / f"{stem}_auto_cad_match_report.json",
    }


def load_config(path: Path):
    payload = json.loads(path.read_text())
    if "roi" not in payload or "object_points" not in payload:
        raise RuntimeError(f"{path} must define roi and object_points")
    object_points = np.asarray(payload["object_points"], dtype=np.float64)
    if object_points.shape != (4, 3):
        raise RuntimeError("object_points must be a 4x3 rectangle")
    return payload, object_points


def axis_index(axis: str):
    mapping = {"x": 0, "y": 1, "z": 2}
    if axis not in mapping:
        raise RuntimeError(f"Unsupported clip axis {axis!r}")
    return mapping[axis]


def filter_edges(vertices: np.ndarray, edges, clip_spec):
    if not clip_spec:
        return list(edges)

    axis = axis_index(clip_spec["axis"])
    minimum = clip_spec.get("min")
    maximum = clip_spec.get("max")
    selected = []

    for a, b in edges:
        values = np.asarray([vertices[a, axis], vertices[b, axis]], dtype=np.float64)
        if minimum is not None and np.any(values < minimum):
            continue
        if maximum is not None and np.any(values > maximum):
            continue
        selected.append((a, b))

    return selected


def order_quad(points: np.ndarray):
    pts = np.asarray(points, dtype=np.float64)
    sums = pts.sum(axis=1)
    diffs = np.diff(pts, axis=1).ravel()
    ordered = np.zeros((4, 2), dtype=np.float64)
    ordered[0] = pts[np.argmin(sums)]   # top-left
    ordered[1] = pts[np.argmin(diffs)]  # top-right
    ordered[2] = pts[np.argmax(sums)]   # bottom-right
    ordered[3] = pts[np.argmax(diffs)]  # bottom-left
    return ordered


def detect_inner_quad(frame_bgr: np.ndarray, config):
    x0, y0, x1, y1 = map(int, config["roi"])
    roi = frame_bgr[y0:y1, x0:x1]
    if roi.size == 0:
        return None

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    hsv_min = tuple(config.get("inner_hsv_min", [0, 0, 245]))
    hsv_max = tuple(config.get("inner_hsv_max", [179, 40, 255]))
    raw_mask = cv2.inRange(hsv, hsv_min, hsv_max)

    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(raw_mask)
    if num_labels <= 1:
        return None

    expected_center = np.asarray(config.get("expected_center_in_roi", [roi.shape[1] / 2.0, roi.shape[0] / 2.0]), dtype=np.float64)
    min_area = int(config.get("min_component_area", 100))
    best_component = None

    for label in range(1, num_labels):
        x, y, w, h, area = stats[label]
        if area < min_area:
            continue
        center = np.asarray([x + w / 2.0, y + h / 2.0], dtype=np.float64)
        # Favor components close to the expected location while rewarding area.
        score = float(np.linalg.norm(center - expected_center) - 0.01 * area)
        if best_component is None or score < best_component[0]:
            best_component = (score, label, (x, y, w, h, area))

    if best_component is None:
        return None

    _, label, (x, y, w, h, area) = best_component
    component_mask = ((labels == label).astype(np.uint8) * 255)
    contours, _ = cv2.findContours(component_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    contour = max(contours, key=cv2.contourArea)
    rect = cv2.minAreaRect(contour)
    quad = order_quad(cv2.boxPoints(rect) + np.array([x0, y0], dtype=np.float32))
    bbox = [int(x0 + x), int(y0 + y), int(x0 + x + w - 1), int(y0 + y + h - 1)]

    return {
        "area": int(area),
        "bbox": bbox,
        "quad": quad,
    }


def make_score_roi(frame_shape, quad: np.ndarray, config):
    margin = config.get("score_roi_margin", {})
    left = int(margin.get("left", 35))
    right = int(margin.get("right", 35))
    top = int(margin.get("top", 35))
    bottom = int(margin.get("bottom", 75))

    x0 = max(0, int(np.floor(quad[:, 0].min())) - left)
    y0 = max(0, int(np.floor(quad[:, 1].min())) - top)
    x1 = min(frame_shape[1], int(np.ceil(quad[:, 0].max())) + right)
    y1 = min(frame_shape[0], int(np.ceil(quad[:, 1].max())) + bottom)

    mask = np.zeros(frame_shape[:2], dtype=np.uint8)
    mask[y0:y1, x0:x1] = 255
    return mask, [x0, y0, x1, y1]


def compute_distance_transform(frame_bgr: np.ndarray, roi_mask: np.ndarray):
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, 60, 150)
    edges = cv2.bitwise_and(edges, roi_mask)
    return cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)


def solve_pose_from_quad(object_points: np.ndarray, image_points: np.ndarray, camera_matrix: np.ndarray, previous_pose=None):
    if previous_pose is None:
        ok, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix, None, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            ok, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix, None, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                return None
        return rvec, tvec

    ippe = cv2.solvePnP(object_points, image_points, camera_matrix, None, flags=cv2.SOLVEPNP_IPPE)
    iterative = cv2.solvePnP(
        object_points,
        image_points,
        camera_matrix,
        None,
        previous_pose[0],
        previous_pose[1],
        True,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )

    candidates = []
    if ippe[0]:
        candidates.append((ippe[1], ippe[2]))
    if iterative[0]:
        candidates.append((iterative[1], iterative[2]))
    if not candidates:
        return None

    return candidates[0]


def score_pose(vertices, edges, object_points, image_points, frame_bgr: np.ndarray, camera_matrix: np.ndarray, rvec, tvec, roi_mask):
    projection_mask = project_edges(vertices, edges, rvec, tvec, camera_matrix, frame_bgr.shape)
    projection_mask = cv2.bitwise_and(projection_mask, roi_mask)
    distance_transform = compute_distance_transform(frame_bgr, roi_mask)
    edge_score = edge_distance_score(projection_mask, distance_transform)
    if edge_score is None:
        return None

    projection, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, None)
    projection = projection.reshape(-1, 2)
    reprojection_error = float(np.mean(np.linalg.norm(projection - image_points, axis=1)))
    total_score = float(edge_score + 0.2 * reprojection_error)
    return {
        "edge_mask": projection_mask,
        "edge_score": float(edge_score),
        "reprojection_error": reprojection_error,
        "total_score": total_score,
    }


def estimate_global_focal(video_path: Path, frame_count: int, object_points: np.ndarray, vertices: np.ndarray, edges, config, focal_min: float, focal_max: float, focal_steps: int):
    requested_frames = config.get("sample_frames")
    if requested_frames:
        sample_frames = [int(v) for v in requested_frames]
    else:
        sample_frames = sorted({0, max(0, frame_count // 4), max(0, frame_count // 2), max(0, 3 * frame_count // 4), max(0, frame_count - 1)})

    cap = cv2.VideoCapture(str(video_path))
    samples = []
    for index in sample_frames:
        cap.set(cv2.CAP_PROP_POS_FRAMES, index)
        ok, frame = cap.read()
        if not ok:
            continue
        detection = detect_inner_quad(frame, config)
        if detection is None:
            continue
        samples.append((index, frame, detection))
    cap.release()

    if not samples:
        raise RuntimeError("Automatic detector could not find the plug head in any sample frame")

    best = None
    for focal in np.linspace(focal_min, focal_max, focal_steps):
        candidate_scores = []
        candidate_details = []
        for index, frame, detection in samples:
            height, width = frame.shape[:2]
            camera_matrix = np.array(
                [[focal, 0.0, width / 2.0], [0.0, focal, height / 2.0], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            pose = solve_pose_from_quad(object_points, detection["quad"], camera_matrix, previous_pose=None)
            if pose is None:
                break
            roi_mask, score_roi = make_score_roi(frame.shape, detection["quad"], config)
            score = score_pose(vertices, edges, object_points, detection["quad"], frame, camera_matrix, pose[0], pose[1], roi_mask)
            if score is None:
                break
            candidate_scores.append(score["total_score"])
            candidate_details.append(
                {
                    "frame": int(index),
                    "score_roi": score_roi,
                    "total_score": score["total_score"],
                }
            )
        if len(candidate_scores) != len(samples):
            continue
        mean_score = float(np.mean(candidate_scores))
        if best is None or mean_score < best["mean_score"]:
            best = {
                "focal": float(focal),
                "mean_score": mean_score,
                "samples": candidate_details,
                "sample_frames": [int(index) for index, _, _ in samples],
            }

    if best is None:
        raise RuntimeError("Failed to estimate a stable global focal length")

    return best


def draw_overlay(frame_bgr: np.ndarray, vertices: np.ndarray, edges, camera_matrix: np.ndarray, rvec, tvec, color):
    overlay = frame_bgr.copy()
    for a, b in edges:
        segment = np.asarray([vertices[a], vertices[b]], dtype=np.float64)
        projection, _ = cv2.projectPoints(segment, rvec, tvec, camera_matrix, None)
        pts = projection.reshape(-1, 2)
        cv2.line(
            overlay,
            tuple(np.round(pts[0]).astype(int)),
            tuple(np.round(pts[1]).astype(int)),
            color,
            1,
            cv2.LINE_AA,
        )
    return overlay


def pose_matrix(rvec, tvec):
    rotation_matrix, _ = cv2.Rodrigues(rvec)
    cMo = np.eye(4, dtype=np.float64)
    cMo[:3, :3] = rotation_matrix
    cMo[:3, 3] = tvec.ravel()
    return cMo


def main():
    parser = argparse.ArgumentParser(
        description="Automatically match the visible plug head in a video by detecting its bright insert and refining with CAD edges."
    )
    parser.add_argument("--obj", type=Path, required=True, help="Path to the OBJ mesh")
    parser.add_argument("--video", type=Path, required=True, help="Input video path")
    parser.add_argument("--config", type=Path, required=True, help="Plug-specific auto-detection config JSON")
    parser.add_argument("--output-video", type=Path, default=None, help="Output overlay video path")
    parser.add_argument("--output-report", type=Path, default=None, help="Output JSON report path")
    parser.add_argument("--focal-min", type=float, default=250.0, help="Minimum focal length for the global search in pixels")
    parser.add_argument("--focal-max", type=float, default=900.0, help="Maximum focal length for the global search in pixels")
    parser.add_argument("--focal-steps", type=int, default=27, help="Number of focal samples for the global search")
    parser.add_argument("--edge-color-bgr", default="0,255,0", help="Overlay edge color as B,G,R")
    parser.add_argument("--no-reuse-last-pose", action="store_true", help="Disable pose reuse on frames where the detector fails")
    args = parser.parse_args()

    outputs = default_output_paths(args.video)
    if args.output_video is None:
        args.output_video = outputs["video"]
    if args.output_report is None:
        args.output_report = outputs["report"]

    args.output_video.parent.mkdir(parents=True, exist_ok=True)
    args.output_report.parent.mkdir(parents=True, exist_ok=True)

    config, object_points = load_config(args.config)
    edge_color = tuple(int(v) for v in args.edge_color_bgr.split(","))
    if len(edge_color) != 3:
        raise RuntimeError("--edge-color-bgr must have exactly 3 comma-separated integers")

    vertices, faces = parse_obj(args.obj)
    raw_edges = select_model_edges(
        vertices,
        faces,
        min_length=float(config.get("edge_min_length", 0.001)),
        front_z_threshold=float(config.get("edge_front_z_threshold", -1.0)),
        angle_threshold_deg=float(config.get("edge_angle_threshold_deg", 5.0)),
    )
    edges = filter_edges(vertices, raw_edges, config.get("edge_clip"))
    if not edges:
        raise RuntimeError("No model edges remain after applying the configured clip")

    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open video: {args.video}")

    frame_count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    if fps <= 0:
        fps = 30.0
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    cap.release()

    focal_result = estimate_global_focal(
        args.video,
        frame_count,
        object_points,
        vertices,
        edges,
        config,
        args.focal_min,
        args.focal_max,
        args.focal_steps,
    )
    focal = focal_result["focal"]
    camera_matrix = np.array([[focal, 0.0, width / 2.0], [0.0, focal, height / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    cap = cv2.VideoCapture(str(args.video))
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(args.output_video), fourcc, fps, (width, height))
    if not writer.isOpened():
        raise RuntimeError(f"Failed to open output video writer: {args.output_video}")

    reuse_last_pose = not args.no_reuse_last_pose
    last_pose = None
    frame_reports = []
    detected_frames = 0
    reused_frames = 0

    for frame_index in range(frame_count):
        ok, frame = cap.read()
        if not ok:
            break

        detection = detect_inner_quad(frame, config)
        pose = None
        frame_report = {"frame": int(frame_index), "detected": detection is not None, "reused_pose": False}

        if detection is not None:
            previous_pose = last_pose if last_pose is not None else None
            roi_mask, score_roi = make_score_roi(frame.shape, detection["quad"], config)
            candidate_poses = []

            for seed_pose in [None, previous_pose]:
                if seed_pose is None and candidate_poses:
                    continue
                result = solve_pose_from_quad(object_points, detection["quad"], camera_matrix, previous_pose=seed_pose)
                if result is None:
                    continue
                pose_score = score_pose(vertices, edges, object_points, detection["quad"], frame, camera_matrix, result[0], result[1], roi_mask)
                if pose_score is None:
                    continue
                candidate_poses.append((pose_score["total_score"], result, pose_score, score_roi))

            if candidate_poses:
                candidate_poses.sort(key=lambda item: item[0])
                _, pose, pose_score, score_roi = candidate_poses[0]
                last_pose = pose
                detected_frames += 1
                frame_report.update(
                    {
                        "bbox": detection["bbox"],
                        "component_area": detection["area"],
                        "edge_score": pose_score["edge_score"],
                        "reprojection_error": pose_score["reprojection_error"],
                        "score_roi": score_roi,
                        "rvec": pose[0].ravel().tolist(),
                        "tvec": pose[1].ravel().tolist(),
                    }
                )

        if pose is None and reuse_last_pose and last_pose is not None:
            pose = last_pose
            reused_frames += 1
            frame_report["reused_pose"] = True
            frame_report.update({"rvec": pose[0].ravel().tolist(), "tvec": pose[1].ravel().tolist()})

        if pose is not None:
            writer.write(draw_overlay(frame, vertices, edges, camera_matrix, pose[0], pose[1], edge_color))
        else:
            writer.write(frame)

        frame_reports.append(frame_report)

    cap.release()
    writer.release()

    last_pose_matrix = pose_matrix(last_pose[0], last_pose[1]).tolist() if last_pose is not None else None
    report = {
        "model": str(args.obj),
        "video": str(args.video),
        "config": str(args.config),
        "frame_count_requested": frame_count,
        "frames_written": len(frame_reports),
        "detected_frames": detected_frames,
        "reused_frames": reused_frames,
        "global_focal_length_pixels": focal,
        "global_focal_search": focal_result,
        "camera_matrix": camera_matrix.tolist(),
        "edge_clip": config.get("edge_clip"),
        "last_pose_cMo": last_pose_matrix,
        "frames": frame_reports,
    }
    args.output_report.write_text(json.dumps(report, indent=2))

    print(f"Saved overlay video to {args.output_video}")
    print(f"Saved report to {args.output_report}")
    print(f"Global focal length: {focal:.3f}")
    print(f"Detected frames: {detected_frames}/{len(frame_reports)}")
    print(f"Reused frames: {reused_frames}")


if __name__ == "__main__":
    main()

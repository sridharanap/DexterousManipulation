#!/usr/bin/env python3

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from match_cad_image_pose import (
    best_planar_correspondence,
    boundary_cycle,
    detect_magenta_polygon,
    draw_object_overlay,
    edge_distance_score,
    estimate_pose,
    magenta_mask_for_image,
    parse_obj,
    project_edges,
    select_model_edges,
)


def default_output_paths(video_path: Path):
    stem = video_path.stem
    parent = video_path.parent
    return {
        "video": parent / f"{stem}_cad_match.mp4",
        "report": parent / f"{stem}_cad_match_report.json",
    }


def read_frame(video_path: Path, frame_index: int):
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open video: {video_path}")

    cap.set(cv2.CAP_PROP_POS_FRAMES, frame_index)
    ok, frame = cap.read()
    cap.release()

    if not ok:
        raise RuntimeError(f"Failed to read frame {frame_index} from {video_path}")

    return frame


def compute_distance_transform(image_bgr: np.ndarray):
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    edge_image = cv2.Canny(gray, 60, 150)
    magenta_mask = magenta_mask_for_image(image_bgr)
    magenta_edges = cv2.Canny(magenta_mask, 50, 150)
    return cv2.distanceTransform(255 - cv2.bitwise_or(edge_image, magenta_edges), cv2.DIST_L2, 3)


def prepare_reference_geometry(obj_path: Path, magenta_material: str):
    vertices, faces = parse_obj(obj_path)
    ordered_indices = boundary_cycle(vertices[:, :2], faces, magenta_material)
    object_polygon_3d = vertices[ordered_indices]
    object_polygon_xy = object_polygon_3d[:, :2]
    polygon_lookup = {
        tuple(np.round(point[:2], 6)): point for point in object_polygon_3d
    }
    selected_edges = select_model_edges(
        vertices,
        faces,
        min_length=0.006,
        front_z_threshold=0.008,
        angle_threshold_deg=8.0,
    )
    return vertices, faces, object_polygon_3d, object_polygon_xy, polygon_lookup, selected_edges


def solve_reference_pose(
    frame_bgr: np.ndarray,
    vertices: np.ndarray,
    faces,
    object_polygon_xy: np.ndarray,
    polygon_lookup,
):
    image_polygon_xy, _ = detect_magenta_polygon(frame_bgr, len(object_polygon_xy))
    matched_object_polygon_xy, homography_error = best_planar_correspondence(object_polygon_xy, image_polygon_xy)
    matched_object_polygon_3d = np.asarray(
        [polygon_lookup[tuple(np.round(point, 6))] for point in matched_object_polygon_xy],
        dtype=np.float64,
    )
    result = estimate_pose(vertices, faces, matched_object_polygon_3d, image_polygon_xy, frame_bgr)
    result["homography_error"] = homography_error
    return result


def solve_pose_for_frame(
    frame_bgr: np.ndarray,
    camera_matrix: np.ndarray,
    vertices: np.ndarray,
    object_polygon_xy: np.ndarray,
    polygon_lookup,
    selected_edges,
    previous_pose=None,
):
    image_polygon_xy, _ = detect_magenta_polygon(frame_bgr, len(object_polygon_xy))
    matched_object_polygon_xy, homography_error = best_planar_correspondence(object_polygon_xy, image_polygon_xy)
    matched_object_polygon_3d = np.asarray(
        [polygon_lookup[tuple(np.round(point, 6))] for point in matched_object_polygon_xy],
        dtype=np.float64,
    )

    if previous_pose is None:
        ok, rvec, tvec = cv2.solvePnP(
            matched_object_polygon_3d,
            image_polygon_xy,
            camera_matrix,
            None,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
    else:
        ok, rvec, tvec = cv2.solvePnP(
            matched_object_polygon_3d,
            image_polygon_xy,
            camera_matrix,
            None,
            previous_pose["rvec"],
            previous_pose["tvec"],
            True,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )

    if not ok:
        raise RuntimeError("solvePnP failed")

    magenta_projection, _ = cv2.projectPoints(matched_object_polygon_3d, rvec, tvec, camera_matrix, None)
    magenta_error = float(
        np.mean(np.linalg.norm(magenta_projection.reshape(-1, 2) - image_polygon_xy, axis=1))
    )

    distance_transform = compute_distance_transform(frame_bgr)
    projection_mask = project_edges(vertices, selected_edges, rvec, tvec, camera_matrix, frame_bgr.shape)
    edge_score = edge_distance_score(projection_mask, distance_transform)
    if edge_score is None:
        raise RuntimeError("Projected overlay produced no visible edges")

    return {
        "edge_score": edge_score,
        "homography_error": homography_error,
        "magenta_error": magenta_error,
        "rvec": rvec,
        "tvec": tvec,
    }


def pose_is_acceptable(result, max_homography_error: float, max_magenta_error: float, max_edge_score: float):
    return (
        result["homography_error"] <= max_homography_error
        and result["magenta_error"] <= max_magenta_error
        and result["edge_score"] <= max_edge_score
    )


def build_overlay(frame_bgr: np.ndarray, vertices: np.ndarray, selected_edges, pose, camera_matrix: np.ndarray):
    overlay = frame_bgr.copy()
    draw_object_overlay(
        overlay,
        vertices,
        selected_edges,
        pose["rvec"],
        pose["tvec"],
        camera_matrix,
        edge_color=(0, 255, 0),
        outer_rect_color=(255, 0, 0),
    )
    return overlay


def main():
    parser = argparse.ArgumentParser(
        description="Create a CAD-matched overlay video using the magenta-anchor image pose method on each frame."
    )
    parser.add_argument("--obj", type=Path, required=True, help="Path to the OBJ mesh")
    parser.add_argument("--video", type=Path, required=True, help="Input video path")
    parser.add_argument("--output-video", type=Path, default=None, help="Output video path")
    parser.add_argument("--output-report", type=Path, default=None, help="Output JSON report path")
    parser.add_argument("--magenta-material", default="MAGENTA4", help="Material name used for the magenta anchor")
    parser.add_argument(
        "--overlay-start-frame",
        type=int,
        default=181,
        help="First frame where the CAD overlay is attempted. Earlier frames are copied through unchanged.",
    )
    parser.add_argument(
        "--reference-frame",
        type=int,
        default=232,
        help="Frame used once to estimate stable camera intrinsics for the whole export.",
    )
    parser.add_argument("--max-homography-error", type=float, default=8.0, help="Reject a frame if homography error exceeds this value")
    parser.add_argument("--max-magenta-error", type=float, default=8.0, help="Reject a frame if magenta reprojection error exceeds this value")
    parser.add_argument("--max-edge-score", type=float, default=35.0, help="Reject a frame if CAD edge distance exceeds this value")
    parser.add_argument(
        "--no-reuse-last-pose",
        action="store_true",
        help="Do not draw an overlay on rejected frames. By default, the last good pose is reused.",
    )
    parser.add_argument("--progress-every", type=int, default=25, help="Progress print cadence in frames")
    args = parser.parse_args()

    outputs = default_output_paths(args.video)
    if args.output_video is None:
        args.output_video = outputs["video"]
    if args.output_report is None:
        args.output_report = outputs["report"]

    args.output_video.parent.mkdir(parents=True, exist_ok=True)
    args.output_report.parent.mkdir(parents=True, exist_ok=True)

    (
        vertices,
        faces,
        object_polygon_3d,
        object_polygon_xy,
        polygon_lookup,
        selected_edges,
    ) = prepare_reference_geometry(args.obj, args.magenta_material)

    reference_frame = read_frame(args.video, args.reference_frame)
    reference_result = solve_reference_pose(
        reference_frame,
        vertices,
        faces,
        object_polygon_xy,
        polygon_lookup,
    )
    camera_matrix = reference_result["camera_matrix"]

    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open video: {args.video}")

    fps = cap.get(cv2.CAP_PROP_FPS)
    if fps <= 0:
        fps = 30.0
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    frame_count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

    if args.overlay_start_frame >= frame_count:
        raise RuntimeError(
            f"overlay-start-frame {args.overlay_start_frame} is outside the video range of {frame_count} frames"
        )
    if args.reference_frame >= frame_count:
        raise RuntimeError(
            f"reference-frame {args.reference_frame} is outside the video range of {frame_count} frames"
        )

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(args.output_video), fourcc, fps, (width, height))
    if not writer.isOpened():
        raise RuntimeError(f"Failed to open output video writer: {args.output_video}")

    reuse_last_pose = not args.no_reuse_last_pose
    last_good_pose = None
    accepted_frames = 0
    reused_frames = 0
    raw_frames = 0
    rejected_frames = []

    frame_index = 0
    while True:
        ok, frame_bgr = cap.read()
        if not ok:
            break

        status = "raw"
        metrics = None

        if frame_index < args.overlay_start_frame:
            writer.write(frame_bgr)
            raw_frames += 1
        else:
            try:
                pose_result = solve_pose_for_frame(
                    frame_bgr,
                    camera_matrix,
                    vertices,
                    object_polygon_xy,
                    polygon_lookup,
                    selected_edges,
                    previous_pose=last_good_pose,
                )
                metrics = {
                    "edge_score": pose_result["edge_score"],
                    "homography_error": pose_result["homography_error"],
                    "magenta_error": pose_result["magenta_error"],
                }

                if pose_is_acceptable(
                    pose_result,
                    args.max_homography_error,
                    args.max_magenta_error,
                    args.max_edge_score,
                ):
                    writer.write(build_overlay(frame_bgr, vertices, selected_edges, pose_result, camera_matrix))
                    last_good_pose = {
                        "rvec": pose_result["rvec"],
                        "tvec": pose_result["tvec"],
                    }
                    accepted_frames += 1
                    status = "accepted"
                elif reuse_last_pose and last_good_pose is not None:
                    writer.write(build_overlay(frame_bgr, vertices, selected_edges, last_good_pose, camera_matrix))
                    reused_frames += 1
                    status = "reused"
                    rejected_frames.append(
                        {
                            "frame": frame_index,
                            "reason": "thresholds",
                            "metrics": metrics,
                        }
                    )
                else:
                    writer.write(frame_bgr)
                    raw_frames += 1
                    status = "raw"
                    rejected_frames.append(
                        {
                            "frame": frame_index,
                            "reason": "thresholds",
                            "metrics": metrics,
                        }
                    )
            except Exception as exc:
                if reuse_last_pose and last_good_pose is not None:
                    writer.write(build_overlay(frame_bgr, vertices, selected_edges, last_good_pose, camera_matrix))
                    reused_frames += 1
                    status = "reused"
                else:
                    writer.write(frame_bgr)
                    raw_frames += 1
                    status = "raw"

                rejected_frames.append(
                    {
                        "frame": frame_index,
                        "reason": str(exc),
                        "metrics": metrics,
                    }
                )

        if args.progress_every > 0 and (frame_index % args.progress_every == 0 or frame_index == frame_count - 1):
            print(
                f"Frame {frame_index + 1}/{frame_count}: {status} "
                f"(accepted={accepted_frames}, reused={reused_frames}, raw={raw_frames})"
            )

        frame_index += 1

    writer.release()
    cap.release()

    report = {
        "camera_matrix": camera_matrix.tolist(),
        "input_video": str(args.video),
        "model": str(args.obj),
        "output_video": str(args.output_video),
        "overlay_start_frame": args.overlay_start_frame,
        "reference_frame": args.reference_frame,
        "reference_metrics": {
            "edge_score": reference_result["edge_score"],
            "homography_error": reference_result["homography_error"],
            "magenta_error": reference_result["magenta_error"],
        },
        "thresholds": {
            "max_edge_score": args.max_edge_score,
            "max_homography_error": args.max_homography_error,
            "max_magenta_error": args.max_magenta_error,
        },
        "summary": {
            "accepted_frames": accepted_frames,
            "raw_frames": raw_frames,
            "reused_frames": reused_frames,
            "total_frames": frame_count,
        },
        "rejected_frames": rejected_frames,
    }
    args.output_report.write_text(json.dumps(report, indent=2))

    print(f"Saved CAD match video to {args.output_video}")
    print(f"Saved report to {args.output_report}")
    print(f"Reference focal length: {camera_matrix[0, 0]:.3f}")


if __name__ == "__main__":
    main()

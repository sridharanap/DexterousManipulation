#!/usr/bin/env python3

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np


DEFAULT_OBJECT_COLORS = [
    (0, 255, 0),
    (0, 0, 255),
    (255, 255, 0),
    (255, 0, 255),
    (0, 165, 255),
]

MAGENTA_HSV_LOWER = np.array([120, 60, 60], dtype=np.uint8)
MAGENTA_HSV_UPPER = np.array([170, 255, 255], dtype=np.uint8)


def set_magenta_hsv_bounds(lower, upper):
    global MAGENTA_HSV_LOWER, MAGENTA_HSV_UPPER
    MAGENTA_HSV_LOWER = np.asarray(lower, dtype=np.uint8)
    MAGENTA_HSV_UPPER = np.asarray(upper, dtype=np.uint8)


def magenta_mask_for_image(image_bgr: np.ndarray):
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, MAGENTA_HSV_LOWER, MAGENTA_HSV_UPPER)


def default_output_paths(image_path: Path):
    stem = image_path.stem
    parent = image_path.parent
    return {
        "overlay": parent / f"{stem}_pose_overlay.png",
        "edge_mask": parent / f"{stem}_pose_edge_mask.png",
        "json": parent / f"{stem}_pose_result.json",
    }


def parse_obj(path: Path):
    vertices = []
    faces = []
    current_material = None

    for line in path.open():
        if line.startswith("v "):
            _, x, y, z = line.split()[:4]
            vertices.append((float(x), float(y), float(z)))
        elif line.startswith("usemtl "):
            current_material = line.split()[1].strip()
        elif line.startswith("f "):
            face = [int(token.split("/")[0]) - 1 for token in line.split()[1:]]
            if len(face) == 3:
                faces.append((current_material, face))

    return np.asarray(vertices, dtype=np.float64), faces


def boundary_cycle(vertices_2d: np.ndarray, faces, material: str):
    edge_counts = Counter()

    for face_material, face in faces:
        if face_material != material:
            continue
        for a, b in ((face[0], face[1]), (face[1], face[2]), (face[2], face[0])):
            edge = (a, b) if a < b else (b, a)
            edge_counts[edge] += 1

    boundary_edges = [edge for edge, count in edge_counts.items() if count == 1]
    if not boundary_edges:
        raise RuntimeError(f"No boundary edges found for material {material!r}")

    adjacency = defaultdict(list)
    for a, b in boundary_edges:
        adjacency[a].append(b)
        adjacency[b].append(a)

    start = min(adjacency, key=lambda idx: (vertices_2d[idx, 0], -vertices_2d[idx, 1]))
    ordered = [start]
    prev = None
    current = start

    while True:
        neighbors = adjacency[current]
        if len(neighbors) != 2:
            raise RuntimeError("Expected a simple boundary cycle")
        nxt = neighbors[0] if neighbors[0] != prev else neighbors[1]
        if nxt == start:
            break
        ordered.append(nxt)
        prev, current = current, nxt
        if len(ordered) > len(adjacency) + 1:
            raise RuntimeError("Boundary cycle traversal failed")

    return ordered


def detect_magenta_polygon(image_bgr: np.ndarray, expected_points: int):
    mask = magenta_mask_for_image(image_bgr)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise RuntimeError("Could not detect the magenta region in the image")

    contour = max(contours, key=cv2.contourArea)
    perimeter = cv2.arcLength(contour, True)

    best = None
    for ratio in (0.003, 0.005, 0.008, 0.01, 0.012, 0.015, 0.02):
        approx = cv2.approxPolyDP(contour, ratio * perimeter, True)[:, 0, :].astype(np.float64)
        score = abs(len(approx) - expected_points)
        if best is None or score < best[0]:
            best = (score, approx, ratio)
        if len(approx) == expected_points:
            best = (score, approx, ratio)
            break

    _, polygon, ratio = best
    if len(polygon) != expected_points:
        raise RuntimeError(
            f"Detected {len(polygon)} magenta contour points with epsilon ratio {ratio}, "
            f"but expected {expected_points}"
        )

    return polygon, mask


def best_planar_correspondence(object_polygon_xy: np.ndarray, image_polygon_xy: np.ndarray):
    best = None

    for reverse in (False, True):
        candidate = object_polygon_xy[::-1] if reverse else object_polygon_xy
        for shift in range(len(candidate)):
            shifted = np.roll(candidate, -shift, axis=0)
            homography, _ = cv2.findHomography(shifted, image_polygon_xy, 0)
            if homography is None:
                continue
            reprojection = cv2.perspectiveTransform(shifted[None, :, :].astype(np.float32), homography)[0]
            error = float(np.mean(np.linalg.norm(reprojection - image_polygon_xy, axis=1)))
            if best is None or error < best[0]:
                best = (error, reverse, shift)

    if best is None:
        raise RuntimeError("Failed to establish planar correspondences")

    _, reverse, shift = best
    candidate = object_polygon_xy[::-1] if reverse else object_polygon_xy
    return np.roll(candidate, -shift, axis=0), best[0]


def compute_face_normals(vertices: np.ndarray, faces):
    normals = []
    for _, face in faces:
        pts = vertices[face]
        normal = np.cross(pts[1] - pts[0], pts[2] - pts[0])
        norm = np.linalg.norm(normal)
        normals.append(normal / norm if norm > 0 else normal)
    return np.asarray(normals)


def select_model_edges(vertices: np.ndarray, faces, min_length: float, front_z_threshold: float, angle_threshold_deg: float):
    normals = compute_face_normals(vertices, faces)
    edge_to_faces = defaultdict(list)

    for face_index, (_, face) in enumerate(faces):
        for a, b in ((face[0], face[1]), (face[1], face[2]), (face[2], face[0])):
            edge = (a, b) if a < b else (b, a)
            edge_to_faces[edge].append(face_index)

    selected = []
    for (a, b), face_indices in edge_to_faces.items():
        length = float(np.linalg.norm(vertices[a] - vertices[b]))
        if length < min_length:
            continue

        if max(vertices[a, 2], vertices[b, 2]) < front_z_threshold and length < 0.02:
            continue

        keep = False
        if len(face_indices) == 1:
            keep = True
        else:
            n1 = normals[face_indices[0]]
            n2 = normals[face_indices[1]]
            cosine = np.clip(abs(np.dot(n1, n2)), -1.0, 1.0)
            angle_deg = float(np.degrees(np.arccos(cosine)))
            materials = {faces[index][0] for index in face_indices}
            if angle_deg > angle_threshold_deg or len(materials) > 1:
                keep = True

        if keep:
            selected.append((a, b))

    return selected


def auto_edge_parameters(vertices: np.ndarray, anchor_object: bool):
    size = vertices.max(axis=0) - vertices.min(axis=0)
    xy_extent = float(np.max(size[:2]))
    z_min = float(vertices[:, 2].min())
    z_max = float(vertices[:, 2].max())
    z_front_threshold = z_min + 0.8 * (z_max - z_min)

    if anchor_object:
        return {
            "angle_threshold_deg": 8.0,
            "front_z_threshold": 0.008,
            "min_length": 0.006,
        }

    return {
        "angle_threshold_deg": 8.0,
        "front_z_threshold": z_front_threshold,
        "min_length": max(0.003, 0.02 * xy_extent),
    }


def project_edges(vertices: np.ndarray, edges, rvec, tvec, camera_matrix: np.ndarray, image_shape):
    height, width = image_shape[:2]
    canvas = np.zeros((height, width), dtype=np.uint8)

    for a, b in edges:
        segment = np.asarray([vertices[a], vertices[b]], dtype=np.float64)
        projection, _ = cv2.projectPoints(segment, rvec, tvec, camera_matrix, None)
        pts = projection.reshape(-1, 2)
        p1 = tuple(np.round(pts[0]).astype(int))
        p2 = tuple(np.round(pts[1]).astype(int))
        cv2.line(canvas, p1, p2, 255, 1, cv2.LINE_AA)

    return canvas


def projected_bbox(vertices: np.ndarray, rvec, tvec, camera_matrix: np.ndarray):
    projection, _ = cv2.projectPoints(vertices, rvec, tvec, camera_matrix, None)
    pts = projection.reshape(-1, 2)
    min_xy = pts.min(axis=0)
    max_xy = pts.max(axis=0)
    return {
        "min": min_xy.tolist(),
        "max": max_xy.tolist(),
    }


def edge_distance_score(projection_mask: np.ndarray, distance_transform: np.ndarray):
    ys, xs = np.where(projection_mask > 0)
    if len(xs) == 0:
        return None
    return float(np.mean(distance_transform[ys, xs]))


def estimate_pose(vertices: np.ndarray, faces, object_polygon_3d: np.ndarray, image_polygon_xy: np.ndarray, image_bgr: np.ndarray):
    height, width = image_bgr.shape[:2]
    cx = width / 2.0
    cy = height / 2.0

    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    magenta_polygon, magenta_mask = detect_magenta_polygon(image_bgr, len(object_polygon_3d))
    edge_image = cv2.Canny(gray, 60, 150)
    magenta_edges = cv2.Canny(magenta_mask, 50, 150)
    distance_transform = cv2.distanceTransform(255 - cv2.bitwise_or(edge_image, magenta_edges), cv2.DIST_L2, 3)

    selected_edges = select_model_edges(
        vertices,
        faces,
        min_length=0.006,
        front_z_threshold=0.008,
        angle_threshold_deg=8.0,
    )

    best = None
    for focal in np.linspace(1000.0, 2400.0, 20):
        camera_matrix = np.array([[focal, 0.0, cx], [0.0, focal, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(
            object_polygon_3d,
            magenta_polygon,
            camera_matrix,
            None,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok:
            continue

        projection_mask = project_edges(vertices, selected_edges, rvec, tvec, camera_matrix, image_bgr.shape)
        edge_score = edge_distance_score(projection_mask, distance_transform)
        if edge_score is None:
            continue
        magenta_projection, _ = cv2.projectPoints(object_polygon_3d, rvec, tvec, camera_matrix, None)
        magenta_error = float(np.mean(np.linalg.norm(magenta_projection.reshape(-1, 2) - magenta_polygon, axis=1)))
        total_score = edge_score + 0.2 * magenta_error

        if best is None or total_score < best["total_score"]:
            best = {
                "camera_matrix": camera_matrix,
                "distance_transform": distance_transform,
                "edge_mask": projection_mask,
                "edge_score": edge_score,
                "image_magenta_polygon": magenta_polygon,
                "magenta_error": magenta_error,
                "rvec": rvec,
                "selected_edges": selected_edges,
                "total_score": total_score,
                "tvec": tvec,
            }

    if best is None:
        raise RuntimeError("Failed to estimate a usable pose")

    return best


def draw_object_overlay(
    overlay: np.ndarray,
    vertices: np.ndarray,
    edges,
    rvec,
    tvec,
    camera_matrix: np.ndarray,
    edge_color,
    outer_rect_color=None,
):
    if outer_rect_color is None:
        outer_rect_color = edge_color

    for a, b in edges:
        segment = np.asarray([vertices[a], vertices[b]], dtype=np.float64)
        projection, _ = cv2.projectPoints(segment, rvec, tvec, camera_matrix, None)
        pts = projection.reshape(-1, 2)
        cv2.line(
            overlay,
            tuple(np.round(pts[0]).astype(int)),
            tuple(np.round(pts[1]).astype(int)),
            edge_color,
            1,
            cv2.LINE_AA,
        )

    min_corner = vertices.min(axis=0)
    max_corner = vertices.max(axis=0)
    front_z = max_corner[2]
    outer_rect = np.array(
        [
            [min_corner[0], min_corner[1], front_z],
            [max_corner[0], min_corner[1], front_z],
            [max_corner[0], max_corner[1], front_z],
            [min_corner[0], max_corner[1], front_z],
        ],
        dtype=np.float64,
    )
    rect_projection, _ = cv2.projectPoints(outer_rect, rvec, tvec, camera_matrix, None)
    rect_projection = rect_projection.reshape(-1, 2)
    for index in range(4):
        cv2.line(
            overlay,
            tuple(np.round(rect_projection[index]).astype(int)),
            tuple(np.round(rect_projection[(index + 1) % 4]).astype(int)),
            outer_rect_color,
            2,
            cv2.LINE_AA,
        )

    return overlay


def main():
    parser = argparse.ArgumentParser(description="Estimate a CAD-to-image pose using the magenta feature as the anchor.")
    parser.add_argument("--obj", type=Path, default=Path("task.obj"), help="Path to the OBJ mesh")
    parser.add_argument(
        "--extra-obj",
        type=Path,
        action="append",
        default=[],
        help="Additional OBJ meshes in the same CAD coordinate frame to overlay using the solved pose",
    )
    parser.add_argument("--image", type=Path, default=Path("Without_NIC_Card.png"), help="Path to the target image")
    parser.add_argument("--magenta-material", default="MAGENTA4", help="Material name used for the magenta feature")
    parser.add_argument("--output-overlay", type=Path, default=None, help="Overlay image output path")
    parser.add_argument("--output-edge-mask", type=Path, default=None, help="Projected edge mask output path")
    parser.add_argument("--output-json", type=Path, default=None, help="Pose report output path")
    args = parser.parse_args()

    outputs = default_output_paths(args.image)
    if args.output_overlay is None:
        args.output_overlay = outputs["overlay"]
    if args.output_edge_mask is None:
        args.output_edge_mask = outputs["edge_mask"]
    if args.output_json is None:
        args.output_json = outputs["json"]

    vertices, faces = parse_obj(args.obj)
    image_bgr = cv2.imread(str(args.image))
    if image_bgr is None:
        raise RuntimeError(f"Failed to read image: {args.image}")

    ordered_indices = boundary_cycle(vertices[:, :2], faces, args.magenta_material)
    object_polygon_3d = vertices[ordered_indices]
    object_polygon_xy = object_polygon_3d[:, :2]

    image_polygon_xy, _ = detect_magenta_polygon(image_bgr, len(object_polygon_3d))
    matched_object_polygon_xy, homography_error = best_planar_correspondence(object_polygon_xy, image_polygon_xy)

    polygon_lookup = {
        tuple(np.round(point[:2], 6)): point for point in object_polygon_3d
    }
    matched_object_polygon_3d = np.asarray(
        [polygon_lookup[tuple(np.round(point, 6))] for point in matched_object_polygon_xy],
        dtype=np.float64,
    )

    result = estimate_pose(vertices, faces, matched_object_polygon_3d, image_polygon_xy, image_bgr)
    overlay = image_bgr.copy()

    object_reports = []

    anchor_report = {
        "edge_parameters": auto_edge_parameters(vertices, anchor_object=True),
        "edge_count": len(result["selected_edges"]),
        "edge_score": result["edge_score"],
        "image_bbox": projected_bbox(vertices, result["rvec"], result["tvec"], result["camera_matrix"]),
        "name": args.obj.name,
    }
    object_reports.append(anchor_report)

    draw_object_overlay(
        overlay,
        vertices,
        result["selected_edges"],
        result["rvec"],
        result["tvec"],
        result["camera_matrix"],
        edge_color=DEFAULT_OBJECT_COLORS[0],
        outer_rect_color=(255, 0, 0),
    )

    result["output_overlay"] = str(args.output_overlay)
    result["output_edge_mask"] = str(args.output_edge_mask)

    rotation_matrix, _ = cv2.Rodrigues(result["rvec"])
    cMo = np.eye(4, dtype=np.float64)
    cMo[:3, :3] = rotation_matrix
    cMo[:3, 3] = result["tvec"].ravel()

    for index, extra_obj in enumerate(args.extra_obj, start=1):
        extra_vertices, extra_faces = parse_obj(extra_obj)
        edge_parameters = auto_edge_parameters(extra_vertices, anchor_object=False)
        extra_edges = select_model_edges(
            extra_vertices,
            extra_faces,
            min_length=edge_parameters["min_length"],
            front_z_threshold=edge_parameters["front_z_threshold"],
            angle_threshold_deg=edge_parameters["angle_threshold_deg"],
        )
        color = DEFAULT_OBJECT_COLORS[index % len(DEFAULT_OBJECT_COLORS)]
        draw_object_overlay(
            overlay,
            extra_vertices,
            extra_edges,
            result["rvec"],
            result["tvec"],
            result["camera_matrix"],
            edge_color=color,
        )
        object_reports.append(
            {
                "edge_parameters": edge_parameters,
                "edge_count": len(extra_edges),
                "edge_score": edge_distance_score(
                    project_edges(
                        extra_vertices,
                        extra_edges,
                        result["rvec"],
                        result["tvec"],
                        result["camera_matrix"],
                        image_bgr.shape,
                    ),
                    result["distance_transform"],
                ),
                "image_bbox": projected_bbox(extra_vertices, result["rvec"], result["tvec"], result["camera_matrix"]),
                "name": extra_obj.name,
            }
        )

    cv2.imwrite(str(args.output_overlay), overlay)
    cv2.imwrite(str(args.output_edge_mask), result["edge_mask"])

    payload = {
        "camera_matrix": result["camera_matrix"].tolist(),
        "edge_score": result["edge_score"],
        "estimated_pose_cMo": cMo.tolist(),
        "homography_match_error_pixels": homography_error,
        "image_magenta_polygon": result["image_magenta_polygon"].tolist(),
        "magenta_reprojection_error_pixels": result["magenta_error"],
        "model_edges_used": len(result["selected_edges"]),
        "object_magenta_polygon": matched_object_polygon_3d.tolist(),
        "objects": object_reports,
        "rvec": result["rvec"].ravel().tolist(),
        "tvec": result["tvec"].ravel().tolist(),
        "total_score": result["total_score"],
    }
    args.output_json.write_text(json.dumps(payload, indent=2))

    print(f"Saved overlay to {args.output_overlay}")
    print(f"Saved edge mask to {args.output_edge_mask}")
    print(f"Saved pose report to {args.output_json}")
    print(f"Selected focal length: {result['camera_matrix'][0, 0]:.3f}")
    print(f"Homography match error: {homography_error:.3f} px")
    print(f"Magenta reprojection error: {result['magenta_error']:.3f} px")
    print(f"Edge score: {result['edge_score']:.3f}")
    if args.extra_obj:
        print(f"Overlayed {len(args.extra_obj)} extra object(s): {', '.join(path.name for path in args.extra_obj)}")


if __name__ == "__main__":
    main()

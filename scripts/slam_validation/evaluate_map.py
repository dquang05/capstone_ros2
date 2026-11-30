#!/usr/bin/env python3
"""Offline geometry evaluation of a saved occupancy map against a Gazebo world.

Uses a hash-checked, fixed rigid world-to-map survey. Never refits the map,
changes its scale, or overwrites inputs. Requires numpy/scipy/Pillow/PyYAML,
matplotlib and the sourced ROS xacro package for nominal LiDAR height.
"""

import argparse
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation, binary_erosion, map_coordinates
from scipy.spatial import cKDTree
import yaml

ROOT = Path(__file__).resolve().parents[2]


def rotation(angle):
    return np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])


def planar_pose(element):
    pose = element.find("pose")
    if pose is None:
        return np.zeros(3), 0.0
    if pose.get("relative_to"):
        raise ValueError("Named pose frames require explicit resolution")
    values = list(map(float, pose.text.split()))
    if len(values) != 6 or not np.all(np.isfinite(values)):
        raise ValueError("Invalid pose")
    if max(abs(values[3]), abs(values[4])) > 1e-10:
        raise ValueError("Tilted geometry is not supported by this slice evaluator")
    return np.array(values[:3]), values[5]


def compose(parent, child):
    a, yaw_a = parent
    b, yaw_b = child
    return np.r_[a[:2] + rotation(yaw_a) @ b[:2], a[2] + b[2]], yaw_a + yaw_b


def nominal_lidar_height():
    import xacro

    source = ROOT / "src/amr_description/urdf/amr.urdf.xacro"
    robot = ET.fromstring(xacro.process_file(str(source)).toxml())
    parents = {j.find("child").get("link"): j for j in robot.findall("joint")}
    height = 0.0
    link = "laser_frame"
    while link in parents:
        joint = parents[link]
        origin = joint.find("origin")
        if origin is not None:
            rpy = list(map(float, origin.get("rpy", "0 0 0").split()))
            if max(abs(v) for v in rpy) > 1e-10:
                raise ValueError("Nonzero mounting rotation: explicit height needed")
            height += float(origin.get("xyz", "0 0 0").split()[2])
        link = joint.find("parent").get("link")
    sensor = robot.find("gazebo[@reference='laser_frame']/sensor")
    if sensor is None or sensor.get("type") != "gpu_lidar":
        raise ValueError("Expected the project GPU LiDAR sensor")
    translation, sensor_yaw = planar_pose(sensor)
    height += translation[2]
    return float(height)


def shapes_at_height(world, height, kind="visual"):
    """Return all horizontal primitive sections; reject unsupported semantics."""
    tree = ET.parse(world)
    if tree.findall(".//include") or tree.findall(".//model/model"):
        raise ValueError("Includes/nested models must be resolved before evaluation")
    shapes, inventory = [], []
    for model in tree.findall(".//world/model"):
        model_pose = planar_pose(model)
        for link in model.findall("link"):
            link_pose = compose(model_pose, planar_pose(link))
            for item in link.findall(kind):
                center, yaw = compose(link_pose, planar_pose(item))
                geometry = item.find("geometry")
                primitive = next(iter(geometry))
                tag = primitive.tag
                record = {
                    "model": model.get("name"),
                    "link": link.get("name"),
                    "name": item.get("name"),
                    "type": tag,
                    "center_world": center.tolist(),
                    "yaw_world": yaw,
                    "intersects": False,
                }
                if tag == "plane":
                    normal = list(map(float, primitive.findtext("normal").split()))
                    if normal != [0.0, 0.0, 1.0]:
                        raise ValueError("Only horizontal ground planes supported")
                    record["excluded"] = "horizontal ground plane"
                    inventory.append(record)
                    continue
                if tag == "box":
                    size = np.array(list(map(float, primitive.findtext("size").split())))
                    half_z = size[2] / 2
                    dimensions = size[:2]
                elif tag == "cylinder":
                    half_z = float(primitive.findtext("length")) / 2
                    dimensions = [float(primitive.findtext("radius"))]
                elif tag == "sphere":
                    radius = float(primitive.findtext("radius"))
                    half_z = radius
                    dimensions = [math.sqrt(max(0.0, radius**2 - (height - center[2]) ** 2))]
                else:
                    raise ValueError("Unsupported primitive: " + tag)
                intersects = bool(abs(height - center[2]) <= half_z)
                record["intersects"] = intersects
                inventory.append(record)
                if intersects:
                    shapes.append((tag, center[:2], yaw, np.asarray(dimensions)))
    if not shapes:
        raise ValueError("No world geometry intersects the sensor plane")
    return shapes, inventory


def rasterize(shapes, transform, x0, y0, width, height, spacing):
    """Union of primitive interiors sampled on a metric grid, y increasing."""
    result = np.zeros((height, width), dtype=bool)
    r = rotation(transform[2])
    for tag, center, yaw, dimensions in shapes:
        center = r @ center + transform[:2]
        yaw += transform[2]
        if tag == "box":
            half = dimensions / 2
            extent = np.abs(rotation(yaw)) @ half
        else:
            extent = np.repeat(dimensions[0], 2)
        low = np.floor((center - extent - [x0, y0]) / spacing).astype(int) - 1
        high = np.ceil((center + extent - [x0, y0]) / spacing).astype(int) + 1
        lo_x, lo_y = np.maximum(low, 0)
        hi_x, hi_y = np.minimum(high, [width, height])
        if hi_x <= lo_x or hi_y <= lo_y:
            continue
        x = x0 + (np.arange(lo_x, hi_x) + 0.5) * spacing - center[0]
        y = y0 + (np.arange(lo_y, hi_y) + 0.5) * spacing - center[1]
        xx, yy = np.meshgrid(x, y)
        if tag == "box":
            local_x = xx * math.cos(yaw) + yy * math.sin(yaw)
            local_y = -xx * math.sin(yaw) + yy * math.cos(yaw)
            inside = (np.abs(local_x) <= half[0]) & (np.abs(local_y) <= half[1])
        else:
            inside = xx**2 + yy**2 <= dimensions[0] ** 2
        result[lo_y:hi_y, lo_x:hi_x] |= inside
    return result


def distribution(distances):
    a = np.asarray(distances)
    if not len(a):
        raise ValueError("Empty boundary comparison")
    return {
        "samples": len(a),
        "mean_m": float(a.mean()),
        "rmse_m": float(np.sqrt(np.mean(a * a))),
        "median_m": float(np.median(a)),
        "p95_m": float(np.percentile(a, 95)),
        "max_m": float(a.max()),
    }


def pixel_coordinates(points, origin, resolution, rows):
    local = (points - origin[:2]) @ rotation(origin[2])
    # Floor indexes containing cells; the image's first row is at the top.
    columns = np.floor(local[:, 0] / resolution).astype(int)
    image_rows = rows - 1 - np.floor(local[:, 1] / resolution).astype(int)
    return image_rows, columns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--map", type=Path, default=ROOT / "src/amr_navigation/maps/restaurant_main.yaml"
    )
    parser.add_argument(
        "--world", type=Path, default=ROOT / "src/amr_gazebo/worlds/restaurant_blueprint.world"
    )
    parser.add_argument(
        "--alignment", type=Path, default=ROOT / "scripts/navigation_validation/world_to_map.json"
    )
    parser.add_argument("--height", type=float, help="nominal LiDAR world height, metres")
    parser.add_argument("--spacing", type=float, default=0.01)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 0.005 <= args.spacing <= 0.025:
        parser.error("Reference spacing must be 0.005 to 0.025 m")
    output = args.output or ROOT / "report/map_quality" / datetime.now().strftime("%Y%m%d_%H%M%S")
    output.mkdir(parents=True, exist_ok=False)
    cfg = yaml.safe_load(args.map.read_text())
    if cfg.get("mode", "trinary") != "trinary":
        raise ValueError("Only trinary occupancy map mode supported")
    image_path = (args.map.parent / cfg["image"]).resolve()
    raw = np.array(Image.open(image_path).convert("L"))
    probability = (raw / 255.0) if cfg.get("negate", 0) else (255.0 - raw) / 255.0
    occupied = probability > cfg["occupied_thresh"]
    free = probability < cfg["free_thresh"]
    known = occupied | free
    origin = np.asarray(cfg["origin"], dtype=float)
    res = float(cfg["resolution"])
    survey = json.loads(args.alignment.read_text())
    if survey["status"] != "GEOMETRY_VALIDATED":
        raise ValueError("Alignment not geometry validated")
    for name, digest in survey["input_hashes"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError("Stale alignment survey: " + name)
    # This survey is specific to these exact input files, not arbitrary maps.
    for path in (args.map, image_path, args.world):
        if str(path.resolve().relative_to(ROOT)) not in survey["input_hashes"]:
            raise ValueError("Input not covered by alignment survey: " + str(path))
    transform = np.asarray(survey["world_to_map"])
    lidar_height = args.height if args.height is not None else nominal_lidar_height()
    shapes, inventory = shapes_at_height(args.world, lidar_height, "visual")
    collision_shapes, collision_inventory = shapes_at_height(args.world, lidar_height, "collision")

    # Padded metric map rectangle prevents raster crop from creating false edges.
    rows, cols = raw.shape
    corners = np.array([[0, 0], [cols * res, 0], [0, rows * res], [cols * res, rows * res]])
    corners = corners @ rotation(origin[2]).T + origin[:2]
    spacing = args.spacing
    low = np.floor((corners.min(axis=0) - 0.5) / spacing) * spacing
    size = np.ceil((corners.max(axis=0) + 0.5 - low) / spacing).astype(int)
    if int(size[0]) * int(size[1]) > 30_000_000:
        raise ValueError("Reference raster exceeds bounded memory budget")
    reference = rasterize(shapes, transform, *low, *size, spacing)
    collisions = rasterize(collision_shapes, transform, *low, *size, spacing)
    boundary = reference & ~binary_erosion(reference, structure=np.ones((3, 3)))
    by, bx = np.where(boundary)
    truth_all = low + (np.c_[bx, by] + 0.5) * spacing
    ir, ic = pixel_coordinates(truth_all, origin, res, rows)
    in_image = (ir >= 0) & (ir < rows) & (ic >= 0) & (ic < cols)
    is_known = np.zeros(len(truth_all), dtype=bool)
    is_known[in_image] = known[ir[in_image], ic[in_image]]
    truth = truth_all[is_known]
    # Compare mapped occupied cells facing known free space; unknown interfaces
    # cannot establish whether a wall has been observed on that side.
    mapped_boundary = occupied & binary_dilation(free, structure=np.ones((3, 3)))
    my, mx = np.where(mapped_boundary)
    mapped = np.c_[(mx + 0.5) * res, (rows - my - 0.5) * res] @ rotation(origin[2]).T + origin[:2]
    if not len(truth) or not len(mapped):
        raise ValueError("Insufficient known reference or mapped boundary")
    forward, _ = cKDTree(truth_all).query(mapped)
    reverse, _ = cKDTree(mapped).query(truth)
    scores = {}
    for tolerance in (0.05, 0.10, 0.15):
        precision = float(np.mean(forward <= tolerance))
        recall = float(np.mean(reverse <= tolerance))
        scores[str(tolerance)] = {
            "precision": precision,
            "recall_known_reference": recall,
            "f1": 2 * precision * recall / (precision + recall) if precision + recall else 0.0,
        }
    worst = {}
    for name, points, distances in [
        ("map_to_reference", mapped, forward),
        ("reference_to_map", truth, reverse),
    ]:
        index = int(np.argmax(distances))
        row, col = pixel_coordinates(points[index : index + 1], origin, res, rows)
        worst[name] = {
            "position_map_m": points[index].tolist(),
            "image_row_col": [int(row[0]), int(col[0])],
            "distance_m": float(distances[index]),
        }

    # Evaluate raster occupancy only in observed cells. Pixel-centre sampling
    # is reported separately because thin legs and 5 cm cell phase affect IoU.
    yy, xx = np.indices(raw.shape)
    centers = np.c_[(xx.ravel() + 0.5) * res, (rows - yy.ravel() - 0.5) * res]
    centers = centers @ rotation(origin[2]).T + origin[:2]
    grid = ((centers - low) / spacing - 0.5).T[::-1]
    ref_at_pixels = (
        map_coordinates(reference.astype(np.uint8), grid, order=0, mode="constant", cval=0)
        .reshape(raw.shape)
        .astype(bool)
    )
    tp = int(np.sum(known & occupied & ref_at_pixels))
    fp = int(np.sum(known & occupied & ~ref_at_pixels))
    fn = int(np.sum(known & ~occupied & ref_at_pixels))
    tn = int(np.sum(known & ~occupied & ~ref_at_pixels))
    summary = {
        "status": "MEASURED",
        "method": "fixed rigid alignment; visual union slice; bidirectional nearest boundary",
        "lidar_height_m": lidar_height,
        "reference_spacing_m": spacing,
        "map_resolution_m": res,
        "map_size_pixels": [cols, rows],
        "world_to_map": transform.tolist(),
        "alignment_refitted": False,
        "alignment_fit_rmse_m": survey["fit_rmse_m"],
        "alignment_held_out_surfaces": survey["held_out_surfaces"],
        "geometry": {
            "visual_sections": len(shapes),
            "collision_sections": len(collision_shapes),
            "visual_collision_xor_area_m2": float(
                np.count_nonzero(reference ^ collisions) * spacing**2
            ),
        },
        "map_cells": {
            "occupied": int(occupied.sum()),
            "free": int(free.sum()),
            "unknown": int((~known).sum()),
            "known_fraction_of_exported_rectangle": float(known.mean()),
        },
        "boundaries": {
            "mapped_boundary_cells": len(mapped),
            "reference_samples_in_rectangle": int(in_image.sum()),
            "reference_samples_in_known_cells": len(truth),
            "known_fraction_of_reference_boundary_in_rectangle": float(
                is_known.sum() / in_image.sum()
            ),
        },
        "map_to_reference": distribution(forward),
        "reference_to_map_known_only": distribution(reverse),
        "boundary_scores_by_tolerance_m": scores,
        "worst_boundary_samples": worst,
        "occupancy_known_cells_pixel_center": {
            "tp": tp,
            "fp": fp,
            "fn": fn,
            "tn": tn,
            "occupied_iou": tp / (tp + fp + fn),
            "accuracy": (tp + tn) / (tp + fp + fn + tn),
        },
        "limitations": [
            "Offline static nominal horizontal sensor plane; no live Gazebo sensor rendering.",
            "No observed-ray history: known-cell mask is an approximation of observed surfaces; unknown excluded from recall.",
            "5 cm map cells and 1 cm reference raster contribute discretization error.",
            "Rigid registration estimated from two annotated walls, not exact external truth; held-out checks reported.",
            "Boundary precision/recall use many-to-one nearest matching; not proof of topological correctness.",
            "Global maximum can include map-edge artefacts, unmatched furniture and local deformation.",
            "Occupancy IoU is sensitive to thin geometry and pixel phase; free-space majority can inflate accuracy.",
            "No universal PASS/FAIL threshold is imposed; no trajectory/loop-closure claim.",
        ],
        "input_sha256": {
            str(p.resolve().relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (args.map, image_path, args.world, args.alignment)
        },
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (output / "geometry_inventory.json").write_text(json.dumps(inventory, indent=2) + "\n")
    np.savetxt(
        output / "mapped_boundary_errors.csv",
        np.c_[mapped, forward],
        delimiter=",",
        header="x_map_m,y_map_m,distance_to_world_boundary_m",
        comments="",
    )
    np.savetxt(
        output / "reference_boundary_errors.csv",
        np.c_[truth, reverse],
        delimiter=",",
        header="x_map_m,y_map_m,distance_to_mapped_boundary_m",
        comments="",
    )
    np.savez_compressed(
        output / "reference_raster.npz", occupied=reference, origin_xy=low, spacing_m=spacing
    )
    plot_report(output, raw, origin, res, truth_all, mapped, forward, truth, reverse)
    write_report(output, summary)
    print(json.dumps(summary, indent=2))
    print("Report:", output / "REPORT.md")


def plot_report(output, raw, origin, res, truth_all, mapped, forward, truth, reverse):
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/capstone_map_eval_mpl")
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    h, w = raw.shape

    def coordinates(points):
        local = (points - origin[:2]) @ rotation(origin[2])
        return local[:, 0] / res - 0.5, h - local[:, 1] / res - 0.5

    fig, axes = plt.subplots(1, 3, figsize=(21, 7), constrained_layout=True)
    for ax in axes:
        ax.imshow(raw, cmap="gray", vmin=0, vmax=255)
        ax.set_xlim(-0.5, w - 0.5)
        ax.set_ylim(h - 0.5, -0.5)
        ax.set_xlabel(f"Map pixel column ({res:g} m/pixel)")
    axes[0].scatter(*coordinates(truth_all), s=0.15, c="red", alpha=0.6)
    axes[0].set_title("World visual boundaries over saved map")
    a = axes[1].scatter(*coordinates(mapped), c=forward * 100, s=3, cmap="turbo", vmin=0, vmax=30)
    axes[1].set_title("Mapped boundary -> world (cm; clipped at 30)")
    axes[2].scatter(*coordinates(truth), c=reverse * 100, s=1, cmap="turbo", vmin=0, vmax=30)
    axes[2].set_title("Known world boundary -> mapped boundary (cm)")
    fig.colorbar(a, ax=axes[1:], label="Nearest boundary distance (cm)", shrink=0.6)
    fig.savefig(output / "map_error_overlay.png", dpi=180)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), constrained_layout=True)
    for data, label in ((forward, "Map -> world"), (reverse, "World -> map (known)")):
        sorted_data = np.sort(data) * 100
        axes[0].plot(sorted_data, np.arange(1, len(data) + 1) / len(data), label=label)
        axes[1].hist(
            np.minimum(data * 100, 50),
            bins=50,
            range=(0, 50),
            weights=np.ones(len(data)) / len(data),
            histtype="step",
            label=label,
        )
    axes[0].set(xlabel="Distance (cm)", ylabel="Cumulative fraction", xlim=(0, 50))
    axes[1].set(xlabel="Distance (cm; values >=50 in final bin)", ylabel="Fraction")
    for ax in axes:
        ax.grid(alpha=0.2)
        ax.legend()
    fig.savefig(output / "error_distribution.png", dpi=180)
    plt.close(fig)


def write_report(output, s):
    """Write an English report from computed metrics without changing their values."""
    a, b = s["map_to_reference"], s["reference_to_map_known_only"]
    lines = [
        "# restaurant_main map evaluation against Gazebo",
        "",
        "Offline evaluation of static geometry; Gazebo/SLAM inputs are read-only.",
        "",
        "## Method",
        "",
        f"World visual cross-section at nominal LiDAR height **{s['lidar_height_m']:.3f} m**. "
        f"Map resolution **{s['map_resolution_m']:.3f} m/cell**, reference raster **{s['reference_spacing_m']:.3f} m**.",
        "",
        "Retain the wall-validated rigid world→map registration without refitting or rescaling the map. "
        "Union object sections before extracting boundaries, removing internal boundaries of overlapping objects. "
        "Map boundaries are occupied cells adjacent to free cells; the reverse direction considers reference boundaries in known map cells only.",
        "",
        "## Boundary error",
        "",
        "| Metric | Map → world | World → map, known region |",
        "|---|---:|---:|",
    ]
    for key, label in [
        ("mean_m", "Mean"),
        ("rmse_m", "RMSE"),
        ("median_m", "Median"),
        ("p95_m", "P95"),
        ("max_m", "Maximum"),
    ]:
        lines.append(f"| {label} | {a[key]*100:.2f} cm | {b[key]*100:.2f} cm |")
    lines += [
        "",
        "| Tolerance | Boundary precision | Known-region boundary recall | F1 |",
        "|---|---:|---:|---:|",
    ]
    for tolerance, values in s["boundary_scores_by_tolerance_m"].items():
        lines.append(
            f"| {float(tolerance)*100:.0f} cm | {values['precision']:.2%} | "
            f"{values['recall_known_reference']:.2%} | {values['f1']:.2%} |"
        )
    lines += [
        "",
        "## Scope and additional metrics",
        "",
        f"- Map: {s['map_size_pixels'][0]} × {s['map_size_pixels'][1]} cells; "
        f"{s['map_cells']['known_fraction_of_exported_rectangle']:.2%} known cells in the exported rectangle.",
        f"- Reference: {s['geometry']['visual_sections']} visual sections; "
        f"visual/collision raster XOR area at the slice: {s['geometry']['visual_collision_xor_area_m2']:.4f} m².",
        f"- {s['boundaries']['known_fraction_of_reference_boundary_in_rectangle']:.2%} world boundary samples "
        "within the map rectangle fall in known cells; this is not coverage of the entire restaurant.",
        f"- Occupied IoU on known cells, sampled at cell centers: "
        f"{s['occupancy_known_cells_pixel_center']['occupied_iou']:.2%}. "
        "Sensitive to thin walls/chair legs and grid alignment; do not use as the sole quality measure.",
        "",
        "## Registration and limitations",
        "",
        f"RMSE on the two registration walls: {s['alignment_fit_rmse_m']*100:.2f} cm. "
        "Independent check-surface errors are stored in summary.json; "
        "registration uncertainty contributes to the measured map error.",
        "",
    ]
    lines += ["- " + item for item in s["limitations"]]
    lines += [
        "",
        "## Output files",
        "",
        "- [Overlay and error heatmap](map_error_overlay.png)",
        "- [Error distribution](error_distribution.png)",
        "- [Metrics and input hashes](summary.json)",
        "- `mapped_boundary_errors.csv`, `reference_boundary_errors.csv`: per-point errors.",
        "- `geometry_inventory.json`: primitive inventory and plane-slice status.",
        "- `reference_raster.npz`: reference raster, origin, and grid spacing.",
        "",
    ]
    (output / "REPORT.md").write_text("\n".join(lines))


if __name__ == "__main__":
    main()

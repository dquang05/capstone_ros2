"""Independent architectural surface survey. Pixel ROIs are explicit manual annotations, not robot poses."""

from pathlib import Path
import os
import json
import hashlib

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
import numpy as np
import xml.etree.ElementTree as E
import math
from PIL import Image
from scipy.optimize import least_squares
import yaml

map_yaml = Path("src/amr_navigation/maps/restaurant_main.yaml")
config = yaml.safe_load(map_yaml.read_text())
assert config["origin"][2] == 0 and config.get("negate", 0) == 0
im = np.array(Image.open(map_yaml.parent / config["image"]))
origin = np.array(config["origin"][:2])
res = float(config["resolution"])
world = E.parse("src/amr_gazebo/worlds/restaurant_blueprint.world")


def line(name, side=None):
    c = world.find('.//collision[@name="' + name + '"]')
    p = np.array(list(map(float, c.findtext("pose").split())))
    size = np.array(list(map(float, c.findtext("geometry/box/size").split())))
    n = np.array([-np.sin(p[5]), np.cos(p[5])])
    side = np.sign(n @ (-p[:2])) if side is None else side
    return n, n @ p[:2] + side * size[1] / 2


def points(roi):
    x0, x1, y0, y1 = roi
    ys, xs = np.where(im[y0:y1, x0:x1] < 65)
    xs += x0
    ys += y0
    return origin + np.c_[xs + 0.5, im.shape[0] - ys - 0.5] * res


def dist(t, pts, name, side=None):
    n, b = line(name, side)
    th = t[2]
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    return ((pts - t[:2]) @ R) @ n - b


fit = [("wall_north_col", (250, 390, 297, 301)), ("wall_east_col", (0, 4, 140, 285))]
f = lambda t: np.concatenate([dist(t, points(roi), name) for name, roi in fit])
# Opposite directed architectural topology fixes the pi branch; translations from measured lines.
R0 = np.array([[-1.0, 0.0], [0.0, -1.0]])
A = []
B = []
for name, roi in fit:
    n, b = line(name)
    nm = R0 @ n
    A.append(nm)
    B.append(np.median(points(roi) @ nm) - b)
seed = np.r_[np.linalg.solve(A, B), np.pi]
t = least_squares(f, seed).x
print("transform", t, "fit", np.sqrt(np.mean(f(t) ** 2)))
checks = []
for name, roi, side in [
    ("wall_south_east_col", (176, 218, 25, 30), None),
    ("wall_west_slant_col", (435, 473, 95, 257), None),
    ("wall_main_entrance_col", (300, 375, 0, 40), None),
    ("kitchen_vert_main_col", (107, 110, 170, 280), 1),
    ("kitchen_vert_main_col", (111, 114, 180, 280), -1),
]:
    pts = points(roi)
    if name == "wall_west_slant_col":
        pts = pts[
            np.abs(
                (pts[:, 0] - origin[0]) / 0.05
                - 422
                - ((im.shape[0] - (pts[:, 1] - origin[1]) / 0.05) - 43) * 60 / 254
            )
            < 2
        ]
    if name == "wall_main_entrance_col":
        pix = (pts - origin) / 0.05
        u = pix[:, 0] - 0.5
        v = im.shape[0] - pix[:, 1] - 0.5
        pts = pts[np.abs(v - (u - 284) * 41 / 101) < 2]
    d = abs(dist(t, pts, name, side))
    checks.append(
        {
            "collision": name,
            "roi_pixels": roi,
            "side": side,
            "samples": len(d),
            "median_m": float(np.median(d)),
            "p95_m": float(np.percentile(d, 95)),
        }
    )
    print(name, len(d), "median", np.median(d), "p95", np.percentile(d, 95))

# Refuse unsupported model/link transforms, rotations, changed visual or sensor-height semantics.
for check in fit + [(c["collision"], c["roi_pixels"]) for c in checks]:
    name = check[0]
    model = world.find('.//model[@name="restaurant_boundary"]')
    assert model.find("pose") is None
    link = next(
        l for l in model.findall("link") if l.find('collision[@name="' + name + '"]') is not None
    )
    assert link.find("pose") is None
    col = link.find('collision[@name="' + name + '"]')
    visual = link.find('visual[@name="' + name.replace("_col", "_vis") + '"]')
    assert col.findtext("pose") == visual.findtext("pose")
    assert col.findtext("geometry/box/size") == visual.findtext("geometry/box/size")
    posevals = list(map(float, col.findtext("pose").split()))
    dims = list(map(float, col.findtext("geometry/box/size").split()))
    assert (
        posevals[3:5] == [0.0, 0.0]
        and posevals[2] - dims[2] / 2 <= 0
        and posevals[2] + dims[2] / 2 >= 2.0
    )
# Opposite (0-degree) semantic branch must fail independent checks.
A0 = []
B0 = []
for name, roi in fit:
    n, b = line(name)
    A0.append(n)
    B0.append(np.median(points(roi) @ n) - b)
wrong = least_squares(f, np.r_[np.linalg.solve(A0, B0), 0.0]).x
wrong_errors = [
    float(np.median(abs(dist(wrong, points(c["roi_pixels"]), c["collision"], c["side"]))))
    for c in checks
]
assert max(wrong_errors) > 1.0, "Orientation branch ambiguous"
status = (
    "GEOMETRY_VALIDATED"
    if all(c["samples"] >= 30 and c["p95_m"] <= 0.10 for c in checks)
    and np.sqrt(np.mean(f(t) ** 2)) < 0.05
    else "UNVERIFIED"
)
files = [
    "src/amr_navigation/maps/restaurant_main.pgm",
    "src/amr_navigation/maps/restaurant_main.yaml",
    "src/amr_gazebo/worlds/restaurant_blueprint.world",
]
result = {
    "status": status,
    "world_to_map": [float(t[0]), float(t[1]), float(np.arctan2(np.sin(t[2]), np.cos(t[2])))],
    "formula": "p_map=R(yaw)*p_world+[tx,ty]; yaw_map=wrap(yaw_world+yaw)",
    "basis": "static collision/visual wall faces vs fixed PGM pixel annotations; no AMCL, odometry, GT trajectory, goal or spawn inputs",
    "rejected_zero_degree_branch_median_residuals_m": wrong_errors,
    "calibration_surfaces": fit,
    "held_out_surfaces": checks,
    "fit_rmse_m": float(np.sqrt(np.mean(f(t) ** 2))),
    "limits": "Approximate rigid map registration, 0.05m pixels. Held-out p95 <=0.10m is an empirical geometry check, not a bound everywhere or exact ground truth. Local SLAM deformation remains.",
    "input_hashes": {n: hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in files},
}
Path("scripts/navigation_validation/world_to_map.json").write_text(json.dumps(result, indent=2))
Path("report/WORLD_TO_MAP_GEOMETRY_EVIDENCE.json").write_text(json.dumps(result, indent=2))
# Overlay only surveyed world wall faces on map, separately from measured pixel annotations.
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

fig, ax = plt.subplots(figsize=(12, 8))
ax.imshow(im, cmap="gray", vmin=0, vmax=255)
for c in checks:
    x0, x1, y0, y1 = c["roi_pixels"]
    ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, color="lime", linewidth=1))
for name, _ in fit + [(c["collision"], c["roi_pixels"]) for c in checks]:
    col = world.find('.//collision[@name="' + name + '"]')
    p = np.array(list(map(float, col.findtext("pose").split())))
    size = np.array(list(map(float, col.findtext("geometry/box/size").split())))
    u = np.array([np.cos(p[5]), np.sin(p[5])])
    n, b = line(name)
    center = p[:2] + n * (b - n @ p[:2])
    q = center + np.linspace(-size[0] / 2, size[0] / 2, 100)[:, None] * u
    R = np.array([[np.cos(t[2]), -np.sin(t[2])], [np.sin(t[2]), np.cos(t[2])]])
    xy = ((q @ R.T + t[:2]) - origin) / res
    ax.plot(xy[:, 0] - 0.5, im.shape[0] - xy[:, 1] - 0.5, "r-", alpha=0.6, linewidth=1)
ax.set_title("World wall surfaces projected into map; green = held-out survey ROIs")
fig.tight_layout()
fig.savefig("report/WORLD_TO_MAP_OVERLAY.png")
plt.close(fig)
print(status)

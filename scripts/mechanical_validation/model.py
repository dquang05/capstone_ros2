"""Prepare an isolated flat-floor model without changing the source configuration."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]


def transform(xyz="0 0 0", rpy="0 0 0"):
    """Return a homogeneous parent-to-child transform in SI units."""
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", list(map(float, rpy.split()))).as_matrix()
    result[:3, 3] = list(map(float, xyz.split()))
    return result


def audit_urdf(robot):
    """Sum link inertias in base_footprint at zero joint positions, including trays."""
    frames = {"base_footprint": np.eye(4)}
    pending = list(robot.findall("joint"))
    while pending:
        resolved = []
        for joint in pending:
            parent, child = joint.find("parent").get("link"), joint.find("child").get("link")
            if parent in frames:
                origin = joint.find("origin")
                local = (
                    transform()
                    if origin is None
                    else transform(origin.get("xyz", "0 0 0"), origin.get("rpy", "0 0 0"))
                )
                frames[child] = frames[parent] @ local
                resolved.append(joint)
        if not resolved:
            raise ValueError("URDF joints do not resolve from base_footprint")
        pending = [joint for joint in pending if joint not in resolved]
    links = []
    for link in robot.findall("link"):
        inertia = link.find("inertial")
        if inertia is None:
            continue
        mass = float(inertia.find("mass").get("value"))
        origin = inertia.find("origin")
        local = (
            transform()
            if origin is None
            else transform(origin.get("xyz", "0 0 0"), origin.get("rpy", "0 0 0"))
        )
        com = (frames[link.get("name")] @ local)[:3, 3]
        links.append(
            {"link": link.get("name"), "mass_kg": mass, "com_base_footprint_m": com.tolist()}
        )
    mass = sum(item["mass_kg"] for item in links)
    com = sum(item["mass_kg"] * np.array(item["com_base_footprint_m"]) for item in links) / mass
    trays = [item for item in links if item["link"].startswith("food_tray_")]
    return {
        "mass_kg": mass,
        "com_base_footprint_m": com.tolist(),
        "tray_links": trays,
        "tray_mass_total_kg": sum(item["mass_kg"] for item in trays),
        "additional_payload_added_kg": 0.0,
        "links": links,
    }


def prepare(output, step=0.004, drive_track_override=None):
    """Reuse the wheel-track world; change only test-local pose observation settings."""
    spec = importlib.util.spec_from_file_location(
        "mechanical_flat_world", ROOT / "scripts/wheel_track_validation/run_test.py"
    )
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    world, geometry = helper.make_world(None, output, step, None)
    audit = audit_urdf(ET.parse(output / "robot.urdf").getroot())
    tree = ET.parse(world)
    model = tree.find("world/model[@name='track_test_robot']")
    sdf_mass, sdf_com = audit_sdf(model)
    if not np.isclose(sdf_mass, audit["mass_kg"], atol=1e-9) or not np.allclose(
        sdf_com, audit["com_base_footprint_m"], atol=1e-9
    ):
        raise ValueError("Converted SDF mass/COM differs from source URDF")
    audit["converted_sdf_mass_kg"] = sdf_mass
    audit["converted_sdf_com_model_m"] = sdf_com
    publisher = tree.find(
        "world/model[@name='track_test_robot']/plugin[@name='gz::sim::systems::OdometryPublisher']"
    )
    publisher.find("dimensions").text = "3"
    # Pose-derived velocities below are authoritative. Preserve the plugin's
    # original filtered twist separately so its averaging is not hidden.
    publisher.find("odom_publish_frequency").text = "50"
    tree.find("world/physics/real_time_factor").text = "1"
    if drive_track_override is not None:
        model.find("plugin[@name='gz::sim::systems::DiffDrive']/wheel_separation").text = str(drive_track_override)
        geometry["drive_track_m"] = drive_track_override
    tree.write(world, encoding="unicode")
    audit.update(
        {
            "geometry": geometry,
            "trial_drive_track_override_m": drive_track_override,
            "physics_step_s": step,
            "gravity_m_s2": 9.8,
            "pose_source": "/ground_truth/odom; gz::sim::systems::OdometryPublisher dimensions=3, 50 Hz",
            "model_changes": "visuals/sensors omitted by reused flat-floor helper; observation dimensions=3; no added mass",
        }
    )
    return world, audit


def audit_sdf(model):
    """Resolve explicit SDF pose frames after fixed-joint lumping, excluding spawn pose."""
    frames = {"__model__": np.eye(4)}
    pending = (
        list(model.findall("link")) + list(model.findall("joint")) + list(model.findall("frame"))
    )
    while pending:
        resolved = []
        for element in pending:
            pose = element.find("pose")
            default = (
                element.get("attached_to", "__model__") if element.tag == "frame" else "__model__"
            )
            relative = default if pose is None else pose.get("relative_to", default)
            if relative in frames:
                values = [0.0] * 6 if pose is None else list(map(float, pose.text.split()))
                local = transform(" ".join(map(str, values[:3])), " ".join(map(str, values[3:])))
                frames[element.get("name")] = frames[relative] @ local
                resolved.append(element)
        if not resolved:
            raise ValueError("Unsupported or unresolved converted SDF pose frames")
        pending = [element for element in pending if element not in resolved]
    mass = 0.0
    weighted = np.zeros(3)
    for link in model.findall("link"):
        inertia = link.find("inertial")
        if inertia is None:
            continue
        link_mass = float(inertia.findtext("mass"))
        pose = inertia.find("pose")
        if pose is not None and pose.get("relative_to"):
            raise ValueError("Explicit inertial relative frame is not supported")
        values = list(map(float, inertia.findtext("pose", "0 0 0 0 0 0").split()))
        com = frames[link.get("name")] @ np.array([*values[:3], 1])
        weighted += link_mass * com[:3]
        mass += link_mass
    return mass, (weighted / mass).tolist()

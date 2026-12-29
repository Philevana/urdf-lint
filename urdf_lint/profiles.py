"""Simulator-readiness profiles: will this URDF survive MuJoCo / Isaac?

These are heuristic warnings, not proofs. Thresholds are deliberately
conservative so a clean, real robot description stays quiet.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

from .checker import Issue, _float

PROFILES = {
    "mujoco": {
        "mesh_ext": {".stl", ".obj", ".msh"},
        "joint_types": {"revolute", "continuous", "prismatic", "fixed", "floating"},
    },
    "isaac": {
        "mesh_ext": {".stl", ".obj", ".dae", ".usd", ".usda", ".usdc"},
        "joint_types": {"revolute", "continuous", "prismatic", "fixed", "floating"},
    },
}

# Below this principal moment (kg*m^2) MuJoCo-style solvers get twitchy
# unless the timestep is very small.
TINY_INERTIA = 1e-7
# Inertia implied radius of gyration vs geometry size: flag wild mismatch.
GYRATION_RATIO_MAX = 5.0


def _geometry_size(link: ET.Element) -> float | None:
    """Characteristic size (max dimension) of first primitive geometry."""
    for kind in ("collision", "visual"):
        for el in link.findall(kind):
            geo = el.find("geometry")
            if geo is None:
                continue
            box = geo.find("box")
            if box is not None:
                parts = [_float(v) for v in box.get("size", "").split()]
                if len(parts) == 3 and all(p for p in parts):
                    return max(parts)
            sphere = geo.find("sphere")
            if sphere is not None and _float(sphere.get("radius")):
                return 2 * _float(sphere.get("radius"))
            cyl = geo.find("cylinder")
            if cyl is not None and _float(cyl.get("length")):
                return max(_float(cyl.get("length")),
                           2 * (_float(cyl.get("radius")) or 0))
    return None


def _com(link: ET.Element) -> list[float] | None:
    origin = link.find("inertial/origin")
    if origin is None:
        return [0.0, 0.0, 0.0]
    parts = [_float(v) for v in origin.get("xyz", "0 0 0").split()]
    return parts if len(parts) == 3 and all(p is not None for p in parts) else None


def check_profile(root: ET.Element, profile: str) -> list[Issue]:
    if profile not in PROFILES:
        return [Issue("error", "profile-unknown",
                      f"Unknown profile '{profile}'; choose from {sorted(PROFILES)}.")]
    spec = PROFILES[profile]
    issues: list[Issue] = []

    masses = []
    for link in root.findall("link"):
        name = link.get("name", "?")
        mass = _float(link.findtext("inertial/mass", default="") or
                      (link.find("inertial/mass").get("value")
                       if link.find("inertial/mass") is not None else None))
        if mass and mass > 0:
            masses.append(mass)

        inertia = link.find("inertial/inertia")
        if inertia is not None:
            diag = [_float(inertia.get(k)) for k in ("ixx", "iyy", "izz")]
            if all(d is not None and d > 0 for d in diag):
                if min(diag) < TINY_INERTIA:
                    issues.append(Issue(
                        "warning", f"{profile}-inertia-tiny",
                        f"Link '{name}' smallest principal moment "
                        f"{min(diag):.3g} kg*m^2 is tiny; {profile} solvers "
                        "may need a much smaller timestep.", name))
                size = _geometry_size(link)
                if mass and size:
                    # radius of gyration implied by largest moment
                    k = math.sqrt(max(diag) / mass)
                    if k > GYRATION_RATIO_MAX * size:
                        issues.append(Issue(
                            "warning", "inertia-implausible",
                            f"Link '{name}' inertia implies radius of gyration "
                            f"{k:.3g} m but geometry is ~{size:.3g} m; check "
                            "units (mm vs m?) in the CAD export.", name))
        com = _com(link)
        size = _geometry_size(link)
        if com is not None and size:
            if math.sqrt(sum(c * c for c in com)) > size:
                issues.append(Issue(
                    "warning", "com-outside-geometry",
                    f"Link '{name}' center of mass {com} lies well outside "
                    f"its ~{size:.3g} m geometry.", name))

        for kind in ("visual", "collision"):
            for el in link.findall(kind):
                mesh = el.find("geometry/mesh")
                if mesh is not None and mesh.get("filename"):
                    ext = Path(mesh.get("filename")).suffix.lower()
                    if ext and ext not in spec["mesh_ext"]:
                        issues.append(Issue(
                            "warning", f"{profile}-mesh-format",
                            f"Link '{name}' {kind} mesh '{mesh.get('filename')}' "
                            f"format '{ext}' is not loaded by {profile} "
                            f"(supported: {sorted(spec['mesh_ext'])}).", name))

    if masses and max(masses) / min(masses) > 1000:
        issues.append(Issue(
            "warning", "mass-ratio-extreme",
            f"Link mass ratio {max(masses)/min(masses):.3g}:1 is extreme; "
            "solver conditioning may suffer."))

    for joint in root.findall("joint"):
        name = joint.get("name", "?")
        jtype = joint.get("type", "")
        if jtype and jtype not in spec["joint_types"]:
            issues.append(Issue(
                "warning", f"{profile}-joint-type",
                f"Joint '{name}' type '{jtype}' is not supported by "
                f"{profile}; it will be dropped or converted.", name))
        dynamics = joint.find("dynamics")
        if profile == "mujoco" and dynamics is None and jtype in (
                "revolute", "continuous", "prismatic"):
            issues.append(Issue(
                "warning", "mujoco-no-dynamics",
                f"Joint '{name}' has no <dynamics> damping/friction; "
                "MuJoCo defaults may differ from your other simulator.", name))
    return issues

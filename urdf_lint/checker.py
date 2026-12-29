"""Static checks for URDF files.

The goal is not to replace a real parser (``urdfdom``, MuJoCo, Isaac Sim),
but to catch the boring mistakes that waste simulation debugging time:
missing inertia, dangling joint references, inverted limits, zero axes,
and physically impossible inertia tensors.

Only the Python standard library is used, so the tool runs anywhere.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, asdict
from pathlib import Path


@dataclass
class Issue:
    severity: str  # "error" | "warning"
    code: str
    message: str
    element: str = ""

    def to_dict(self) -> dict:
        return asdict(self)


def _float(value, default=None):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _check_links(root: ET.Element, issues: list[Issue], base_dir=None, package_map=None) -> dict[str, ET.Element]:
    links: dict[str, ET.Element] = {}
    for link in root.findall("link"):
        name = link.get("name", "")
        if not name:
            issues.append(Issue("error", "link-no-name", "A <link> has no name attribute."))
            continue
        if name in links:
            issues.append(Issue("error", "link-duplicate", f"Duplicate link name '{name}'.", name))
            continue
        links[name] = link
        _check_inertial(link, name, issues)
        _check_geometry(link, name, issues, base_dir, package_map)
    if not links:
        issues.append(Issue("error", "no-links", "The robot contains no <link> elements."))
    return links


def _check_inertial(link: ET.Element, name: str, issues: list[Issue]) -> None:
    inertial = link.find("inertial")
    if inertial is None:
        issues.append(Issue(
            "warning", "link-no-inertial",
            f"Link '{name}' has no <inertial>; simulators will assume zero/default mass.", name))
        return

    mass_el = inertial.find("mass")
    mass = _float(mass_el.get("value")) if mass_el is not None else None
    if mass is None:
        issues.append(Issue("error", "mass-missing", f"Link '{name}' inertial has no valid mass.", name))
    elif mass <= 0:
        issues.append(Issue("error", "mass-non-positive", f"Link '{name}' mass must be > 0, got {mass}.", name))

    inertia_el = inertial.find("inertia")
    if inertia_el is None:
        issues.append(Issue("error", "inertia-missing", f"Link '{name}' inertial has no <inertia>.", name))
        return

    diag = {}
    for key in ("ixx", "iyy", "izz"):
        value = _float(inertia_el.get(key))
        if value is None:
            issues.append(Issue("error", "inertia-invalid",
                                f"Link '{name}' inertia {key} is missing or not a number.", name))
        elif value <= 0:
            issues.append(Issue("error", "inertia-non-positive",
                                f"Link '{name}' inertia {key} must be > 0, got {value}.", name))
        else:
            diag[key] = value

    # Principal moments of a real rigid body satisfy the triangle inequalities.
    if len(diag) == 3:
        ixx, iyy, izz = diag["ixx"], diag["iyy"], diag["izz"]
        if ixx + iyy < izz or iyy + izz < ixx or izz + ixx < iyy:
            issues.append(Issue(
                "warning", "inertia-triangle",
                f"Link '{name}' principal moments ({ixx}, {iyy}, {izz}) violate the "
                "triangle inequality; no real rigid body has this inertia tensor.", name))


MESH_EXTENSIONS = {".stl", ".dae", ".obj", ".glb", ".gltf", ".ply"}


def _resolve_mesh(filename: str, base_dir, package_map) -> Path | None:
    """Resolve a mesh filename to a local path, or None if unresolvable."""
    if filename.startswith("package://"):
        rest = filename[len("package://"):]
        pkg, _, rel = rest.partition("/")
        if package_map and pkg in package_map:
            return Path(package_map[pkg]) / rel
        return None
    if filename.startswith("file://"):
        return Path(filename[len("file://"):])
    path = Path(filename)
    if path.is_absolute():
        return path
    return (Path(base_dir) / path) if base_dir else path


def _check_geometry(link: ET.Element, name: str, issues: list[Issue],
                    base_dir=None, package_map=None) -> None:
    for kind in ("visual", "collision"):
        for el in link.findall(kind):
            geometry = el.find("geometry")
            if geometry is None or len(geometry) == 0:
                issues.append(Issue("warning", f"{kind}-no-geometry",
                                    f"Link '{name}' has a <{kind}> without geometry.", name))
                continue
            mesh = geometry.find("mesh")
            if mesh is None:
                continue
            filename = mesh.get("filename")
            if not filename:
                issues.append(Issue("error", "mesh-no-filename",
                                    f"Link '{name}' {kind} mesh has no filename.", name))
                continue
            scale = mesh.get("scale")
            if scale:
                parts = [_float(v) for v in scale.split()]
                if len(parts) != 3 or any(v is None or v <= 0 for v in parts):
                    issues.append(Issue(
                        "error", "mesh-scale-invalid",
                        f"Link '{name}' {kind} mesh scale '{scale}' is not "
                        "three positive numbers.", name))
            suffix = Path(filename).suffix.lower()
            if suffix and suffix not in MESH_EXTENSIONS:
                issues.append(Issue(
                    "warning", "mesh-extension-unknown",
                    f"Link '{name}' {kind} mesh '{filename}' has unusual "
                    f"extension '{suffix}'.", name))
            if base_dir is not None:
                resolved = _resolve_mesh(filename, base_dir, package_map)
                if resolved is None:
                    issues.append(Issue(
                        "warning", "mesh-package-unresolved",
                        f"Link '{name}' {kind} mesh '{filename}' cannot be "
                        "resolved; pass --package NAME=PATH to check it.", name))
                elif not resolved.exists():
                    issues.append(Issue(
                        "error", "mesh-not-found",
                        f"Link '{name}' {kind} mesh '{filename}' not found "
                        f"(looked at {resolved}).", name))


def _check_joints(root: ET.Element, links: dict, issues: list[Issue]) -> None:
    seen: set[str] = set()
    children: set[str] = set()

    for joint in root.findall("joint"):
        name = joint.get("name", "")
        jtype = joint.get("type", "")
        if not name:
            issues.append(Issue("error", "joint-no-name", "A <joint> has no name attribute."))
            continue
        if name in seen:
            issues.append(Issue("error", "joint-duplicate", f"Duplicate joint name '{name}'.", name))
        seen.add(name)

        if jtype not in ("revolute", "continuous", "prismatic", "fixed", "floating", "planar"):
            issues.append(Issue("error", "joint-type-unknown",
                                f"Joint '{name}' has unknown type '{jtype}'.", name))

        for role in ("parent", "child"):
            el = joint.find(role)
            ref = el.get("link") if el is not None else None
            if not ref:
                issues.append(Issue("error", f"joint-no-{role}",
                                    f"Joint '{name}' has no {role} link.", name))
            elif ref not in links:
                issues.append(Issue("error", f"joint-{role}-missing",
                                    f"Joint '{name}' {role} link '{ref}' does not exist.", name))
            elif role == "child":
                if ref in children:
                    issues.append(Issue("error", "link-multiple-parents",
                                        f"Link '{ref}' is the child of more than one joint; "
                                        "URDF must be a tree.", ref))
                children.add(ref)

        if jtype in ("revolute", "continuous", "prismatic"):
            _check_axis(joint, name, issues)
        if jtype in ("revolute", "prismatic"):
            _check_limit(joint, name, issues)

    roots = [n for n in links if n not in children]
    if links and not roots:
        issues.append(Issue("error", "no-root-link",
                            "Every link is a joint child; the kinematic tree has a cycle."))
    elif len(roots) > 1:
        issues.append(Issue("warning", "multiple-root-links",
                            f"Multiple root links {roots}; expected exactly one tree."))


def _check_axis(joint: ET.Element, name: str, issues: list[Issue]) -> None:
    axis_el = joint.find("axis")
    if axis_el is None:
        return  # URDF default axis is (1, 0, 0).
    raw = axis_el.get("xyz", "")
    parts = [_float(p) for p in raw.split()]
    if len(parts) != 3 or any(p is None for p in parts):
        issues.append(Issue("error", "axis-invalid",
                            f"Joint '{name}' axis xyz='{raw}' is not three numbers.", name))
        return
    norm = math.sqrt(sum(p * p for p in parts))
    if norm == 0:
        issues.append(Issue("error", "axis-zero",
                            f"Joint '{name}' axis is the zero vector.", name))
    elif abs(norm - 1.0) > 1e-6:
        issues.append(Issue("warning", "axis-not-normalized",
                            f"Joint '{name}' axis norm is {norm:.4g}, expected 1.", name))


def _check_limit(joint: ET.Element, name: str, issues: list[Issue]) -> None:
    limit = joint.find("limit")
    if limit is None:
        issues.append(Issue("error", "limit-missing",
                            f"Joint '{name}' is {joint.get('type')} but has no <limit>.", name))
        return
    lower, upper = _float(limit.get("lower")), _float(limit.get("upper"))
    if lower is None or upper is None:
        issues.append(Issue("error", "limit-invalid",
                            f"Joint '{name}' limit needs numeric lower/upper.", name))
    elif lower > upper:
        issues.append(Issue("error", "limit-inverted",
                            f"Joint '{name}' limit lower ({lower}) > upper ({upper}).", name))
    for key in ("effort", "velocity"):
        value = _float(limit.get(key))
        if value is None:
            issues.append(Issue("warning", f"limit-no-{key}",
                                f"Joint '{name}' limit has no {key}; some simulators reject this.", name))
        elif value <= 0:
            issues.append(Issue("error", f"limit-{key}-non-positive",
                                f"Joint '{name}' limit {key} must be > 0, got {value}.", name))


def check_urdf(xml_text: str, base_dir=None, package_map=None,
               filename: str = "", profile: str | None = None) -> list[Issue]:
    """Check URDF (or xacro) given as a string. Returns Issue objects.

    ``base_dir`` enables mesh existence checks relative to that directory;
    ``package_map`` maps ROS package names to directories for
    ``package://`` mesh paths.
    """
    from .xacro import XacroError, expand_xacro, is_xacro

    issues: list[Issue] = []
    if is_xacro(xml_text, filename):
        try:
            xml_text, warnings = expand_xacro(
                xml_text, base_dir or ".", package_map)
        except XacroError as exc:
            return [Issue("error", "xacro-expand", f"xacro expansion failed: {exc}")]
        except ET.ParseError as exc:
            return [Issue("error", "xml-parse", f"XML parse error: {exc}")]
        for warning in warnings:
            issues.append(Issue("warning", "xacro-unsupported", warning))
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        return [Issue("error", "xml-parse", f"XML parse error: {exc}")]
    if root.tag != "robot":
        return [Issue("error", "root-not-robot",
                      f"Root element is <{root.tag}>, expected <robot>.")]
    links = _check_links(root, issues, base_dir, package_map)
    _check_joints(root, links, issues)
    if profile:
        from .profiles import check_profile
        issues.extend(check_profile(root, profile))
    return issues


def check_file(path: str | Path, package_map=None, profile: str | None = None) -> list[Issue]:
    path = Path(path)
    return check_urdf(path.read_text(encoding="utf-8"),
                      base_dir=path.parent, package_map=package_map,
                      filename=path.name, profile=profile)

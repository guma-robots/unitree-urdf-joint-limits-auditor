"""Static URDF joint limit, inertia positive-definiteness & topology auditor."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from pathlib import Path
import re
from typing import Any, Dict, List, Optional, Set
import xml.etree.ElementTree as ET


VALID_JOINT_TYPES = {"revolute", "continuous", "prismatic", "fixed", "floating", "planar"}
SNAKE_NAME_RE = re.compile(r"^[a-z][a-z0-9_]*$")


@dataclass
class UrdfAuditReport:
    robot_name: str
    link_count: int
    joint_count: int
    actuated_joint_count: int
    total_mass_kg: float
    inertia_failures: int
    joint_limit_failures: int
    collision_failures: int
    naming_or_topology_errors: int
    status: str  # PASS | WARN | REJECT
    warnings: List[str] = field(default_factory=list)
    reject_reasons: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def to_text(self) -> str:
        lines = [
            f"Unitree URDF Joint & Inertia Audit [{self.status}]",
            f"  Robot / Links    : {self.robot_name} | links={self.link_count} | joints={self.joint_count} (actuated={self.actuated_joint_count})",
            f"  Total Mass       : {self.total_mass_kg:.3f} kg",
            f"  Defect Counters  : inertia={self.inertia_failures}, joint_limits={self.joint_limit_failures}, collision={self.collision_failures}, topology={self.naming_or_topology_errors}",
        ]
        for w in self.warnings:
            lines.append(f"  [WARN]   {w}")
        for r in self.reject_reasons:
            lines.append(f"  [REJECT] {r}")
        return "\n".join(lines)


def _parse_floats(raw: str, count: int, context: str) -> List[float]:
    parts = raw.strip().split()
    if len(parts) != count:
        raise ValueError(f"{context} expected {count} floats, got {len(parts)} ('{raw}').")
    vals = [float(p) for p in parts]
    if any(not math.isfinite(v) for v in vals):
        raise ValueError(f"{context} contains non-finite NaN/Inf value (fail-closed).")
    return vals


def _parse_attr_float(elem: ET.Element, attr: str, default: Optional[float] = None, context: str = "") -> float:
    raw = elem.attrib.get(attr)
    if raw is None:
        if default is not None:
            return default
        raise ValueError(f"{context} missing required attribute '{attr}'.")
    val = float(raw)
    if not math.isfinite(val):
        raise ValueError(f"{context}.{attr} is NaN or Inf (fail-closed).")
    return val


def _is_inertia_pd_and_triangle(ixx: float, ixy: float, ixz: float, iyy: float, iyz: float, izz: float) -> Optional[str]:
    """Verify Sylvester's criterion for 3x3 inertia matrix and rigid-body triangle inequality."""
    if ixx <= 0.0 or iyy <= 0.0 or izz <= 0.0:
        return f"non-positive diagonal moments ({ixx:.2e}, {iyy:.2e}, {izz:.2e})"
    # Minor 2: Ixx*Iyy - Ixy^2 > 0
    det2 = (ixx * iyy) - (ixy * ixy)
    if det2 <= 0.0:
        return f"2x2 principal minor <= 0 ({det2:.2e})"
    # Minor 3: 3x3 determinant > 0
    det3 = (
        ixx * (iyy * izz - iyz * iyz)
        - ixy * (ixy * izz - iyz * ixz)
        + ixz * (ixy * iyz - iyy * ixz)
    )
    if det3 <= 0.0:
        return f"3x3 inertia determinant <= 0 ({det3:.2e}); matrix not positive definite"
    if (ixx + iyy <= izz) or (ixx + izz <= iyy) or (iyy + izz <= ixx):
        return "violates rigid-body triangle inequality (I_a + I_b > I_c)"
    return None


def audit_urdf_text(xml_text: str, *, strict_snake_case: bool = False) -> UrdfAuditReport:
    """Statically audit a URDF XML document."""
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise ValueError(f"Malformed URDF XML: {exc}") from exc

    if root.tag != "robot":
        raise ValueError(f"Root tag must be <robot>, got <{root.tag}>.")

    robot_name = root.attrib.get("name", "").strip() or "unnamed_robot"
    warnings: List[str] = []
    rejects: List[str] = []

    inertia_failures = 0
    limit_failures = 0
    collision_failures = 0
    topo_errors = 0

    link_names: Set[str] = set()
    link_masses: Dict[str, float] = {}
    link_has_collision: Dict[str, bool] = {}
    total_mass = 0.0

    for link in root.findall("link"):
        lname = link.attrib.get("name", "").strip()
        if not lname:
            topo_errors += 1
            rejects.append("Found <link> missing 'name' attribute.")
            continue
        if lname in link_names:
            topo_errors += 1
            rejects.append(f"Duplicate <link name='{lname}'>.")
            continue
        link_names.add(lname)
        if strict_snake_case and not SNAKE_NAME_RE.match(lname):
            warnings.append(f"Link '{lname}' does not follow lowercase snake_case naming.")

        inertial = link.find("inertial")
        if inertial is not None:
            mass_el = inertial.find("mass")
            if mass_el is None:
                inertia_failures += 1
                rejects.append(f"Link '{lname}' <inertial> omits <mass>.")
                link_masses[lname] = 0.0
            else:
                try:
                    m = _parse_attr_float(mass_el, "value", context=f"link[{lname}].mass")
                    if m < 0.0:
                        inertia_failures += 1
                        rejects.append(f"Link '{lname}' has negative mass {m:.4f} kg.")
                    else:
                        link_masses[lname] = m
                        total_mass += m
                except ValueError as exc:
                    inertia_failures += 1
                    rejects.append(str(exc))
                    link_masses[lname] = 0.0

            inertia_el = inertial.find("inertia")
            if inertia_el is None:
                inertia_failures += 1
                rejects.append(f"Link '{lname}' <inertial> omits <inertia>.")
            else:
                try:
                    ixx = _parse_attr_float(inertia_el, "ixx", context=f"link[{lname}].inertia")
                    ixy = _parse_attr_float(inertia_el, "ixy", 0.0, context=f"link[{lname}].inertia")
                    ixz = _parse_attr_float(inertia_el, "ixz", 0.0, context=f"link[{lname}].inertia")
                    iyy = _parse_attr_float(inertia_el, "iyy", context=f"link[{lname}].inertia")
                    iyz = _parse_attr_float(inertia_el, "iyz", 0.0, context=f"link[{lname}].inertia")
                    izz = _parse_attr_float(inertia_el, "izz", context=f"link[{lname}].inertia")
                    err = _is_inertia_pd_and_triangle(ixx, ixy, ixz, iyy, iyz, izz)
                    if err:
                        inertia_failures += 1
                        rejects.append(f"Link '{lname}' invalid inertia tensor: {err}.")
                except ValueError as exc:
                    inertia_failures += 1
                    rejects.append(str(exc))
        else:
            link_masses[lname] = 0.0

        collisions = link.findall("collision")
        link_has_collision[lname] = len(collisions) > 0
        for col in collisions:
            origin = col.find("origin")
            if origin is not None:
                try:
                    if "xyz" in origin.attrib:
                        _parse_floats(origin.attrib["xyz"], 3, f"link[{lname}].collision.xyz")
                    if "rpy" in origin.attrib:
                        _parse_floats(origin.attrib["rpy"], 3, f"link[{lname}].collision.rpy")
                except ValueError as exc:
                    collision_failures += 1
                    rejects.append(str(exc))

            geom = col.find("geometry")
            if geom is None:
                collision_failures += 1
                rejects.append(f"Link '{lname}' <collision> omits <geometry>.")
                continue
            box = geom.find("box")
            cyl = geom.find("cylinder")
            sph = geom.find("sphere")
            if box is not None:
                try:
                    dims = _parse_floats(box.attrib.get("size", ""), 3, f"link[{lname}].box.size")
                    if any(d <= 0.0 for d in dims):
                        collision_failures += 1
                        rejects.append(f"Link '{lname}' collision <box> has non-positive size {dims}.")
                except ValueError as exc:
                    collision_failures += 1
                    rejects.append(str(exc))
            elif cyl is not None:
                try:
                    r = _parse_attr_float(cyl, "radius", context=f"link[{lname}].cylinder")
                    l = _parse_attr_float(cyl, "length", context=f"link[{lname}].cylinder")
                    if r <= 0.0 or l <= 0.0:
                        collision_failures += 1
                        rejects.append(f"Link '{lname}' collision <cylinder> radius={r}, length={l} must be > 0.")
                except ValueError as exc:
                    collision_failures += 1
                    rejects.append(str(exc))
            elif sph is not None:
                try:
                    r = _parse_attr_float(sph, "radius", context=f"link[{lname}].sphere")
                    if r <= 0.0:
                        collision_failures += 1
                        rejects.append(f"Link '{lname}' collision <sphere> radius={r} must be > 0.")
                except ValueError as exc:
                    collision_failures += 1
                    rejects.append(str(exc))

    joint_names: Set[str] = set()
    child_links: Set[str] = set()
    actuated_count = 0

    for joint in root.findall("joint"):
        jname = joint.attrib.get("name", "").strip()
        jtype = joint.attrib.get("type", "").strip().lower()
        if not jname:
            topo_errors += 1
            rejects.append("Found <joint> missing 'name' attribute.")
            continue
        if jname in joint_names:
            topo_errors += 1
            rejects.append(f"Duplicate <joint name='{jname}'>.")
            continue
        joint_names.add(jname)
        if jtype not in VALID_JOINT_TYPES:
            topo_errors += 1
            rejects.append(f"Joint '{jname}' has invalid type '{jtype}'.")
            continue
        if strict_snake_case and not SNAKE_NAME_RE.match(jname):
            warnings.append(f"Joint '{jname}' does not follow lowercase snake_case naming.")

        parent_el = joint.find("parent")
        child_el = joint.find("child")
        pname = parent_el.attrib.get("link", "").strip() if parent_el is not None else ""
        cname = child_el.attrib.get("link", "").strip() if child_el is not None else ""

        if pname not in link_names or cname not in link_names:
            topo_errors += 1
            rejects.append(f"Joint '{jname}' references undefined link(s): parent='{pname}', child='{cname}'.")
        elif pname == cname:
            topo_errors += 1
            rejects.append(f"Joint '{jname}' forms self-loop on link '{pname}'.")
        else:
            if cname in child_links:
                topo_errors += 1
                rejects.append(f"Link '{cname}' has multiple parent joints (closed kinematic cycle not tree).")
            child_links.add(cname)

        if jtype in {"revolute", "prismatic"}:
            actuated_count += 1
            lim = joint.find("limit")
            if lim is None:
                limit_failures += 1
                rejects.append(f"Actuated {jtype} joint '{jname}' missing <limit> tag.")
            else:
                try:
                    low = _parse_attr_float(lim, "lower", context=f"joint[{jname}].limit")
                    upp = _parse_attr_float(lim, "upper", context=f"joint[{jname}].limit")
                    eff = _parse_attr_float(lim, "effort", context=f"joint[{jname}].limit")
                    vel = _parse_attr_float(lim, "velocity", context=f"joint[{jname}].limit")
                    if low >= upp:
                        limit_failures += 1
                        rejects.append(f"Joint '{jname}' inverted range lower={low} >= upper={upp}.")
                    if eff <= 0.0 or vel <= 0.0:
                        limit_failures += 1
                        rejects.append(f"Joint '{jname}' effort={eff} and velocity={vel} must both be > 0.")
                except ValueError as exc:
                    limit_failures += 1
                    rejects.append(str(exc))

            # Warn if dynamic heavy child link lacks collision geometry
            if cname in link_masses and link_masses[cname] >= 0.25 and not link_has_collision.get(cname, False):
                warnings.append(f"Actuated link '{cname}' (mass {link_masses[cname]:.2f} kg) lacks <collision> geometry.")
        elif jtype == "continuous":
            actuated_count += 1

    roots = sorted(link_names - child_links)
    if len(roots) > 1:
        topo_errors += 1
        rejects.append(f"URDF tree has {len(roots)} disconnected root links: {roots}.")
    elif not link_names:
        topo_errors += 1
        rejects.append("URDF defines 0 links.")

    status = "REJECT" if rejects else ("WARN" if warnings else "PASS")
    return UrdfAuditReport(
        robot_name=robot_name,
        link_count=len(link_names),
        joint_count=len(joint_names),
        actuated_joint_count=actuated_count,
        total_mass_kg=round(total_mass, 4),
        inertia_failures=inertia_failures,
        joint_limit_failures=limit_failures,
        collision_failures=collision_failures,
        naming_or_topology_errors=topo_errors,
        status=status,
        warnings=warnings,
        reject_reasons=rejects,
    )


def audit_urdf_file(path: str | Path, *, strict_snake_case: bool = False) -> UrdfAuditReport:
    return audit_urdf_text(Path(path).read_text(encoding="utf-8"), strict_snake_case=strict_snake_case)


def build_demo_urdf() -> str:
    """Return a minimal valid 2-link, 1-joint Unitree-style URDF XML snippet."""
    return (
        '<robot name="demo_g1_limb">\n'
        '  <link name="pelvis">\n'
        "    <inertial>\n"
        '      <mass value="3.5"/>\n'
        '      <inertia ixx="0.025" ixy="0.0" ixz="0.0" iyy="0.022" iyz="0.0" izz="0.030"/>\n'
        "    </inertial>\n"
        '    <collision><geometry><box size="0.22 0.18 0.12"/></geometry></collision>\n'
        "  </link>\n"
        '  <link name="left_hip_pitch_link">\n'
        "    <inertial>\n"
        '      <mass value="1.8"/>\n'
        '      <inertia ixx="0.012" ixy="0.0" ixz="0.0" iyy="0.014" iyz="0.0" izz="0.010"/>\n'
        "    </inertial>\n"
        '    <collision><geometry><cylinder radius="0.055" length="0.24"/></geometry></collision>\n'
        "  </link>\n"
        '  <joint name="left_hip_pitch_joint" type="revolute">\n'
        '    <parent link="pelvis"/>\n'
        '    <child link="left_hip_pitch_link"/>\n'
        '    <axis xyz="0 1 0"/>\n'
        '    <limit lower="-2.53" upper="2.88" effort="88.0" velocity="20.0"/>\n'
        "  </joint>\n"
        "</robot>\n"
    )

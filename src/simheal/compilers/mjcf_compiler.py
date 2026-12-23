"""Deterministic SceneSpec -> MuJoCo MJCF XML compiler.

Uses <compiler angle="radian" autolimits="true"/> and explicit wxyz quaternions so
joint limits, actuator control ranges, and spatial transforms share uniform SI/radian
units with zero Euler-order ambiguity.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

from simheal.math_utils import euler_deg_to_mj_quat
from simheal.scene_graph import BodyNode, GeomPrim, JointSpec, SceneSpec


@dataclass(frozen=True)
class ActuatedJointBinding:
    """Maps a compiled MuJoCo position actuator back to its SceneSpec JointSpec."""

    body_name: str
    joint_name: str
    actuator_name: str
    kind: str
    lower_sim: float
    upper_sim: float
    lower_user: float
    upper_user: float
    unit: str
    is_access_gate: bool
    open_target_sim: float


@dataclass
class CompiledMJCF:
    """Compiled MJCF XML string plus actuator metadata bindings."""

    xml: str
    actuators: list[ActuatedJointBinding]


def _fmt_vec(vals: tuple[float, ...] | list[float]) -> str:
    return " ".join(f"{float(v):.6g}" for v in vals)


def compile_to_mjcf(scene: SceneSpec) -> CompiledMJCF:
    """Compile a parametric SceneSpec into an executable MuJoCo MJCF XML model."""
    mujoco_el = ET.Element("mujoco", {"model": scene.name})
    ET.SubElement(
        mujoco_el,
        "compiler",
        {"angle": "radian", "autolimits": "true", "inertiafromgeom": "true"},
    )
    ET.SubElement(
        mujoco_el,
        "option",
        {
            "timestep": f"{scene.timestep:.6g}",
            "gravity": "0 0 -9.81",
            "integrator": "implicitfast",
        },
    )

    default_el = ET.SubElement(mujoco_el, "default")
    ET.SubElement(
        default_el,
        "geom",
        {
            "friction": "0.7 0.005 0.0001",
            "solref": "0.015 1.0",
            "solimp": "0.9 0.95 0.001",
        },
    )

    asset_el = ET.SubElement(mujoco_el, "asset")
    worldbody_el = ET.SubElement(mujoco_el, "worldbody")
    ET.SubElement(
        worldbody_el,
        "light",
        {"name": "key_light", "pos": "1.5 -1.5 3.2", "dir": "-0.4 0.4 -0.82", "directional": "true"},
    )
    ET.SubElement(
        worldbody_el,
        "geom",
        {
            "name": "__floor__",
            "type": "plane",
            "pos": f"0 0 {scene.floor_z:.6g}",
            "size": "5 5 0.05",
            "rgba": "0.86 0.88 0.90 1.0",
            "contype": "1",
            "conaffinity": "1",
        },
    )

    actuator_el = ET.SubElement(mujoco_el, "actuator")
    bindings: list[ActuatedJointBinding] = []

    def _emit_geom(parent_body_el: ET.Element, geom: GeomPrim) -> None:
        quat = euler_deg_to_mj_quat(geom.euler_deg)
        attrs: dict[str, str] = {
            "name": geom.name,
            "pos": _fmt_vec(geom.pos),
            "quat": _fmt_vec(quat),
            "density": f"{max(geom.density, 1.0):.6g}",
            "rgba": _fmt_vec(geom.rgba),
            "contype": "1" if geom.collision else "0",
            "conaffinity": "1" if geom.collision else "0",
        }
        if geom.kind == "box":
            attrs["type"] = "box"
            attrs["size"] = _fmt_vec(
                (max(geom.params[0], 1e-4), max(geom.params[1], 1e-4), max(geom.params[2], 1e-4))
            )
        elif geom.kind == "cylinder":
            attrs["type"] = "cylinder"
            attrs["size"] = _fmt_vec((max(geom.params[0], 1e-4), max(geom.params[1], 1e-4)))
        elif geom.kind == "sphere":
            attrs["type"] = "sphere"
            attrs["size"] = f"{max(geom.params[0], 1e-4):.6g}"
        elif geom.kind == "mesh":
            mesh_asset_name = f"{geom.name}_asset"
            if not geom.mesh_vertices or not geom.mesh_faces:
                raise ValueError(f"Mesh geom '{geom.name}' is missing mesh_vertices or mesh_faces")
            flat_verts = " ".join(
                f"{v[0] * geom.params[0]:.6g} {v[1] * geom.params[1]:.6g} {v[2] * geom.params[2]:.6g}"
                for v in geom.mesh_vertices
            )
            flat_faces = " ".join(f"{f[0]} {f[1]} {f[2]}" for f in geom.mesh_faces)
            ET.SubElement(
                asset_el,
                "mesh",
                {"name": mesh_asset_name, "vertex": flat_verts, "face": flat_faces},
            )
            attrs["type"] = "mesh"
            attrs["mesh"] = mesh_asset_name
        else:
            raise ValueError(f"Unsupported GeomPrim kind: {geom.kind}")
        ET.SubElement(parent_body_el, "geom", attrs)

    def _emit_joint(body_el: ET.Element, body_name: str, joint: JointSpec) -> None:
        if joint.kind == "fixed":
            return
        if joint.kind == "free":
            ET.SubElement(body_el, "freejoint", {"name": joint.name})
            return

        is_hinge = joint.kind == "hinge"
        j_attrs: dict[str, str] = {
            "name": joint.name,
            "type": joint.kind,
            "pos": _fmt_vec(joint.pos),
            "axis": _fmt_vec(joint.axis),
            "damping": f"{joint.damping:.6g}",
            "armature": "0.01",
        }

        if joint.range_limits is not None:
            low_u, high_u = joint.range_limits
            if is_hinge:
                low_sim = math.radians(low_u)
                high_sim = math.radians(high_u)
                unit = "deg"
            else:
                low_sim = low_u
                high_sim = high_u
                unit = "m"
            j_attrs["limited"] = "true"
            j_attrs["range"] = f"{low_sim:.6g} {high_sim:.6g}"

            act_name = f"act_{joint.name}"
            ET.SubElement(
                actuator_el,
                "position",
                {
                    "name": act_name,
                    "joint": joint.name,
                    "kp": f"{joint.actuator_kp:.6g}",
                    "ctrlrange": f"{low_sim:.6g} {high_sim:.6g}",
                },
            )

            if joint.open_target is not None:
                open_sim = math.radians(joint.open_target) if is_hinge else joint.open_target
            else:
                open_sim = high_sim if abs(high_sim) >= abs(low_sim) else low_sim

            bindings.append(
                ActuatedJointBinding(
                    body_name=body_name,
                    joint_name=joint.name,
                    actuator_name=act_name,
                    kind=joint.kind,
                    lower_sim=low_sim,
                    upper_sim=high_sim,
                    lower_user=low_u,
                    upper_user=high_u,
                    unit=unit,
                    is_access_gate=joint.is_access_gate,
                    open_target_sim=open_sim,
                )
            )

        ET.SubElement(body_el, "joint", j_attrs)

    def _emit_body(parent_el: ET.Element, node: BodyNode) -> None:
        quat = euler_deg_to_mj_quat(node.euler_deg)
        body_el = ET.SubElement(
            parent_el,
            "body",
            {"name": node.name, "pos": _fmt_vec(node.pos), "quat": _fmt_vec(quat)},
        )
        if node.joint is not None:
            _emit_joint(body_el, node.name, node.joint)
        for geom in node.geoms:
            _emit_geom(body_el, geom)
        for child in node.children:
            _emit_body(body_el, child)

    for root_body in scene.bodies:
        _emit_body(worldbody_el, root_body)

    if len(asset_el) == 0:
        mujoco_el.remove(asset_el)
    if len(actuator_el) == 0:
        mujoco_el.remove(actuator_el)

    ET.indent(mujoco_el, space="  ")
    xml_str = ET.tostring(mujoco_el, encoding="unicode")
    return CompiledMJCF(xml=xml_str, actuators=bindings)

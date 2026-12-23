"""Parametric, editable 3D scene-graph intermediate representation (IR).

Preserves hierarchical body transforms, semantic tags, parametric collision/visual
primitives, optional procedural triangle meshes, articulated joints, and workspace
traversability specifications for iterative agentic self-healing.
"""

from __future__ import annotations

import copy
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal, Optional


GeomKind = Literal["box", "cylinder", "sphere", "mesh"]
JointKind = Literal["fixed", "free", "hinge", "slide"]


@dataclass
class GeomPrim:
    """Parametric primitive or procedural triangle mesh attached to a BodyNode.

    Attributes:
        name: Unique geometry identifier within the scene.
        kind: Primitive kind ('box', 'cylinder', 'sphere', or 'mesh').
        params: Dimensions in meters:
            - box: (half_x, half_y, half_z)
            - cylinder: (radius, half_height, 0.0)
            - sphere: (radius, 0.0, 0.0)
            - mesh: (scale_x, scale_y, scale_z)
        pos: Local offset (x, y, z) inside the parent BodyNode frame (meters).
        euler_deg: Local XYZ Euler rotation in degrees.
        density: Material density in kg/m^3.
        rgba: Display color (r, g, b, a) in [0, 1].
        collision: Whether this geometry participates in physics collision checks.
        mesh_vertices: Optional Nx3 vertex list when kind == 'mesh'.
        mesh_faces: Optional Mx3 triangle index list when kind == 'mesh'.
    """

    name: str
    kind: GeomKind
    params: tuple[float, float, float]
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    density: float = 600.0
    rgba: tuple[float, float, float, float] = (0.72, 0.68, 0.62, 1.0)
    collision: bool = True
    mesh_vertices: Optional[list[list[float]]] = None
    mesh_faces: Optional[list[list[int]]] = None

    def to_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "name": self.name,
            "kind": self.kind,
            "params": list(self.params),
            "pos": list(self.pos),
            "euler_deg": list(self.euler_deg),
            "density": self.density,
            "rgba": list(self.rgba),
            "collision": self.collision,
        }
        if self.mesh_vertices is not None:
            data["mesh_vertices"] = self.mesh_vertices
        if self.mesh_faces is not None:
            data["mesh_faces"] = self.mesh_faces
        return data

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> GeomPrim:
        return cls(
            name=str(data["name"]),
            kind=data["kind"],
            params=tuple(float(x) for x in data["params"]),  # type: ignore[arg-type]
            pos=tuple(float(x) for x in data.get("pos", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
            euler_deg=tuple(float(x) for x in data.get("euler_deg", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
            density=float(data.get("density", 600.0)),
            rgba=tuple(float(x) for x in data.get("rgba", (0.72, 0.68, 0.62, 1.0))),  # type: ignore[arg-type]
            collision=bool(data.get("collision", True)),
            mesh_vertices=data.get("mesh_vertices"),
            mesh_faces=data.get("mesh_faces"),
        )


@dataclass
class JointSpec:
    """Kinematic joint connecting a BodyNode to its parent.

    For 'hinge' joints, range_limits and target_open_value are specified in degrees.
    For 'slide' joints, range_limits and target_open_value are specified in meters.
    """

    name: str
    kind: JointKind
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    range_limits: Optional[tuple[float, float]] = None
    damping: float = 3.5
    actuator_kp: float = 140.0
    is_access_gate: bool = False
    open_target: Optional[float] = None

    def to_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "name": self.name,
            "kind": self.kind,
            "pos": list(self.pos),
            "axis": list(self.axis),
            "damping": self.damping,
            "actuator_kp": self.actuator_kp,
            "is_access_gate": self.is_access_gate,
        }
        if self.range_limits is not None:
            data["range_limits"] = list(self.range_limits)
        if self.open_target is not None:
            data["open_target"] = self.open_target
        return data

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> JointSpec:
        rl = data.get("range_limits")
        return cls(
            name=str(data["name"]),
            kind=data["kind"],
            pos=tuple(float(x) for x in data.get("pos", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
            axis=tuple(float(x) for x in data.get("axis", (0.0, 0.0, 1.0))),  # type: ignore[arg-type]
            range_limits=(float(rl[0]), float(rl[1])) if rl is not None else None,
            damping=float(data.get("damping", 3.5)),
            actuator_kp=float(data.get("actuator_kp", 140.0)),
            is_access_gate=bool(data.get("is_access_gate", False)),
            open_target=float(data["open_target"]) if data.get("open_target") is not None else None,
        )


@dataclass
class BodyNode:
    """Hierarchical rigid body node in the editable 3D scene graph."""

    name: str
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    semantic_tag: str = "static_fixture"
    joint: Optional[JointSpec] = None
    geoms: list[GeomPrim] = field(default_factory=list)
    children: list[BodyNode] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "pos": list(self.pos),
            "euler_deg": list(self.euler_deg),
            "semantic_tag": self.semantic_tag,
            "joint": self.joint.to_dict() if self.joint is not None else None,
            "geoms": [g.to_dict() for g in self.geoms],
            "children": [c.to_dict() for c in self.children],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> BodyNode:
        j_data = data.get("joint")
        return cls(
            name=str(data["name"]),
            pos=tuple(float(x) for x in data.get("pos", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
            euler_deg=tuple(float(x) for x in data.get("euler_deg", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
            semantic_tag=str(data.get("semantic_tag", "static_fixture")),
            joint=JointSpec.from_dict(j_data) if j_data is not None else None,
            geoms=[GeomPrim.from_dict(g) for g in data.get("geoms", [])],
            children=[cls.from_dict(c) for c in data.get("children", [])],
        )


@dataclass
class TraversabilitySpec:
    """2.5D volumetric navigation & clearance requirements for mobile agents."""

    agent_radius: float = 0.20
    grid_resolution: float = 0.04
    bounds_xy: tuple[float, float, float, float] = (-1.8, -1.8, 1.8, 1.8)
    z_band: tuple[float, float] = (0.03, 1.35)
    waypoints: list[tuple[tuple[float, float], tuple[float, float]]] = field(default_factory=list)
    evaluate_with_access_gates_open: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "agent_radius": self.agent_radius,
            "grid_resolution": self.grid_resolution,
            "bounds_xy": list(self.bounds_xy),
            "z_band": list(self.z_band),
            "waypoints": [[list(s), list(g)] for s, g in self.waypoints],
            "evaluate_with_access_gates_open": self.evaluate_with_access_gates_open,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> TraversabilitySpec:
        wps = [
            ((float(pair[0][0]), float(pair[0][1])), (float(pair[1][0]), float(pair[1][1])))
            for pair in data.get("waypoints", [])
        ]
        return cls(
            agent_radius=float(data.get("agent_radius", 0.20)),
            grid_resolution=float(data.get("grid_resolution", 0.04)),
            bounds_xy=tuple(float(x) for x in data.get("bounds_xy", (-1.8, -1.8, 1.8, 1.8))),  # type: ignore[arg-type]
            z_band=tuple(float(x) for x in data.get("z_band", (0.03, 1.35))),  # type: ignore[arg-type]
            waypoints=wps,
            evaluate_with_access_gates_open=bool(data.get("evaluate_with_access_gates_open", False)),
        )


@dataclass
class SceneSpec:
    """Top-level parametric 3D scene specification."""

    name: str
    description: str = ""
    timestep: float = 0.002
    floor_z: float = 0.0
    bodies: list[BodyNode] = field(default_factory=list)
    traversability: Optional[TraversabilitySpec] = None

    def clone(self) -> SceneSpec:
        return copy.deepcopy(self)

    def find_body(self, name: str) -> Optional[BodyNode]:
        stack = list(self.bodies)
        while stack:
            node = stack.pop()
            if node.name == name:
                return node
            stack.extend(node.children)
        return None

    def find_geom(self, name: str) -> Optional[GeomPrim]:
        for body in self.iter_bodies():
            for geom in body.geoms:
                if geom.name == name:
                    return geom
        return None

    def iter_bodies(self) -> list[BodyNode]:
        result: list[BodyNode] = []

        def _visit(node: BodyNode) -> None:
            result.append(node)
            for child in node.children:
                _visit(child)

        for root in self.bodies:
            _visit(root)
        return result

    def apply_patch(self, patch_ops: list[dict[str, Any]]) -> SceneSpec:
        """Apply declarative parameter patches produced by an agent repair step.

        Supported targets:
          - {"target_type": "body", "name": "...", "fields": {"pos": [...], "euler_deg": [...]}}
          - {"target_type": "geom", "name": "...", "fields": {"pos": [...], "params": [...]}}
          - {"target_type": "joint", "body": "...", "fields": {"pos": [...], "range_limits": [...]}}
        """
        updated = self.clone()
        for op in patch_ops:
            t_type = op["target_type"]
            fields = op["fields"]
            if t_type == "body":
                body = updated.find_body(op["name"])
                if body is None:
                    raise KeyError(f"Body '{op['name']}' not found in scene '{self.name}'")
                if "pos" in fields:
                    body.pos = tuple(float(x) for x in fields["pos"])  # type: ignore[assignment]
                if "euler_deg" in fields:
                    body.euler_deg = tuple(float(x) for x in fields["euler_deg"])  # type: ignore[assignment]
            elif t_type == "geom":
                geom = updated.find_geom(op["name"])
                if geom is None:
                    raise KeyError(f"Geom '{op['name']}' not found in scene '{self.name}'")
                if "pos" in fields:
                    geom.pos = tuple(float(x) for x in fields["pos"])  # type: ignore[assignment]
                if "euler_deg" in fields:
                    geom.euler_deg = tuple(float(x) for x in fields["euler_deg"])  # type: ignore[assignment]
                if "params" in fields:
                    geom.params = tuple(float(x) for x in fields["params"])  # type: ignore[assignment]
                if "mesh_vertices" in fields:
                    geom.mesh_vertices = fields["mesh_vertices"]
                if "mesh_faces" in fields:
                    geom.mesh_faces = fields["mesh_faces"]
            elif t_type == "joint":
                body = updated.find_body(op["body"])
                if body is None or body.joint is None:
                    raise KeyError(f"Articulated body '{op['body']}' not found in scene '{self.name}'")
                if "pos" in fields:
                    body.joint.pos = tuple(float(x) for x in fields["pos"])  # type: ignore[assignment]
                if "axis" in fields:
                    body.joint.axis = tuple(float(x) for x in fields["axis"])  # type: ignore[assignment]
                if "range_limits" in fields:
                    rl = fields["range_limits"]
                    body.joint.range_limits = (float(rl[0]), float(rl[1]))
                if "open_target" in fields:
                    body.joint.open_target = float(fields["open_target"])
            else:
                raise ValueError(f"Unsupported patch target_type: {t_type}")
        return updated

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "description": self.description,
            "timestep": self.timestep,
            "floor_z": self.floor_z,
            "bodies": [b.to_dict() for b in self.bodies],
            "traversability": self.traversability.to_dict() if self.traversability else None,
        }

    def to_json(self, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    def save_json(self, path: str | Path) -> None:
        Path(path).write_text(self.to_json(indent=2), encoding="utf-8")

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> SceneSpec:
        trav = data.get("traversability")
        return cls(
            name=str(data["name"]),
            description=str(data.get("description", "")),
            timestep=float(data.get("timestep", 0.002)),
            floor_z=float(data.get("floor_z", 0.0)),
            bodies=[BodyNode.from_dict(b) for b in data.get("bodies", [])],
            traversability=TraversabilitySpec.from_dict(trav) if trav is not None else None,
        )

    @classmethod
    def load_json(cls, path: str | Path) -> SceneSpec:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(raw)

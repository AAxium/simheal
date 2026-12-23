"""Stage 1 Oracle: Topological & Static Geometric Integrity Gate.

Verifies:
  1. Manifold / watertight mesh topology, consistent winding, and positive volume via Trimesh.
  2. Floor clearance at t=0 (no geometry sunk beneath the floor plane).
  3. Narrow-phase resting interpenetration at t=0 across distinct bodies via MuJoCo's exact
     C narrow-phase signed distance (`mj_geomDistance`), catching both dynamic and static-static
     collision hull overlaps with 3D witness coordinates.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np
import trimesh

from simheal.compilers.mjcf_compiler import CompiledMJCF
from simheal.math_utils import make_se3
from simheal.scene_graph import BodyNode, GeomPrim, SceneSpec


@dataclass
class TopologyViolation:
    kind: str
    target: str
    detail: str
    metric_value: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "target": self.target,
            "detail": self.detail,
            "metric_value": round(self.metric_value, 6),
        }


@dataclass
class TopologyGateResult:
    passed: bool
    checked_geoms: int
    checked_pairs: int
    max_penetration_m: float
    violations: list[TopologyViolation] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "checked_geoms": self.checked_geoms,
            "checked_pairs": self.checked_pairs,
            "max_penetration_m": round(self.max_penetration_m, 6),
            "violations": [v.to_dict() for v in self.violations],
        }


def build_geom_trimesh(geom: GeomPrim, world_tf: np.ndarray) -> trimesh.Trimesh:
    """Construct a world-space Trimesh for topological inspection."""
    p = geom.params
    if geom.kind == "box":
        mesh = trimesh.creation.box(extents=(2.0 * p[0], 2.0 * p[1], 2.0 * p[2]))
    elif geom.kind == "cylinder":
        mesh = trimesh.creation.cylinder(radius=p[0], height=2.0 * p[1], sections=24)
    elif geom.kind == "sphere":
        mesh = trimesh.creation.icosphere(subdivisions=2, radius=p[0])
    elif geom.kind == "mesh":
        if not geom.mesh_vertices or not geom.mesh_faces:
            return trimesh.Trimesh()
        verts = np.asarray(geom.mesh_vertices, dtype=np.float64) * np.asarray(p, dtype=np.float64)
        faces = np.asarray(geom.mesh_faces, dtype=np.int64)
        mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    else:
        raise ValueError(f"Unknown geom kind: {geom.kind}")

    local_tf = make_se3(geom.pos, geom.euler_deg)
    mesh.apply_transform(world_tf @ local_tf)
    return mesh


def evaluate_topology_gate(
    scene: SceneSpec,
    compiled: CompiledMJCF,
    penetration_tol_m: float = 0.002,
) -> TopologyGateResult:
    """Run Stage 1 manifold, floor-clearance, and t=0 narrow-phase penetration checks."""
    violations: list[TopologyViolation] = []
    geom_count = 0

    def _inspect_node(node: BodyNode, parent_tf: np.ndarray) -> None:
        nonlocal geom_count
        body_tf = parent_tf @ make_se3(node.pos, node.euler_deg)
        for geom in node.geoms:
            geom_count += 1
            if geom.density <= 0.0:
                violations.append(
                    TopologyViolation(
                        kind="invalid_density",
                        target=f"{node.name}/{geom.name}",
                        detail=f"Density must be positive, got {geom.density}",
                        metric_value=geom.density,
                    )
                )
            if any(d <= 0.0 for d in geom.params[: (1 if geom.kind == "sphere" else (2 if geom.kind == "cylinder" else 3))]):
                violations.append(
                    TopologyViolation(
                        kind="non_positive_dimension",
                        target=f"{node.name}/{geom.name}",
                        detail=f"Invalid non-positive primitive params {geom.params}",
                    )
                )
                continue

            mesh = build_geom_trimesh(geom, body_tf)
            if len(mesh.faces) == 0:
                violations.append(
                    TopologyViolation(
                        kind="empty_mesh",
                        target=f"{node.name}/{geom.name}",
                        detail="Mesh contains zero faces.",
                    )
                )
                continue

            if not mesh.is_watertight:
                violations.append(
                    TopologyViolation(
                        kind="non_manifold_or_open_mesh",
                        target=f"{node.name}/{geom.name}",
                        detail="Mesh is not watertight (contains open boundary or non-manifold edges).",
                    )
                )
            elif not mesh.is_winding_consistent or float(mesh.volume) <= 1e-9:
                violations.append(
                    TopologyViolation(
                        kind="inverted_or_degenerate_volume",
                        target=f"{node.name}/{geom.name}",
                        detail=f"Mesh has inconsistent winding or non-positive volume ({float(mesh.volume):.3e} m^3).",
                        metric_value=float(mesh.volume),
                    )
                )

            if geom.collision:
                min_z = float(mesh.bounds[0, 2])
                floor_pen = scene.floor_z - min_z
                if floor_pen > penetration_tol_m:
                    violations.append(
                        TopologyViolation(
                            kind="floor_interpenetration",
                            target=f"{node.name}/{geom.name}",
                            detail=(
                                f"Geometry penetrates floor (z={scene.floor_z:.3f}m) by {floor_pen * 1000:.1f}mm "
                                f"(min_z={min_z:.4f}m). Raise body.pos[2] or geom.pos[2] by >= {floor_pen:.4f}m."
                            ),
                            metric_value=floor_pen,
                        )
                    )

        for child in node.children:
            _inspect_node(child, body_tf)

    for root in scene.bodies:
        _inspect_node(root, np.eye(4, dtype=np.float64))

    max_pen = 0.0
    checked_pairs = 0
    try:
        model = mujoco.MjModel.from_xml_string(compiled.xml)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        floor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "__floor__")
        collidable_ids = [
            gid
            for gid in range(model.ngeom)
            if gid != floor_id and (model.geom_contype[gid] != 0 or model.geom_conaffinity[gid] != 0)
        ]

        fromto = np.zeros(6, dtype=np.float64)
        for idx_a in range(len(collidable_ids)):
            gid_a = collidable_ids[idx_a]
            bid_a = int(model.geom_bodyid[gid_a])
            for idx_b in range(idx_a + 1, len(collidable_ids)):
                gid_b = collidable_ids[idx_b]
                bid_b = int(model.geom_bodyid[gid_b])
                if bid_a == bid_b:
                    continue
                checked_pairs += 1
                dist = float(mujoco.mj_geomDistance(model, data, gid_a, gid_b, 0.05, fromto))
                if dist < 0.0:
                    pen = -dist
                    if pen > max_pen:
                        max_pen = pen
                    if pen > penetration_tol_m:
                        gname_a = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid_a) or f"geom_{gid_a}"
                        gname_b = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid_b) or f"geom_{gid_b}"
                        bname_a = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid_a) or f"body_{bid_a}"
                        bname_b = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid_b) or f"body_{bid_b}"
                        midpoint = 0.5 * (fromto[:3] + fromto[3:])
                        violations.append(
                            TopologyViolation(
                                kind="resting_interpenetration",
                                target=f"{bname_a}/{gname_a} <-> {bname_b}/{gname_b}",
                                detail=(
                                    f"Static t=0 collision overlap of {pen * 1000:.1f}mm near world "
                                    f"({midpoint[0]:.3f}, {midpoint[1]:.3f}, {midpoint[2]:.3f})."
                                ),
                                metric_value=pen,
                            )
                        )
    except Exception as exc:
        violations.append(
            TopologyViolation(
                kind="mjcf_compile_error",
                target=scene.name,
                detail=f"MuJoCo failed to compile scene XML: {exc}",
            )
        )

    return TopologyGateResult(
        passed=len(violations) == 0,
        checked_geoms=geom_count,
        checked_pairs=checked_pairs,
        max_penetration_m=max_pen,
        violations=violations,
    )

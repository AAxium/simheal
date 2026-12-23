"""Canonical multi-step spatial-physical failure benchmarks for simheal.

Each task pairs:
  - `broken_scene`: A realistic single-shot procedural 3D generation output exhibiting
    coupled topological, dynamic, or kinematic affordance bugs.
  - `reference_patches`: Multi-step declarative repair trajectory converging to a 100%
    verified, simulation-ready editable SceneSpec.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from simheal.scene_graph import (
    BodyNode,
    GeomPrim,
    JointSpec,
    SceneSpec,
    TraversabilitySpec,
)


@dataclass
class BenchmarkTask:
    task_id: str
    title: str
    failure_modes: list[str]
    broken_scene: SceneSpec
    reference_patches: list[list[dict[str, Any]]]


def _make_articulated_cabinet_task() -> BenchmarkTask:
    cabinet = BodyNode(
        name="cabinet_frame",
        pos=(0.0, 0.0, 0.0),
        semantic_tag="static_fixture",
        geoms=[
            GeomPrim("back_panel", "box", (0.30, 0.02, 0.40), pos=(0.0, 0.24, 0.40)),
            GeomPrim("left_panel", "box", (0.02, 0.22, 0.40), pos=(-0.28, 0.0, 0.40)),
            GeomPrim("right_panel", "box", (0.02, 0.22, 0.40), pos=(0.28, 0.0, 0.40)),
            GeomPrim("bottom_panel", "box", (0.26, 0.22, 0.02), pos=(0.0, 0.0, 0.02)),
            GeomPrim("mid_shelf", "box", (0.26, 0.22, 0.015), pos=(0.0, 0.0, 0.54)),
            GeomPrim("top_panel", "box", (0.31, 0.27, 0.02), pos=(0.0, 0.0, 0.82)),
        ],
        children=[
            # Bug 1: Door panel too wide (overlaps side walls at t=0) and hinge pivot left at body center (0,0,0)
            BodyNode(
                name="cabinet_door",
                pos=(0.0, -0.215, 0.28),
                semantic_tag="articulated_part",
                joint=JointSpec(
                    name="door_hinge",
                    kind="hinge",
                    pos=(0.0, 0.0, 0.0),
                    axis=(0.0, 0.0, 1.0),
                    range_limits=(-95.0, 0.0),
                ),
                geoms=[
                    GeomPrim(
                        "door_panel",
                        "box",
                        (0.275, 0.015, 0.235),
                        pos=(0.0, 0.0, 0.0),
                        rgba=(0.55, 0.64, 0.75, 1.0),
                    )
                ],
            ),
            # Bug 2: Drawer oversized in X and slide axis inverted (+Y slams into back_panel)
            BodyNode(
                name="upper_drawer",
                pos=(0.0, 0.0, 0.675),
                semantic_tag="articulated_part",
                joint=JointSpec(
                    name="drawer_slide",
                    kind="slide",
                    pos=(0.0, 0.0, 0.0),
                    axis=(0.0, 1.0, 0.0),
                    range_limits=(0.0, 0.30),
                ),
                geoms=[
                    GeomPrim(
                        "drawer_box",
                        "box",
                        (0.275, 0.195, 0.095),
                        pos=(0.0, 0.0, 0.0),
                        rgba=(0.78, 0.66, 0.50, 1.0),
                    )
                ],
            ),
        ],
    )

    scene = SceneSpec(
        name="articulated_cabinet",
        description="Base cabinet with lower hinged door and upper sliding drawer.",
        bodies=[cabinet],
    )

    patches = [
        # Step 1: Resolve static t=0 collision overlaps on door and drawer widths/offsets
        [
            {"target_type": "body", "name": "cabinet_door", "fields": {"pos": [0.0, -0.240, 0.28]}},
            {"target_type": "geom", "name": "door_panel", "fields": {"params": [0.255, 0.015, 0.235]}},
            {"target_type": "geom", "name": "drawer_box", "fields": {"params": [0.240, 0.195, 0.095]}},
        ],
        # Step 2: Realign hinge pivot to outer-left front edge & flip drawer slide axis outward (-Y)
        [
            {"target_type": "joint", "body": "cabinet_door", "fields": {"pos": [-0.255, -0.015, 0.0]}},
            {"target_type": "joint", "body": "upper_drawer", "fields": {"axis": [0.0, -1.0, 0.0]}},
        ],
    ]

    return BenchmarkTask(
        task_id="articulated_cabinet",
        title="Articulated Base Cabinet (Hinge Pivot & Slide Axis Self-Repair)",
        failure_modes=[
            "resting_interpenetration",
            "centered_hinge_jamming",
            "inverted_prismatic_axis",
        ],
        broken_scene=scene,
        reference_patches=patches,
    )


def _make_overhang_workbench_task() -> BenchmarkTask:
    # Open 3-triangle mesh missing bottom face -> non-watertight / non-manifold defect
    broken_verts = [
        [0.0, 0.0, 0.0],
        [0.12, 0.0, 0.0],
        [0.0, 0.12, 0.0],
        [0.0, 0.0, 0.12],
    ]
    open_faces = [
        [0, 1, 3],
        [0, 3, 2],
        [1, 2, 3],
    ]
    closed_manifold_faces = [
        [0, 2, 1],
        [0, 1, 3],
        [0, 3, 2],
        [1, 2, 3],
    ]

    workbench = BodyNode(
        name="workbench",
        pos=(0.0, 0.0, 0.0),
        semantic_tag="static_fixture",
        geoms=[
            GeomPrim("table_top", "box", (0.55, 0.35, 0.025), pos=(0.0, 0.0, 0.75)),
            # Bug 1: Legs sunk 42.5mm below z=0 floor plane
            GeomPrim("leg_fl", "box", (0.03, 0.03, 0.3625), pos=(-0.48, -0.28, 0.32)),
            GeomPrim("leg_fr", "box", (0.03, 0.03, 0.3625), pos=(0.48, -0.28, 0.32)),
            GeomPrim("leg_bl", "box", (0.03, 0.03, 0.3625), pos=(-0.48, 0.28, 0.32)),
            GeomPrim("leg_br", "box", (0.03, 0.03, 0.3625), pos=(0.48, 0.28, 0.32)),
        ],
    )

    sensor_mount = BodyNode(
        name="sensor_mount",
        pos=(-0.35, 0.12, 0.778),
        semantic_tag="procedural_mesh_fixture",
        geoms=[
            # Bug 2: Open non-manifold procedural triangle mesh
            GeomPrim(
                "mount_wedge",
                "mesh",
                (1.0, 1.0, 1.0),
                mesh_vertices=broken_verts,
                mesh_faces=open_faces,
                rgba=(0.35, 0.58, 0.68, 1.0),
            )
        ],
    )

    calibration_scope = BodyNode(
        name="calibration_scope",
        # Bug 3: Center of mass overhangs table edge x=0.55 -> tips and falls 75cm under gravity
        pos=(0.57, -0.32, 0.84),
        semantic_tag="dynamic_prop",
        joint=JointSpec(name="scope_free", kind="free"),
        geoms=[
            GeomPrim(
                "scope_chassis",
                "box",
                (0.10, 0.08, 0.06),
                density=800.0,
                rgba=(0.82, 0.42, 0.36, 1.0),
            )
        ],
    )

    scene = SceneSpec(
        name="overhang_workbench",
        description="Laboratory workbench with procedural mesh fixture and free-body instrument.",
        bodies=[workbench, sensor_mount, calibration_scope],
    )

    patches = [
        # Step 1: Close open boundary on procedural mesh & raise table legs flush to floor z=0
        [
            {"target_type": "geom", "name": "mount_wedge", "fields": {"mesh_faces": closed_manifold_faces}},
            {"target_type": "geom", "name": "leg_fl", "fields": {"pos": [-0.48, -0.28, 0.3625]}},
            {"target_type": "geom", "name": "leg_fr", "fields": {"pos": [0.48, -0.28, 0.3625]}},
            {"target_type": "geom", "name": "leg_bl", "fields": {"pos": [-0.48, 0.28, 0.3625]}},
            {"target_type": "geom", "name": "leg_br", "fields": {"pos": [0.48, 0.28, 0.3625]}},
        ],
        # Step 2: Reposition dynamic free-body instrument inside tabletop support polygon
        [
            {"target_type": "body", "name": "calibration_scope", "fields": {"pos": [0.15, 0.0, 0.836]}},
        ],
    ]

    return BenchmarkTask(
        task_id="overhang_workbench",
        title="Precision Workbench (Non-Manifold Mesh, Floor Penetration & CoM Collapse)",
        failure_modes=[
            "non_manifold_or_open_mesh",
            "floor_interpenetration",
            "dynamic_prop_collapse",
        ],
        broken_scene=scene,
        reference_patches=patches,
    )


def _make_corridor_workcell_task() -> BenchmarkTask:
    wall_left = BodyNode(
        name="wall_left",
        pos=(-0.75, 0.0, 0.55),
        geoms=[GeomPrim("wall_left_geom", "box", (0.45, 0.04, 0.55))],
    )
    wall_right = BodyNode(
        name="wall_right",
        pos=(0.75, 0.0, 0.55),
        geoms=[GeomPrim("wall_right_geom", "box", (0.45, 0.04, 0.55))],
    )
    # Bug 1: Equipment placed right inside doorway swing zone (+Y side)
    inner_equipment = BodyNode(
        name="inner_equipment",
        pos=(-0.18, 0.24, 0.45),
        semantic_tag="obstacle",
        geoms=[GeomPrim("equip_pedestal", "box", (0.14, 0.12, 0.45), rgba=(0.75, 0.55, 0.32, 1.0))],
    )
    # Bug 2: Safety gate configured to swing inward (+90 deg) directly into inner_equipment,
    # stalling mid-corridor and blocking robot A* traversability.
    safety_gate = BodyNode(
        name="safety_gate",
        pos=(0.0, -0.065, 0.50),
        semantic_tag="articulated_part",
        joint=JointSpec(
            name="gate_hinge",
            kind="hinge",
            pos=(-0.275, 0.0, 0.0),
            axis=(0.0, 0.0, 1.0),
            range_limits=(0.0, 95.0),
            is_access_gate=True,
            open_target=90.0,
        ),
        geoms=[
            GeomPrim(
                "gate_panel",
                "box",
                (0.275, 0.015, 0.45),
                rgba=(0.38, 0.72, 0.52, 1.0),
            )
        ],
    )

    scene = SceneSpec(
        name="corridor_workcell",
        description="Robotic workcell partition with access gate and mobile agent corridor waypoint.",
        bodies=[wall_left, wall_right, inner_equipment, safety_gate],
        traversability=TraversabilitySpec(
            agent_radius=0.18,
            grid_resolution=0.04,
            bounds_xy=(-1.4, -1.2, 1.4, 1.2),
            z_band=(0.03, 1.20),
            waypoints=[((0.10, -0.85), (0.0, 0.85))],
            evaluate_with_access_gates_open=True,
        ),
    )

    patches = [
        # Step 1: Relocate inner equipment behind left partition wall outside corridor clearance
        [
            {"target_type": "body", "name": "inner_equipment", "fields": {"pos": [-0.72, 0.36, 0.45]}},
        ],
        # Step 2: Reconfigure safety gate hinge to swing outward (-95..0 deg) clear of doorway
        [
            {
                "target_type": "joint",
                "body": "safety_gate",
                "fields": {
                    "pos": [-0.275, -0.015, 0.0],
                    "range_limits": [-95.0, 0.0],
                    "open_target": -90.0,
                },
            }
        ],
    ]

    return BenchmarkTask(
        task_id="corridor_workcell",
        title="Robotic Workcell Access Gate (Swing Obstruction & A* Corridor Clearance)",
        failure_modes=[
            "inward_gate_collision_stall",
            "corridor_traversability_blocked",
        ],
        broken_scene=scene,
        reference_patches=patches,
    )


def load_benchmark_suite() -> dict[str, BenchmarkTask]:
    """Return all built-in multi-step spatial-physical self-healing benchmark tasks."""
    tasks = [
        _make_articulated_cabinet_task(),
        _make_overhang_workbench_task(),
        _make_corridor_workcell_task(),
    ]
    return {t.task_id: t for t in tasks}

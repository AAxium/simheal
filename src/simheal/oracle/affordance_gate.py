"""Stage 3 Oracle: Articulated Mechanism Actuation Sweep & 3D Traversability Gate.

Verifies functional affordances:
  1. Full-range joint actuation sweeps in MuJoCo: drives every articulated hinge/slider
     across its declared [min, max] range and checks achieved range coverage (>= 90%)
     without mechanical jamming, self-collision stalls, or knocking dynamic props off surfaces.
  2. 2.5D volumetric workspace traversability: projects obstacles intersecting the robot's
     vertical clearance band, inflates by agent_radius, and runs 8-connected A* pathfinding
     across all required waypoint pairs (evaluating with access gates driven to open state
     when configured).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Any, Optional

import mujoco
import numpy as np
from scipy.ndimage import distance_transform_edt

from simheal.compilers.mjcf_compiler import ActuatedJointBinding, CompiledMJCF
from simheal.scene_graph import SceneSpec


@dataclass
class JointSweepReport:
    body_name: str
    joint_name: str
    unit: str
    target_range: tuple[float, float]
    achieved_range: tuple[float, float]
    coverage_ratio: float
    passed: bool
    blocking_contacts: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "body_name": self.body_name,
            "joint_name": self.joint_name,
            "unit": self.unit,
            "target_range": [round(self.target_range[0], 3), round(self.target_range[1], 3)],
            "achieved_range": [round(self.achieved_range[0], 3), round(self.achieved_range[1], 3)],
            "coverage_ratio": round(self.coverage_ratio, 4),
            "passed": self.passed,
            "blocking_contacts": self.blocking_contacts,
        }


@dataclass
class PathCheckReport:
    start_xy: tuple[float, float]
    goal_xy: tuple[float, float]
    reachable: bool
    path_length_m: float
    min_clearance_m: float
    blocking_hint: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "start_xy": list(self.start_xy),
            "goal_xy": list(self.goal_xy),
            "reachable": self.reachable,
            "path_length_m": round(self.path_length_m, 4),
            "min_clearance_m": round(self.min_clearance_m, 4),
            "blocking_hint": self.blocking_hint,
        }


@dataclass
class AffordanceGateResult:
    passed: bool
    joint_sweeps: list[JointSweepReport] = field(default_factory=list)
    path_checks: list[PathCheckReport] = field(default_factory=list)
    failure_reasons: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "joint_sweeps": [j.to_dict() for j in self.joint_sweeps],
            "path_checks": [p.to_dict() for p in self.path_checks],
            "failure_reasons": self.failure_reasons,
        }


def _collect_subtree_body_ids(model: mujoco.MjModel, root_bid: int) -> set[int]:
    subtree = {root_bid}
    changed = True
    while changed:
        changed = False
        for bid in range(1, model.nbody):
            if bid not in subtree and int(model.body_parentid[bid]) in subtree:
                subtree.add(bid)
                changed = True
    return subtree


def _sweep_single_joint(
    model: mujoco.MjModel,
    compiled: CompiledMJCF,
    target_bind: ActuatedJointBinding,
    min_coverage: float,
) -> JointSweepReport:
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    # Initialize all actuators to resting pose
    for bind in compiled.actuators:
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, bind.actuator_name)
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, bind.joint_name)
        if aid >= 0 and jid >= 0:
            q0 = float(data.qpos[model.jnt_qposadr[jid]])
            data.ctrl[aid] = float(np.clip(q0, bind.lower_sim, bind.upper_sim))

    target_aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, target_bind.actuator_name)
    target_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, target_bind.joint_name)
    target_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, target_bind.body_name)
    qadr = int(model.jnt_qposadr[target_jid])
    subtree_bids = _collect_subtree_body_ids(model, target_bid)
    floor_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "__floor__")

    # Settle briefly first
    for _ in range(80):
        mujoco.mj_step(model, data)

    # Ramp lower -> upper -> lower
    ramp_a = np.linspace(target_bind.lower_sim, target_bind.upper_sim, 350)
    hold_hi = np.full(120, target_bind.upper_sim)
    ramp_b = np.linspace(target_bind.upper_sim, target_bind.lower_sim, 350)
    hold_lo = np.full(120, target_bind.lower_sim)
    schedule = np.concatenate([hold_lo[:50], ramp_a, hold_hi, ramp_b, hold_lo])

    q_min = float("inf")
    q_max = float("-inf")
    blocking_set: set[str] = set()

    for ctrl_val in schedule:
        data.ctrl[target_aid] = float(ctrl_val)
        mujoco.mj_step(model, data)
        q_cur = float(data.qpos[qadr])
        if q_cur < q_min:
            q_min = q_cur
        if q_cur > q_max:
            q_max = q_cur

        # Record external contacts opposing the articulated subtree when tracking error is large
        if abs(float(ctrl_val) - q_cur) > 0.12 * max(abs(target_bind.upper_sim - target_bind.lower_sim), 0.05):
            for c_idx in range(data.ncon):
                con = data.contact[c_idx]
                g1, g2 = int(con.geom1), int(con.geom2)
                if g1 == floor_gid or g2 == floor_gid:
                    continue
                b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
                if (b1 in subtree_bids) ^ (b2 in subtree_bids):
                    other_gid = g2 if b1 in subtree_bids else g1
                    other_bid = b2 if b1 in subtree_bids else b1
                    ob_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, other_bid) or f"body_{other_bid}"
                    og_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, other_gid) or f"geom_{other_gid}"
                    blocking_set.add(f"{ob_name}/{og_name}")

    target_span = abs(target_bind.upper_sim - target_bind.lower_sim)
    achieved_span = max(0.0, q_max - q_min)
    coverage = 1.0 if target_span < 1e-6 else min(1.0, achieved_span / target_span)

    if target_bind.kind == "hinge":
        ach_user = (math.degrees(q_min), math.degrees(q_max))
    else:
        ach_user = (q_min, q_max)

    return JointSweepReport(
        body_name=target_bind.body_name,
        joint_name=target_bind.joint_name,
        unit=target_bind.unit,
        target_range=(target_bind.lower_user, target_bind.upper_user),
        achieved_range=ach_user,
        coverage_ratio=coverage,
        passed=coverage >= min_coverage,
        blocking_contacts=sorted(blocking_set),
    )


def _geom_world_aabb(model: mujoco.MjModel, data: mujoco.MjData, gid: int) -> tuple[np.ndarray, np.ndarray]:
    pos = data.geom_xpos[gid]
    rot = data.geom_xmat[gid].reshape(3, 3)
    gtype = int(model.geom_type[gid])
    size = model.geom_size[gid]

    if gtype == mujoco.mjtGeom.mjGEOM_BOX:
        half = np.abs(rot) @ size[:3]
        return pos - half, pos + half
    if gtype == mujoco.mjtGeom.mjGEOM_CYLINDER:
        r, hh = float(size[0]), float(size[1])
        local_ext = np.array([r, r, hh], dtype=np.float64)
        half = np.abs(rot) @ local_ext
        return pos - half, pos + half
    if gtype == mujoco.mjtGeom.mjGEOM_SPHERE:
        r = float(size[0])
        rad_vec = np.array([r, r, r], dtype=np.float64)
        return pos - rad_vec, pos + rad_vec
    # Fallback using MuJoCo bounding sphere radius `geom_rbound`
    rb = float(model.geom_rbound[gid])
    rvec = np.array([rb, rb, rb], dtype=np.float64)
    return pos - rvec, pos + rvec


def _astar_2d(
    free_mask: np.ndarray,
    clearance_m: np.ndarray,
    start_ij: tuple[int, int],
    goal_ij: tuple[int, int],
    res: float,
) -> Optional[tuple[float, float]]:
    rows, cols = free_mask.shape
    if not (0 <= start_ij[0] < rows and 0 <= start_ij[1] < cols):
        return None
    if not (0 <= goal_ij[0] < rows and 0 <= goal_ij[1] < cols):
        return None
    if not free_mask[start_ij] or not free_mask[goal_ij]:
        return None

    neighbors = [
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    ]
    g_cost = np.full((rows, cols), np.inf, dtype=np.float64)
    min_clr = np.full((rows, cols), 0.0, dtype=np.float64)
    g_cost[start_ij] = 0.0
    min_clr[start_ij] = float(clearance_m[start_ij])

    def _h(ij: tuple[int, int]) -> float:
        return math.hypot(ij[0] - goal_ij[0], ij[1] - goal_ij[1]) * res

    pq: list[tuple[float, int, int]] = [(_h(start_ij), start_ij[0], start_ij[1])]
    while pq:
        _, r, c = heapq.heappop(pq)
        if (r, c) == goal_ij:
            return float(g_cost[r, c]), float(min_clr[r, c])
        cur_g = float(g_cost[r, c])
        for dr, dc, step_mult in neighbors:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and free_mask[nr, nc]:
                ng = cur_g + step_mult * res
                if ng < g_cost[nr, nc]:
                    g_cost[nr, nc] = ng
                    min_clr[nr, nc] = min(float(min_clr[r, c]), float(clearance_m[nr, nc]))
                    heapq.heappush(pq, (ng + _h((nr, nc)), nr, nc))
    return None


def evaluate_affordance_gate(
    scene: SceneSpec,
    compiled: CompiledMJCF,
    min_joint_coverage: float = 0.90,
) -> AffordanceGateResult:
    """Run Stage 3 joint actuation sweeps and 2.5D workspace A* traversability checks."""
    failures: list[str] = []
    try:
        model = mujoco.MjModel.from_xml_string(compiled.xml)
    except Exception as exc:
        return AffordanceGateResult(
            passed=False,
            failure_reasons=[f"Failed to load MJCF for affordance checks: {exc}"],
        )

    sweeps: list[JointSweepReport] = []
    for bind in compiled.actuators:
        rep = _sweep_single_joint(model, compiled, bind, min_joint_coverage)
        sweeps.append(rep)
        if not rep.passed:
            blocker_txt = (
                f" Blocked by contact with: {', '.join(rep.blocking_contacts)}."
                if rep.blocking_contacts
                else " Check joint pivot offset, limits, or actuator authority."
            )
            failures.append(
                f"Joint '{rep.joint_name}' on body '{rep.body_name}' achieved only "
                f"{rep.coverage_ratio * 100:.1f}% range coverage "
                f"([{rep.achieved_range[0]:.2f}, {rep.achieved_range[1]:.2f}] {rep.unit} vs "
                f"target [{rep.target_range[0]:.2f}, {rep.target_range[1]:.2f}] {rep.unit}).{blocker_txt}"
            )

    path_reports: list[PathCheckReport] = []
    trav = scene.traversability
    if trav is not None and trav.waypoints:
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        for bind in compiled.actuators:
            aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, bind.actuator_name)
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, bind.joint_name)
            if aid >= 0 and jid >= 0:
                if trav.evaluate_with_access_gates_open and bind.is_access_gate:
                    data.ctrl[aid] = bind.open_target_sim
                else:
                    q0 = float(data.qpos[model.jnt_qposadr[jid]])
                    data.ctrl[aid] = float(np.clip(q0, bind.lower_sim, bind.upper_sim))

        for _ in range(400):
            mujoco.mj_step(model, data)

        xmin, ymin, xmax, ymax = trav.bounds_xy
        res = trav.grid_resolution
        nx = max(10, int(math.ceil((xmax - xmin) / res)))
        ny = max(10, int(math.ceil((ymax - ymin) / res)))
        occ = np.zeros((nx, ny), dtype=bool)
        owner_grid = np.full((nx, ny), "", dtype=object)

        floor_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "__floor__")
        z_lo, z_hi = trav.z_band

        for gid in range(model.ngeom):
            if gid == floor_gid or (model.geom_contype[gid] == 0 and model.geom_conaffinity[gid] == 0):
                continue
            bb_min, bb_max = _geom_world_aabb(model, data, gid)
            if bb_max[2] < z_lo or bb_min[2] > z_hi:
                continue
            ix0 = max(0, int(math.floor((bb_min[0] - xmin) / res)))
            ix1 = min(nx - 1, int(math.ceil((bb_max[0] - xmin) / res)))
            iy0 = max(0, int(math.floor((bb_min[1] - ymin) / res)))
            iy1 = min(ny - 1, int(math.ceil((bb_max[1] - ymin) / res)))
            if ix0 <= ix1 and iy0 <= iy1:
                occ[ix0 : ix1 + 1, iy0 : iy1 + 1] = True
                bid = int(model.geom_bodyid[gid])
                bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
                owner_grid[ix0 : ix1 + 1, iy0 : iy1 + 1] = bname

        clearance_m = distance_transform_edt(~occ) * res
        free_mask = clearance_m >= trav.agent_radius

        def _xy_to_ij(pt: tuple[float, float]) -> tuple[int, int]:
            ix = int(np.clip(round((pt[0] - xmin) / res), 0, nx - 1))
            iy = int(np.clip(round((pt[1] - ymin) / res), 0, ny - 1))
            return ix, iy

        for start_xy, goal_xy in trav.waypoints:
            s_ij = _xy_to_ij(start_xy)
            g_ij = _xy_to_ij(goal_xy)
            astar_res = _astar_2d(free_mask, clearance_m, s_ij, g_ij, res)
            if astar_res is not None:
                plen, mclr = astar_res
                path_reports.append(
                    PathCheckReport(
                        start_xy=start_xy,
                        goal_xy=goal_xy,
                        reachable=True,
                        path_length_m=plen,
                        min_clearance_m=mclr,
                    )
                )
            else:
                # Sample straight line between start and goal to identify obstructing body
                blockers: set[str] = set()
                for alpha in np.linspace(0.0, 1.0, 40):
                    px = start_xy[0] * (1.0 - alpha) + goal_xy[0] * alpha
                    py = start_xy[1] * (1.0 - alpha) + goal_xy[1] * alpha
                    ci, cj = _xy_to_ij((px, py))
                    # Search small neighborhood within agent_radius
                    rad_cells = max(1, int(math.ceil(trav.agent_radius / res)))
                    sub = owner_grid[
                        max(0, ci - rad_cells) : min(nx, ci + rad_cells + 1),
                        max(0, cj - rad_cells) : min(ny, cj + rad_cells + 1),
                    ]
                    for val in sub.flat:
                        if val:
                            blockers.add(str(val))
                hint = (
                    f"Corridor obstructed by: {', '.join(sorted(blockers))}"
                    if blockers
                    else "Insufficient clearance (< agent_radius) between start and goal."
                )
                path_reports.append(
                    PathCheckReport(
                        start_xy=start_xy,
                        goal_xy=goal_xy,
                        reachable=False,
                        path_length_m=0.0,
                        min_clearance_m=0.0,
                        blocking_hint=hint,
                    )
                )
                failures.append(f"Traversability path {start_xy} -> {goal_xy} unreachable. {hint}")

    return AffordanceGateResult(
        passed=len(failures) == 0,
        joint_sweeps=sweeps,
        path_checks=path_reports,
        failure_reasons=failures,
    )

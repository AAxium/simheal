"""Stage 2 Oracle: Headless MuJoCo Dynamic Settling & Contact Stability Gate.

Executes a deterministic multi-second gravity + lateral micro-perturbation rollout to detect:
  - Contact-induced kinetic energy explosions (ejection from overlapping constraints).
  - Numerical solver divergence (NaN / BADQACC / BADQVEL warnings).
  - Persistent limit oscillation or contact jitter (high residual kinetic energy at t=T).
  - Unintended collapse, falling, or tipping of dynamic (`free` joint) props.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np

from simheal.compilers.mjcf_compiler import CompiledMJCF


@dataclass
class DynamicsViolation:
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
class DynamicsGateResult:
    passed: bool
    rollout_steps: int
    peak_kinetic_energy_j: float
    final_kinetic_energy_j: float
    max_free_body_drop_m: float
    max_free_body_tilt_deg: float
    violations: list[DynamicsViolation] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "rollout_steps": self.rollout_steps,
            "peak_kinetic_energy_j": round(self.peak_kinetic_energy_j, 6),
            "final_kinetic_energy_j": round(self.final_kinetic_energy_j, 6),
            "max_free_body_drop_m": round(self.max_free_body_drop_m, 6),
            "max_free_body_tilt_deg": round(self.max_free_body_tilt_deg, 3),
            "violations": [v.to_dict() for v in self.violations],
        }


def _compute_kinetic_energy(model: mujoco.MjModel, data: mujoco.MjData) -> float:
    if model.nv == 0:
        return 0.0
    mujoco.mj_energyVel(model, data)
    return float(data.energy[1])


def evaluate_dynamics_gate(
    compiled: CompiledMJCF,
    rollout_duration_s: float = 2.0,
    max_peak_ke_j: float = 12.0,
    max_settled_ke_j: float = 2.5e-3,
    max_drop_m: float = 0.045,
    max_tilt_deg: float = 18.0,
) -> DynamicsGateResult:
    """Run Stage 2 deterministic gravity + micro-perturbation physics rollout."""
    violations: list[DynamicsViolation] = []
    try:
        model = mujoco.MjModel.from_xml_string(compiled.xml)
        data = mujoco.MjData(model)
    except Exception as exc:
        return DynamicsGateResult(
            passed=False,
            rollout_steps=0,
            peak_kinetic_energy_j=0.0,
            final_kinetic_energy_j=0.0,
            max_free_body_drop_m=0.0,
            max_free_body_tilt_deg=0.0,
            violations=[DynamicsViolation("mjcf_load_failure", "scene", str(exc))],
        )

    # Hold position actuators at clamped resting initial values during passive settling
    for bind in compiled.actuators:
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, bind.actuator_name)
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, bind.joint_name)
        if aid >= 0 and jid >= 0:
            q0 = float(data.qpos[model.jnt_qposadr[jid]])
            data.ctrl[aid] = float(np.clip(q0, bind.lower_sim, bind.upper_sim))

    mujoco.mj_forward(model, data)
    xpos0 = data.xpos.copy()
    xmat0 = data.xmat.reshape(model.nbody, 3, 3).copy()

    free_bodies: list[tuple[int, str, int]] = []
    for jid in range(model.njnt):
        if model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_FREE:
            bid = int(model.jnt_bodyid[jid])
            bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
            dof_adr = int(model.jnt_dofadr[jid])
            free_bodies.append((bid, bname, dof_adr))

    dt = float(model.opt.timestep)
    total_steps = max(int(round(rollout_duration_s / dt)), 100)
    perturb_step = min(100, total_steps // 5)
    tail_window = min(100, total_steps // 4)

    peak_ke = 0.0
    tail_kes: list[float] = []
    diverged = False

    for step in range(total_steps):
        if step == perturb_step:
            for _, _, dof_adr in free_bodies:
                data.qvel[dof_adr + 0] += 0.04
                data.qvel[dof_adr + 1] -= 0.03

        mujoco.mj_step(model, data)

        if (
            not np.all(np.isfinite(data.qpos))
            or not np.all(np.isfinite(data.qvel))
            or data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number > 0
            or data.warning[mujoco.mjtWarning.mjWARN_BADQVEL].number > 0
        ):
            diverged = True
            violations.append(
                DynamicsViolation(
                    kind="numerical_divergence",
                    target="solver",
                    detail=f"Physics solver diverged or emitted BADQACC/BADQVEL at step {step}.",
                    metric_value=float(step),
                )
            )
            break

        ke = _compute_kinetic_energy(model, data)
        if ke > peak_ke:
            peak_ke = ke
        if step >= total_steps - tail_window:
            tail_kes.append(ke)

    final_ke = float(np.mean(tail_kes)) if tail_kes else peak_ke

    if not diverged and peak_ke > max_peak_ke_j:
        violations.append(
            DynamicsViolation(
                kind="kinetic_energy_spike",
                target="scene",
                detail=(
                    f"Peak kinetic energy spiked to {peak_ke:.2f} J (limit {max_peak_ke_j:.2f} J), "
                    "indicating contact-explosion energy injection or heavy structural collapse."
                ),
                metric_value=peak_ke,
            )
        )

    if not diverged and final_ke > max_settled_ke_j:
        violations.append(
            DynamicsViolation(
                kind="unsettled_residual_motion",
                target="scene",
                detail=(
                    f"Scene failed to settle after {rollout_duration_s:.1f}s: residual kinetic energy "
                    f"{final_ke:.5f} J exceeds threshold {max_settled_ke_j:.5f} J."
                ),
                metric_value=final_ke,
            )
        )

    max_drop = 0.0
    max_tilt = 0.0
    if not diverged:
        xmat_final = data.xmat.reshape(model.nbody, 3, 3)
        for bid, bname, _ in free_bodies:
            dz = float(data.xpos[bid, 2] - xpos0[bid, 2])
            drop = max(0.0, -dz)
            if drop > max_drop:
                max_drop = drop

            up0 = xmat0[bid, :, 2]
            up_f = xmat_final[bid, :, 2]
            cos_ang = float(np.clip(np.dot(up0, up_f), -1.0, 1.0))
            tilt_deg = math.degrees(math.acos(cos_ang))
            if tilt_deg > max_tilt:
                max_tilt = tilt_deg

            if drop > max_drop_m or tilt_deg > max_tilt_deg:
                violations.append(
                    DynamicsViolation(
                        kind="dynamic_prop_collapse",
                        target=bname,
                        detail=(
                            f"Dynamic body '{bname}' collapsed/tipped under gravity + micro-perturbation: "
                            f"vertical drop={drop * 100:.1f}cm, tilt={tilt_deg:.1f} deg "
                            f"(initial pos=({xpos0[bid,0]:.3f}, {xpos0[bid,1]:.3f}, {xpos0[bid,2]:.3f}) -> "
                            f"final pos=({data.xpos[bid,0]:.3f}, {data.xpos[bid,1]:.3f}, {data.xpos[bid,2]:.3f}))."
                        ),
                        metric_value=max(drop, tilt_deg / 100.0),
                    )
                )

    return DynamicsGateResult(
        passed=len(violations) == 0,
        rollout_steps=total_steps,
        peak_kinetic_energy_j=peak_ke,
        final_kinetic_energy_j=final_ke,
        max_free_body_drop_m=max_drop,
        max_free_body_tilt_deg=max_tilt,
        violations=violations,
    )

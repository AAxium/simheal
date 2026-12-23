"""Stage 4 Unified Deterministic Verifier & Structured Agent Diagnostic Telemetry."""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Any

from simheal.compilers.mjcf_compiler import CompiledMJCF, compile_to_mjcf
from simheal.oracle.affordance_gate import AffordanceGateResult, evaluate_affordance_gate
from simheal.oracle.dynamics_gate import DynamicsGateResult, evaluate_dynamics_gate
from simheal.oracle.topology_gate import TopologyGateResult, evaluate_topology_gate
from simheal.scene_graph import SceneSpec


@dataclass
class VerificationReport:
    """Complete deterministic verification report across all oracle stages."""

    scene_name: str
    passed: bool
    composite_score: float
    topology: TopologyGateResult
    dynamics: DynamicsGateResult
    affordance: AffordanceGateResult

    def to_dict(self) -> dict[str, Any]:
        return {
            "scene_name": self.scene_name,
            "passed": self.passed,
            "composite_score": round(self.composite_score, 4),
            "gates": {
                "topology": self.topology.to_dict(),
                "dynamics": self.dynamics.to_dict(),
                "affordance": self.affordance.to_dict(),
            },
        }

    def to_json(self, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    def format_agent_feedback(self) -> str:
        """Render structured spatial-physical failure telemetry for an iterative LLM repair turn."""
        if self.passed:
            return (
                f"[VERIFICATION PASSED] Scene '{self.scene_name}' passed all 4 deterministic gates "
                f"(score={self.composite_score:.2f})."
            )

        lines = [
            f"[VERIFICATION FAILED] Scene '{self.scene_name}' | Composite Score: {self.composite_score:.2f}/1.00",
            "",
        ]
        if not self.topology.passed:
            lines.append("## Stage 1 — Topological & Static Geometric Violations:")
            for v in self.topology.violations:
                lines.append(f"  - [{v.kind}] {v.target}: {v.detail}")
            lines.append("")

        if not self.dynamics.passed:
            lines.append(
                f"## Stage 2 — MuJoCo Dynamic Settling Violations "
                f"(peak_KE={self.dynamics.peak_kinetic_energy_j:.3f}J, "
                f"final_KE={self.dynamics.final_kinetic_energy_j:.5f}J):"
            )
            for v in self.dynamics.violations:
                lines.append(f"  - [{v.kind}] {v.target}: {v.detail}")
            lines.append("")

        if not self.affordance.passed:
            lines.append("## Stage 3 — Articulation & Workspace Traversability Violations:")
            for reason in self.affordance.failure_reasons:
                lines.append(f"  - {reason}")
            lines.append("")

        lines.append(
            "Emit declarative JSON patch operations (`apply_patch`) resolving all listed spatial and "
            "kinematic violations without breaking existing passing constraints."
        )
        return "\n".join(lines)


class SceneVerifier:
    """Deterministic headless scene verifier executing Stages 1-4 sequentially."""

    def __init__(
        self,
        penetration_tol_m: float = 0.002,
        rollout_duration_s: float = 2.0,
        min_joint_coverage: float = 0.90,
    ) -> None:
        self.penetration_tol_m = penetration_tol_m
        self.rollout_duration_s = rollout_duration_s
        self.min_joint_coverage = min_joint_coverage

    def verify(self, scene: SceneSpec) -> tuple[VerificationReport, CompiledMJCF]:
        compiled = compile_to_mjcf(scene)

        topo = evaluate_topology_gate(
            scene=scene,
            compiled=compiled,
            penetration_tol_m=self.penetration_tol_m,
        )
        dyn = evaluate_dynamics_gate(
            compiled=compiled,
            rollout_duration_s=self.rollout_duration_s,
        )
        aff = evaluate_affordance_gate(
            scene=scene,
            compiled=compiled,
            min_joint_coverage=self.min_joint_coverage,
        )

        # Weighted rubric: 0.35 topology + 0.35 dynamics + 0.30 affordance
        s_topo = 1.0 if topo.passed else max(0.0, 1.0 - 0.35 * len(topo.violations))
        s_dyn = 1.0 if dyn.passed else max(0.0, 1.0 - 0.40 * len(dyn.violations))
        if aff.passed:
            s_aff = 1.0
        else:
            sweep_scores = [j.coverage_ratio for j in aff.joint_sweeps] or [1.0]
            path_scores = [1.0 if p.reachable else 0.0 for p in aff.path_checks] or [1.0]
            s_aff = 0.5 * (sum(sweep_scores) / len(sweep_scores)) + 0.5 * (sum(path_scores) / len(path_scores))
            s_aff = min(s_aff, 0.75)

        score = 0.35 * s_topo + 0.35 * s_dyn + 0.30 * s_aff
        passed = topo.passed and dyn.passed and aff.passed

        report = VerificationReport(
            scene_name=scene.name,
            passed=passed,
            composite_score=score,
            topology=topo,
            dynamics=dyn,
            affordance=aff,
        )
        return report, compiled

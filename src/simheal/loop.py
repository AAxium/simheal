"""Closed-loop multi-step agentic self-healing runner.

Supports both:
  - Deterministic trajectory replay (`ReferencePatchPolicy`) for CI and benchmark validation.
  - Pluggable LLM policy callbacks (`Callable[[SceneSpec, VerificationReport, int], list[dict]]`)
    for evaluating frontier long-horizon reasoning models via API.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable

from simheal.oracle.verifier import SceneVerifier, VerificationReport
from simheal.scene_graph import SceneSpec


PatchPolicy = Callable[[SceneSpec, VerificationReport, int], list[dict[str, Any]]]


@dataclass
class StepTrace:
    iteration: int
    score_before: float
    passed_before: bool
    applied_patches: list[dict[str, Any]]
    feedback_excerpt: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "iteration": self.iteration,
            "score_before": round(self.score_before, 4),
            "passed_before": self.passed_before,
            "applied_patches": self.applied_patches,
            "feedback_excerpt": self.feedback_excerpt,
        }


@dataclass
class SelfHealRunResult:
    scene_name: str
    converged: bool
    iterations_used: int
    initial_score: float
    final_score: float
    final_scene: SceneSpec
    final_report: VerificationReport
    traces: list[StepTrace] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "scene_name": self.scene_name,
            "converged": self.converged,
            "iterations_used": self.iterations_used,
            "initial_score": round(self.initial_score, 4),
            "final_score": round(self.final_score, 4),
            "traces": [t.to_dict() for t in self.traces],
            "final_report": self.final_report.to_dict(),
        }


def make_reference_policy(patch_schedule: list[list[dict[str, Any]]]) -> PatchPolicy:
    """Create a deterministic step-by-step repair policy from a patch schedule."""

    def _policy(_scene: SceneSpec, _report: VerificationReport, step_idx: int) -> list[dict[str, Any]]:
        if step_idx < len(patch_schedule):
            return patch_schedule[step_idx]
        return []

    return _policy


def run_self_healing_loop(
    initial_scene: SceneSpec,
    policy: PatchPolicy,
    verifier: SceneVerifier | None = None,
    max_iterations: int = 8,
) -> SelfHealRunResult:
    """Execute the verify -> telemetry -> patch self-healing loop until convergence or budget."""
    active_verifier = verifier or SceneVerifier()
    current = initial_scene.clone()

    report, _ = active_verifier.verify(current)
    initial_score = report.composite_score
    traces: list[StepTrace] = []

    step = 0
    while not report.passed and step < max_iterations:
        feedback = report.format_agent_feedback()
        patches = policy(current, report, step)
        traces.append(
            StepTrace(
                iteration=step,
                score_before=report.composite_score,
                passed_before=report.passed,
                applied_patches=patches,
                feedback_excerpt=feedback.splitlines()[0] if feedback else "",
            )
        )
        if not patches:
            break
        current = current.apply_patch(patches)
        report, _ = active_verifier.verify(current)
        step += 1

    return SelfHealRunResult(
        scene_name=initial_scene.name,
        converged=report.passed,
        iterations_used=step,
        initial_score=initial_score,
        final_score=report.composite_score,
        final_scene=current,
        final_report=report,
        traces=traces,
    )

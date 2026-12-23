"""End-to-end deterministic unit tests for simheal."""

from __future__ import annotations

from pathlib import Path

import pytest

from simheal.benchmarks import load_benchmark_suite
from simheal.cli import main as cli_main
from simheal.compilers.blender_adapter import generate_blender_script
from simheal.compilers.mjcf_compiler import compile_to_mjcf
from simheal.loop import make_reference_policy, run_self_healing_loop
from simheal.oracle.verifier import SceneVerifier
from simheal.scene_graph import SceneSpec


def test_scene_ir_roundtrip_serialization(tmp_path: Path) -> None:
    suite = load_benchmark_suite()
    cab = suite["articulated_cabinet"].broken_scene
    json_path = tmp_path / "cab.scene.json"
    cab.save_json(json_path)

    reloaded = SceneSpec.load_json(json_path)
    assert reloaded.name == cab.name
    assert len(reloaded.iter_bodies()) == len(cab.iter_bodies())
    assert reloaded.to_dict() == cab.to_dict()


def test_blender_bpy_script_syntax_validity() -> None:
    suite = load_benchmark_suite()
    for task_id, task in suite.items():
        script = generate_blender_script(
            task.broken_scene,
            export_gltf_path=f"out/{task_id}.glb",
            diagnostic_render_dir=f"out/{task_id}_renders",
        )
        # Ensure emitted Headless Blender Python code parses cleanly as valid Python AST
        compile(script, f"build_{task_id}.py", "exec")
        assert "bpy.ops.render.render" in script
        assert "simheal_joint" in script


@pytest.mark.parametrize(
    "task_id",
    ["articulated_cabinet", "overhang_workbench", "corridor_workcell"],
)
def test_benchmark_broken_detection_and_multistep_self_healing(task_id: str) -> None:
    suite = load_benchmark_suite()
    task = suite[task_id]
    verifier = SceneVerifier()

    # 1. Broken baseline must deterministically fail the oracle with actionable feedback
    initial_report, _ = verifier.verify(task.broken_scene)
    assert not initial_report.passed
    assert initial_report.composite_score < 0.90
    feedback_text = initial_report.format_agent_feedback()
    assert "[VERIFICATION FAILED]" in feedback_text

    # 2. Multi-step self-healing trajectory must converge to 100% pass across all 4 gates
    result = run_self_healing_loop(
        initial_scene=task.broken_scene,
        policy=make_reference_policy(task.reference_patches),
        verifier=verifier,
    )
    assert result.converged, result.final_report.format_agent_feedback()
    assert result.final_report.passed
    assert result.final_report.topology.passed
    assert result.final_report.dynamics.passed
    assert result.final_report.affordance.passed
    assert result.final_score == pytest.approx(1.0)


def test_specific_failure_mode_attribution() -> None:
    suite = load_benchmark_suite()
    verifier = SceneVerifier()

    # Cabinet: must catch resting t=0 overlap AND jammed hinge/drawer sweeps
    cab_rep, _ = verifier.verify(suite["articulated_cabinet"].broken_scene)
    topo_kinds = {v.kind for v in cab_rep.topology.violations}
    assert "resting_interpenetration" in topo_kinds
    assert not cab_rep.affordance.passed

    # Workbench: must catch open non-manifold mesh, floor penetration, and free-body collapse
    wb_rep, _ = verifier.verify(suite["overhang_workbench"].broken_scene)
    wb_topo_kinds = {v.kind for v in wb_rep.topology.violations}
    assert "non_manifold_or_open_mesh" in wb_topo_kinds
    assert "floor_interpenetration" in wb_topo_kinds
    wb_dyn_kinds = {v.kind for v in wb_rep.dynamics.violations}
    assert "dynamic_prop_collapse" in wb_dyn_kinds

    # Corridor workcell: must catch stalled inward access gate AND blocked A* waypoint path
    wc_rep, _ = verifier.verify(suite["corridor_workcell"].broken_scene)
    assert not wc_rep.affordance.passed
    assert any(not j.passed for j in wc_rep.affordance.joint_sweeps)
    assert any(not p.reachable for p in wc_rep.affordance.path_checks)


def test_cli_commands(tmp_path: Path) -> None:
    assert cli_main(["benchmark", "--json"]) == 0
    out_dir = tmp_path / "exported"
    assert cli_main(["export", "articulated_cabinet", "--repaired", "--out-dir", str(out_dir)]) == 0
    exported_json = out_dir / "articulated_cabinet.scene.json"
    assert exported_json.exists()
    assert (out_dir / "articulated_cabinet.xml").exists()
    assert (out_dir / "build_articulated_cabinet_bpy.py").exists()
    assert cli_main(["verify", str(exported_json)]) == 0

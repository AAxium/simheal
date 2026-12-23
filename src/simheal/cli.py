"""Command-line interface for simheal."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from simheal.benchmarks import load_benchmark_suite
from simheal.compilers.blender_adapter import generate_blender_script
from simheal.compilers.mjcf_compiler import compile_to_mjcf
from simheal.loop import make_reference_policy, run_self_healing_loop
from simheal.oracle.verifier import SceneVerifier
from simheal.scene_graph import SceneSpec


def _cmd_benchmark(args: argparse.Namespace) -> int:
    suite = load_benchmark_suite()
    verifier = SceneVerifier()
    selected = [suite[args.task]] if args.task else list(suite.values())

    summary = []
    all_ok = True
    for task in selected:
        broken_rep, _ = verifier.verify(task.broken_scene)
        heal_res = run_self_healing_loop(
            initial_scene=task.broken_scene,
            policy=make_reference_policy(task.reference_patches),
            verifier=verifier,
        )
        ok = (not broken_rep.passed) and heal_res.converged
        all_ok = all_ok and ok
        summary.append(
            {
                "task_id": task.task_id,
                "title": task.title,
                "failure_modes": task.failure_modes,
                "broken_score": round(broken_rep.composite_score, 3),
                "repaired_score": round(heal_res.final_score, 3),
                "iterations": heal_res.iterations_used,
                "converged": heal_res.converged,
            }
        )

    if args.json:
        print(json.dumps(summary, indent=2))
    else:
        print("simheal Benchmark Suite — Headless Blender/MuJoCo 4-Stage Oracle")
        print("-" * 76)
        for row in summary:
            status = "PASS" if row["converged"] else "FAIL"
            print(
                f"[{status}] {row['task_id']:<20} | "
                f"score: {row['broken_score']:.2f} -> {row['repaired_score']:.2f} "
                f"({row['iterations']} repair steps)"
            )
        print("-" * 76)
    return 0 if all_ok else 1


def _cmd_verify(args: argparse.Namespace) -> int:
    scene = SceneSpec.load_json(args.scene_json)
    report, _ = SceneVerifier().verify(scene)
    if args.json:
        print(report.to_json(indent=2))
    else:
        print(report.format_agent_feedback())
    return 0 if report.passed else 2


def _cmd_export(args: argparse.Namespace) -> int:
    suite = load_benchmark_suite()
    if args.task in suite:
        task = suite[args.task]
        if args.repaired:
            res = run_self_healing_loop(
                task.broken_scene, make_reference_policy(task.reference_patches)
            )
            scene = res.final_scene
        else:
            scene = task.broken_scene
    else:
        scene = SceneSpec.load_json(args.task)

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    scene_path = out_dir / f"{scene.name}.scene.json"
    mjcf_path = out_dir / f"{scene.name}.xml"
    bpy_path = out_dir / f"build_{scene.name}_bpy.py"

    scene.save_json(scene_path)
    mjcf_path.write_text(compile_to_mjcf(scene).xml, encoding="utf-8")
    bpy_path.write_text(
        generate_blender_script(
            scene,
            export_gltf_path=str(out_dir / f"{scene.name}.glb"),
            diagnostic_render_dir=str(out_dir / "renders"),
        ),
        encoding="utf-8",
    )
    print(f"Exported scene IR  -> {scene_path}")
    print(f"Exported MJCF XML  -> {mjcf_path}")
    print(f"Exported Blender   -> {bpy_path}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="simheal",
        description="Deterministic Headless Blender-to-MuJoCo Verification & Self-Healing Harness",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_bench = sub.add_parser("benchmark", help="Run built-in multi-step self-healing benchmark tasks")
    p_bench.add_argument("--task", type=str, default=None, help="Specific task_id to run")
    p_bench.add_argument("--json", action="store_true", help="Output structured JSON results")
    p_bench.set_defaults(func=_cmd_benchmark)

    p_ver = sub.add_parser("verify", help="Verify a parametric SceneSpec JSON file")
    p_ver.add_argument("scene_json", type=str, help="Path to *.scene.json")
    p_ver.add_argument("--json", action="store_true", help="Emit full JSON verification report")
    p_ver.set_defaults(func=_cmd_verify)

    p_exp = sub.add_parser("export", help="Compile a task or SceneSpec JSON to MJCF XML and Blender bpy")
    p_exp.add_argument("task", type=str, help="Benchmark task_id or path to *.scene.json")
    p_exp.add_argument("--repaired", action="store_true", help="Export repaired state for benchmark task")
    p_exp.add_argument("--out-dir", type=str, default="artifacts", help="Target output directory")
    p_exp.set_defaults(func=_cmd_export)

    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())

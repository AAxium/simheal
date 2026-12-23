"""Example: Evaluating an OpenAI reasoning model on the simheal multi-step repair loop.

Prerequisites:
    pip install openai
    export OPENAI_API_KEY="sk-..."

Usage:
    python examples/openai_agent_loop.py --model o3 --task articulated_cabinet
"""

from __future__ import annotations

import argparse
import json
import os
from typing import Any

from simheal.benchmarks import load_benchmark_suite
from simheal.loop import run_self_healing_loop
from simheal.oracle.verifier import VerificationReport
from simheal.scene_graph import SceneSpec

SYSTEM_PROMPT = """You are a 3D spatial-physical systems repair agent.
Given a parametric 3D SceneSpec JSON and deterministic failure telemetry from a 4-stage
Trimesh + Headless MuJoCo verification oracle, emit a JSON object with key "patches"
containing a list of declarative repair operations:
  - {"target_type": "body", "name": "<body_name>", "fields": {"pos": [x, y, z], "euler_deg": [rx, ry, rz]}}
  - {"target_type": "geom", "name": "<geom_name>", "fields": {"pos": [x, y, z], "params": [p0, p1, p2], "mesh_faces": [...]}}
  - {"target_type": "joint", "body": "<body_name>", "fields": {"pos": [x, y, z], "axis": [ax, ay, az], "range_limits": [lo, hi], "open_target": val}}

Maintain global spatial invariants: fixing one collision overlap must not corrupt parent-child
hierarchies, joint sweep clearance, or mobile-agent corridor traversability.
"""


def make_openai_patch_policy(model_name: str):
    from openai import OpenAI

    client = OpenAI(api_key=os.environ["OPENAI_API_KEY"])

    def _policy(scene: SceneSpec, report: VerificationReport, step_idx: int) -> list[dict[str, Any]]:
        user_msg = (
            f"### Iteration {step_idx}\n\n"
            f"#### Current SceneSpec JSON\n```json\n{scene.to_json(indent=2)}\n```\n\n"
            f"#### Deterministic Oracle Telemetry\n```\n{report.format_agent_feedback()}\n```"
        )
        resp = client.chat.completions.create(
            model=model_name,
            response_format={"type": "json_object"},
            messages=[
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_msg},
            ],
        )
        payload = json.loads(resp.choices[0].message.content or "{}")
        return list(payload.get("patches", []))

    return _policy


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate an OpenAI model on simheal benchmarks")
    parser.add_argument("--model", type=str, default="gpt-4.1", help="OpenAI model identifier")
    parser.add_argument("--task", type=str, default="articulated_cabinet", help="Benchmark task ID")
    parser.add_argument("--max-iters", type=int, default=6, help="Maximum self-repair iterations")
    args = parser.parse_args()

    suite = load_benchmark_suite()
    task = suite[args.task]
    result = run_self_healing_loop(
        initial_scene=task.broken_scene,
        policy=make_openai_patch_policy(args.model),
        max_iterations=args.max_iters,
    )
    print(json.dumps(result.to_dict(), indent=2))


if __name__ == "__main__":
    main()

"""Example: Evaluating xAI Grok (grok-4.7) on the simheal multi-step spatial self-healing loop.

Connects `run_self_healing_loop` directly to xAI's Grok API (`https://api.x.ai/v1`),
with optional multimodal orthographic diagnostic PNG input from Headless Blender.

Prerequisites:
    pip install openai
    export XAI_API_KEY="xai-..."

Usage:
    python examples/grok_agent_loop.py --model grok-4.7 --task articulated_cabinet --max-iters 6
    python examples/grok_agent_loop.py --model grok-4.7 --all-tasks --max-iters 6
"""

from __future__ import annotations

import argparse
import base64
import json
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from simheal.benchmarks import load_benchmark_suite
from simheal.loop import make_reference_policy, run_self_healing_loop
from simheal.oracle.verifier import VerificationReport
from simheal.scene_graph import SceneSpec

XAI_BASE_URL = "https://api.x.ai/v1"

SYSTEM_PROMPT = """You are a 3D spatial-physical systems repair agent powered by xAI Grok.
Given a parametric 3D SceneSpec JSON, deterministic failure telemetry from a 4-stage
Trimesh + Headless MuJoCo verification oracle, and optional orthographic diagnostic renders,
emit a JSON object with key "patches" containing a list of declarative repair operations:
  - {"target_type": "body", "name": "<body_name>", "fields": {"pos": [x, y, z], "euler_deg": [rx, ry, rz]}}
  - {"target_type": "geom", "name": "<geom_name>", "fields": {"pos": [x, y, z], "params": [p0, p1, p2], "mesh_faces": [...]}}
  - {"target_type": "joint", "body": "<body_name>", "fields": {"pos": [x, y, z], "axis": [ax, ay, az], "range_limits": [lo, hi], "open_target": val}}

Maintain global spatial invariants: fixing one collision overlap must not corrupt parent-child
hierarchies, joint sweep clearance, or mobile-agent corridor traversability.
"""


@dataclass
class TokenUsageTracker:
    calls: int = 0
    prompt_tokens: int = 0
    completion_tokens: int = 0
    turn_notes: list[str] = field(default_factory=list)

    def record(self, usage: Any) -> None:
        self.calls += 1
        if usage is not None:
            self.prompt_tokens += int(getattr(usage, "prompt_tokens", 0) or 0)
            self.completion_tokens += int(getattr(usage, "completion_tokens", 0) or 0)

    def to_dict(self) -> dict[str, int]:
        return {
            "api_calls": self.calls,
            "prompt_tokens": self.prompt_tokens,
            "completion_tokens": self.completion_tokens,
            "total_tokens": self.prompt_tokens + self.completion_tokens,
        }


def _encode_png_data_url(image_path: Path) -> str:
    b64 = base64.b64encode(image_path.read_bytes()).decode("ascii")
    return f"data:image/png;base64,{b64}"


def make_grok_patch_policy(
    model_name: str = "grok-4.7",
    tracker: TokenUsageTracker | None = None,
    ortho_dir: Path | None = None,
):
    from openai import OpenAI

    api_key = os.environ.get("XAI_API_KEY")
    if not api_key:
        raise RuntimeError(
            "XAI_API_KEY is not set. Export `export XAI_API_KEY='xai-...'` or run with --dry-run-reference."
        )

    client = OpenAI(
        api_key=api_key,
        base_url=os.environ.get("XAI_BASE_URL", XAI_BASE_URL),
    )
    active_tracker = tracker if tracker is not None else TokenUsageTracker()

    def _policy(scene: SceneSpec, report: VerificationReport, step_idx: int) -> list[dict[str, Any]]:
        history_block = ""
        if active_tracker.turn_notes:
            history_block = "#### Prior Turns\n" + "\n".join(active_tracker.turn_notes[-3:]) + "\n\n"

        user_text = (
            f"### Iteration {step_idx}\n\n"
            f"{history_block}"
            f"#### Current SceneSpec JSON\n```json\n{scene.to_json(indent=2)}\n```\n\n"
            f"#### Deterministic Oracle Telemetry\n```\n{report.format_agent_feedback()}\n```"
        )

        user_content: str | list[dict[str, Any]] = user_text
        if ortho_dir is not None and ortho_dir.is_dir():
            pngs = sorted(ortho_dir.glob(f"*{scene.name}*.png"))[:2]
            if pngs:
                user_content = [{"type": "text", "text": user_text}] + [
                    {"type": "image_url", "image_url": {"url": _encode_png_data_url(p), "detail": "high"}}
                    for p in pngs
                ]

        resp = client.chat.completions.create(
            model=model_name,
            temperature=0.1,
            response_format={"type": "json_object"},
            messages=[
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_content},
            ],
        )
        active_tracker.record(getattr(resp, "usage", None))
        payload = json.loads(resp.choices[0].message.content or "{}")
        patches = list(payload.get("patches", []))
        active_tracker.turn_notes.append(
            f"- Iter {step_idx}: score={report.composite_score:.2f}, patches={len(patches)}"
        )
        return patches

    return _policy


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate xAI Grok models on simheal benchmarks")
    parser.add_argument("--model", type=str, default="grok-4.7", help="xAI Grok model identifier")
    parser.add_argument("--task", type=str, default="articulated_cabinet", help="Benchmark task ID")
    parser.add_argument("--all-tasks", action="store_true", help="Run all tasks in the benchmark suite")
    parser.add_argument("--max-iters", type=int, default=6, help="Maximum self-repair iterations")
    parser.add_argument(
        "--ortho-dir",
        type=Path,
        default=None,
        help="Optional directory of headless Blender orthographic diagnostic PNGs",
    )
    parser.add_argument(
        "--dry-run-reference",
        action="store_true",
        help="Verify loop offline using built-in reference repair patches",
    )
    args = parser.parse_args()

    suite = load_benchmark_suite()
    task_ids = list(suite.keys()) if args.all_tasks else [args.task]
    tracker = TokenUsageTracker()

    runs: list[dict[str, Any]] = []
    for task_id in task_ids:
        task = suite[task_id]
        policy = (
            make_reference_policy(task.reference_patches)
            if args.dry_run_reference
            else make_grok_patch_policy(args.model, tracker=tracker, ortho_dir=args.ortho_dir)
        )
        result = run_self_healing_loop(
            initial_scene=task.broken_scene,
            policy=policy,
            max_iterations=args.max_iters,
        )
        runs.append(result.to_dict())

    output = {
        "provider": "xAI Grok API" if not args.dry_run_reference else "reference",
        "model": args.model if not args.dry_run_reference else "reference",
        "usage": tracker.to_dict(),
        "results": runs if args.all_tasks else runs[0],
    }
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()

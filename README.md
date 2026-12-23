# simheal

[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Python 3.10+](https://img.shields.io/badge/python-3.10+-blue.svg)](pyproject.toml)
[![Physics](https://img.shields.io/badge/Physics-MuJoCo_3.1%2B_%7C_4.x-007ec6.svg)](https://mujoco.org/)
[![Authoring](https://img.shields.io/badge/Authoring-Headless_Blender_bpy-ea7600.svg)](https://www.blender.org/)

**Deterministic Headless Blender-to-MuJoCo Verification & Self-Healing Harness for Parametric 3D Scenes.**

`simheal` is an open evaluation and verification harness for **long-horizon agentic 3D systems engineering**. Rather than generating static, uneditable neural meshes, `simheal` targets structured, parametrically editable scene graphs (`bpy` / `MJCF`) with articulated kinematic mechanisms and deterministic rigid-body physics guarantees.

---

## Motivation: The Visual–Physical Disconnect

Single-turn procedural 3D scripts emitted by frontier models often look plausible in static renders while failing immediately inside deterministic physics engines. Across multi-step repair loops, models frequently lose track of global spatial invariants:

- **Static Narrow-Phase Interpenetration ($t = 0$)**: Overlapping collision primitives or geometry sunk below the ground plane inject artificial elastic energy on the first solver step.
- **Topological Mesh Defects**: Open boundaries, inconsistent triangle winding, or non-manifold procedural geometry break downstream convex decomposition and inertia estimation.
- **Dynamic Instability & Overhang Collapse**: Free-body props placed outside parent support polygons tip or collapse under gravity and micro-perturbations.
- **Articulation Jamming & Corridor Obstruction**: Centered hinge pivots, inverted prismatic axes, or inward-swinging access gates collide with surrounding fixtures and block mobile-agent workspace traversability.

`simheal` closes this loop with a **zero-human-in-the-loop 4-stage headless oracle** that grades candidate scene graphs and emits structured coordinate-level diagnostic telemetry for iterative agentic self-repair.

---

## Architecture

```mermaid
flowchart LR
    IR["Parametric SceneSpec IR\n(Editable Hierarchy & Joints)"] --> BPY["Headless Blender Adapter\n(bpy Collections & Ortho Cams)"]
    IR --> MJCF["Deterministic MJCF Compiler\n(wxyz Quaternions & SI Actuators)"]
    MJCF --> G1["Stage 1: Topology Gate\n(Trimesh Manifold + mj_geomDistance)"]
    G1 --> G2["Stage 2: Dynamics Gate\n(MuJoCo Gravity & Perturbation Rollout)"]
    G2 --> G3["Stage 3: Affordance Gate\n(Actuation Sweeps + 2.5D A* Clearance)"]
    G3 --> G4["Stage 4: Structured Telemetry\n(Coordinate Diagnostics -> JSON Patch)"]
    G4 -->|Iterative Self-Healing| IR
```

### Four-Stage Deterministic Oracle

| Stage | Module | Verification Mechanism | Quantitative Pass Criterion |
| :--- | :--- | :--- | :--- |
| **1. Topology & Static Geometry** | `simheal.oracle.topology_gate` | `trimesh` manifold/winding inspection + MuJoCo C narrow-phase `mj_geomDistance` at $t = 0$ | Watertight 2-manifold (`volume > 0`), floor & pairwise resting penetration $\le 2\text{ mm}$ |
| **2. Dynamic Settling** | `simheal.oracle.dynamics_gate` | Headless `MuJoCo` $2.0\text{ s}$ gravity + lateral micro-perturbation rollout | Zero solver divergence, peak $E_k \le 12\text{ J}$, residual settled $E_k \le 2.5\times 10^{-3}\text{ J}$, prop drop $\le 4.5\text{ cm}$, tilt $\le 18^\circ$ |
| **3. Functional Affordances** | `simheal.oracle.affordance_gate` | Closed-loop position actuator sweeps across `[min, max]` + EDT-inflated 2.5D A* pathfinding | $\ge 90\%$ range coverage on all hinges/sliders + collision-free clearance $\ge r_{\text{agent}}$ across waypoints |
| **4. Diagnostic Telemetry** | `simheal.oracle.verifier` | Structured violation attribution with witness world coordinates and blocking contact pairs | Composite rubric $= 1.00$ across all active gates |

---

## Quickstart

### Installation

```bash
git clone https://github.com/AAxium/simheal.git
cd simheal
python -m venv .venv
# Linux / macOS: source .venv/bin/activate
# Windows PowerShell: .\.venv\Scripts\Activate.ps1
pip install -e ".[dev]"
```

### Run the Multi-Step Self-Healing Benchmark Suite

```bash
simheal benchmark
```

Expected output:

```text
simheal Benchmark Suite — Headless Blender/MuJoCo 4-Stage Oracle
----------------------------------------------------------------------------
[PASS] articulated_cabinet  | score: 0.52 -> 1.00 (2 repair steps)
[PASS] overhang_workbench   | score: 0.37 -> 1.00 (2 repair steps)
[PASS] corridor_workcell    | score: 0.76 -> 1.00 (1 repair steps)
----------------------------------------------------------------------------
```

### Export Parametric IR to MuJoCo MJCF & Headless Blender (`bpy`)

```bash
simheal export articulated_cabinet --repaired --out-dir artifacts/cabinet
simheal verify artifacts/cabinet/articulated_cabinet.scene.json
```

If Blender is installed on `PATH`, build the hierarchical `.glb` asset and orthographic diagnostic renders headlessly:

```bash
blender --background --factory-startup --python artifacts/cabinet/build_articulated_cabinet_bpy.py
```

### Run Automated Tests

```bash
pytest -v
```

---

## Built-In Failure-Mode Benchmark Tasks

| Task ID | Coupled Failure Modes in Initial Scene | Multi-Step Repair Invariants |
| :--- | :--- | :--- |
| `articulated_cabinet` | Oversized door/drawer resting overlap ($t=0$), centered door hinge pivot $(0,0,0)$ jamming against side frame, inverted drawer prismatic slide axis $(+Y)$ | Resolve narrow-phase clearances while aligning hinge axis to outer front edge and preserving full $-95^\circ$ swing + $0.30\text{ m}$ drawer extension |
| `overhang_workbench` | Non-watertight open procedural triangle mesh, table legs sunk $42.5\text{ mm}$ below floor plane, `free`-joint instrument overhanging support polygon | Close manifold mesh winding, align support legs to $z=0$, and relocate dynamic instrument within tabletop CoM stability envelope |
| `corridor_workcell` | Inward-swinging safety gate stalling against interior equipment pedestal ($<40\%$ actuation coverage) and obstructing mobile-agent corridor traversal | Relocate interior obstacle behind partition wall and reconfigure access gate to outward swing while satisfying $r=0.18\text{ m}$ A* corridor clearance |

---

## Evaluating Frontier Reasoning Models

### xAI Grok (`grok-4.7` & Multimodal Vision)

See [`examples/grok_agent_loop.py`](examples/grok_agent_loop.py) for connecting `run_self_healing_loop` directly to the xAI Grok API (`https://api.x.ai/v1`), with optional headless Blender orthographic PNG feedback:

```bash
export XAI_API_KEY="xai-..."
python examples/grok_agent_loop.py --model grok-4.7 --task articulated_cabinet --max-iters 6
python examples/grok_agent_loop.py --model grok-4.7 --all-tasks --max-iters 6
```

### OpenAI

See [`examples/openai_agent_loop.py`](examples/openai_agent_loop.py) for evaluating OpenAI reasoning models:

```bash
export OPENAI_API_KEY="sk-..."
python examples/openai_agent_loop.py --model o3 --task articulated_cabinet --max-iters 6
```

---

## License

Apache License 2.0. See [LICENSE](LICENSE).

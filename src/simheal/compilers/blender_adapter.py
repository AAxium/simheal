"""Headless Blender Python (bpy) procedural scene generator and diagnostic camera setup.

Compiles a parametric SceneSpec into a standalone, modular Blender `bpy` Python script
that preserves named Collection hierarchies, Empty parent pivots, articulated joint
custom properties, PBR material assignments, and orthographic diagnostic cameras.
"""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path
from typing import Optional

from simheal.scene_graph import SceneSpec


def generate_blender_script(
    scene: SceneSpec,
    export_gltf_path: Optional[str] = None,
    diagnostic_render_dir: Optional[str] = None,
) -> str:
    """Emit a deterministic Headless Blender (`bpy`) Python script for `scene`."""
    scene_json = json.dumps(scene.to_dict(), indent=2)
    gltf_literal = repr(str(export_gltf_path)) if export_gltf_path else "None"
    render_literal = repr(str(diagnostic_render_dir)) if diagnostic_render_dir else "None"

    return f'''"""Auto-generated Headless Blender (bpy) parametric scene builder for '{scene.name}'.

Run headlessly via:
    blender --background --python build_{scene.name}.py
"""

import json
import math
from pathlib import Path
import bpy

SCENE_SPEC = json.loads(r"""{scene_json}""")
EXPORT_GLTF_PATH = {gltf_literal}
DIAGNOSTIC_RENDER_DIR = {render_literal}


def reset_scene() -> bpy.types.Collection:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    root_col = bpy.data.collections.new(SCENE_SPEC["name"])
    bpy.context.scene.collection.children.link(root_col)
    return root_col


def make_material(name: str, rgba: list[float]) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=f"mat_{{name}}")
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf is not None:
        bsdf.inputs["Base Color"].default_value = tuple(rgba)
        bsdf.inputs["Roughness"].default_value = 0.55
    return mat


def build_geom(geom: dict, parent_obj: bpy.types.Object, col: bpy.types.Collection) -> bpy.types.Object:
    kind = geom["kind"]
    p = geom["params"]
    if kind == "box":
        bpy.ops.mesh.primitive_cube_add(size=2.0)
        obj = bpy.context.active_object
        obj.scale = (p[0], p[1], p[2])
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    elif kind == "cylinder":
        bpy.ops.mesh.primitive_cylinder_add(radius=p[0], depth=2.0 * p[1], vertices=32)
        obj = bpy.context.active_object
    elif kind == "sphere":
        bpy.ops.mesh.primitive_uv_sphere_add(radius=p[0], segments=24, ring_count=16)
        obj = bpy.context.active_object
    elif kind == "mesh":
        mesh = bpy.data.meshes.new(geom["name"])
        verts = [(v[0] * p[0], v[1] * p[1], v[2] * p[2]) for v in geom["mesh_vertices"]]
        mesh.from_pydata(verts, [], geom["mesh_faces"])
        mesh.update()
        obj = bpy.data.objects.new(geom["name"], mesh)
        col.objects.link(obj)
    else:
        raise ValueError(f"Unsupported geom kind: {{kind}}")

    obj.name = geom["name"]
    if obj.name not in col.objects:
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        col.objects.link(obj)

    obj.parent = parent_obj
    obj.location = tuple(geom["pos"])
    obj.rotation_mode = "XYZ"
    obj.rotation_euler = tuple(math.radians(a) for a in geom["euler_deg"])
    obj.data.materials.append(make_material(geom["name"], geom["rgba"]))
    obj["simheal_collision"] = bool(geom["collision"])
    obj["simheal_density"] = float(geom["density"])
    return obj


def build_body(node: dict, parent_obj: bpy.types.Object | None, col: bpy.types.Collection) -> bpy.types.Object:
    anchor = bpy.data.objects.new(node["name"], None)
    anchor.empty_display_type = "ARROWS"
    anchor.empty_display_size = 0.12
    col.objects.link(anchor)
    if parent_obj is not None:
        anchor.parent = parent_obj
    anchor.location = tuple(node["pos"])
    anchor.rotation_mode = "XYZ"
    anchor.rotation_euler = tuple(math.radians(a) for a in node["euler_deg"])
    anchor["semantic_tag"] = node["semantic_tag"]

    if node.get("joint") is not None:
        anchor["simheal_joint"] = json.dumps(node["joint"])

    for geom in node.get("geoms", []):
        build_geom(geom, anchor, col)
    for child in node.get("children", []):
        build_body(child, anchor, col)
    return anchor


def setup_diagnostic_cameras(col: bpy.types.Collection) -> list[bpy.types.Object]:
    specs = [
        ("cam_ortho_top", (0.0, 0.0, 4.5), (0.0, 0.0, 0.0), True, 3.8),
        ("cam_ortho_front", (0.0, -4.0, 1.0), (math.radians(82.0), 0.0, 0.0), True, 3.4),
        ("cam_iso_persp", (2.6, -2.6, 2.2), (math.radians(60.0), 0.0, math.radians(45.0)), False, 35.0),
    ]
    cams = []
    for name, loc, rot, is_ortho, scale_or_lens in specs:
        cam_data = bpy.data.cameras.new(name)
        if is_ortho:
            cam_data.type = "ORTHO"
            cam_data.ortho_scale = scale_or_lens
        else:
            cam_data.type = "PERSP"
            cam_data.lens = scale_or_lens
        cam_obj = bpy.data.objects.new(name, cam_data)
        cam_obj.location = loc
        cam_obj.rotation_euler = rot
        col.objects.link(cam_obj)
        cams.append(cam_obj)
    return cams


def main() -> None:
    root_col = reset_scene()
    for body in SCENE_SPEC["bodies"]:
        build_body(body, None, root_col)
    cams = setup_diagnostic_cameras(root_col)

    if EXPORT_GLTF_PATH is not None:
        out = Path(EXPORT_GLTF_PATH)
        out.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.export_scene.gltf(filepath=str(out), export_format="GLB")

    if DIAGNOSTIC_RENDER_DIR is not None:
        rdir = Path(DIAGNOSTIC_RENDER_DIR)
        rdir.mkdir(parents=True, exist_ok=True)
        scene = bpy.context.scene
        scene.render.resolution_x = 1024
        scene.render.resolution_y = 1024
        for cam in cams:
            scene.camera = cam
            scene.render.filepath = str(rdir / f"{{cam.name}}.png")
            bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
'''


def run_headless_blender_if_available(script_path: str | Path, timeout_s: int = 60) -> tuple[bool, str]:
    """Execute a generated bpy script if `blender` binary is available on PATH."""
    blender_bin = shutil.which("blender")
    if blender_bin is None:
        return False, "Blender binary not found on PATH; skipped external bpy execution."
    proc = subprocess.run(
        [blender_bin, "--background", "--factory-startup", "--python", str(script_path)],
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    if proc.returncode != 0:
        return False, proc.stderr or proc.stdout
    return True, proc.stdout

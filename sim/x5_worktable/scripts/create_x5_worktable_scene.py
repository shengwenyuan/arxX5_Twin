#!/usr/bin/env python3
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from x5_worktable_common import ensure_parent, load_config, repo_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Create the minimal X5 Isaac worktable USD scene.")
    parser.add_argument("--config", default=None, help="Path to x5_worktable.json")
    parser.add_argument("--headless", action="store_true", help="Accepted for parity with Isaac app scripts")
    parser.add_argument(
        "--allow-missing-robot-usd",
        action="store_true",
        help="Create the scene even if assets/x5/usd/x5_2023.usd has not been generated yet",
    )
    return parser.parse_args()


def _vec3(values, gf):
    return gf.Vec3f(float(values[0]), float(values[1]), float(values[2]))


def _set_xform(prim, position, scale, gf, usd_geom) -> None:
    api = usd_geom.XformCommonAPI(prim)
    api.SetTranslate(gf.Vec3d(float(position[0]), float(position[1]), float(position[2])))
    if scale is not None:
        api.SetScale(_vec3(scale, gf))


def _set_color(prim, color, gf, usd_geom) -> None:
    usd_geom.Gprim(prim).CreateDisplayColorAttr([_vec3(color, gf)])


def _add_cube(stage, item, gf, sdf, usd_geom, usd_physics, dynamic: bool) -> None:
    cube = usd_geom.Cube.Define(stage, sdf.Path(item["prim_path"]))
    cube.CreateSizeAttr(1.0)
    prim = cube.GetPrim()
    _set_xform(prim, item["position"], item["size"], gf, usd_geom)
    _set_color(prim, item["color"], gf, usd_geom)
    usd_physics.CollisionAPI.Apply(prim)
    if dynamic:
        usd_physics.RigidBodyAPI.Apply(prim)


def _add_cylinder(stage, item, gf, sdf, usd_geom, usd_physics) -> None:
    cylinder = usd_geom.Cylinder.Define(stage, sdf.Path(item["prim_path"]))
    cylinder.CreateRadiusAttr(float(item["radius"]))
    cylinder.CreateHeightAttr(float(item["height"]))
    prim = cylinder.GetPrim()
    _set_xform(prim, item["position"], None, gf, usd_geom)
    _set_color(prim, item["color"], gf, usd_geom)
    usd_physics.CollisionAPI.Apply(prim)
    usd_physics.RigidBodyAPI.Apply(prim)


def _add_table_legs(stage, table_cfg, gf, sdf, usd_geom, usd_physics) -> None:
    leg_size = table_cfg.get("leg_size")
    if not leg_size:
        return
    inset = float(table_cfg.get("leg_inset", 0.05))
    table_pos = table_cfg["position"]
    table_size = table_cfg["size"]
    half_x = float(table_size[0]) / 2.0 - inset
    half_y = float(table_size[1]) / 2.0 - inset
    leg_z = float(table_pos[2]) - float(table_size[2]) / 2.0 - float(leg_size[2]) / 2.0
    color = table_cfg.get("leg_color", [0.32, 0.34, 0.32])

    for index, (dx, dy) in enumerate(((-half_x, -half_y), (-half_x, half_y), (half_x, -half_y), (half_x, half_y)), 1):
        leg = {
            "prim_path": f"{table_cfg['prim_path']}/Leg{index}",
            "size": leg_size,
            "position": [float(table_pos[0]) + dx, float(table_pos[1]) + dy, leg_z],
            "color": color,
        }
        _add_cube(stage, leg, gf, sdf, usd_geom, usd_physics, dynamic=False)


def _prepend_env_path(env: dict[str, str], name: str, paths: list[Path]) -> None:
    existing = env.get(name, "")
    prefix = ":".join(str(path) for path in paths)
    env[name] = f"{prefix}:{existing}" if existing else prefix


def _latest_ext(isaac_root: Path, pattern: str) -> Path | None:
    matches = sorted((isaac_root / "extscache").glob(pattern))
    return matches[-1] if matches else None


def _ensure_pxr_runtime() -> None:
    if os.environ.get("X5_USD_PXR_READY") == "1":
        return
    isaac_path = os.environ.get("ISAAC_PATH")
    if not isaac_path:
        return

    isaac_root = Path(isaac_path)
    usd_libs = _latest_ext(isaac_root, "omni.usd.libs-*")
    if not usd_libs:
        return

    env = os.environ.copy()
    _prepend_env_path(env, "PYTHONPATH", [usd_libs])
    _prepend_env_path(env, "LD_LIBRARY_PATH", [usd_libs / "bin"])
    _prepend_env_path(env, "PXR_PLUGINPATH_NAME", [usd_libs / "bin" / "usd"])
    env["X5_USD_PXR_READY"] = "1"
    os.execvpe(sys.executable, [sys.executable, *sys.argv], env)


def main() -> int:
    args = parse_args()
    config = load_config(args.config)
    scene_cfg = config["scene"]
    robot_cfg = config["robot"]
    robot_usd = repo_path(robot_cfg["usd"])
    scene_usd = ensure_parent(scene_cfg["usd"])

    if not robot_usd.exists() and not args.allow_missing_robot_usd:
        raise FileNotFoundError(
            f"Robot USD does not exist: {robot_usd}. Run import_x5_urdf_to_usd.py first."
        )

    _ensure_pxr_runtime()
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

    stage = Usd.Stage.CreateNew(str(scene_usd))
    if stage is None:
        raise RuntimeError(f"Failed to create USD stage: {scene_usd}")

    world = UsdGeom.Xform.Define(stage, Sdf.Path(scene_cfg["world_prim"])).GetPrim()
    stage.SetDefaultPrim(world)
    UsdGeom.SetStageMetersPerUnit(stage, float(scene_cfg.get("stage_units_in_meters", 1.0)))
    up_axis = scene_cfg.get("up_axis", "z").upper()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z if up_axis == "Z" else UsdGeom.Tokens.y)

    physics_scene = UsdPhysics.Scene.Define(stage, Sdf.Path(scene_cfg["physics_prim"]))
    physics_scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    physics_scene.CreateGravityMagnitudeAttr().Set(9.81)

    ground_cfg = scene_cfg["ground"]
    ground_size = float(ground_cfg["size"])
    ground_thickness = 0.01
    ground_item = {
        "prim_path": ground_cfg["prim_path"],
        "size": [ground_size, ground_size, ground_thickness],
        "position": [0.0, 0.0, float(ground_cfg["z"]) - ground_thickness / 2.0],
        "color": ground_cfg["color"],
    }
    _add_cube(stage, ground_item, Gf, Sdf, UsdGeom, UsdPhysics, dynamic=False)

    table_cfg = scene_cfg["table"]
    _add_cube(stage, table_cfg, Gf, Sdf, UsdGeom, UsdPhysics, dynamic=False)
    _add_table_legs(stage, table_cfg, Gf, Sdf, UsdGeom, UsdPhysics)

    UsdGeom.Xform.Define(stage, Sdf.Path("/World/Objects"))
    for item in scene_cfg["objects"]:
        if item["type"] == "cube":
            _add_cube(stage, item, Gf, Sdf, UsdGeom, UsdPhysics, dynamic=True)
        elif item["type"] == "cylinder":
            _add_cylinder(stage, item, Gf, Sdf, UsdGeom, UsdPhysics)
        else:
            raise ValueError(f"Unsupported scene object type: {item['type']}")

    if robot_usd.exists():
        robot_prim = UsdGeom.Xform.Define(stage, Sdf.Path(robot_cfg["prim_path"])).GetPrim()
        _set_xform(robot_prim, robot_cfg.get("scene_position", [0.0, 0.0, 0.0]), None, Gf, UsdGeom)
        robot_prim.GetReferences().AddReference(str(robot_usd))

    light_cfg = scene_cfg["light"]
    light = UsdLux.DistantLight.Define(stage, Sdf.Path(light_cfg["prim_path"]))
    light.CreateIntensityAttr(float(light_cfg["intensity"]))
    light.CreateAngleAttr(float(light_cfg["angle"]))

    if not stage.GetRootLayer().Save():
        raise RuntimeError(f"Failed to save USD stage: {scene_usd}")
    print(f"Wrote {scene_usd}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

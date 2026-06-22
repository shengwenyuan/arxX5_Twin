#!/usr/bin/env python3
from __future__ import annotations

import argparse

from x5_worktable_common import ensure_parent, load_config, repo_path


def _set_import_option(import_config, name: str, value) -> None:
    setter = getattr(import_config, f"set_{name}", None)
    if setter is not None:
        setter(value)
        return
    setattr(import_config, name, value)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Import the X5-2023 URDF into an Isaac USD asset.")
    parser.add_argument("--config", default=None, help="Path to x5_worktable.json")
    parser.add_argument("--headless", action="store_true", help="Run Isaac without the GUI")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config = load_config(args.config)
    robot_cfg = config["robot"]
    urdf_path = repo_path(robot_cfg["urdf"])
    usd_path = ensure_parent(robot_cfg["usd"])

    if not urdf_path.exists():
        raise FileNotFoundError(f"URDF does not exist: {urdf_path}")

    from isaacsim import SimulationApp

    app = SimulationApp({"renderer": "RaytracedLighting", "headless": bool(args.headless)})
    try:
        import omni.kit.commands
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.asset.importer.urdf")
        app.update()

        status, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
        if not status:
            raise RuntimeError("URDFCreateImportConfig failed")

        options = {
            "merge_fixed_joints": robot_cfg.get("merge_fixed_joints", False),
            "convex_decomp": robot_cfg.get("convex_decomp", False),
            "import_inertia_tensor": robot_cfg.get("import_inertia_tensor", True),
            "fix_base": robot_cfg.get("fixed_base", True),
            "distance_scale": robot_cfg.get("distance_scale", 1.0),
            "make_default_prim": True
        }
        for name, value in options.items():
            _set_import_option(import_config, name, value)

        status, prim_path = omni.kit.commands.execute(
            "URDFParseAndImportFile",
            urdf_path=str(urdf_path),
            import_config=import_config,
            dest_path=str(usd_path),
            get_articulation_root=True,
        )
        if not status:
            raise RuntimeError(f"URDF import failed for {urdf_path}")

        print(f"Imported {urdf_path}")
        print(f"Wrote {usd_path}")
        print(f"Articulation root: {prim_path}")
        return 0
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

try:
    import yaml
except ImportError:  # pragma: no cover - Isaac Python normally ships PyYAML, local py_compile may not.
    yaml = None

from x5_worktable_common import load_config, repo_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Add the X5 wrist-mounted D435 sensor prims to the worktable USD.")
    parser.add_argument("--config", default=None, help="Path to x5_worktable.json")
    parser.add_argument("--scene-usd", default=None, help="Scene USD to patch; defaults to scene.usd in config")
    parser.add_argument("--extrinsics-yaml", default=None, help="Override T_link6_d435_color_optical YAML")
    parser.add_argument("--intrinsics-yaml", default=None, help="Override D435 camera_info YAML")
    parser.add_argument(
        "--require-calibration",
        action="store_true",
        help="Fail if the configured extrinsics or intrinsics YAML files are missing",
    )
    parser.add_argument("--headless", action="store_true", help="Accepted for parity with Isaac app scripts")
    return parser.parse_args()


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


def _as_float_list(value: Any, expected_len: int, field_name: str) -> list[float]:
    if value is None:
        raise ValueError(f"Missing {field_name}")
    result = [float(item) for item in value]
    if len(result) != expected_len:
        raise ValueError(f"{field_name} must have {expected_len} values, got {len(result)}")
    return result


def _identity_transform() -> dict[str, list[float]]:
    return {"translation": [0.0, 0.0, 0.0], "rotation_rpy_deg": [0.0, 0.0, 0.0]}


def _normalise_transform(value: dict[str, Any] | None, field_name: str) -> dict[str, list[float]]:
    transform = _identity_transform()
    if value is None:
        return transform
    transform["translation"] = _as_float_list(value.get("translation", transform["translation"]), 3, field_name)

    if "rotation_rpy_deg" in value:
        transform["rotation_rpy_deg"] = _as_float_list(value["rotation_rpy_deg"], 3, f"{field_name}.rotation_rpy_deg")
    elif "rotation_quat_xyzw" in value:
        transform["rotation_rpy_deg"] = _rpy_deg_from_quat_xyzw(
            _as_float_list(value["rotation_quat_xyzw"], 4, f"{field_name}.rotation_quat_xyzw")
        )
    elif "rotation_quat_wxyz" in value:
        qw, qx, qy, qz = _as_float_list(value["rotation_quat_wxyz"], 4, f"{field_name}.rotation_quat_wxyz")
        transform["rotation_rpy_deg"] = _rpy_deg_from_quat_xyzw([qx, qy, qz, qw])
    return transform


def _rpy_deg_from_quat_xyzw(quat: list[float]) -> list[float]:
    x, y, z, w = quat
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError("Quaternion norm is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def _mat3_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[sum(a[row][k] * b[k][col] for k in range(3)) for col in range(3)] for row in range(3)]


def _mat3_vec_mul(a: list[list[float]], v: list[float]) -> list[float]:
    return [sum(a[row][k] * v[k] for k in range(3)) for row in range(3)]


def _mat3_transpose(a: list[list[float]]) -> list[list[float]]:
    return [[a[col][row] for col in range(3)] for row in range(3)]


def _rotation_matrix_xyz(rpy_deg: list[float]) -> list[list[float]]:
    roll, pitch, yaw = [math.radians(value) for value in rpy_deg]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]
    ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]
    rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]
    return _mat3_mul(_mat3_mul(rz, ry), rx)


def _transform_from_parts(translation: list[float], rpy_deg: list[float]) -> dict[str, list[Any]]:
    return {"rotation": _rotation_matrix_xyz(rpy_deg), "translation": [float(value) for value in translation]}


def _compose_transform(a: dict[str, list[Any]], b: dict[str, list[Any]]) -> dict[str, list[Any]]:
    rotation = _mat3_mul(a["rotation"], b["rotation"])
    translated_b = _mat3_vec_mul(a["rotation"], b["translation"])
    translation = [translated_b[i] + a["translation"][i] for i in range(3)]
    return {"rotation": rotation, "translation": translation}


def _inverse_transform(transform: dict[str, list[Any]]) -> dict[str, list[Any]]:
    rotation = _mat3_transpose(transform["rotation"])
    translation = _mat3_vec_mul(rotation, [-value for value in transform["translation"]])
    return {"rotation": rotation, "translation": translation}


def _rpy_deg_from_rotation_matrix(rotation: list[list[float]]) -> list[float]:
    r20 = max(-1.0, min(1.0, rotation[2][0]))
    pitch = math.asin(-r20)
    cp = math.cos(pitch)
    if abs(cp) > 1e-9:
        roll = math.atan2(rotation[2][1], rotation[2][2])
        yaw = math.atan2(rotation[1][0], rotation[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-rotation[0][1], rotation[1][1])
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def _clean_float(value: float, digits: int = 9) -> float:
    if abs(value) < 1e-10:
        return 0.0
    return round(value, digits)


def _clean_angle_deg(value: float) -> float:
    nearest_right_angle = round(value / 90.0) * 90.0
    if abs(value - nearest_right_angle) < 1e-8:
        return float(nearest_right_angle)
    return _clean_float(value, 6)


def _transform_to_config(transform: dict[str, list[Any]]) -> dict[str, list[float]]:
    return {
        "translation": [_clean_float(value) for value in transform["translation"]],
        "rotation_rpy_deg": [_clean_angle_deg(value) for value in _rpy_deg_from_rotation_matrix(transform["rotation"])],
    }


def _read_yaml(path: Path, label: str) -> dict[str, Any]:
    if yaml is None:
        raise RuntimeError(f"PyYAML is required to read {label}: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{label} must contain a YAML mapping: {path}")
    return data


def _optional_yaml(path_value: str | None, required: bool, label: str) -> tuple[Path | None, dict[str, Any] | None]:
    if not path_value:
        if required:
            raise ValueError(f"{label} path is required")
        return None, None
    path = repo_path(path_value)
    if not path.exists():
        if required:
            raise FileNotFoundError(f"{label} does not exist: {path}")
        print(f"{label} not found, using config placeholders: {path}")
        return path, None
    return path, _read_yaml(path, label)


def _extract_transform_from_yaml(data: dict[str, Any], fallback: dict[str, Any]) -> dict[str, list[float]]:
    candidates = (
        data.get("T_link6_d435_color_optical"),
        data.get("color_optical_transform"),
        data.get("transform"),
        data,
    )
    for candidate in candidates:
        if isinstance(candidate, dict) and (
            "translation" in candidate
            or "rotation_rpy_deg" in candidate
            or "rotation_quat_xyzw" in candidate
            or "rotation_quat_wxyz" in candidate
        ):
            merged = dict(fallback)
            merged.update(candidate)
            return _normalise_transform(merged, "extrinsics_yaml")
    return _normalise_transform(fallback, "color_optical_transform")


def _camera_projection(camera_cfg: dict[str, Any], intrinsics: dict[str, Any] | None) -> dict[str, Any]:
    projection = {
        "resolution": [int(v) for v in camera_cfg.get("resolution", [1280, 720])],
        "horizontal_aperture_mm": float(camera_cfg.get("horizontal_aperture_mm", 20.955)),
        "vertical_aperture_mm": float(camera_cfg.get("vertical_aperture_mm", 11.785)),
        "focal_length_mm": float(camera_cfg.get("focal_length_mm", 18.0)),
        "clipping_range": [float(v) for v in camera_cfg.get("clipping_range", [0.01, 5.0])],
        "focus_distance": float(camera_cfg.get("focus_distance", 0.6)),
    }
    if not intrinsics:
        return projection

    width = intrinsics.get("image_width", intrinsics.get("width"))
    height = intrinsics.get("image_height", intrinsics.get("height"))
    matrix = intrinsics.get("camera_matrix", {})
    matrix_data = matrix.get("data") if isinstance(matrix, dict) else intrinsics.get("K")
    if width is None or height is None or not matrix_data:
        return projection

    width = int(width)
    height = int(height)
    fx = float(matrix_data[0])
    fy = float(matrix_data[4])
    horizontal_aperture = projection["horizontal_aperture_mm"]
    focal_length = horizontal_aperture * fx / float(width)
    vertical_aperture = focal_length * float(height) / fy
    projection.update(
        {
            "resolution": [width, height],
            "focal_length_mm": focal_length,
            "vertical_aperture_mm": vertical_aperture,
        }
    )
    return projection


def _read_ascii_stl(path: Path) -> tuple[list[tuple[float, float, float]], list[int], list[int], list[tuple[float, float, float]]]:
    points: list[tuple[float, float, float]] = []
    face_vertex_counts: list[int] = []
    face_vertex_indices: list[int] = []
    normals: list[tuple[float, float, float]] = []
    current_normal = (0.0, 0.0, 0.0)
    current_vertices: list[tuple[float, float, float]] = []

    with path.open("r", encoding="ascii", errors="strict") as f:
        for line_no, line in enumerate(f, 1):
            words = line.strip().split()
            if not words:
                continue
            if words[0] == "facet" and len(words) >= 5 and words[1] == "normal":
                current_normal = (float(words[2]), float(words[3]), float(words[4]))
                current_vertices = []
            elif words[0] == "vertex" and len(words) >= 4:
                current_vertices.append((float(words[1]), float(words[2]), float(words[3])))
            elif words[0] == "endfacet":
                if len(current_vertices) != 3:
                    raise ValueError(f"STL facet ending at line {line_no} has {len(current_vertices)} vertices")
                start_index = len(points)
                points.extend(current_vertices)
                face_vertex_counts.append(3)
                face_vertex_indices.extend([start_index, start_index + 1, start_index + 2])
                normals.extend([current_normal, current_normal, current_normal])
                current_vertices = []

    if not face_vertex_counts:
        raise ValueError(f"No facets found in ASCII STL: {path}")
    return points, face_vertex_counts, face_vertex_indices, normals


def _read_binary_stl(path: Path) -> tuple[list[tuple[float, float, float]], list[int], list[int], list[tuple[float, float, float]]]:
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"Binary STL is too short: {path}")
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    expected = 84 + triangle_count * 50
    if len(data) < expected:
        raise ValueError(f"Binary STL is truncated: {path}")

    points: list[tuple[float, float, float]] = []
    face_vertex_counts: list[int] = []
    face_vertex_indices: list[int] = []
    normals: list[tuple[float, float, float]] = []
    for triangle_index in range(triangle_count):
        offset = 84 + triangle_index * 50
        values = struct.unpack_from("<12f", data, offset)
        normal = (values[0], values[1], values[2])
        start_index = len(points)
        points.extend(
            [
                (values[3], values[4], values[5]),
                (values[6], values[7], values[8]),
                (values[9], values[10], values[11]),
            ]
        )
        face_vertex_counts.append(3)
        face_vertex_indices.extend([start_index, start_index + 1, start_index + 2])
        normals.extend([normal, normal, normal])
    return points, face_vertex_counts, face_vertex_indices, normals


def _read_stl(path: Path) -> tuple[list[tuple[float, float, float]], list[int], list[int], list[tuple[float, float, float]]]:
    with path.open("rb") as f:
        header = f.read(512)
    if header.lstrip().lower().startswith(b"solid"):
        try:
            return _read_ascii_stl(path)
        except (UnicodeDecodeError, ValueError):
            pass
    return _read_binary_stl(path)


def _dae_tag(name: str) -> str:
    return f"{{http://www.collada.org/2005/11/COLLADASchema}}{name}"


def _dae_child(parent: ET.Element, name: str) -> ET.Element | None:
    return parent.find(_dae_tag(name))


def _dae_find(parent: ET.Element, path: str) -> ET.Element | None:
    return parent.find("/".join(_dae_tag(part) for part in path.split("/")))


def _dae_id_map(root: ET.Element, name: str) -> dict[str, ET.Element]:
    return {element.attrib["id"]: element for element in root.iter(_dae_tag(name)) if "id" in element.attrib}


def _parse_float_array(source: ET.Element) -> tuple[list[tuple[float, float, float]], int]:
    float_array = _dae_child(source, "float_array")
    if float_array is None or not float_array.text:
        raise ValueError(f"DAE source has no float_array: {source.attrib.get('id', '<unknown>')}")

    accessor = _dae_find(source, "technique_common/accessor")
    stride = int(accessor.attrib.get("stride", "3")) if accessor is not None else 3
    if stride < 3:
        raise ValueError(f"DAE position source stride must be at least 3, got {stride}")

    values = [float(value) for value in float_array.text.split()]
    points = [(values[i], values[i + 1], values[i + 2]) for i in range(0, len(values), stride)]
    return points, stride


def _read_dae(path: Path) -> tuple[list[tuple[float, float, float]], list[int], list[int]]:
    root = ET.parse(path).getroot()
    sources = _dae_id_map(root, "source")

    points: list[tuple[float, float, float]] = []
    face_vertex_counts: list[int] = []
    face_vertex_indices: list[int] = []

    for geometry in root.iter(_dae_tag("geometry")):
        mesh = _dae_child(geometry, "mesh")
        if mesh is None:
            continue

        vertices_sources: dict[str, str] = {}
        for vertices in mesh.findall(_dae_tag("vertices")):
            position_input = next(
                (item for item in vertices.findall(_dae_tag("input")) if item.attrib.get("semantic") == "POSITION"),
                None,
            )
            if position_input is None:
                continue
            vertices_sources[vertices.attrib["id"]] = position_input.attrib["source"].lstrip("#")

        for triangles in mesh.findall(_dae_tag("triangles")):
            count = int(triangles.attrib.get("count", "0"))
            inputs = triangles.findall(_dae_tag("input"))
            vertex_input = next((item for item in inputs if item.attrib.get("semantic") == "VERTEX"), None)
            if vertex_input is None:
                continue

            vertices_id = vertex_input.attrib["source"].lstrip("#")
            position_source_id = vertices_sources.get(vertices_id)
            if position_source_id is None:
                raise ValueError(f"DAE triangles reference missing vertices source: {vertices_id}")

            position_source = sources[position_source_id]
            local_points, _stride = _parse_float_array(position_source)
            vertex_offset = int(vertex_input.attrib.get("offset", "0"))
            input_stride = max(int(item.attrib.get("offset", "0")) for item in inputs) + 1
            indices_text = _dae_child(triangles, "p")
            if indices_text is None or not indices_text.text:
                continue

            raw_indices = [int(value) for value in indices_text.text.split()]
            point_offset = len(points)
            points.extend(local_points)
            for triangle_index in range(count):
                base = triangle_index * 3 * input_stride
                face_vertex_counts.append(3)
                for corner in range(3):
                    raw_index = raw_indices[base + corner * input_stride + vertex_offset]
                    face_vertex_indices.append(point_offset + raw_index)

    if not face_vertex_counts:
        raise ValueError(f"No triangle mesh data found in DAE: {path}")
    return points, face_vertex_counts, face_vertex_indices


def _bounds_center(points: list[tuple[float, float, float]]) -> list[float]:
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    zs = [point[2] for point in points]
    return [
        (min(xs) + max(xs)) / 2.0,
        (min(ys) + max(ys)) / 2.0,
        (min(zs) + max(zs)) / 2.0,
    ]


def _recenter_points(
    points: list[tuple[float, float, float]],
    center: list[float],
) -> list[tuple[float, float, float]]:
    return [(point[0] - center[0], point[1] - center[1], point[2] - center[2]) for point in points]


D435_BODY_VISUAL_SOURCE = "d435_body_visual"
D435_COLOR_TO_DEPTH_SOURCE = "d435_color_to_depth_optical"
D435_MESH_TO_CAMERA_LINK_TRANSLATION = [0.0149, -0.0175, 0.0]
D435_MESH_TO_CAMERA_LINK_RPY_DEG = [90.0, 0.0, 90.0]
D435_COLOR_FROM_CAMERA_LINK_TRANSLATION = [0.0, 0.015, 0.0]
D435_OPTICAL_RPY_DEG = [-90.0, 0.0, -90.0]
D435_DEPTH_FROM_COLOR_OPTICAL_TRANSLATION = [0.015, 0.0, 0.0]


def _compute_d435_color_optical_from_body_visual(wrist_cfg: dict[str, Any]) -> dict[str, list[float]]:
    body_cfg = wrist_cfg.get("body", {})
    asset_mesh = body_cfg.get("asset_mesh")
    if not asset_mesh:
        raise ValueError("wrist_camera.body.asset_mesh is required for color_optical_transform.source=d435_body_visual")

    asset_scale = float(body_cfg.get("asset_scale", 1.0))
    if abs(asset_scale - 1.0) > 1e-9:
        raise ValueError("color_optical_transform.source=d435_body_visual currently expects wrist_camera.body.asset_scale=1.0")

    asset_path = repo_path(asset_mesh)
    if not asset_path.exists():
        raise FileNotFoundError(f"D435 body asset does not exist: {asset_path}")

    mesh_center = [0.0, 0.0, 0.0]
    if body_cfg.get("asset_origin", "as_authored") == "center":
        points, _counts, _indices = _read_dae(asset_path)
        mesh_center = _bounds_center(points)

    mount_transform = _normalise_transform(wrist_cfg.get("mount_link_transform"), "mount_link_transform")
    body_transform = _normalise_transform(body_cfg, "body")

    t_link_mount = _transform_from_parts(mount_transform["translation"], mount_transform["rotation_rpy_deg"])
    t_mount_body = _transform_from_parts(body_transform["translation"], body_transform["rotation_rpy_deg"])
    t_link_body = _compose_transform(t_link_mount, t_mount_body)

    t_camera_link_mesh = _transform_from_parts(
        D435_MESH_TO_CAMERA_LINK_TRANSLATION,
        D435_MESH_TO_CAMERA_LINK_RPY_DEG,
    )
    t_mesh_body = _transform_from_parts(mesh_center, [0.0, 0.0, 0.0])
    t_camera_link_body = _compose_transform(t_camera_link_mesh, t_mesh_body)
    t_body_camera_link = _inverse_transform(t_camera_link_body)

    t_camera_link_color = _transform_from_parts(D435_COLOR_FROM_CAMERA_LINK_TRANSLATION, [0.0, 0.0, 0.0])
    t_color_optical = _transform_from_parts([0.0, 0.0, 0.0], D435_OPTICAL_RPY_DEG)

    return _transform_to_config(
        _compose_transform(
            _compose_transform(
                _compose_transform(t_link_body, t_body_camera_link),
                t_camera_link_color,
            ),
            t_color_optical,
        )
    )


def _resolve_color_optical_transform(
    wrist_cfg: dict[str, Any],
    extrinsics: dict[str, Any] | None,
) -> dict[str, list[float]]:
    fallback = wrist_cfg.get("color_optical_transform", {})
    if extrinsics:
        return _extract_transform_from_yaml(extrinsics, fallback)
    if isinstance(fallback, dict) and fallback.get("source") == D435_BODY_VISUAL_SOURCE:
        return _compute_d435_color_optical_from_body_visual(wrist_cfg)
    return _normalise_transform(fallback, "color_optical_transform")


def _resolve_depth_from_color_transform(wrist_cfg: dict[str, Any]) -> dict[str, list[float]]:
    depth_cfg = wrist_cfg.get("depth_from_color_transform", {})
    if isinstance(depth_cfg, dict) and depth_cfg.get("source") == D435_COLOR_TO_DEPTH_SOURCE:
        return {
            "translation": D435_DEPTH_FROM_COLOR_OPTICAL_TRANSLATION.copy(),
            "rotation_rpy_deg": [0.0, 0.0, 0.0],
        }
    return _normalise_transform(depth_cfg, "depth_from_color_transform")


def _set_xform_ops(prim, translate, rotate_rpy_deg, scale, gf, usd_geom) -> None:
    xformable = usd_geom.Xformable(prim)
    xformable.ClearXformOpOrder()
    if translate is not None:
        values = _as_float_list(translate, 3, f"{prim.GetPath()}.translation")
        xformable.AddTranslateOp().Set(gf.Vec3d(values[0], values[1], values[2]))
    if rotate_rpy_deg is not None:
        values = _as_float_list(rotate_rpy_deg, 3, f"{prim.GetPath()}.rotation_rpy_deg")
        xformable.AddRotateXYZOp().Set(gf.Vec3f(values[0], values[1], values[2]))
    if scale is not None:
        if isinstance(scale, (float, int)):
            values = [float(scale), float(scale), float(scale)]
        else:
            values = _as_float_list(scale, 3, f"{prim.GetPath()}.scale")
        xformable.AddScaleOp().Set(gf.Vec3f(values[0], values[1], values[2]))


def _set_display_color(prim, color, gf, usd_geom) -> None:
    values = _as_float_list(color, 3, f"{prim.GetPath()}.displayColor")
    usd_geom.Gprim(prim).CreateDisplayColorAttr([gf.Vec3f(values[0], values[1], values[2])])


def _find_link_prim(stage, robot_prim_path: str, link_name: str):
    robot_prim = stage.GetPrimAtPath(robot_prim_path)
    if not robot_prim:
        raise RuntimeError(f"Robot prim does not exist in scene: {robot_prim_path}")

    from pxr import Usd

    matches = [prim for prim in Usd.PrimRange(robot_prim) if prim.GetName() == link_name]
    if not matches:
        raise RuntimeError(f"Could not find link prim named {link_name!r} under {robot_prim_path}")
    if len(matches) > 1:
        paths = ", ".join(str(prim.GetPath()) for prim in matches)
        raise RuntimeError(f"Found multiple {link_name!r} prims under {robot_prim_path}: {paths}")
    return matches[0]


def _define_mount_mesh(stage, mount_path, wrist_cfg: dict[str, Any], gf, usd_geom) -> None:
    stl_path = repo_path(wrist_cfg["mount_mesh"])
    if not stl_path.exists():
        raise FileNotFoundError(f"D435 mount STL does not exist: {stl_path}")

    points, counts, indices, normals = _read_stl(stl_path)
    mesh = usd_geom.Mesh.Define(stage, mount_path.AppendChild("mount_visual"))
    mesh.CreatePointsAttr([gf.Vec3f(*point) for point in points])
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateNormalsAttr([gf.Vec3f(*normal) for normal in normals])
    mesh.SetNormalsInterpolation(usd_geom.Tokens.faceVarying)
    mesh.CreateSubdivisionSchemeAttr(usd_geom.Tokens.none)
    mesh.CreateDoubleSidedAttr(True)
    mesh.GetPrim().SetCustomDataByKey("source_stl", str(stl_path))

    transform = _normalise_transform(wrist_cfg.get("mount_mesh_transform"), "mount_mesh_transform")
    _set_xform_ops(
        mesh.GetPrim(),
        transform["translation"],
        transform["rotation_rpy_deg"],
        float(wrist_cfg.get("mount_mesh_scale", 0.001)),
        gf,
        usd_geom,
    )
    _set_display_color(mesh.GetPrim(), wrist_cfg.get("mount_mesh_color", [0.16, 0.16, 0.16]), gf, usd_geom)
    print(f"Authored mount mesh from {stl_path} with {len(counts)} triangles")


def _remove_camera_body_prims(stage, mount_path, body_prim_name: str) -> None:
    mount_prim = stage.GetPrimAtPath(mount_path)
    if mount_prim:
        for child in list(mount_prim.GetChildren()):
            name = child.GetName()
            if name == body_prim_name or name.startswith("x5_d435_body_proxy"):
                stage.RemovePrim(child.GetPath())


def _define_body_asset(stage, mount_path, wrist_cfg: dict[str, Any], gf, usd_geom) -> None:
    body_cfg = wrist_cfg.get("body", {})
    prim_name = body_cfg.get("prim_name", "x5_d435_body")
    asset_mesh = body_cfg.get("asset_mesh")
    if not asset_mesh:
        raise ValueError("wrist_camera.body.asset_mesh is required for the D435 body visual")

    _remove_camera_body_prims(stage, mount_path, prim_name)

    asset_path = repo_path(asset_mesh)
    if not asset_path.exists():
        raise FileNotFoundError(f"D435 body asset does not exist: {asset_path}")

    asset_scale = float(body_cfg.get("asset_scale", 1.0))
    asset_origin = body_cfg.get("asset_origin", "as_authored")
    asset_prim = usd_geom.Xform.Define(stage, mount_path.AppendChild(prim_name)).GetPrim()
    _set_xform_ops(
        asset_prim,
        body_cfg.get("translation", [0.0, 0.0, 0.0]),
        body_cfg.get("rotation_rpy_deg", [0.0, 0.0, 0.0]),
        asset_scale,
        gf,
        usd_geom,
    )

    suffix = asset_path.suffix.lower()
    if suffix in {".usd", ".usda", ".usdc"}:
        asset_prim.GetReferences().AddReference(str(asset_path))
    elif suffix == ".stl":
        points, counts, indices, normals = _read_stl(asset_path)
        if asset_origin == "center":
            points = _recenter_points(points, _bounds_center(points))
        mesh = usd_geom.Mesh.Define(stage, asset_prim.GetPath().AppendChild("visual"))
        mesh.CreatePointsAttr([gf.Vec3f(*point) for point in points])
        mesh.CreateFaceVertexCountsAttr(counts)
        mesh.CreateFaceVertexIndicesAttr(indices)
        mesh.CreateNormalsAttr([gf.Vec3f(*normal) for normal in normals])
        mesh.SetNormalsInterpolation(usd_geom.Tokens.faceVarying)
        mesh.CreateSubdivisionSchemeAttr(usd_geom.Tokens.none)
        mesh.CreateDoubleSidedAttr(True)
        mesh.GetPrim().SetCustomDataByKey("source_stl", str(asset_path))
        _set_xform_ops(mesh.GetPrim(), [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], None, gf, usd_geom)
        _set_display_color(mesh.GetPrim(), body_cfg.get("color", [0.55, 0.56, 0.54]), gf, usd_geom)
    elif suffix == ".dae":
        points, counts, indices = _read_dae(asset_path)
        if asset_origin == "center":
            points = _recenter_points(points, _bounds_center(points))
        mesh = usd_geom.Mesh.Define(stage, asset_prim.GetPath().AppendChild("visual"))
        mesh.CreatePointsAttr([gf.Vec3f(*point) for point in points])
        mesh.CreateFaceVertexCountsAttr(counts)
        mesh.CreateFaceVertexIndicesAttr(indices)
        mesh.CreateSubdivisionSchemeAttr(usd_geom.Tokens.none)
        mesh.CreateDoubleSidedAttr(True)
        mesh.GetPrim().SetCustomDataByKey("source_dae", str(asset_path))
        _set_xform_ops(mesh.GetPrim(), [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], None, gf, usd_geom)
        _set_display_color(mesh.GetPrim(), body_cfg.get("color", [0.55, 0.56, 0.54]), gf, usd_geom)
        print(f"DAE mesh triangles: {len(counts)}")
    else:
        raise ValueError(f"Unsupported D435 body asset type: {asset_path}")

    print(f"Authored D435 body asset from {asset_path}")


def _define_camera(stage, color_frame_path, wrist_cfg: dict[str, Any], projection: dict[str, Any], gf, usd_geom):
    camera_cfg = wrist_cfg.get("camera", {})
    camera = usd_geom.Camera.Define(stage, color_frame_path.AppendChild(camera_cfg.get("prim_name", "x5_d435_rgbd_camera")))
    camera.CreateFocalLengthAttr(float(projection["focal_length_mm"]))
    camera.CreateHorizontalApertureAttr(float(projection["horizontal_aperture_mm"]))
    camera.CreateVerticalApertureAttr(float(projection["vertical_aperture_mm"]))
    clipping = projection["clipping_range"]
    camera.CreateClippingRangeAttr(gf.Vec2f(float(clipping[0]), float(clipping[1])))
    camera.CreateFocusDistanceAttr(float(projection["focus_distance"]))
    resolution = projection["resolution"]
    camera.GetPrim().SetCustomDataByKey("resolution", f"{resolution[0]}x{resolution[1]}")
    camera.GetPrim().SetCustomDataByKey("frame_convention", "USD camera child of ROS optical frame; rotateXYZ=[180, 0, 0]")

    # USD cameras look down local -Z with +Y up. The parent frame is ROS optical
    # (+Z forward, +X right, +Y down), so rotate the camera child 180 deg about X.
    _set_xform_ops(camera.GetPrim(), [0.0, 0.0, 0.0], [180.0, 0.0, 0.0], None, gf, usd_geom)
    return camera.GetPrim()


def main() -> int:
    args = parse_args()
    config = load_config(args.config)
    wrist_cfg = config.get("wrist_camera", {})
    if not wrist_cfg.get("enabled", False):
        print("wrist_camera.enabled is false; nothing to do")
        return 0

    scene_path = repo_path(args.scene_usd or config["scene"]["usd"])
    if not scene_path.exists():
        raise FileNotFoundError(f"Scene USD does not exist: {scene_path}. Run create_x5_worktable_scene.py first.")

    extrinsics_path, extrinsics = _optional_yaml(
        args.extrinsics_yaml or wrist_cfg.get("extrinsics_yaml"),
        args.require_calibration,
        "D435 extrinsics YAML",
    )
    intrinsics_path, intrinsics = _optional_yaml(
        args.intrinsics_yaml or wrist_cfg.get("intrinsics_yaml"),
        args.require_calibration,
        "D435 intrinsics YAML",
    )
    color_transform = _resolve_color_optical_transform(wrist_cfg, extrinsics)
    depth_transform = _resolve_depth_from_color_transform(wrist_cfg)
    mount_transform = _normalise_transform(wrist_cfg.get("mount_link_transform"), "mount_link_transform")
    projection = _camera_projection(wrist_cfg.get("camera", {}), intrinsics)

    _ensure_pxr_runtime()
    from pxr import Gf, Usd, UsdGeom

    stage = Usd.Stage.Open(str(scene_path))
    if stage is None:
        raise RuntimeError(f"Failed to open USD stage: {scene_path}")

    link_prim = _find_link_prim(stage, config["robot"]["prim_path"], wrist_cfg.get("parent_link", "link6"))
    link_path = link_prim.GetPath()
    mount_path = link_path.AppendChild(wrist_cfg.get("mount_link", "x5_d435_mount_link"))
    mount_prim = UsdGeom.Xform.Define(stage, mount_path).GetPrim()
    _set_xform_ops(mount_prim, mount_transform["translation"], mount_transform["rotation_rpy_deg"], None, Gf, UsdGeom)
    mount_prim.SetCustomDataByKey("frame_role", "D435 mechanical mount frame")

    _define_mount_mesh(stage, mount_path, wrist_cfg, Gf, UsdGeom)
    _define_body_asset(stage, mount_path, wrist_cfg, Gf, UsdGeom)

    color_frame_path = link_path.AppendChild(wrist_cfg.get("color_frame", "x5_d435_color_optical_frame"))
    color_frame = UsdGeom.Xform.Define(stage, color_frame_path).GetPrim()
    _set_xform_ops(
        color_frame,
        color_transform["translation"],
        color_transform["rotation_rpy_deg"],
        None,
        Gf,
        UsdGeom,
    )
    color_frame.SetCustomDataByKey("frame_role", "ROS color optical frame")
    if not extrinsics and wrist_cfg.get("color_optical_transform", {}).get("source") == D435_BODY_VISUAL_SOURCE:
        color_frame.SetCustomDataByKey("transform_source", D435_BODY_VISUAL_SOURCE)
        print(
            "Computed D435 color optical frame from body visual: "
            f"translation={color_transform['translation']} rotation_rpy_deg={color_transform['rotation_rpy_deg']}"
        )
    if extrinsics_path is not None:
        color_frame.SetCustomDataByKey("extrinsics_yaml", str(extrinsics_path))

    depth_frame = UsdGeom.Xform.Define(
        stage,
        color_frame_path.AppendChild(wrist_cfg.get("depth_frame", "x5_d435_depth_optical_frame")),
    ).GetPrim()
    _set_xform_ops(
        depth_frame,
        depth_transform["translation"],
        depth_transform["rotation_rpy_deg"],
        None,
        Gf,
        UsdGeom,
    )
    depth_frame.SetCustomDataByKey("frame_role", "ROS depth optical frame placeholder")

    camera_prim = _define_camera(stage, color_frame_path, wrist_cfg, projection, Gf, UsdGeom)
    if intrinsics_path is not None:
        camera_prim.SetCustomDataByKey("intrinsics_yaml", str(intrinsics_path))

    if not stage.GetRootLayer().Save():
        raise RuntimeError(f"Failed to save USD stage: {scene_path}")

    print(f"Patched D435 wrist camera under {link_path}")
    print(f"Color optical frame: {color_frame_path}")
    print(f"Scene USD: {scene_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

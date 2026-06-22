#!/usr/bin/env python3
import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Iterable, Optional


REPO_ROOT = Path(__file__).resolve().parents[2]
SDK_ROOT = REPO_ROOT / "ARX_X5" / "py" / "arx_x5_python"
DEFAULT_LOG_DIR = REPO_ROOT / "data" / "bringup_logs"


def add_sdk_to_path() -> None:
    sdk_path = str(SDK_ROOT)
    if sdk_path not in sys.path:
        sys.path.insert(0, sdk_path)


def create_arm(can_port: str, arm_type: int):
    add_sdk_to_path()
    try:
        from bimanual import SingleArm
    except Exception as exc:
        raise SystemExit(
            "Failed to import SDK. Run from a prepared terminal:\n"
            "  cd /home/yanziwei/swy/arx_twin/ARX_X5/py/arx_x5_python\n"
            "  source /opt/ros/humble/setup.bash\n"
            "  source ./setup.sh\n"
            "Then launch the script with /usr/bin/python3.10."
        ) from exc

    return SingleArm({"can_port": can_port, "type": arm_type})


def add_common_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--can", default="can1", help="CAN interface, default: can1")
    parser.add_argument("--type", type=int, default=0, help="X5 SDK type, default: 0 for X5-2023")
    parser.add_argument("--log-dir", default=str(DEFAULT_LOG_DIR), help="Directory for jsonl logs")
    parser.add_argument("--no-log", action="store_true", help="Do not write a jsonl log")


def make_log_file(log_dir: str, prefix: str, disabled: bool) -> Optional[Path]:
    if disabled:
        return None
    path = Path(log_dir).expanduser()
    path.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    return path / f"{stamp}_{prefix}.jsonl"


def append_jsonl(path: Optional[Path], payload: dict[str, Any]) -> None:
    if path is None:
        return
    with path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(payload, ensure_ascii=False) + "\n")


def as_float_list(value: Any) -> list[float]:
    if hasattr(value, "tolist"):
        value = value.tolist()
    if isinstance(value, (int, float)):
        return [float(value)]
    if isinstance(value, Iterable):
        return [float(x) for x in value]
    raise TypeError(f"Cannot convert to float list: {type(value)!r}")


def finite_or_raise(name: str, value: Any) -> list[float]:
    values = as_float_list(value)
    bad = [x for x in values if not math.isfinite(x)]
    if bad:
        raise RuntimeError(f"{name} contains non-finite values: {bad}")
    return values


def fmt(values: Any, digits: int = 4) -> str:
    vals = as_float_list(values)
    return "[" + ", ".join(f"{x:.{digits}f}" for x in vals) + "]"


def require_run_confirmation(action: str, assume_yes: bool) -> None:
    if assume_yes:
        return
    print()
    print(f"About to execute: {action}")
    print("Confirm workspace is clear and your hand is away from the arm.")
    answer = input("Type RUN to continue, anything else to abort: ").strip()
    if answer != "RUN":
        raise SystemExit("Aborted before sending any command.")

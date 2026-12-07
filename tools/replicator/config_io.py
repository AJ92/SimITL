"""Read and write Pr0Drone quad/component JSON configs cleanly.

Creates new '<base>-<suffix>.json' component & quad configs with updated
internal `name`, `fileName`, and cross-references so Pr0Drone resolves them
without overwriting built-in presets. Reruns cleanly overwrite the same
'-<suffix>' files.
"""

from __future__ import annotations

import copy
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict


@dataclass
class QuadConfigBundle:
    config_root: Path
    quad_path: Path
    motor_path: Path
    prop_path: Path
    battery_path: Path
    quad: Dict[str, Any]
    motor: Dict[str, Any]
    prop: Dict[str, Any]
    battery: Dict[str, Any]


def _find_by_name(directory: Path, target_name: str) -> Path:
    for p in directory.glob("*.json"):
        try:
            obj = json.loads(p.read_text(encoding="utf-8"))
            if obj.get("name") == target_name:
                return p
        except Exception:
            continue
    raise FileNotFoundError(f'Component named "{target_name}" not found in {directory}')


def load_quad_bundle(quad_json_path: str | Path) -> QuadConfigBundle:
    quad_path = Path(quad_json_path).resolve()
    config_root = quad_path.parent.parent
    quad = json.loads(quad_path.read_text(encoding="utf-8"))

    motor_path = _find_by_name(config_root / "motor", quad["motor"])
    prop_path = _find_by_name(config_root / "propeller", quad["propeller"])
    battery_path = _find_by_name(config_root / "battery", quad["battery"])

    return QuadConfigBundle(
        config_root=config_root,
        quad_path=quad_path,
        motor_path=motor_path,
        prop_path=prop_path,
        battery_path=battery_path,
        quad=quad,
        motor=json.loads(motor_path.read_text(encoding="utf-8")),
        prop=json.loads(prop_path.read_text(encoding="utf-8")),
        battery=json.loads(battery_path.read_text(encoding="utf-8")),
    )


def _suffixed_slug(stem: str, suffix: str) -> str:
    tag = f"-{suffix}"
    return stem if stem.endswith(tag) else f"{stem}{tag}"


def _suffixed_name(name: str, suffix: str) -> str:
    tag = f" ({suffix})"
    return name if name.endswith(tag) else f"{name}{tag}"


def write_measured_bundle(
    bundle: QuadConfigBundle,
    motor_updates: Dict[str, Any],
    prop_updates: Dict[str, Any],
    battery_updates: Dict[str, Any],
    suffix: str = "measured",
) -> QuadConfigBundle:
    """Write new/overwritten '-<suffix>' component & quad JSONs into config_root."""
    motor_new = copy.deepcopy(bundle.motor)
    prop_new = copy.deepcopy(bundle.prop)
    battery_new = copy.deepcopy(bundle.battery)
    quad_new = copy.deepcopy(bundle.quad)

    motor_new.update(motor_updates)
    prop_new.update(prop_updates)
    battery_new.update(battery_updates)

    motor_slug = _suffixed_slug(bundle.motor_path.stem, suffix)
    prop_slug = _suffixed_slug(bundle.prop_path.stem, suffix)
    bat_slug = _suffixed_slug(bundle.battery_path.stem, suffix)
    quad_slug = _suffixed_slug(bundle.quad_path.stem, suffix)

    motor_new["name"] = _suffixed_name(bundle.motor["name"], suffix)
    motor_new["fileName"] = motor_slug
    motor_new["buildIn"] = False

    prop_new["name"] = _suffixed_name(bundle.prop["name"], suffix)
    prop_new["fileName"] = prop_slug
    prop_new["buildIn"] = False

    battery_new["name"] = _suffixed_name(bundle.battery["name"], suffix)
    battery_new["fileName"] = bat_slug
    battery_new["buildIn"] = False

    quad_new["name"] = _suffixed_name(bundle.quad["name"], suffix)
    quad_new["fileName"] = quad_slug
    quad_new["buildIn"] = False
    quad_new["motor"] = motor_new["name"]
    quad_new["propeller"] = prop_new["name"]
    quad_new["battery"] = battery_new["name"]

    out_motor = bundle.config_root / "motor" / f"{motor_slug}.json"
    out_prop = bundle.config_root / "propeller" / f"{prop_slug}.json"
    out_bat = bundle.config_root / "battery" / f"{bat_slug}.json"
    out_quad = bundle.config_root / "quad" / f"{quad_slug}.json"

    for path, payload in (
        (out_motor, motor_new),
        (out_prop, prop_new),
        (out_bat, battery_new),
        (out_quad, quad_new),
    ):
        path.write_text(json.dumps(payload, indent=4) + "\n", encoding="utf-8")

    return QuadConfigBundle(
        config_root=bundle.config_root,
        quad_path=out_quad,
        motor_path=out_motor,
        prop_path=out_prop,
        battery_path=out_bat,
        quad=quad_new,
        motor=motor_new,
        prop=prop_new,
        battery=battery_new,
    )

"""Load the TRON2 right-arm dynamics and PD gains from assets/training/tron2_arm_dynamics.json.

PD gains (kp, kd) match the physical robot DACH_TRON2A config.yaml; armature,
viscous_damping and friction come from upstream limxdynamics/tron2-robot-description
DACH_TRON2A/xml/robot.xml.

Usage:
    python3 scripts/tron2_arm_profile.py              # table of the 7 right-arm joints
    python3 scripts/tron2_arm_profile.py --isaaclab   # per-field dicts for ImplicitActuatorCfg

Library use:
    from tron2_arm_profile import load_arm_profile
    joints = load_arm_profile()
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

ARM_DYNAMICS_PATH = Path(__file__).resolve().parents[1] / "assets/training/tron2_arm_dynamics.json"
FIELDS = ("kp", "kd", "armature", "friction", "viscous_damping", "effort_limit", "velocity_limit")
ISAACLAB_FIELDS = {
    "kp": "stiffness",
    "kd": "damping",
    "armature": "armature",
    "friction": "friction",
    "viscous_damping": "viscous_friction",
    "effort_limit": "effort_limit_sim",
    "velocity_limit": "velocity_limit_sim",
}


def load_arm_dynamics(path: Path = ARM_DYNAMICS_PATH) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def load_arm_profile(path: Path = ARM_DYNAMICS_PATH) -> dict[str, dict[str, float]]:
    """Return {joint_name: {field: value}} for the 7 TRON2 right-arm joints."""
    return {joint: dict(values) for joint, values in load_arm_dynamics(path)["parameters"]["joints"].items()}


def isaaclab_arm_actuator_kwargs(path: Path = ARM_DYNAMICS_PATH) -> dict:
    """Per-joint dicts keyed by Isaac Lab actuator config field names."""
    joints = load_arm_profile(path)
    return {
        cfg_field: {joint: values[field] for joint, values in joints.items()}
        for field, cfg_field in ISAACLAB_FIELDS.items()
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--isaaclab", action="store_true", help="print Isaac Lab actuator field dicts as JSON")
    args = parser.parse_args(argv)
    if args.isaaclab:
        print(json.dumps(isaaclab_arm_actuator_kwargs(), indent=2))
        return 0
    joints = load_arm_profile()
    print(f"{'joint':<24}" + "".join(f"{field:>16}" for field in FIELDS))
    for joint, values in joints.items():
        print(f"{joint:<24}" + "".join(f"{values[field]:>16.6g}" for field in FIELDS))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

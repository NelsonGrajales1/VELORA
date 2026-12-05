"""Combina las medidas del robot con los parámetros de simulación."""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ROBOT_CFG = ROOT / "configs" / "robot.yaml"
DEFAULT_ENV_CFG = ROOT / "configs" / "env.yaml"
DESIGN_CFG = ROOT.parent / "robot.yaml"


def load_yaml(path) -> dict:
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def load_robot_config(path=DEFAULT_ROBOT_CFG) -> dict:
    config = load_yaml(path)
    design = load_yaml(DESIGN_CFG)["robot"]
    chassis = design["chassis"]
    wheels = design["locomotion"]["wheels_configuration"]
    scan = design["structure"]["lidar_mount"]
    length = chassis["dimensions_mm"]["length"] / 1000
    width = chassis["dimensions_mm"]["width"] / 1000
    wheel_diameter = wheels["diameter_mm"] / 1000
    wheelbase = wheels["wheelbase_mm"] / 1000
    clearance = sum(chassis["ground_clearance_mm"].values()) / 2000
    height = (
        chassis["lower_platform_thickness_mm"]
        + chassis["upper_platform_thickness_mm"]
        + sum(chassis["platform_separation_mm"].values()) / 2
    ) / 1000
    config["robot"].update(
        length=length,
        width=width,
        clearance=clearance,
        body_height=height,
        wheel_radius=wheel_diameter / 2,
        wheel_width=wheels["width_mm"] / 1000,
        wheelbase=wheelbase,
        outer_length=max(length, wheelbase + wheel_diameter),
        outer_width=width + 2 * wheels["lateral_protrusion_mm"] / 1000,
    )
    config["lidar"].update(
        height=scan["scan_plane_height_mm"] / 1000,
        min_range=scan["range_m"]["min"],
    )
    config["control"]["dt"] = 1 / design["control"]["frequency_hz"]
    return config

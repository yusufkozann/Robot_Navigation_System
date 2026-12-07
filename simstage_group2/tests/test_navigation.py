"""Unit and configuration validation tests for simstage_group2."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_ROOT.parent
sys.path.insert(0, str(PKG_ROOT / "src"))

from simstage_group2.navigation_core import (  # noqa: E402
    NavigationConfig,
    ReactiveController,
    min_valid_range,
)


def test_min_valid_range_filters_nan_inf_and_noise():
    assert math.isclose(min_valid_range([float("nan"), float("inf"), 0.01, 2.4, 1.3]), 1.3)
    assert math.isclose(min_valid_range([float("nan"), float("inf")], range_max=5.6), 5.6)
    assert min_valid_range(None) == 0.0


def test_reactive_controller_stops_until_all_scans_received():
    ctrl = ReactiveController()
    cmd = ctrl.compute_command([3.0], None, [3.0])
    assert cmd.linear_x == 0.0 and cmd.angular_z == 0.0


def test_reactive_controller_behavior_across_sectors():
    cfg = NavigationConfig(front_threshold_m=0.9, side_threshold_m=1.2)
    ctrl = ReactiveController(cfg)

    # Clear path -> cruise forward
    cmd = ctrl.compute_command([3.0], [3.0], [3.0])
    assert cmd.linear_x == cfg.forward_speed_mps and cmd.angular_z == 0.0

    # Front blocked, left more open -> rotate CCW (+angular_z)
    cmd = ctrl.compute_command([0.4], [2.5], [0.8])
    assert cmd.linear_x == 0.0 and cmd.angular_z > 0.0

    # Front blocked, right more open -> rotate CW (-angular_z)
    cmd = ctrl.compute_command([0.4], [0.8], [2.5])
    assert cmd.linear_x == 0.0 and cmd.angular_z < 0.0

    # Obstacle on right -> steer left (+angular_z)
    cmd = ctrl.compute_command([3.0], [3.0], [0.7])
    assert cmd.linear_x > 0.0 and cmd.angular_z > 0.0

    # Obstacle on left -> steer right (-angular_z)
    cmd = ctrl.compute_command([3.0], [0.7], [3.0])
    assert cmd.linear_x > 0.0 and cmd.angular_z < 0.0

    # Narrow corridor -> cautious forward movement
    cmd = ctrl.compute_command([3.0], [0.8], [0.8])
    assert cmd.linear_x == cfg.caution_speed_mps and math.isclose(cmd.angular_z, 0.0, abs_tol=1e-6)


def test_launch_files_and_yaml_configs_are_valid_and_portable():
    assert not (REPO_ROOT / "robotic_mapping.zip").exists()

    for launch_file in (PKG_ROOT / "launch").glob("*.launch"):
        tree = ET.parse(launch_file)
        text = launch_file.read_text(encoding="utf-8")
        assert "/home/" not in text, f"Hardcoded local path found in {launch_file.name}"

        if launch_file.name == "amcl.launch":
            beams_param = tree.find(".//param[@name='laser_max_beams']")
            assert beams_param is not None
            assert int(beams_param.attrib["value"]) > 10

    map_yaml = yaml.safe_load((PKG_ROOT / "maps" / "example.yaml").read_text(encoding="utf-8"))
    assert map_yaml["image"] == "example.pgm"
    assert (PKG_ROOT / "maps" / "example.pgm").is_file()

    mb_yaml = yaml.safe_load((PKG_ROOT / "params" / "move_base_params.yaml").read_text(encoding="utf-8"))
    assert "global_costmap" in mb_yaml and "local_costmap" in mb_yaml

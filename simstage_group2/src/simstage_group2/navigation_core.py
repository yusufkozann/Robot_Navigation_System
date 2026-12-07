"""ROS-independent reactive obstacle-avoidance controller for 3-sector LaserScan robots."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Optional


@dataclass(frozen=True)
class NavigationConfig:
    front_threshold_m: float = 0.90
    side_threshold_m: float = 1.20
    forward_speed_mps: float = 0.80
    caution_speed_mps: float = 0.45
    turn_speed_radps: float = 0.65
    max_sensor_range_m: float = 5.60


@dataclass(frozen=True)
class VelocityCommand:
    linear_x: float
    angular_z: float


def min_valid_range(
    ranges: Optional[Iterable[float]],
    range_min: float = 0.05,
    range_max: float = 5.60,
) -> float:
    """Return the minimum finite LaserScan distance within [range_min, range_max].

    Returns ``range_max`` when no valid obstacle return is present (clear sector),
    and ``0.0`` when ``ranges`` is None (fail-safe until sensor data arrives).
    """
    if ranges is None:
        return 0.0

    valid = [
        float(r)
        for r in ranges
        if math.isfinite(r) and range_min <= r <= range_max
    ]
    if not valid:
        return range_max
    return min(valid)


class ReactiveController:
    """Symmetric 3-laser (front, left, right) reactive obstacle-avoidance controller."""

    def __init__(self, config: NavigationConfig | None = None) -> None:
        self.config = config or NavigationConfig()

    def compute_command(
        self,
        front_ranges: Optional[Iterable[float]],
        left_ranges: Optional[Iterable[float]],
        right_ranges: Optional[Iterable[float]],
    ) -> VelocityCommand:
        """Compute linear and angular velocity commands from front, left, and right scans."""
        if front_ranges is None or left_ranges is None or right_ranges is None:
            return VelocityCommand(linear_x=0.0, angular_z=0.0)

        cfg = self.config
        front = min_valid_range(front_ranges, range_max=cfg.max_sensor_range_m)
        left = min_valid_range(left_ranges, range_max=cfg.max_sensor_range_m)
        right = min_valid_range(right_ranges, range_max=cfg.max_sensor_range_m)

        # 1. Front obstacle: stop and rotate toward the more open side (positive angular_z = CCW/left)
        if front < cfg.front_threshold_m:
            turn_dir = cfg.turn_speed_radps if left >= right else -cfg.turn_speed_radps
            return VelocityCommand(linear_x=0.0, angular_z=turn_dir)

        left_close = left < cfg.side_threshold_m
        right_close = right < cfg.side_threshold_m

        # 2. Narrow corridor (both sides close, front clear): proceed cautiously centered
        if left_close and right_close:
            centering_bias = (left - right) * 0.4
            clamped_ang = max(-cfg.turn_speed_radps, min(cfg.turn_speed_radps, centering_bias))
            return VelocityCommand(linear_x=cfg.caution_speed_mps, angular_z=clamped_ang)

        # 3. Obstacle close on right: steer gently left (+angular_z)
        if right_close:
            return VelocityCommand(linear_x=cfg.caution_speed_mps, angular_z=cfg.turn_speed_radps * 0.7)

        # 4. Obstacle close on left: steer gently right (-angular_z)
        if left_close:
            return VelocityCommand(linear_x=cfg.caution_speed_mps, angular_z=-cfg.turn_speed_radps * 0.7)

        # 5. All sectors clear: cruise forward
        return VelocityCommand(linear_x=cfg.forward_speed_mps, angular_z=0.0)

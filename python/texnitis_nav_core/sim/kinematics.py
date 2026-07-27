"""Robot kinematics for the simulator."""

from __future__ import annotations

import math
from typing import Tuple

def step_unicycle(pose: Tuple[float, float, float],
                  twist: Tuple[float, float, float],
                  dt: float) -> Tuple[float, float, float]:
    """Differential-drive forward integration. `vy` is ignored."""
    x, y, yaw = pose
    vx, _, wz = twist
    nx = x + vx * math.cos(yaw) * dt
    ny = y + vx * math.sin(yaw) * dt
    nyaw = (yaw + wz * dt + math.pi) % (2.0 * math.pi) - math.pi
    return nx, ny, nyaw


def step_holonomic(pose: Tuple[float, float, float],
                   twist: Tuple[float, float, float],
                   dt: float) -> Tuple[float, float, float]:
    """Mecanum / holonomic forward integration in the body frame."""
    x, y, yaw = pose
    vx, vy, wz = twist
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    nx = x + (vx * cos_y - vy * sin_y) * dt
    ny = y + (vx * sin_y + vy * cos_y) * dt
    nyaw = (yaw + wz * dt + math.pi) % (2.0 * math.pi) - math.pi
    return nx, ny, nyaw


__all__ = [
    "step_unicycle",
    "step_holonomic",
]

"""Shared MPC validation and explicit safety-result types."""

from dataclasses import dataclass
from enum import Enum

import numpy as np


class SafetyRequest(str, Enum):
    NONE = "none"
    STOP = "stop"


@dataclass(frozen=True)
class MPCConfig:
    wheelbase: float
    max_steer: float
    max_steer_rate: float
    dt: float = 0.02
    horizon: int = 25
    q_position: float = 12.0
    q_heading: float = 4.0
    r_steer: float = 0.2
    r_rate: float = 1.0
    terminal_scale: float = 3.0
    solver_time_limit: float = 0.008
    deadline: float = 0.015
    max_iter: int = 400
    max_tracking_error: float = 1.0
    max_heading_error: float = 0.7

    def __post_init__(self):
        for name, value in vars(self).items():
            if name in getattr(self, 'ZERO_ALLOWED', ()):
                continue
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"MPC {name} must be finite and positive")
        if not isinstance(self.horizon, int) or not 2 <= self.horizon <= 100:
            raise ValueError("MPC horizon must be an integer in [2, 100]")
        if not isinstance(self.max_iter, int):
            raise ValueError("MPC max_iter must be an integer")
        if self.max_steer >= np.pi / 2:
            raise ValueError("MPC steering must be below pi/2")
        if not self.solver_time_limit <= self.deadline <= self.dt:
            raise ValueError("Require solver_time_limit <= deadline <= control dt")

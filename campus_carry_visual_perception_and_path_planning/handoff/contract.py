"""4 → 5 号接口 v1。dataclasses.asdict 后可直接编码为 JSON。"""

from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True)
class Target:
    target_valid: bool = False
    target_id: int | None = None
    target_x: float | None = None
    target_y: float | None = None
    bbox: tuple[int, int, int, int] | None = None
    err_x: float | None = None
    h_ratio: float | None = None
    area_ratio: float | None = None
    distance: float | None = None
    angle: float | None = None


@dataclass(frozen=True)
class Motion:
    action: Literal["STOP", "FORWARD", "LEFT", "RIGHT"]
    reason: str


@dataclass(frozen=True)
class ControlFrame:
    frame_id: int
    target: Target
    grid_available: bool
    motion: Motion
    version: int = 1

"""将本帧的目标观测和占用栅格转换为给 5 号的控制输入。"""

import csv
from pathlib import Path

from ArUco.main import detect_boxes
from handoff.contract import ControlFrame, Motion, Target

from planning.planner import Grid, select_path


def load_matlab_grid(path: Path) -> Grid:
    with path.open(encoding="utf-8-sig", newline="") as source:
        grid = [[float(value) for value in row] for row in csv.reader(source)]
    if len(grid) != 120 or any(len(row) != 400 for row in grid):
        raise ValueError("当前 MATLAB 配置需要 120 行 × 400 列")
    if any(not 0 <= value <= 1 for row in grid for value in row):
        raise ValueError("占用概率必须是 0 到 1 之间的有限数值")
    return grid


def observe_target(detector, frame, target_id: int) -> Target:
    matches = [box for box in detect_boxes(detector, frame) if box[0] == target_id]
    if len(matches) != 1:
        return Target()
    marker_id, x, y, bbox = matches[0]
    height, width = frame.shape[:2]
    _, _, box_width, box_height = bbox
    return Target(
        target_valid=True, target_id=marker_id, target_x=x, target_y=y, bbox=bbox,
        err_x=2 * x / width - 1, h_ratio=box_height / height,
        area_ratio=box_width * box_height / (width * height),
    )


def process_frame(detector, frame, target_id: int, grid: Grid | None, frame_id: int) -> ControlFrame:
    target = observe_target(detector, frame, target_id)
    if not target.target_valid:
        motion = Motion("STOP", "target_missing")
    elif grid is None:
        motion = Motion("STOP", "grid_missing")
    else:
        motion = select_path(target, grid)
    return ControlFrame(frame_id, target, grid is not None, motion)

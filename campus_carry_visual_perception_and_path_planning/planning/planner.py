"""根据目标观测与占用栅格选择运动意图。"""

from handoff.contract import Motion, Target

Grid = list[list[float]]


def select_path(target: Target, grid: Grid) -> Motion:
    """路径算法扩展点。收到有效目标和栅格后选择本帧的运动意图。"""
    return Motion("STOP", "planner_pending")

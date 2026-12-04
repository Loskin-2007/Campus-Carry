"""Campus Carry 项目入口。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import cv2

from ArUco.main import create_detector, detect_frame, print_markers, run_camera
from navigation import load_matlab_grid, process_frame


SAMPLE = Path(__file__).resolve().parent / "ArUco" / "markers" / "marker_0.png"


def main():
    parser = argparse.ArgumentParser(description="Campus Carry 视觉识别与控制接口")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--image", type=Path, default=SAMPLE, help="输入图片，默认使用项目示例")
    source.add_argument("--camera", type=int, help="预览摄像头，例如 0")
    parser.add_argument("--handoff", action="store_true", help="从图片生成给 5 号的一帧 JSON")
    parser.add_argument("--grid", type=Path, help="与图片对应的 MATLAB 占用栅格 CSV")
    parser.add_argument("--target-id", type=int, default=0, help="需要跟踪的标签编号")
    args = parser.parse_args()
    if args.grid and not args.handoff:
        parser.error("--grid 需要 --handoff")
    if args.camera is not None:
        if args.handoff:
            parser.error("--handoff 当前使用离线图片，请使用 --image")
        return run_camera(args.camera)

    frame = cv2.imread(str(args.image))
    if frame is None:
        parser.exit(1, f"无法读取图片 {args.image}\n")
    detector = create_detector()
    if args.handoff:
        try:
            grid = load_matlab_grid(args.grid) if args.grid else None
        except (ValueError, OSError) as exc:
            parser.exit(1, f"无法加载栅格 {args.grid}：{exc}\n")
        packet = process_frame(detector, frame, args.target_id, grid, frame_id=0)
        print(json.dumps(asdict(packet), allow_nan=False))
    else:
        markers = detect_frame(detector, frame)
        if markers:
            print_markers(markers)
        else:
            print("未检测到 DICT_4X4_50 标签。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

# -*- coding: utf-8 -*-
"""
IPM（Inverse Perspective Mapping，逆透视变换）交互式演示程序

功能：
1. 从电脑摄像头、视频文件或单张图片读取画面；
2. 在原始画面中依次点击地面矩形区域的四个角点；
3. 使用 OpenCV 单应性变换，将该区域变换为俯视/鸟瞰图；
4. 支持实时预览、重新选点和保存当前 IPM 图像。

角点点击顺序必须是：
    1. 远端左上角（画面中较靠上、较靠左）
    2. 远端右上角
    3. 近端右下角（画面中较靠下、较靠右）
    4. 近端左下角

注意：IPM 假设被变换区域位于同一个平面（通常是地面）。
它不会自动识别障碍物，只负责把地面区域转换为鸟瞰视角。
"""

import argparse
from datetime import datetime
from pathlib import Path
import sys

import cv2
import numpy as np


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def parse_source(source_text: str):
    """将纯数字输入转换为摄像头编号，否则作为文件路径/视频地址。"""
    if source_text.isdigit():
        return int(source_text)
    return source_text


def draw_selection(frame: np.ndarray, points: list[tuple[int, int]]) -> np.ndarray:
    """在画面上绘制已选择的点、编号和多边形。"""
    canvas = frame.copy()

    for index, point in enumerate(points):
        cv2.circle(canvas, point, 7, (0, 255, 255), -1)
        cv2.putText(
            canvas,
            str(index + 1),
            (point[0] + 10, point[1] - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

    if len(points) >= 2:
        for i in range(len(points) - 1):
            cv2.line(canvas, points[i], points[i + 1], (0, 255, 0), 2)
    if len(points) == 4:
        cv2.line(canvas, points[3], points[0], (0, 255, 0), 2)

    instructions = [
        "Click 4 ground-plane corners in order: far-left, far-right, near-right, near-left",
        f"Selected: {len(points)}/4 | ENTER: confirm (after 4 points) | R: reset | Q: quit",
    ]
    y = 28
    for line in instructions:
        cv2.putText(
            canvas,
            line,
            (12, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        y += 25
    return canvas


def select_ground_points(frame: np.ndarray):
    """交互选择地面区域四角，返回 float32 的 4x2 点集；按 Q 返回 None。"""
    points: list[tuple[int, int]] = []
    window_name = "IPM - Select 4 Ground Points"

    def mouse_callback(event, x, y, flags, userdata):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < 4:
            points.append((int(x), int(y)))

    cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window_name, mouse_callback)

    while True:
        preview = draw_selection(frame, points)
        cv2.imshow(window_name, preview)
        key = cv2.waitKey(20) & 0xFF

        if key == ord("q"):
            cv2.destroyWindow(window_name)
            return None
        if key == ord("r"):
            points.clear()
        if len(points) == 4 and key in (10, 13):  # Enter
            cv2.destroyWindow(window_name)
            return np.asarray(points, dtype=np.float32)


def make_destination_points(width: int, height: int) -> np.ndarray:
    """目标鸟瞰图中的矩形四角，顺序与源点一一对应。"""
    return np.asarray(
        [
            [0, 0],
            [width - 1, 0],
            [width - 1, height - 1],
            [0, height - 1],
        ],
        dtype=np.float32,
    )


def create_ipm_matrix(src_points: np.ndarray, width: int, height: int) -> np.ndarray:
    dst_points = make_destination_points(width, height)
    return cv2.getPerspectiveTransform(src_points, dst_points)


def main():
    parser = argparse.ArgumentParser(
        description="交互式 IPM 逆透视变换：将摄像头中的地面区域转换为鸟瞰图。"
    )
    parser.add_argument(
        "--source",
        default="0",
        help="输入源：摄像头编号（默认 0）、视频文件路径或图片路径，例如 0 / test.mp4 / test.jpg",
    )
    parser.add_argument("--width", type=int, default=600, help="鸟瞰图宽度（像素），默认 600")
    parser.add_argument("--height", type=int, default=800, help="鸟瞰图高度（像素），默认 800")
    parser.add_argument(
        "--real-width",
        type=float,
        default=None,
        help="地面区域实际宽度（米）；与 --real-length 同时使用时按实际尺寸生成输出图",
    )
    parser.add_argument(
        "--real-length",
        type=float,
        default=None,
        help="地面区域实际长度（米）；与 --real-width 同时使用时按实际尺寸生成输出图",
    )
    parser.add_argument(
        "--pixels-per-meter",
        type=float,
        default=100.0,
        help="每米对应的像素数，默认 100；仅在指定实际宽度和长度时使用",
    )
    args = parser.parse_args()

    if args.width < 2 or args.height < 2:
        parser.error("--width 和 --height 必须大于或等于 2。")
    if (args.real_width is None) != (args.real_length is None):
        parser.error("--real-width 和 --real-length 必须同时指定。")
    if args.real_width is not None:
        if args.real_width <= 0 or args.real_length <= 0 or args.pixels_per_meter <= 0:
            parser.error("实际宽度、实际长度和 pixels-per-meter 必须为正数。")
        output_width = max(2, round(args.real_width * args.pixels_per_meter))
        output_height = max(2, round(args.real_length * args.pixels_per_meter))
    else:
        output_width, output_height = args.width, args.height

    source = parse_source(args.source)
    is_image = isinstance(source, str) and Path(source).suffix.lower() in IMAGE_SUFFIXES

    capture = None
    if is_image:
        first_frame = cv2.imread(source)
        if first_frame is None:
            print(f"错误：无法读取图片：{source}")
            return 1
    else:
        capture = cv2.VideoCapture(source)
        if not capture.isOpened():
            print(f"错误：无法打开输入源：{source}")
            return 1
        # 尽量减少启动时读取延迟；实际分辨率由摄像头或视频文件决定。
        ok, first_frame = capture.read()
        if not ok or first_frame is None:
            print("错误：输入源已打开，但无法读取画面。")
            capture.release()
            return 1

    print("输入源已打开。请在弹出的原始画面中依次点击地面区域四个角点：")
    print("1 远端左上角 -> 2 远端右上角 -> 3 近端右下角 -> 4 近端左下角")
    print("选完后按 Enter 确认；按 R 重选；按 Q 退出。")

    current_frame = first_frame
    src_points = select_ground_points(current_frame)
    if src_points is None:
        if capture is not None:
            capture.release()
        cv2.destroyAllWindows()
        return 0

    matrix = create_ipm_matrix(src_points, output_width, output_height)
    print(f"IPM 变换矩阵已生成，输出尺寸：{output_width} x {output_height}")
    print("实时窗口快捷键：Q 退出，R 重新选择地面四角，S 保存当前鸟瞰图。")

    first_iteration = True
    last_warped = None

    try:
        while True:
            if first_iteration:
                frame = first_frame
                first_iteration = False
            elif is_image:
                frame = first_frame
            else:
                ok, frame = capture.read()
                if not ok or frame is None:
                    print("视频播放结束或无法继续读取画面。")
                    break

            # 将选定的地面四边形映射到矩形鸟瞰图。
            warped = cv2.warpPerspective(
                frame,
                matrix,
                (output_width, output_height),
                flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT,
            )
            last_warped = warped

            original_view = frame.copy()
            polygon = np.round(src_points).astype(np.int32).reshape((-1, 1, 2))
            cv2.polylines(original_view, [polygon], True, (0, 255, 0), 2)
            cv2.putText(
                original_view,
                "Ground ROI | Q: quit  R: reselect  S: save IPM",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

            cv2.imshow("Original Camera View", original_view)
            cv2.imshow("IPM Bird's-eye View", warped)

            # 图片模式需要停留，视频/摄像头模式按正常帧率刷新。
            key = cv2.waitKey(0 if is_image else 1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("s") and last_warped is not None:
                filename = f"ipm_result_{datetime.now():%Y%m%d_%H%M%S}.jpg"
                if cv2.imwrite(filename, last_warped):
                    print(f"已保存鸟瞰图：{Path(filename).resolve()}")
                else:
                    print("保存失败，请检查当前目录是否有写入权限。")
            elif key == ord("r"):
                # 使用当前帧重新标定，适合摄像头位置发生变化的情况。
                new_points = select_ground_points(frame)
                if new_points is None:
                    break
                src_points = new_points
                matrix = create_ipm_matrix(src_points, output_width, output_height)
                print("已更新 IPM 变换矩阵。")

            if is_image and key not in (ord("r"),):
                # 单张图片显示一次后，按任意键（或 Q）即可退出。
                break
    finally:
        if capture is not None:
            capture.release()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("程序已由用户中断。")
        cv2.destroyAllWindows()
        raise SystemExit(0)

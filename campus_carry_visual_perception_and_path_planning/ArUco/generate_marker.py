
import cv2
import numpy as np
from pathlib import Path

# 获取项目目录
project_dir = Path(__file__).resolve().parent

# 创建标签保存目录
marker_dir = project_dir / "markers"
marker_dir.mkdir(exist_ok=True)

# 选择 ArUco 字典
aruco_dict = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

# 设置标签 ID 和尺寸
marker_id = 0
marker_size = 400
margin = 60

# 生成 ArUco 标签
marker = cv2.aruco.generateImageMarker(
    aruco_dict,
    marker_id,
    marker_size
)

# 添加白色边距，方便摄像头检测
canvas = np.full(
    (marker_size + 2 * margin,
     marker_size + 2 * margin),
    255,
    dtype=np.uint8
)

canvas[margin:margin + marker_size,
       margin:margin + marker_size] = marker

# 保存图片
save_path = marker_dir / f"marker_{marker_id}.png"

success = cv2.imwrite(str(save_path), canvas)

if success:
    print(f"标签生成成功！")
    print(f"标签 ID：{marker_id}")
    print(f"图片路径：{save_path}")
else:
    print("标签保存失败！")

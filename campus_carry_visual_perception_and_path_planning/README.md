# Campus Carry 主工程

工程根目录为 `D:\campus_carry`。当前项目使用 ArUco 目录内已有的 Python 3.13 环境，以下命令从工程根目录运行。

## 从识别到控制

| 位置 | 职责 |
| --- | --- |
| `main.py` | 图片识别、摄像头预览、离线控制帧输出 |
| `ArUco/` | 标签生成、检测、中心坐标与包围框 |
| [ipm/](ipm/IPM使用说明.txt) | 鸟瞰变换交互工具、操作说明和样图 |
| [obstacle/matlab/](obstacle/matlab/README.md) | MATLAB 单目障碍检测参考工程、模型和示例栅格 |
| [navigation.py](navigation.py) | 读取栅格、选择指定标签、调用路径选择函数并生成控制帧 |
| [planning/planner.py](planning/planner.py) | 主程序的路径选择入口 `select_path(target, grid)`，目前返回停车 |
| [planning/smac_demo.py](planning/smac_demo.py) | 独立的 ROS 2 / Nav2 Smac 离线演示，使用同目录的 `smac_offline.yaml` 和示例栅格查询固定起终点之间的路径 |
| [handoff/](handoff/README.md) | 4 号给 5 号的控制帧类型、字段说明、JSONL 样例和回放程序 |
| [handoff/serial_v7.py](handoff/serial_v7.py) | 5 号控制端可复用的 ESP32 命令编码、单路遥测解析和离线回放入口 |
| `给5号_视觉与路径接口_v1.zip` | 可直接转交的 v1 接口包 |

路径选择读取同一帧的目标观测和栅格，输出停车、前进、左转或右转意图。5 号把意图转换为左右轮速度。目前规划器返回停车，摄像头仅支持识别预览。

## 底盘单路配置

本项目按[单路引脚表](Campus_Carry_单路超声波引脚表_v7.docx)解释[串口 v7](串口协议_v7_团队接口.md) 的距离字段。前向超声波 TRIG 接 GPIO17，ECHO 接 GPIO36，ECHO 输入须 ≤3.3 V。D 帧中的 d3 是正前方厘米读数，其余四路固定为 −1。d3 为 −1 表示无有效回波。协议草案中依赖左右外缘传感器的检测与故障判断只适用于多路硬件。

视觉帧仍使用 v1 JSON。串口读写与 25 Hz 的 PWM 指令刷新由底盘控制端负责，接口调用示例见[交接说明](handoff/README.md#5-号对接-esp32-v7)。

## 运行

```powershell
Set-Location D:\campus_carry
$python = '.\ArUco\.venv\Scripts\python.exe'
& $python main.py
& $python main.py --camera 0
& $python main.py --handoff --grid obstacle\matlab\occupancy_grid_demo.csv
& $python handoff\replay.py
& $python ipm\demo.py --source ipm\photos\hallway.jpg
```

在已加载 ROS 2 和 Nav2（含 Smac 插件）的 Linux 环境中，从项目根目录运行 `python3 planning/smac_demo.py` 可单独查询示例路径。

默认标签图和栅格来自不同场景，仅供检查接口。处理同一场景的数据时，用 `--image` 指定图片，用 `--grid` 传入对应的无表头 CSV。当前约定为 每格 5 cm × 5 cm，共 120 行 × 400 列（横向 6 m，前向 20 m）。随附示例由旧栅格按 5 × 5 等值细分得到，行从车体右侧到左侧，列从近到远，每个值是 0 到 1 之间的占用概率。MATLAB 中可用 `writematrix(OccupancyGrid, 'grid.csv')` 导出。

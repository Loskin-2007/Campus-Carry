# 4 号 → 5 号 · 视觉与路径接口 v1

5 号可以先用包里的 `examples.jsonl` 编写控制器。每行是同一帧的目标观测和运动意图。解压后在本目录运行 `python replay.py`，只需要 Python 3.10 或更高版本。文件中的运动样例为人工构造，供离线联调。实际规划器当前始终输出停车。

## 一帧数据怎样走到车轮

摄像头画面 → ArUco 得到指定标签的位置和大小；同帧障碍检测 → 车体坐标系占用栅格。4 号的路径选择读取这两项，输出本帧的运动意图。5 号根据意图、目标偏差及标定参数计算左右轮速度，处理死区、限幅与平滑。3 号沿用已有串口协议接收 `S 左 右` 或停车指令 `X`。

## 接收字段

| JSON 字段 | 类型 | 含义与约定 |
| --- | --- | --- |
| version / frame_id | 整数 / 整数 | 版本固定 1；帧号从 0 起，由生产者在一个会话内递增，单张图片为 0 |
| target.target_valid | 布尔 | 当前帧恰好识别到一个指定 ID 的标签；为 false 时其余 target 字段全部为 null |
| target.target_id | 整数或 null | ArUco 标签 ID，默认跟踪 0 |
| target.target_x / target.target_y | 数值或 null | 标签四角的平均中心，单位 px，图像左上为原点，向右、向下为正 |
| target.bbox | 四个整数的数组或 null | 标签轴对齐框 [左上 x, 左上 y, 宽, 高]，单位 px |
| target.err_x | 数值或 null | 2 × 中心 x / 图宽 − 1，范围 [−1, 1]，正数表示目标在右侧 |
| target.h_ratio / target.area_ratio | 数值或 null | 框高 / 图高、框面积 / 图面积，范围 (0, 1]。跟随距离标定可记录理想位置的框高比，再计算期望值减当前值 |
| target.distance / target.angle | 数值或 null | 预留米和度，角度向右为正；即使目标有效，目前两项也为 null |
| grid_available | 布尔 | 本帧提供了栅格。true 仅表示数据可用，不能据此判断前方可通行 |
| motion.action | 字符串枚举 | STOP 停车、FORWARD 沿车头前进、LEFT 向车体左侧转向、RIGHT 向右侧转向 |
| motion.reason | 字符串 | 诊断信息。当前实现为 target_missing（目标丢失或 ID 重复）、grid_missing（无栅格）、planner_pending（路径算法待接入） |

## 5 号怎样使用运动意图

先检查版本、目标和栅格有效性，再读 action。STOP 优先级最高，即使目标居中且距离较远，也应立即输出停车。LEFT / RIGHT 表示规划选定的转向，绕障时可能与目标偏移方向相反；转弯半径和速度由控制端设定。FORWARD 表示可以前行，由控制端根据跟随距离决定速度，已到跟随位置可以停车。控制器每帧更新，输入中断、字段无法解析或动作未知时停车。

包内 `contract.py` 给出 Python 字段类型，`replay.py` 演示读取样例和分派动作。四种动作都是上层意图；最终轮速、PWM 和串口发送由控制端实现。

## 5 号对接 ESP32 v7

USB 串口使用 115200、8N1。控制端可将 `encode_command("S", left, right)` 返回的字节写入串口，左右值是 −255 到 255 的有符号 PWM。运动期间约每 40 ms 更新一次，视觉输入中断时立即请求 `X` 并停止重发旧速度。超过 600 ms 没有刷新看门狗的命令时，固件将目标置零。协议没有命令回执。

| 调用 | 用途 |
| --- | --- |
| `encode_command("X")` | 软件停车，后续非零速度可重新启动 |
| `encode_command("B")` 或 `encode_command("B", 100)` | 默认鸣叫 80 ms，指定时长可取 10 至 2000 ms |
| `encode_command("G", 1)` / `encode_command("G", 0)` | 请求或退出穿越限速。单路配置无左右测距，30% 限速效果需用对应固件实测 |
| `encode_command("R")` | 两侧触须释放后请求解锁；检查状态后再给新速度 |

从同目录的 `serial_v7.py` 导入 `parse_telemetry`，传入一条完整的 ASCII 遥测行（bytes）。固件约每 100 ms 输出一条 D 帧，保留五个距离位置，只有第三个位置接正前方传感器。解析结果的 `front_cm` 是**车头到回波物体**的距离，与视觉 JSON 中预留的目标距离 `target.distance` 分开使用。单路设计以 25 cm 为前方停车阈值、50 cm 为减速阈值。无回波返回 `None`，前方是否畅通未知。单路测距无法判断侧向空档。

解析器忽略诊断行和无效帧，保留十进制 `whisk`、`state`、`flags`。例如 `flags & 0x08` 表示触须锁存。俯仰或横滚的 9999、RSSI 的 0 分别转换为对应字段的 `None`。可在交接包目录用 PowerShell 离线检查字段顺序：

```powershell
'D -1 -1 37.5 -1 -1 1.0 -2.0 0 0 1 2' | python serial_v7.py
```

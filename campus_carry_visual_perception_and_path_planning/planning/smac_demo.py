"""在独立 ROS 域用示例 CSV 做单次路径查询，不下发控制指令。"""

import csv
import math
import os
import subprocess
import tempfile
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

HERE = Path(__file__).resolve().parent
RESOLUTION = 0.05
START = (52, 62)
GOAL = (27, 257)


def pose(node, cell):
    row, col = cell
    point = PoseStamped()
    point.header.frame_id = "map"
    point.header.stamp = node.get_clock().now().to_msg()
    point.pose.position.x = (col + 0.5) * RESOLUTION
    point.pose.position.y = (row + 0.5 - 60) * RESOLUTION
    point.pose.orientation.w = 1.0
    return point


def wait(node, future, timeout=15):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError("ROS 请求超时")
    return future.result()


def service(node, kind, name):
    client = node.create_client(kind, name)
    if not client.wait_for_service(timeout_sec=15):
        raise TimeoutError(name)
    return client


def plan(node):
    source = HERE.parent / "obstacle" / "matlab" / "occupancy_grid_demo.csv"
    with source.open(encoding="utf-8-sig", newline="") as stream:
        rows = [[float(value) for value in row] for row in csv.reader(stream)]
    if len(rows) != 120 or any(len(row) != 400 for row in rows):
        raise ValueError("示例需要 120 × 400 栅格")
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.header.stamp = node.get_clock().now().to_msg()
    grid.info.height, grid.info.width = 120, 400
    grid.info.resolution = RESOLUTION
    grid.info.origin.position.y = -3.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [100 if value > 0.5 else 0 for row in rows for value in row]
    publisher = node.create_publisher(OccupancyGrid, "/offline_grid", QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher.publish(grid)
    start = pose(node, START)
    transform = TransformStamped()
    transform.header = start.header
    transform.child_frame_id = "base_link"
    transform.transform.translation.x = start.pose.position.x
    transform.transform.translation.y = start.pose.position.y
    transform.transform.rotation.w = 1.0
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(transform)
    lifecycle = service(node, ChangeState, "/planner_server/change_state")
    for state in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        request = ChangeState.Request()
        request.transition.id = state
        if not wait(node, lifecycle.call_async(request)).success:
            raise RuntimeError(f"规划器状态转换失败：{state}")
    costmap = service(node, GetCostmap, "/global_costmap/get_costmap")
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        snapshot = wait(node, costmap.call_async(GetCostmap.Request())).map
        if (snapshot.metadata.size_x, snapshot.metadata.size_y) == (400, 120) and snapshot.data[0] == 254:
            break
        time.sleep(0.2)
    else:
        raise RuntimeError("规划器尚未加载示例地图")
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=10):
        raise TimeoutError("规划 action 未启动")
    query = ComputePathToPose.Goal()
    query.start, query.goal = start, pose(node, GOAL)
    query.use_start, query.planner_id = True, "GridBased"
    handle = wait(node, client.send_goal_async(query))
    if not handle.accepted:
        raise RuntimeError("规划请求被拒绝")
    result = wait(node, handle.get_result_async()).result
    if result.error_code or not result.path.poses:
        raise RuntimeError(f"Smac 规划失败：{result.error_code} {result.error_msg}")
    points = [entry.pose.position for entry in result.path.poses]
    length = sum(math.hypot(end.x - begin.x, end.y - begin.y)
                 for begin, end in zip(points, points[1:]))
    print(f"Smac 2D 规划成功：{len(points)} 个路径点，路径长度 {length:.2f} 米（示例比例）")
    canvas = [["#" if value > 0.5 else "." for value in row] for row in rows]
    for point in points:
        canvas[int((point.y + 3) / RESOLUTION)][int(point.x / RESOLUTION)] = "*"
    for cell, marker in ((START, "S"), (GOAL, "G")):
        canvas[cell[0]][cell[1]] = marker
    print("S 起点，G 终点，* 路径，# 障碍；从左到右为近到远")
    print("\n".join("".join(row) for row in canvas))


def main():
    os.environ["ROS_DOMAIN_ID"] = "87"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    rclpy.init()
    node = rclpy.create_node("offline_smac_demo")
    executable = Path(get_package_prefix("nav2_planner")) / "lib/nav2_planner/planner_server"
    with tempfile.TemporaryFile(mode="w+") as log:
        process = subprocess.Popen([str(executable), "--ros-args", "--params-file",
                                    str(HERE / "smac_offline.yaml")], stdout=log, stderr=log)
        try:
            plan(node)
        except Exception:
            log.seek(0)
            print(log.read()[-4000:])
            raise
        finally:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()

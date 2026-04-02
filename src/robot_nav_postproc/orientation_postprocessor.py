#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, OccupancyGrid
import math, time

try:
    import serial
except ImportError:
    serial = None  # 没有 pyserial 时也能运行

def crc16(data: bytes, poly=0xA001) -> int:
    """计算CRC16-IBM/Modbus"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ poly
            else:
                crc >>= 1
    return crc & 0xFFFF

class PathObstacleChecker(Node):
    def __init__(self):
        super().__init__('path_obstacle_checker')

        # 串口配置（可选）
        self.serial_port = '/dev/ttyACM0'
        self.baudrate = 115200
        self.ser = None
        if serial is not None:
            try:
                self.ser = serial.Serial(self.serial_port, self.baudrate, timeout=1)
                self.get_logger().info(f'串口 {self.serial_port} 已打开')
            except Exception as e:
                self.get_logger().warn(f'无法打开串口: {e}，进入日志调试模式')
        else:
            self.get_logger().warn('未安装 pyserial，进入日志调试模式')

        # 可配置参数
        self.declare_parameter('path_topic', '/plan')
        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('check_frequency', 10.0)
        self.declare_parameter('obstacle_threshold', 100)
        self.declare_parameter('include_unknown', True)
        self.declare_parameter('neighborhood_size', 1)
        self.declare_parameter('inflation_radius', 0.3)   # 障碍物膨胀半径
        self.declare_parameter('robot_radius', 0.25)      # 机器人半径

        path_topic = self.get_parameter('path_topic').value
        costmap_topic = self.get_parameter('costmap_topic').value
        freq = self.get_parameter('check_frequency').value

        # 订阅路径和代价地图
        self.path_subscription = self.create_subscription(
            Path, path_topic, self.path_callback, 10)
        self.costmap_subscription = self.create_subscription(
            OccupancyGrid, costmap_topic, self.costmap_callback, 10)

        self.saved_path = None
        self.current_costmap = None
        self.obstacle_detected = False
        self.last_block_time = None
        self.block_interval = 1.0  # 阻塞包至少发1秒

        # 定时器
        self.timer = self.create_timer(1.0/freq, self.check_obstacles)
        self.get_logger().info(f' PathObstacleChecker 节点已启动，频率 {freq}Hz，订阅 {path_topic} 和 {costmap_topic}')

    def path_callback(self, msg):
        self.saved_path = msg
        self.get_logger().info(f'收到新路径，共 {len(msg.poses)} 个点')

    def costmap_callback(self, msg):
        self.current_costmap = msg

    def check_obstacles(self):
        if not self.saved_path or not self.current_costmap:
            return

        obstacle_found = False

        for i, pose_stamped in enumerate(self.saved_path.poses):
            pose = pose_stamped.pose
            blocked = self.is_pose_in_obstacle(pose)

            if blocked:
                obstacle_found = True
                if not self.obstacle_detected:
                    self.get_logger().warn(f'路径点 {i} 检测到障碍物！进入阻塞状态')
                    self.obstacle_detected = True
                    self.last_block_time = time.time()

                # 阻塞状态下发阻塞包
                frame = self.encode_frame(i, True, pose)
                self.send_frame(frame)
                return  # 阻塞时只发阻塞包，不再发正常包

        if self.obstacle_detected and not obstacle_found:
            elapsed = time.time() - self.last_block_time
            if elapsed >= self.block_interval:
                self.get_logger().info("障碍物已清除，恢复正常发包")
                self.obstacle_detected = False
                self.last_block_time = None
            else:
                # 还没到1秒，继续发阻塞包
                pose = self.saved_path.poses[0].pose  # 用第一个路径点位置发阻塞包
                frame = self.encode_frame(0, True, pose)
                self.send_frame(frame)
                self.get_logger().debug(f"阻塞发阻塞包 ({elapsed:.2f}s)")
                return

        # 没有障碍物，正常发包
        if not obstacle_found and not self.obstacle_detected:
            for i, pose_stamped in enumerate(self.saved_path.poses):
                pose = pose_stamped.pose
                frame = self.encode_frame(i, False, pose)
                self.send_frame(frame)

    def is_pose_in_obstacle(self, pose):
        if not self.current_costmap:
            return False

        x = pose.position.x
        y = pose.position.y
        costmap = self.current_costmap
        resolution = costmap.info.resolution
        origin_x = costmap.info.origin.position.x
        origin_y = costmap.info.origin.position.y

        pixel_x = int((x - origin_x) / resolution)
        pixel_y = int((y - origin_y) / resolution)

        if (pixel_x < 0 or pixel_x >= costmap.info.width or
            pixel_y < 0 or pixel_y >= costmap.info.height):
            return False

        threshold = self.get_parameter('obstacle_threshold').value
        include_unknown = self.get_parameter('include_unknown').value
        radius = self.get_parameter('neighborhood_size').value
        inflation_radius = self.get_parameter('inflation_radius').value
        robot_radius = self.get_parameter('robot_radius').value
        safe_radius = robot_radius + inflation_radius

        for dx in range(-radius, radius+1):
            for dy in range(-radius, radius+1):
                nx = pixel_x + dx
                ny = pixel_y + dy
                if nx < 0 or nx >= costmap.info.width or ny < 0 or ny >= costmap.info.height:
                    continue
                index = ny * costmap.info.width + nx
                cost = costmap.data[index]
                if cost >= threshold or (include_unknown and cost == -1):
                    obs_x = origin_x + nx * resolution
                    obs_y = origin_y + ny * resolution
                    dist = math.hypot(x - obs_x, y - obs_y)
                    if dist <= safe_radius:
                        return True
        return False

    def encode_frame(self, index, blocked, pose):
        header = "CC"
        footer = "EE"
        blocked_flag = 1 if blocked else 0
        timestamp = int(time.time())  # 秒级时间戳
        x = pose.position.x
        y = pose.position.y
        theta = 0.0
        if pose.orientation.z or pose.orientation.w:
            theta = math.atan2(2.0*(pose.orientation.w*pose.orientation.z),
                               1.0 - 2.0*(pose.orientation.z*pose.orientation.z))

        payload = f"{header},{index},{blocked_flag},{timestamp},{x:.3f},{y:.3f},{theta:.3f}"
        crc_val = crc16(payload.encode('utf-8'))
        crc_str = f"{crc_val:04X}"
        frame_str = f"{payload},{crc_str},{footer}"
        return frame_str.encode('utf-8')

    def send_frame(self, frame):
        if self.ser:
            try:
                self.ser.write(frame)
                self.get_logger().debug(f'已发送数据帧: {frame.decode("utf-8")}')
            except Exception as e:
                self.get_logger().error(f'串口发送失败: {e}')
        else:
            self.get_logger().info(f'调试模式: 数据帧 {frame.decode("utf-8")}')

def main(args=None):
    rclpy.init(args=args)
    node = PathObstacleChecker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser:
            node.ser.close()
        node
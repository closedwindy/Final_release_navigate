#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, OccupancyGrid

class PathObstacleChecker(Node):
    def __init__(self):
        super().__init__('path_obstacle_checker')

        # 订阅路径和代价地图
        self.path_subscription = self.create_subscription(
            Path, '/plan', self.path_callback, 10)
        self.costmap_subscription = self.create_subscription(
            OccupancyGrid, '/global_costmap/costmap', self.costmap_callback, 10)

        self.saved_path = None
        self.current_costmap = None
        self.obstacle_detected = False

        # 定时器频率提升到 10Hz
        self.timer = self.create_timer(0.1, self.check_obstacles)
        self.get_logger().info('✅ PathObstacleChecker 节点已启动，定时器频率 10Hz')

    def path_callback(self, msg):
        self.saved_path = msg
        self.get_logger().info(f'📌 收到新路径，共 {len(msg.poses)} 个点')

    def costmap_callback(self, msg):
        self.current_costmap = msg
        self.get_logger().info(f'📌 收到代价地图，尺寸 {msg.info.width}x{msg.info.height}，分辨率 {msg.info.resolution}')

    def check_obstacles(self):
        self.get_logger().info('🔄 定时器触发，开始检查路径障碍物')

        if not self.saved_path:
            self.get_logger().warn('⚠️ 尚未收到路径')
            return
        if not self.current_costmap:
            self.get_logger().warn('⚠️ 尚未收到代价地图')
            return

        obstacle_found = False

        for i, pose in enumerate(self.saved_path.poses):
            if self.is_pose_in_obstacle(pose.pose):
                obstacle_found = True
                if not self.obstacle_detected:
                    self.get_logger().warn(f'🛑 路径点 {i} 检测到障碍物！')
                    self.obstacle_detected = True
                break

        if self.obstacle_detected and not obstacle_found:
            self.get_logger().info('✅ 障碍物已清除，恢复运动')
            self.obstacle_detected = False

    def is_pose_in_obstacle(self, pose):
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
            self.get_logger().debug(f'路径点 ({x:.2f},{y:.2f}) 超出地图范围')
            return False

        # 检查邻域 3x3 区域
        for dx in range(-1, 2):
            for dy in range(-1, 2):
                nx = pixel_x + dx
                ny = pixel_y + dy
                if nx < 0 or nx >= costmap.info.width or ny < 0 or ny >= costmap.info.height:
                    continue
                index = ny * costmap.info.width + nx
                cost = costmap.data[index]
                self.get_logger().debug(f'检查邻域点 ({nx},{ny}) cost={cost}')
                if cost >= 100 or cost == -1:
                    return True
        return False

def main(args=None):
    rclpy.init(args=args)
    node = PathObstacleChecker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

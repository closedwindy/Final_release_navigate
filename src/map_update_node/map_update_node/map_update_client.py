import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty

class PeriodicResetClient(Node):
    def __init__(self):
        super().__init__('periodic_reset_client')
        
        self.declare_parameter('period', 1.0)
        self.period = self.get_parameter('period').value
        if self.period <= 0:
            self.get_logger().warn("参数 period 必须大于 0，已重置为默认值 1.0s")
            self.period = 1.0

        self.client = self.create_client(Empty, '/reset')

        self.timer = self.create_timer(self.period, self.timer_callback)
        self.get_logger().info(f'节点已启动')

    def timer_callback(self):
        # 检查服务是否可用，避免无效请求
        if not self.client.service_is_ready():
            self.get_logger().warn('/reset 服务尚未就绪，跳过本次调用')
            return

        # 异步调用服务
        request = Empty.Request()
        future = self.client.call_async(request)
        future.add_done_callback(self.handle_response)

    def handle_response(self, future):
        try:
            response = future.result()
            self.get_logger().info('成功调用服务')
        except Exception as e:
            self.get_logger().error(f'服务调用失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = PeriodicResetClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
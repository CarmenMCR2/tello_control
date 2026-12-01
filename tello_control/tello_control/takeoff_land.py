
import rclpy
from rclpy.node import Node
from tello_msgs.srv import TelloAction
from tello_msgs.msg import TelloResponse


class TelloController(Node):

    def __init__(self):
        super().__init__('takeoff_land')

        self.client = self.create_client(TelloAction, '/tello_action')
        self.subscription = self.create_subscription(TelloResponse, '/tello_response', self.response_callback, 10)

        self.state = 'idle'
        self.timer = None

        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for Tello service...')

        self.send_command('takeoff')

    def send_command(self, command):
        self.state = command

        request = TelloAction.Request()
        request.cmd = command

        future = self.client.call_async(request)
        future.add_done_callback(self.service_callback)

        self.get_logger().info(f'Sending command: {command}')

    def service_callback(self, future):
        try:
            result = future.result()

            if result.rc != 1:
                self.get_logger().error(
                    f'Service rejected command: {result.rc}'
                )
                self.state = 'error'

        except Exception as e:
            self.get_logger().error(f'Service error: {e}')
            self.state = 'error'

    def response_callback(self, msg):
        if self.state not in ('takeoff', 'land'):
            return

        if msg.rc != 1 or msg.str.strip() != 'ok':
            self.get_logger().error(f'Tello error: {msg.str}')
            self.state = 'error'
            return

        if self.state == 'takeoff':
            self.get_logger().info('Takeoff completed!')
            self.state = 'hover'

            # Wait 3 seconds before landing
            self.timer = self.create_timer(3.0, self.land)

        elif self.state == 'land':
            self.get_logger().info('Landing completed!')
            self.state = 'done'

    def land(self):
        self.timer.cancel()
        self.send_command('land')


def main(args=None):
    rclpy.init(args=args)

    node = TelloController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

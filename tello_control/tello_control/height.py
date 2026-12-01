
import rclpy
from rclpy.node import Node
from tello_msgs.srv import TelloAction
from geometry_msgs.msg import Twist
from tello_msgs.msg import FlightData, TelloResponse


class TelloController(Node):

    def __init__(self):
        super().__init__('height')

        self.z_sp = 1.0
        self.kp_z = 0.5
        self.max_cmd = 0.20
        self.z_tolerance = 0.1

        self.sample_time = 0.01
        self.data_timeout = 0.7

        self.z = 0.0

        self.pose_received = False
        self.last_pose_time = None

        self.state = 'WAIT_DATA'
        self.last_log_time = self.get_clock().now()

        ########

        self.timer = self.create_timer(self.sample_time, self.timer_cb)

        self.flight_sub = self.create_subscription(FlightData, '/flight_data', self.flight_callback, 10)
        self.response_sub = self.create_subscription(TelloResponse, '/tello_response', self.response_callback, 10)
        
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.tello_client = self.create_client(TelloAction, '/tello_action')

        while not self.tello_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for Tello service...')

        self.get_logger().info('Tello height controller initialized')
    
    def timer_cb(self):
        now = self.get_clock().now()

        if self.state == 'WAIT_DATA':
            
            if not self.pose_received:
                return
                
            self.state = 'TAKING_OFF'
            self.send_action('takeoff')
            return

        if self.state in ('DONE', 'ERROR', 'LANDING'):
            return

        if self.last_pose_time is not None:
            elapsed = (now - self.last_pose_time).nanoseconds / 1e9

            if elapsed > self.data_timeout:
                self.get_logger().error('Flight data signal lost')
                self.send_control(0.0)
                self.land()
                return

        if self.state == 'TAKING_OFF' and self.z >= 0.7:
            self.state = 'CONTROLLING'

        if self.state == 'CONTROLLING':

            command_z = self.control()
            self.send_control(command_z)

            self.get_logger().info(
                f'z_sp: {self.z_sp:.2f} m | '
                f'z: {self.z:.2f} m | '
                f'error: {self.z_sp - self.z:.2f} m | '
                f'cmd_z: {command_z:.3f}'
            )

    def flight_callback(self, msg):
        self.z = msg.h / 100.0
        self.pose_received = True
        self.last_pose_time = self.get_clock().now()

    def control(self):
        error_z = self.z_sp - self.z
        p_z = self.kp_z * error_z

        command_z = max(-self.max_cmd, min(self.max_cmd, p_z))

        if abs(error_z) < self.z_tolerance:
            command_z = 0.0
            self.land()

        return command_z

    def send_control(self, command_z):

        msg = Twist()

        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = float(command_z)

        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0

        self.cmd_vel_pub.publish(msg)
    
    def send_action(self, command):
        request = TelloAction.Request()
        request.cmd = command

        future = self.tello_client.call_async(request)
        future.add_done_callback(self.action_callback)

        self.get_logger().info(f'Sending command: {command}')

    def action_callback(self, future):
        try:
            result = future.result()

            if result.rc != 1:
                self.get_logger().error(
                    f'Service rejected command: {result.rc}'
                )
                self.state = 'ERROR'

        except Exception as e:
            self.get_logger().error(f'Service error: {e}')
            self.state = 'ERROR'

    def response_callback(self, msg):
        if self.state not in ('TAKING_OFF', 'LANDING'):
            return

        response = msg.str.strip().lower()

        if msg.rc != 1 or msg.str.strip() != 'ok':
            self.get_logger().error(f'Tello error: {msg.str}')
            self.state = 'ERROR'
            return

        if self.state == 'TAKING_OFF':
            self.get_logger().info('Takeoff completed!')

        elif self.state == 'LANDING':
            self.get_logger().info('Landing completed!')
            self.state = 'DONE'

    def land(self):
        if self.state in ('LANDING', 'DONE'):
            return
        self.send_control(0.0)
        self.state = 'LANDING'
        self.send_action('land')


def main(args=None):
    rclpy.init(args=args)

    node = TelloController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Aterrizaje de seguridad...")

        if rclpy.ok() and node.tello_client.service_is_ready():
            request = TelloAction.Request()
            request.cmd = 'land'
            future = node.tello_client.call_async(request)
            try:
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            except Exception:
                pass

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

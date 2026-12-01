import rclpy
from rclpy.node import Node
from tello_msgs.srv import TelloAction
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Float32
from tello_msgs.msg import FlightData, TelloResponse
import math

class TelloController(Node):
    def __init__(self):
        super().__init__('square')

        # Controller parameters
        self.kp_x = 0.5
        self.kp_y = 0.5

        self.max_cmd = 0.20
        self.position_tolerance = 0.1

        self.sample_time = 0.05

        self.waypoints = [
            ('MOVING_LEFT',     0.00, 0.30),
            ('MOVING_FORWARD',  0.30, 0.30),
            ('MOVING_RIGHT',    0.30, 0.00),
            ('MOVING_BACKWARD', 0.00, 0.00)
        ]

        self.current_wp = 0

        # Drone position
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

        # ArUco localization
        self.camera_position = None

        self.initial_position = None

        self.pose_received = False
        self.new_pose = False

        # Tello telemetry
        self.flight_received = False

        # Flight control
        self.takeoff_ok = False
        self.state = 'WAIT_DATA'

        self.goal_samples = 0
        self.required_samples = 5

        #Aruco loss during control
        self.missing_pose_cycles = 0
        self.max_missing_pose_cycles = 50

        self.timer = self.create_timer(self.sample_time, self.timer_cb)

        self.flight_sub = self.create_subscription(FlightData, '/flight_data', self.flight_callback, 10)
        self.response_sub = self.create_subscription(TelloResponse, '/tello_response', self.response_callback, 10)
        self.pose_sub = self.create_subscription(PoseStamped, '/tello/aruco_pose', self.pose_callback, 10)

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.x_pub = self.create_publisher(Float32, '/tello/x', 10)
        self.y_pub = self.create_publisher(Float32, '/tello/y', 10)

        self.tello_client = self.create_client(TelloAction, '/tello_action')
        while not self.tello_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for Tello service...')

        self.get_logger().info('Tello square controller initialized')

    def timer_cb(self):
        self.get_logger().info(
            f'z: {self.z:.3f} m | '
            f'state: {self.state} | '
            f'takeoff_ok: {self.takeoff_ok} | '
            f'ArUco: {self.pose_received} | '
            f'x: {self.x:.2f} | '
            f'y: {self.y:.2f} | '
        )

        # WAIT_DATA
        if self.state == 'WAIT_DATA':
            if not self.flight_received:
                return

            self.state = 'TAKING_OFF'
            self.send_action('takeoff')
            return

        if self.state in ('DONE', 'ERROR', 'LANDING'):
            return

        # TAKING_OFF
        if self.state == 'TAKING_OFF':
            if self.takeoff_ok and self.z >= 0.50:
                self.state = 'MOVING_LEFT'
                self.get_logger().info('Starting lateral movement')
            return

        # MOVE SQUARE
        if self.state in ('MOVING_LEFT', 'MOVING_FORWARD', 'MOVING_RIGHT', 'MOVING_BACKWARD'):
            if self.initial_position is None:
                self.send_control(0.0, 0.0)
                return

            # Check for new ArUco measurements
            if self.new_pose:
                self.new_pose = False
                self.missing_pose_cycles = 0

            else:
                self.missing_pose_cycles += 1

                if self.missing_pose_cycles >= 10:
                    self.send_control(0.0, 0.0)

                if self.missing_pose_cycles >= self.max_missing_pose_cycles:
                    self.get_logger().warn('ArUco localization lost. Landing...')
                    self.land()
                return

            self.control()

    def flight_callback(self, msg):
        self.z = msg.h / 100.0
        self.flight_received = True

    def pose_callback(self, msg):
        # Camera position relative to ArUco
        self.camera_position = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

        # Camera orientation
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w

        # Normalize quaternion
        norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)

        if norm < 1e-6:
            return

        self.pose_received = True

        if self.state not in ('MOVING_LEFT', 'MOVING_FORWARD', 'MOVING_RIGHT', 'MOVING_BACKWARD'):
            return

        # First ArUco detection during lateral movement
        if self.initial_position is None:
            self.initial_position = self.camera_position
            
            self.x = 0.0
            self.y = 0.0

            self.get_logger().info('ArUco detected! Initial position saved')
            self.new_pose = True
            return

        # Relative displacement
        self.x = self.camera_position[0] - self.initial_position[0]
        self.y = self.camera_position[1] - self.initial_position[1]

        # New ArUco position received
        self.new_pose = True

        # Publish X
        msg_x = Float32()
        msg_x.data = float(self.x)
        self.x_pub.publish(msg_x)

        # Publish Y position
        msg_y = Float32()
        msg_y.data = float(self.y)
        self.y_pub.publish(msg_y)

    def control(self):
        state, x_sp, y_sp = self.waypoints[self.current_wp]

        error_x = x_sp - self.x
        error_y = y_sp - self.y

        p_x = self.kp_x * error_x
        p_y = self.kp_y * error_y

        command_x = max(-self.max_cmd, min(self.max_cmd, p_x))
        command_y = max(-self.max_cmd, min(self.max_cmd, p_y))

        if (abs(error_x) < self.position_tolerance and abs(error_y) < self.position_tolerance):
            self.send_control(0.0, 0.0)
            self.goal_samples += 1

            if self.goal_samples >= self.required_samples:

                self.get_logger().info(f'Waypoint {self.current_wp + 1} reached!')

                self.current_wp += 1
                self.goal_samples = 0

                if self.current_wp >= len(self.waypoints):
                    self.get_logger().info('Square completed!')
                    self.land()
                    return
            
                self.state = self.waypoints[self.current_wp][0]
                self.get_logger().info(f'Starting {self.state}')
            return
        else:
            self.goal_samples = 0

        self.send_control(command_x, command_y)

        self.get_logger().info(
            f'{state} | '
            f'x_sp: {x_sp:.2f} | '
            f'y_sp: {y_sp:.2f} | '
            f'x: {self.x:.2f} | '
            f'y: {self.y:.2f} | '
            f'error_x: {error_x:.3f} | '
            f'error_y: {error_y:.3f} | '
            f'cmd_x: {command_x:.3f} | '
            f'cmd_y: {command_y:.3f}'
        )

    def send_control(self, command_x, command_y):
        msg = Twist()

        msg.linear.x = float(command_x)
        msg.linear.y = float(command_y)
        msg.linear.z = 0.0

        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0

        self.cmd_vel_pub.publish(msg)

    def send_action(self, command):
        request = TelloAction.Request()
        request.cmd = command

        future = self.tello_client.call_async(request)
        future.add_done_callback(lambda f: self.action_callback(f, command))

        self.get_logger().info(f'Sending command: {command}')

    def action_callback(self, future, command):
        try:
            result = future.result()
            if result.rc != 1:

                self.get_logger().error(f'Service rejected {command}: {result.rc}')
                self.send_control(0.0, 0.0)

                if command != 'land':
                    self.land()
                else:
                    self.state = 'ERROR'

        except Exception as e:
            self.get_logger().error(f'Service error: {e}')
            self.send_control(0.0, 0.0)

            if command != 'land':
                self.land()
            else:
                self.state = 'ERROR'

    def response_callback(self, msg):
        if self.state not in ('TAKING_OFF', 'LANDING'):
            return

        response = msg.str.strip().lower()

        if msg.rc != 1 or response != 'ok':
            self.get_logger().error(f'Tello error: {msg.str}')

            if self.state == 'TAKING_OFF':
                self.land()
            else:
                self.state = 'ERROR'

            return

        if self.state == 'TAKING_OFF':
            self.takeoff_ok = True
            self.get_logger().info('Takeoff completed!')

        elif self.state == 'LANDING':
            self.get_logger().info('Landing completed!')
            self.state = 'DONE'

    def land(self):
        if self.state in ('LANDING', 'DONE'):
            return

        self.send_control(0.0, 0.0)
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
        node.get_logger().info('Aterrizaje de seguridad...')
        if (rclpy.ok() and node.tello_client.service_is_ready() and node.state not in ('DONE', 'WAIT_DATA', 'LANDING')):
            node.send_control(0.0, 0.0)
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

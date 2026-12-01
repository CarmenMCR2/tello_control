import rclpy
from rclpy.node import Node
from rclpy.time import Time
from collections import deque
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException


class TelloArucoLocalisation(Node):

    def __init__(self):
        super().__init__('tello_aruco_localisation')

        # Parameters
        self.declare_parameter('marker_id', 9)
        self.declare_parameter('camera_frame', 'camera_frame')

        marker_id = self.get_parameter('marker_id').value
        self.marker_frame = f'marker_{marker_id}'

        self.camera_frame = self.get_parameter('camera_frame').value

        self.sample_time = 0.01
        self.data_timeout = 2

        # Position
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

        # Moving Average Filter
        self.window_size = 3

        self.x_window = deque(maxlen=self.window_size)
        self.y_window = deque(maxlen=self.window_size)
        self.z_window = deque(maxlen=self.window_size)

        # Detection validation
        self.last_tf_stamp = None
        self.last_raw_position = None
        self.max_position_jump = 0.30

        # TF listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publisher
        self.pose_pub = self.create_publisher(PoseStamped, '/tello/aruco_pose', 10)

        # Timer
        self.timer = self.create_timer(self.sample_time, self.timer_cb)
        self.last_log_time = self.get_clock().now()

        self.get_logger().info('Tello ArUco localisation initialized')

    def timer_cb(self):

        try:
            # Camera pose relative to marker
            transform = self.tf_buffer.lookup_transform(self.marker_frame, self.camera_frame, Time())

        except TransformException:
            return

        now = self.get_clock().now()
        tf_time = Time.from_msg(transform.header.stamp)

        # Ignore stale detections
        elapsed = (now - tf_time).nanoseconds / 1e9

        if elapsed > self.data_timeout or elapsed < -0.1:
            return

        # Process each TF measurement only once
        tf_stamp = tf_time.nanoseconds

        if self.last_tf_stamp == tf_stamp:
            return

        self.last_tf_stamp = tf_stamp

        # Read position
        aruco_x = transform.transform.translation.x
        aruco_y = transform.transform.translation.y
        aruco_z = transform.transform.translation.z

        # Coordinate transformation
        raw_x = -aruco_z
        raw_y = -aruco_x
        raw_z = -aruco_y

        # Reject sudden measurement jumps
        if self.last_raw_position is not None:

            last_x, last_y, last_z = self.last_raw_position

            '''if (abs(raw_x - last_x) > self.max_position_jump or
                    abs(raw_y - last_y) > self.max_position_jump or
                    abs(raw_z - last_z) > self.max_position_jump):

                self.get_logger().warn('Invalid ArUco position jump')
                return'''

        self.last_raw_position = (raw_x, raw_y, raw_z)

        # Add measurements to windows
        self.x_window.append(raw_x)
        self.y_window.append(raw_y)
        self.z_window.append(raw_z)

        # Moving Average Filter
        self.x = sum(self.x_window) / len(self.x_window)
        self.y = sum(self.y_window) / len(self.y_window)
        self.z = sum(self.z_window) / len(self.z_window)

        # Publish pose
        msg = PoseStamped()

        msg.header = transform.header
        msg.header.frame_id = self.marker_frame

        msg.pose.position.x = self.x
        msg.pose.position.y = self.y
        msg.pose.position.z = self.z

        msg.pose.orientation = transform.transform.rotation

        self.pose_pub.publish(msg)

        # Log every 0.5 seconds
        log_elapsed = (now - self.last_log_time).nanoseconds / 1e9

        if log_elapsed >= 0.5:
            self.get_logger().info(
                f'x: {self.x:.3f} m | '
                f'y: {self.y:.3f} m | '
                f'z: {self.z:.3f} m'
            )
            self.last_log_time = now


def main(args=None):

    rclpy.init(args=args)
    node = TelloArucoLocalisation()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

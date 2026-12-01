import rclpy
import numpy as np
import transforms3d
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import Buffer, TransformListener,TransformException, TransformBroadcaster, StaticTransformBroadcaster


class TelloArucoLocalisation(Node):

    def __init__(self):
        super().__init__('tello_aruco_localisation')

        # Parameters
        self.declare_parameter('camera_frame', 'camera_frame')
        self.camera_frame = self.get_parameter('camera_frame').value

        self.map_frame = 'map'
        self.sample_time = 0.01
        self.data_timeout = 0.5
        self.max_time_difference = 0.15

        self.R_wall = np.array([
            [0.0, 0.0, -1.0],
            [-1.0, 0.0,  0.0],
            [0.0, 1.0, 0.0]
        ])

        self.R_right_wall = np.array([
            [ -1.0,  0.0, 0.0],
            [ 0.0,  0.0, 1.0],
            [ 0.0, 1.0, 0.0]
        ])

        self.R_left_wall = np.array([
            [ 1.0,  0.0, 0.0],
            [ 0.0,  0.0, -1.0],
            [ 0.0, 1.0, 0.0]
        ])

        self.R_back_wall = np.array([
            [ 0.0,  0.0, 1.0],
            [ 1.0,  0.0, 0.0],
            [ 0.0, 1.0, 0.0]
        ])

        self.markers = {
            9: {'position': [0.76, 0.0, 0.80], 'rotation': self.R_wall},
            8: {'position': [0.0, -1.14, 0.80], 'rotation': self.R_right_wall},
            4: {'position': [0.0, 1.14, 0.80], 'rotation': self.R_left_wall},
            5: {'position': [-0.76, 0.0, 0.80], 'rotation': self.R_back_wall}
            }

        # Position
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

        # Detection validation
        self.last_tf_stamp = {marker_id: None for marker_id in self.markers}

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        # Publisher
        self.pose_pub = self.create_publisher(PoseStamped, '/tello/aruco_pose', 10)

        # Publish known marker positions
        self.publish_marker_transforms()

        # Timer
        self.timer = self.create_timer(self.sample_time, self.timer_cb)

        self.last_log_time = self.get_clock().now()

        self.get_logger().info('Tello multi-ArUco localisation initialized')

    # Homogeneous transformation matrix
    def homogeneous_matrix(self, position, rotation):
        T = np.eye(4)
        T[:3, :3] = rotation
        T[:3, 3] = position
        return T

    # Quaternion to rotation matrix
    def quaternion_to_matrix(self, q):
        quaternion = [q.w, q.x, q.y, q.z]
        return transforms3d.quaternions.quat2mat(quaternion)

    # Publish static marker frames
    def publish_marker_transforms(self):
        transforms = []
        for marker_id, marker_data in self.markers.items():
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.map_frame

            # Separate frames from detector frames
            t.child_frame_id = (f'reference_marker_{marker_id}')

            position = marker_data['position']
            rotation = marker_data['rotation']

            t.transform.translation.x = float(position[0])
            t.transform.translation.y = float(position[1])
            t.transform.translation.z = float(position[2])

            q = transforms3d.quaternions.mat2quat(rotation)

            t.transform.rotation.w = float(q[0])
            t.transform.rotation.x = float(q[1])
            t.transform.rotation.y = float(q[2])
            t.transform.rotation.z = float(q[3])

            transforms.append(t)

        self.static_tf_broadcaster.sendTransform(transforms)

    # Get camera pose from one marker
    def get_marker_measurement(self, marker_id, now):
        marker_frame = f'marker_{marker_id}'

        try:
            transform = self.tf_buffer.lookup_transform(marker_frame, self.camera_frame, Time())
        except TransformException:
            return None

        tf_time = Time.from_msg(transform.header.stamp)
        elapsed = (now - tf_time).nanoseconds / 1e9

        # Ignore stale measurements
        if elapsed > self.data_timeout or elapsed < -0.1:
            return None

        # Process each TF measurement only once
        tf_stamp = tf_time.nanoseconds

        if self.last_tf_stamp[marker_id] == tf_stamp:
            return None

        # Camera position relative to marker
        p_marker_camera = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z
        ])

        # Camera orientation relative to marker
        R_marker_camera = self.quaternion_to_matrix(transform.transform.rotation)

        # T_marker_camera
        T_marker_camera = self.homogeneous_matrix(p_marker_camera, R_marker_camera)

        # Known marker pose in map
        marker_data = self.markers[marker_id]
        T_map_marker = self.homogeneous_matrix(marker_data['position'], marker_data['rotation'])

        # T_map_camera = T_map_marker * T_marker_camera
        T_map_camera = (T_map_marker @ T_marker_camera)

        self.last_tf_stamp[marker_id] = tf_stamp

        return {
            'position': T_map_camera[:3, 3].copy(),
            'rotation': T_map_camera[:3, :3].copy(),
            'stamp': tf_stamp,
            'marker_id': marker_id
        }

    def timer_cb(self):
        now = self.get_clock().now()
        measurements = []

        # Get measurements from all markers
        for marker_id in self.markers:
            measurement = self.get_marker_measurement(marker_id, now)
            if measurement is not None:
                measurements.append(measurement)

        if not measurements:
            return

        # Use measurements close in time
        newest_stamp = max(m['stamp'] for m in measurements)

        valid_measurements = []

        for m in measurements:
            time_difference = (newest_stamp - m['stamp']) / 1e9

            if time_difference <= self.max_time_difference:
                valid_measurements.append(m)

        measurements = valid_measurements

        # Position fusion
        positions = np.array([m['position'] for m in measurements])

        # Equal weights initially
        fused_position = np.mean(positions, axis=0)

        raw_x = float(fused_position[0])
        raw_y = float(fused_position[1])
        raw_z = float(fused_position[2])

        # Position without moving average
        self.x = raw_x
        self.y = raw_y
        self.z = raw_z

        # Orientation
        orientation_measurement = max(measurements, key=lambda m: m['stamp'])
        R_map_camera = orientation_measurement['rotation']
        q = transforms3d.quaternions.mat2quat(R_map_camera)

        # Publish PoseStamped
        msg = PoseStamped()

        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.map_frame

        msg.pose.position.x = self.x
        msg.pose.position.y = self.y
        msg.pose.position.z = self.z

        msg.pose.orientation.w = float(q[0])
        msg.pose.orientation.x = float(q[1])
        msg.pose.orientation.y = float(q[2])
        msg.pose.orientation.z = float(q[3])

        self.pose_pub.publish(msg)

        # Broadcast estimated camera transform
        t = TransformStamped()

        t.header = msg.header
        t.child_frame_id = 'tello_camera_estimate'

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = self.z

        t.transform.rotation = msg.pose.orientation

        self.tf_broadcaster.sendTransform(t)

        # Log every 0.5 seconds
        log_elapsed = (now - self.last_log_time).nanoseconds / 1e9

        if log_elapsed >= 0.5:
            used_markers = [m['marker_id'] for m in measurements]

            self.get_logger().info(
                f'ArUcos: {used_markers} | '
                f'x: {self.x:.3f} m | '
                f'y: {self.y:.3f} m | '
                f'z: {self.z:.3f} m')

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

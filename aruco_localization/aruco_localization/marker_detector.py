import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge, CvBridgeError
from rclpy.qos import qos_profile_sensor_data
import yaml


path_to_poses_yaml = '/ros2_ws/robotics_with_romi/romi_gazebo/markers/poses.yaml'

def make_transform(R, t):
    # Build a 4x4 homogeneous transform:
    #   [ R R R | t ]
    #   [ R R R | t ]
    #   [ R R R | t ]
    #   [ 0 0 0 | 1 ]
    T = np.eye(4)          # 4x4 identity -> bottom row is already [0,0,0,1]
    T[0:3, 0:3] = R        # top-left 3x3 block  (rows 0-2, cols 0-2)
    T[0:3, 3] = t        # last column, first 3 rows
    return T

def yaw_from_rotation(R):
    # Heading of a frame = angle of its x arrow (column 0) in the world x-y plane.
    return np.arctan2(R[1,0], R[0,0])

class MarkerDetector(Node):
    def __init__(self):
        super().__init__('marker_detector')
        self.get_logger().info('Marker detector started')

        self.bridge = CvBridge()

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create()

        self.create_subscription(Image,'/model/romi/camera', self.image_callback, qos_profile_sensor_data)

        self.debug_pub = self.create_publisher(Image, '/aruco/debug_image', 1)

        self.create_subscription(CameraInfo, '/model/romi/camera_info', self.info_callback, qos_profile_sensor_data)

        with open(path_to_poses_yaml) as f:
            self.data = yaml.safe_load(f)

        self.markers = {}
        self.camera_matrix = None
        self.dist_coeffs = None


        for m in self.data['markers']:
            # --- Piece 7: build T_world_marker (pose of marker in world) ---
            position = np.array(m['position'])
            out = np.array(m['normal'])               # marker z arrow, in world axes
            up = np.array([0,0,1])                # marker y arrow, in world axes
            right = np.cross(up, out)        # marker x arrow (order matters!)
            R = np.column_stack([right, up, out])   # columns = marker x, y, z arrows
            T_world_marker = make_transform(R, position)

            self.markers[m['id']] = {
                'position' : m['position'],
                'normal' : m['normal'],
                'T_world_marker' : T_world_marker,
            }

        self.marker_size = self.data['marker_size_m']

        self.get_logger().info(f'Loaded {len(self.markers)} markers, size {self.marker_size} m')

        # --- Piece 8a: T_robot_cam (pose of camera OPTICAL frame in ROBOT frame) ---
        # Same idea as Piece 7: columns of R = the camera's arrows, written in robot axes.
        cam_x = np.array([0,-1,0])   # camera +x (right)   as a robot-frame arrow
        cam_y = np.array([0,0,-1])   # camera +y (down)    as a robot-frame arrow
        cam_z = np.array([1,0,0])    # camera +z (forward) as a robot-frame arrow
        R_robot_cam = np.column_stack([cam_x, cam_y, cam_z])
        t_robot_cam = np.array([0.07, 0, 0.045])   # camera position on the robot, in metres
        self.T_robot_cam = make_transform(R_robot_cam, t_robot_cam)


    def image_callback(self,msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f'Conversion failed: {e}')
            return

        if self.camera_matrix is None:
            return

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

        corners, ids, rejected = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)

            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, self.marker_size, self.camera_matrix, self.dist_coeffs)

            poses = []   # one robot-pose estimate per known marker
            for marker_id, rvec, tvec in zip(ids.flatten(),rvecs, tvecs):
                cv2.drawFrameAxes(cv_image, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.1)

                if marker_id not in self.markers:   # unknown ID -> no world pose to use
                    continue

                # --- Piece 8b: T_cam_marker (pose of marker in CAMERA frame) ---
                R_cam_marker, _ = cv2.Rodrigues(rvec)
                T_cam_marker = make_transform(R_cam_marker, tvec[0])   # tvec has shape (1,3)

                # --- Piece 8c: chain the transforms -> robot pose in WORLD ---
                T_world_marker = self.markers[marker_id]['T_world_marker']
                T_world_robot = T_world_marker @ np.linalg.inv(T_cam_marker) @ np.linalg.inv(self.T_robot_cam)
                rx = T_world_robot[0,3]
                ry = T_world_robot[1,3]
                rtheta = yaw_from_rotation(T_world_robot[0:3, 0:3])
                poses.append(f'{marker_id}: x {rx:.2f}, y {ry:.2f}, θ {np.degrees(rtheta):.1f}°')

            if poses:
                self.get_logger().info('ROBOT POSE  ' + ' | '.join(poses), throttle_duration_sec=1.0)

        out = self.bridge.cv2_to_imgmsg(cv_image, 'bgr8')

        out.header = msg.header
        self.debug_pub.publish(out)

    def info_callback(self, msg):
        if self.camera_matrix is not None:
            return
        self.camera_matrix = np.array(msg.k).reshape(3,3)

        self.dist_coeffs = np.array(msg.d)

        self.get_logger().info('Camera intrinsics received')

        

def main():
    rclpy.init()
    node = MarkerDetector()

    try: 
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    

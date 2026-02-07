#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
import numpy as np
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation as R

# Elimina estas importaciones que ya no se usan
# from tf2_ros import TransformBroadcaster
# from gazebo_msgs.msg import ModelStates
# from geometry_msgs.msg import TransformStamped

class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')

        self.path_pub = self.create_publisher(Path, '/trajectory_path', 10)
        self.marker_pub = self.create_publisher(Marker, '/visualization_marker', 10)
        
        # Un solo timer es suficiente si la trayectoria no cambia
        self.timer_ = self.create_timer(1.0, self.publish_trajectory)

        # Elimina todo lo relacionado al TF Broadcaster
        # self.tf_broadcaster = TransformBroadcaster(self)
        # self.create_subscription(
        #     ModelStates,
        #     '/gazebo/model_states',
        #     self.on_model_states,
        #     10
        # )

        # Puntos de control para curva Bézier


        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )




        self.num_points = 50
        self.offset = np.array([2.0, 1.0, 0.0])
        self.control_pts = [
            np.array([0.0, 0.0, 0.0]) + self.offset,
            np.array([0.0, 1.0, 0.0]) + self.offset,
            np.array([0.0, 1.5, 0.0]) + self.offset,
            np.array([2.0, 2.0, 0.0]) + self.offset
        ]

    def odom_callback(self, msg):
        x=msg.pose.pose.position.x
        y=msg.pose.pose.position.y
        z=msg.pose.pose.position.z
        self.offset=np.array([x, y, z])
        quat_du=msg.pose.pose.orientation
        quaternion = [quat_du.x, quat_du.y, quat_du.z, quat_du.w]
        r = R.from_quat(quaternion)
        euler = r.as_euler('zyx', degrees=True)
        yaw = euler[0]
        self.control_pts = [
            self.rotar_en_z(np.array([0.0, 0.0, 0.0]),yaw) + self.offset,
            self.rotar_en_z(np.array([0.0, 1.0, 0.0]),yaw)+ self.offset,
            self.rotar_en_z(np.array([0.0, 1.5, 0.0]),yaw)+ self.offset,
            self.rotar_en_z(np.array([2.0, 2.0, 0.0]),yaw)+ self.offset
        ]
        print(yaw)
        self.destroy_subscription(self.subscription)


    def bernstein(self, i, n, t):
        return math.comb(n, i) * (t**i) * ((1 - t)**(n - i))

    def bezier_curve(self, pts, N):
        n = len(pts) - 1
        curve = []
        for t in np.linspace(0, 1, N):
            p = np.zeros(3)
            for i, P in enumerate(pts):
                p += self.bernstein(i, n, t) * P
            curve.append(p)
        return curve

    # Unifica los dos publishers en una sola función
    def publish_trajectory(self):
        now = self.get_clock().now().to_msg()
        puntos_bezier = self.bezier_curve(self.control_pts, self.num_points + 1)
        
        # Publicar Path
        path = Path()
        path.header.frame_id = "odom"
        path.header.stamp = now
        for p in puntos_bezier:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)
        self.get_logger().info('Trayectoria Bézier publicada (Path)')

        # Publicar Marker
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.header.stamp = now
        marker.ns = 'trayectoria'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.02
        marker.color.r = 1.0
        marker.color.a = 1.0
        for x, y, z in puntos_bezier:
            marker.points.append(Point(x=x, y=y, z=z))
        self.marker_pub.publish(marker)
        self.get_logger().info('Trayectoria Bézier publicada (Marker)')
    
    # Elimina la función on_model_states
    # def on_model_states(self, msg: ModelStates):
    #     ...
    def rotar_en_z(self,punto, angulo_grados):
        theta = np.radians(angulo_grados)
        Rz = np.array([
            [np.cos(theta), -np.sin(theta), 0],
            [np.sin(theta),  np.cos(theta), 0],
            [0,              0,             1]
        ])
        punto = np.array(punto)
        return Rz @ punto    
    

# El main no cambia
def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
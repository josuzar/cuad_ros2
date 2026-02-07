#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import numpy as np
from tf2_ros import TransformBroadcaster
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TransformStamped

class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')

        self.publisher_ = self.create_publisher(Path, '/trajectory_path', 10)

        # Timer para publicar la trayectoria periódicamente
        self.timer_ = self.create_timer(1.0, self.publish_path)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self.on_model_states,
            10
        )


        # Punto de inicio (posición actual del robot, ejemplo: centro)
        self.start = np.array([0.0, 0.0, 0.0])  # x, y, z

        # Punto objetivo (puedes cambiar esto)
        self.goal = np.array([1.0, 0.0, 0.0])   # x, y, z

        self.num_points = 50  # cantidad de puntos intermedios

    def publish_path(self):
        path_msg = Path()
        path_msg.header.frame_id = "odom"  # Usa el mismo frame que RViz2
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for i in range(self.num_points + 1):
            t = i / self.num_points
            interp = (1 - t) * self.start + t * self.goal
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = float(interp[0])
            pose.pose.position.y = float(interp[1])
            pose.pose.position.z = float(interp[2])
            pose.pose.orientation.w = 1.0  # sin rotación
            path_msg.poses.append(pose)

        self.publisher_.publish(path_msg)
        self.get_logger().info('Trayectoria publicada')
        
    def on_model_states(self, msg: ModelStates):
        # Ajusta 'Cuad_dog' al nombre real de tu entidad en Gazebo
        if 'Cuad_dog' not in msg.name:
            return
        idx = msg.name.index('Cuad_dog')
        pose = msg.pose[idx]

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'        # o 'odom', como prefieras
        t.child_frame_id = 'base_link'
        t.transform.translation = pose.position
        t.transform.rotation = pose.orientation

        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

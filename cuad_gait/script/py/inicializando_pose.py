#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class InitPosePublisher(Node):
    def __init__(self):
        super().__init__('init_pose_publisher')

        self.publisher_ = self.create_publisher(
            JointTrajectory,
            '/joint_group_effort_controller/joint_trajectory',
            10
        )

        self.timer = self.create_timer(1.0, self.publish_initial_pose)

    def publish_initial_pose(self):
        msg = JointTrajectory()
        msg.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz',
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de',
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz',
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]

        point = JointTrajectoryPoint()
        point.positions = [
            0.0, 0.2, -0.5,
            0.0, 0.2, -0.5,
            0.0, 0.2, -0.5,
            0.0, 0.2, -0.5
        ]
        point.time_from_start.sec = 1
        msg.points = [point]

        self.publisher_.publish(msg)
        self.get_logger().info("🦿 Posición inicial publicada")
        self.destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = InitPosePublisher()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()

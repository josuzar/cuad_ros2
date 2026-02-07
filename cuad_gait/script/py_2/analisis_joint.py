#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math

class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.publisher = self.create_publisher(JointTrajectory, '/joint_group_effort_controller/joint_trajectory', 10)
        self.timer = self.create_timer(0.1, self.publish_trajectory)
        self.counter = 0

        self.joint_names = [
            "torso_cadera_back_iz", "cadera_antebrazo_back_iz", "antebrazo_brazo_back_iz",
            "torso_cadera_back_de", "cadera_antebrazo_back_de", "antebrazo_brazo_back_de",
            "torso_cadera_ade_iz", "cadera_antebrazo_ade_iz", "antebrazo_brazo_ade_iz",
            "torso_cadera_ade_de", "cadera_antebrazo_ade_de", "antebrazo_brazo_ade_de"
        ]

    def publish_trajectory(self):
        msg = JointTrajectory()
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        pos = [0.0] * 12
        pos[2] = 0.5 * math.sin(self.counter * 0.1)  # solo una articulación
        point.positions = pos
        point.time_from_start = Duration(sec=1, nanosec=0)

        msg.points.append(point)
        self.publisher.publish(msg)

        self.counter += 1
        self.get_logger().info(f'Publishing trajectory point {self.counter}')

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()
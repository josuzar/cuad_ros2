#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import numpy as np


class VerticalStanceController(Node):
    """
    Control vertical mínimo tipo CHAMP:
    - regula la altura del torso
    - modifica suavemente referencias articulares
    - el JointTrajectoryController genera el torque
    """

    def __init__(self):
        super().__init__('vertical_stance_controller')

        # --------------------
        # Parámetros
        # --------------------
        self.declare_parameter('z_ref', 0.32)     # altura deseada del torso [m]
        self.declare_parameter('alpha', 0.02)     # ganancia de corrección (MUY pequeña)
        self.declare_parameter('dt', 0.01)

        self.z_ref = self.get_parameter('z_ref').value
        self.alpha = self.get_parameter('alpha').value
        self.dt = self.get_parameter('dt').value

        # Articulaciones que afectan la altura (ajusta si deseas)
        self.joints = [
            'cadera_antebrazo_back_iz',
            'antebrazo_brazo_back_iz',
            'cadera_antebrazo_back_de',
            'antebrazo_brazo_back_de',
            'cadera_antebrazo_ade_iz',
            'antebrazo_brazo_ade_iz',
            'cadera_antebrazo_ade_de',
            'antebrazo_brazo_ade_de',
        ]

        # Estado
        self.q_ref = {j: 0.0 for j in self.joints}
        self.z = None

        # ROS
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.pub = self.create_publisher(
            JointTrajectory,
            '/joint_group_effort_controller/joint_trajectory',
            10
        )

        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info("VerticalStanceController activo (modo CHAMP-like).")

    # --------------------
    # Callbacks
    # --------------------
    def odom_cb(self, msg):
        self.z = msg.pose.pose.position.z

    # --------------------
    # Control loop
    # --------------------
    def control_loop(self):
        if self.z is None:
            return

        # Error vertical
        ez = self.z_ref - self.z

        # Corrección suave
        dq = self.alpha * ez

        for j in self.joints:
            self.q_ref[j] += dq

        # Construir trayectoria
        traj = JointTrajectory()
        traj.joint_names = self.joints

        point = JointTrajectoryPoint()
        point.positions = [self.q_ref[j] for j in self.joints]
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = int(self.dt * 1e9)

        traj.points.append(point)

        self.pub.publish(traj)


def main():
    rclpy.init()
    node = VerticalStanceController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

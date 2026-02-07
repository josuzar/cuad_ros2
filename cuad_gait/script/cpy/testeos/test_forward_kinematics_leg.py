#!/usr/bin/env python3
"""
Nodo ROS 2 para testear la cinemática directa de una pierna.

NO controla el robot.
NO publica comandos.
SOLO valida ForwardKinematicsLeg en ejecución.
"""

import rclpy
from rclpy.node import Node
import numpy as np

from adaptar.conf_robot import RobotConfig
from adaptar.urdf_loader import URDFLoader
from model.forward_kinematics_leg import ForwardKinematicsLeg

from visualizar.marker_publisher import MarkerPublisher

class FKLegTestNode(Node):

    def __init__(self):
        super().__init__('fk_leg_test_node')
        self.marker_pub = MarkerPublisher(node=self,
                                          topic="/fk_leg_markers", 
                                          frame_id="base_link")

        # -----------------------------
        # Parámetros ROS
        # -----------------------------
        self.declare_parameter('leg_name', 'ade_de')
        self.declare_parameter('theta_hip', 0.0)
        self.declare_parameter('theta_thigh', 0.2)
        self.declare_parameter('theta_shank', -0.5)
        self.declare_parameter('dt', 0.5)
        leg_name = self.get_parameter('leg_name').value
        dt = float(self.get_parameter('dt').value)
            # 'ade_iz':  [0.3, 0.2, -0.5],
        # -----------------------------
        # Cargar configuración
        # -----------------------------
        self.get_logger().info('Cargando configuración del robot...')

        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.joints_map = self.config.get_legs_joints()
        self.urdf = URDFLoader(pkg= 'cuad_description',
                               urdf_file = 'descripcion_robot_modelo_contacto_geometria.urdf',
                               joints_map  = self.joints_map)

        # -----------------------------
        # Instanciar FK
        # -----------------------------
        self.fk = ForwardKinematicsLeg(
            robot_config=self.config,
            urdf_loader=self.urdf,
            leg_name=leg_name
        )

        self.get_logger().info(f'FK inicializada para pierna: {leg_name}')

        # -----------------------------
        # Timer
        # -----------------------------
        self.timer = self.create_timer(dt, self.timer_cb)

    def timer_cb(self):

        theta = [
            float(self.get_parameter('theta_hip').value),
            float(self.get_parameter('theta_thigh').value),
            float(self.get_parameter('theta_shank').value)
        ]

        fk_points = self.fk.compute(theta)

        self.get_logger().info(
            f"\nFK RESULTADO:\n"
            f"  hip   : {fk_points['hip']}\n"
            f"  thigh : {fk_points['thigh']}\n"
            f"  shank : {fk_points['shank']}\n"
            f"  foot  : {fk_points['foot']}\n"
        )
        
        self.marker_pub.publish_sphere(
            position=fk_points["hip"],
            marker_id=0,
            color=(1, 0, 0),
            ns="hip"
        )

        self.marker_pub.publish_sphere(
            position=fk_points["thigh"],
            marker_id=1,
            color=(0, 1, 0),
            ns="thigh"
        )

        self.marker_pub.publish_sphere(
            position=fk_points["shank"],
            marker_id=2,
            color=(0, 0, 1),
            ns="shank"
        )

        self.marker_pub.publish_sphere(
            position=fk_points["foot"],
            marker_id=3,
            color=(1, 1, 0),
            ns="foot"
        )


def main():
    rclpy.init()
    node = FKLegTestNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

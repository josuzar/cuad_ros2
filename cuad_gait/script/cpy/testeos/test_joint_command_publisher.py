#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from control.JointCommandPublisher import JointCommandPublisher

class TestJointPublisher(Node):
    def __init__(self):
        super().__init__('test_joint_publisher')

        # Mapa mínimo de articulaciones (3 DOF por pierna)
        self.legs_joints = {
            'back_iz': [
                'torso_cadera_back_iz',
                'cadera_antebrazo_back_iz',
                'antebrazo_brazo_back_iz',
                'brazo_back_iz_final_joint'
            ],
            'back_de': [
                'torso_cadera_back_de',
                'cadera_antebrazo_back_de',
                'antebrazo_brazo_back_de',
                'brazo_back_de_final_joint'
            ],
            'ade_iz': [
                'torso_cadera_ade_iz',
                'cadera_antebrazo_ade_iz',
                'antebrazo_brazo_ade_iz',
                'brazo_ade_iz_final_joint'
            ],
            'ade_de': [
                'torso_cadera_ade_de',
                'cadera_antebrazo_ade_de',
                'antebrazo_brazo_ade_de',
                'brazo_ade_de_final_joint'
            ],
        }


        self.pub = JointCommandPublisher(
            node=self,
            legs_joints=self.legs_joints,
            dt_s=0.01,
            n_interp=3
        )

        self.create_timer(1.0, self.send_test)

    def send_test(self):
        angulos = {
            'back_iz': [0.0, 0.2, -0.5],
            'back_de': [0.0, 0.2, -0.5],
            'ade_iz':  [0.30, 0.2, -0.5],
            'ade_de':  [0.0, 0.2, -0.5],
        }

        self.get_logger().info("📤 Publicando JointTrajectory de prueba")
        self.pub.publish(angulos)

def main():
    rclpy.init()
    node = TestJointPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

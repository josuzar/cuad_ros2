#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np

# Clases tuyas
from adaptar.conf_robot import RobotConfig
from adaptar.urdf_loader import URDFLoader
from model.inverse_kinematics_leg import InverseKinematicsLegged


class IKTestNode(Node):

    def __init__(self):
        super().__init__('ik_test_node')



        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.joints_map = self.config.get_legs_joints()
        self.urdf = URDFLoader(pkg= 'cuad_description',
                               urdf_file = 'descripcion_robot_modelo_contacto_geometria.urdf',
                               joints_map  = self.joints_map)

        # --- Instanciar IK ---
        self.ik = InverseKinematicsLegged(
            legs_joints=self.joints_map,
            joint_origins=self.urdf.listado_vector_final_joints,
            link_offsets=self.urdf.link_offsets
        )

        # --- Target de prueba ---
        # self.leg_test = "ade_iz"
        # self.target_test = np.array([ -0.16383539,  0.14585606, -0.19707 ])
        
        
        self.leg_test = "ade_de"
        self.target_test = np.array([ 0.093423,    0.14585606, -0.22082005 ])
 
        # Ejecutar test cada 1 s
        self.create_timer(1.0, self.test_step)

    def test_step(self):
        data = self.ik.pierna(self.leg_test, self.target_test)

        self.get_logger().info(
            f"Test IK | leg={self.leg_test} | target={self.target_test.tolist()}"
        )

        self.get_logger().info(
            f"Resultado pierna(): {data}"
        )
        
        self.get_logger().info(
            print()
        )

def main(args=None):
    rclpy.init(args=args)
    node = IKTestNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

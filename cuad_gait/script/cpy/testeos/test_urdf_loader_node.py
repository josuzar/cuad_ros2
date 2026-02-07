#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np

from adaptar.urdf_loader import URDFLoader


class TestURDFLoaderNode(Node):

    def __init__(self):
        super().__init__('test_urdf_loader')

        JOINTS_MAP = {
            "back_iz": [
                "torso_cadera_back_iz",
                "cadera_antebrazo_back_iz",
                "antebrazo_brazo_back_iz",
                "brazo_back_iz_final_joint"
            ],
            "back_de": [
                "torso_cadera_back_de",
                "cadera_antebrazo_back_de",
                "antebrazo_brazo_back_de",
                "brazo_back_de_final_joint"
            ],
            "ade_iz": [
                "torso_cadera_ade_iz",
                "cadera_antebrazo_ade_iz",
                "antebrazo_brazo_ade_iz",
                "brazo_ade_iz_final_joint"
            ],
            "ade_de": [
                "torso_cadera_ade_de",
                "cadera_antebrazo_ade_de",
                "antebrazo_brazo_ade_de",
                "brazo_ade_de_final_joint"
            ]
        }

        self.get_logger().info("Iniciando test URDFLoader...")

        urdf = URDFLoader(
            pkg="cuad_description",
            urdf_file="descripcion_robot_modelo_contacto_geometria.urdf",
            joints_map=JOINTS_MAP
        )

        # -------------------------
        # TEST 
        # -------------------------
        print(urdf.listado_vector_final_joints)
        print(urdf.Calculo_offset_urdf(JOINTS_MAP))
        # -------------------------
        # TEST 1
        # -------------------------
        for leg, joints in JOINTS_MAP.items():
            for j in joints:
                assert j in urdf.listado_vector_final_joints, f"Joint {j} no existe"
                v = urdf.listado_vector_final_joints[j]
                assert v.shape == (3,)
                assert np.all(np.isfinite(v))

        self.get_logger().info("TEST 1 OK: joints cargados")

        # -------------------------
        # TEST 2
        # -------------------------
        for leg in JOINTS_MAP:
            θ1, θ2, l1, l2, l0 = urdf.link_offsets[leg]
            assert l0 > 0 and l1 > 0 and l2 > 0
            assert np.isfinite(θ1) and np.isfinite(θ2)

            self.get_logger().info(
                f"{leg} | θ1={θ1:.3f}, θ2={θ2:.3f}, "
                f"l0={l0:.3f}, l1={l1:.3f}, l2={l2:.3f}"
            )

        self.get_logger().info("TEST 2 OK: offsets geométricos")

        self.get_logger().info("✅ URDFLoader FUNCIONAL")


def main():
    rclpy.init()
    node = TestURDFLoaderNode()
    rclpy.spin_once(node)
    node.destroy_node()


if __name__ == "__main__":
    main()

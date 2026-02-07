#!/usr/bin/env python3
import os
import xml.etree.ElementTree as ET
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory

class DirectKinematicsNode(Node):
    def __init__(self):
        super().__init__('direct_kinematics_node')
        # Nombre del joint padre cuyo ángulo es θ₁
        self.parent_joint = 'cadera_antebrazo_back_iz'
        # Nombre del joint hijo cuyo punto queremos en el torso
        self.child_joint = 'antebrazo_brazo_back_iz'

        # Carga del URDF y extracción de posiciones xyz
        self.joints_xyz = self.load_joints_xyz()

        # Para la extremidad trasera izquierda (índice 1)
        # posición de la cadera respecto al torso:
        self.p_parent = self.joints_xyz[1][0]    # joints_xyz[1][0] → [x_t, y_t, z_t]
        print( self.p_parent )
        # posición del antebrazo respecto a la cadera:
        self.p_local  = np.append(self.joints_xyz[1][1], 1.0)  # homogeneizar [x, y, z, 1]
        print(self.p_local)
        # Suscripción al tópico /joint_states
        self.create_subscription(JointState, '/joint_states', self.cb_joint_states, 10)

    def load_joints_xyz(self):
        # --- tu código URDF intacto hasta llenar joints_xyz dict ---
        package_name = "cuad_description"
        urdf_filename = "descripcion_robot.urdf"
        urdf_path = os.path.join(
            get_package_share_directory(package_name),
            "description/urdf",
            urdf_filename)
        tree = ET.parse(urdf_path)
        root = tree.getroot()

        joints = []
        for joint in root.findall('joint'):
            name = joint.get('name')
            origin = joint.find('origin')
            xyz = [0.0,0.0,0.0]
            if origin is not None:
                xyz = [float(x) for x in origin.get('xyz','0 0 0').split()]
            joints.append((name, xyz))

        # clasificar por extremidad
        joints_xyz = {i:[] for i in range(5)}
        extremidad_map = {
          'torso_cadera_back_iz':1,'cadera_antebrazo_back_iz':1,
          'antebrazo_brazo_back_iz':1,'brazo_back_iz_final_joint':1,
          # … resto …
        }
        for name,xyz in joints:
            if name in extremidad_map:
                joints_xyz[ extremidad_map[name] ].append(np.array(xyz))

        # convertir a arrays numpy
        for k in joints_xyz:
            joints_xyz[k] = np.array(joints_xyz[k])
        return joints_xyz

    def cb_joint_states(self, msg: JointState):
        # 1) extraer θ₁
        try:
            idx = msg.name.index(self.parent_joint)
            theta1 = msg.position[idx-1]
        except ValueError:
            self.get_logger().warn(f"No está {self.parent_joint} en joint_states")
            return

        # 2) construir T_y(θ₁) + traslación p_parent
        c, s = np.cos(theta1), np.sin(theta1)
        x_t,y_t,z_t = self.p_parent
        T = np.array([
            [ c, 0,  s, x_t],
            [ 0, 1,  0, y_t],
            [-s, 0,  c, z_t],
            [ 0, 0,  0,   1]
        ])

        # 3) transformar el punto local
        p_global = T @ self.p_local

        # 4) resultado
        x,y,z,_ = p_global
        self.get_logger().info(
            f"[Cinemática directa] antebrazo_brazo_back_iz en torso: "
            f"x={x:.5f}, y={y:.5f}, z={z:.5f}"
            f" joint={theta1:.5f}"
        )

def main(args=None):
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()

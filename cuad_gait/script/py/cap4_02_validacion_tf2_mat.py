#!/usr/bin/env python3
import os
import xml.etree.ElementTree as ET
import numpy as np
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped

import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from collections import deque

class DirectKinematicsNode(Node):
    def __init__(self):
        super().__init__('direct_kinematics_node')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joint_chains = {
            'back_iz': ['torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz', 'brazo_back_iz_final_joint'],
            'back_de': ['torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de', 'brazo_back_de_final_joint'],
            'ade_iz':  ['torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz', 'brazo_ade_iz_final_joint'],
            'ade_de':  ['torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de', 'brazo_ade_de_final_joint'],
        }

        self.joints_xyz = self.load_joints_xyz()
        self.positions = {}   # Guarda posiciones calculadas de cada pierna
        self.error_log = deque(maxlen=400)  # Últimos 400 errores (~4s a 0.01s)
        self.timer_plot = self.create_timer(2.0, self.plot_error)  # Cada 2 segundos
        self.create_subscription(JointState, '/joint_states', self.cb_joint_states, 10)
        self.timer = self.create_timer(0.001, self.read_tf)
        plt.ion()  # Modo interactivo para gráficos

    def load_joints_xyz(self):
        package_name = "cuad_description"
        urdf_filename = "descripcion_robot.urdf"
        urdf_path = os.path.join(get_package_share_directory(package_name), "description/urdf", urdf_filename)

        tree = ET.parse(urdf_path)
        root = tree.getroot()
        joints = {}
        for joint in root.findall('joint'):
            name = joint.get('name')
            origin = joint.find('origin')
            xyz = [0.0, 0.0, 0.0]
            if origin is not None:
                xyz = [float(x) for x in origin.get('xyz', '0 0 0').split()]
            joints[name] = np.array(xyz)
        return joints

    def cb_joint_states(self, msg: JointState):
        # Solo analizamos una pierna, por ejemplo, 'back_de'
        leg = 'back_de'
        joints = self.joint_chains[leg]
        try:
            theta1_idx = msg.name.index(joints[0])
            theta2_idx = msg.name.index(joints[1])
            theta3_idx = msg.name.index(joints[2])
            theta1 = msg.position[theta1_idx]
            theta2 = msg.position[theta2_idx]
            theta3 = msg.position[theta3_idx]
        except ValueError:
            self.get_logger().warn(f"Articulaciones faltantes en joint_states para {leg}")
            return

        p_parent = self.joints_xyz[joints[0]]
        p_mid = self.joints_xyz[joints[1]]
        p_next = self.joints_xyz[joints[2]]
        p_foot = self.joints_xyz[joints[3]]

        T1 = self.matriz_homogenea_y(theta1, p_parent)
        pos_mid_global = T1 @ np.append(p_mid, 1.0)

        T2 = self.matriz_homogenea_x(theta2, p_mid)
        T12 = T1 @ T2
        pos_next_global = T12 @ np.append(p_next, 1.0)

        T3 = self.matriz_homogenea_x(theta3, p_next)
        T_final = T12 @ T3
        pos_foot_global = T_final @ np.append(p_foot, 1.0)

        self.positions[leg] = pos_foot_global[:3]  # Guarda solo la posición del pie final

    def read_tf(self):
        leg = 'back_de'
        tf_link = 'brazo_back_de_final'
        try:
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'base_link', tf_link, rclpy.time.Time())
            t = trans.transform.translation
            tf_pos_rviz2 = np.array([t.x, t.y, t.z])

            # Compara solo si ya se calculó la posición cinemática
            if leg in self.positions:
                pos_cal = self.positions[leg]
                error = np.linalg.norm(tf_pos_rviz2 - pos_cal)
                self.error_log.append(error)
                self.get_logger().info(
                    f"[{leg}] TF: {tf_pos_rviz2} | Kin: {pos_cal} | Error: {error:.10f}"
                )
                # Guarda en archivo para análisis externo
        except Exception as e:
            self.get_logger().warn(f"No se encontró la transformación: {e}")

    def plot_error(self):
        if not self.error_log:
            return
        plt.clf()
        plt.plot(list(self.error_log), marker='o', linestyle='-', label='Error Euclidiano')
        plt.title("Error cinemática directa vs TF (cada 2s)")
        plt.xlabel("Muestras (cada 0.01s)")
        plt.ylabel("Error (m)")
        plt.grid()
        plt.legend()
        plt.tight_layout()
        plt.pause(0.001)

    def matriz_homogenea_y(self, theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return np.array([
            [ c, 0,  s, x],
            [ 0, 1,  0, y],
            [-s, 0,  c, z],
            [ 0, 0,  0, 1]
        ])

    def matriz_homogenea_x(self, theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return np.array([
            [ 1,  0,  0, x],
            [ 0,  c, -s, y],
            [ 0,  s,  c, z],
            [ 0,  0,  0, 1]
        ])

def main(args=None):
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()

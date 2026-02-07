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

        self.joint_pairs = {
            'back_iz': ['torso_cadera_back_iz', 'cadera_antebrazo_back_iz'],
            'back_de': ['torso_cadera_back_de', 'cadera_antebrazo_back_de'],
            'ade_iz':  ['torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz'],
            'ade_de':  ['torso_cadera_ade_de', 'cadera_antebrazo_ade_de'],
        }

        self.joints_xyz = self.load_joints_xyz()
        print(self.joints_xyz)

        # Suscripción al tópico /joint_states
        self.create_subscription(JointState, '/joint_states', self.cb_joint_states, 10)

    def load_joints_xyz(self):
        package_name = "cuad_description"
        urdf_filename = "descripcion_robot.urdf"
        urdf_path = os.path.join(get_package_share_directory(package_name), "description/urdf", urdf_filename)

        tree = ET.parse(urdf_path)
        root = tree.getroot()

        joints = []
        for joint in root.findall('joint'):
            name = joint.get('name')
            origin = joint.find('origin')
            xyz = [0.0, 0.0, 0.0]
            if origin is not None:
                xyz = [float(x) for x in origin.get('xyz', '0 0 0').split()]
            joints.append((name, xyz))

        extremidad_map = {
            'torso_cadera_back_iz':1,
            'cadera_antebrazo_back_iz':1,
            'torso_cadera_back_de':2,
            'cadera_antebrazo_back_de':2,
            'torso_cadera_ade_iz':3,
            'cadera_antebrazo_ade_iz':3,
            'torso_cadera_ade_de':4,
            'cadera_antebrazo_ade_de':4,
        }

        joints_xyz = {i:[] for i in range(1, 5)}
        for name, xyz in joints:
            if name in extremidad_map:
                joints_xyz[extremidad_map[name]].append(np.array(xyz))

        for k in joints_xyz:
            joints_xyz[k] = np.array(joints_xyz[k])

        return joints_xyz

    def cb_joint_states(self, msg: JointState):
        for leg, (joint_parent, joint_child) in self.joint_pairs.items():
            try:
                idx = msg.name.index(joint_parent)
                theta = msg.position[idx]
            except ValueError:
                self.get_logger().warn(f"No está {joint_parent} en joint_states")
                continue

            leg_idx = {'back_iz':1, 'back_de':2, 'ade_iz':3, 'ade_de':4}[leg]

            p_parent = self.joints_xyz[leg_idx][0]
            p_child_local = np.append(self.joints_xyz[leg_idx][1], 1.0)

            T = self.matriz_homogenea(theta, p_parent)
            p_global = T @ p_child_local

            self.get_logger().info(
                f"[{leg}] {joint_child} en torso: x={p_global[0]:.5f}, y={p_global[1]:.5f}, z={p_global[2]:.5f} | theta={theta:.5f}"
            )

    def matriz_homogenea(self, theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return np.array([
            [ c, 0,  s, x],
            [ 0, 1,  0, y],
            [-s, 0,  c, z],
            [ 0, 0,  0, 1]
        ])

def main(args=None):
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()

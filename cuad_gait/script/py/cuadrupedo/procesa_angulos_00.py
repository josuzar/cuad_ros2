#!/usr/bin/env python3
import numpy as np
from sensor_msgs.msg import JointState

from cuadrupedo.GeometriaRobot import GeometriaRobot

class ProcesadorDeAngulos:
    def __init__(self, node, joint_origins, legs_joints):
        self.node = node
        self.joint_origins = joint_origins  # Posiciones xyz del URDF
        self.legs_joints = legs_joints      # Diccionario de articulaciones por pierna
        self.angles = {}                    # Ángulos actuales por pierna
        self.positions = {}                 # Posiciones espaciales de las articulaciones.
       
        # Estados iniciales
        self.initial_angles = None
        self.initial_positions = None
        self.t0_sim = None
        self.t_last_sim = None

  
        # Último mensaje almacenado
        self._last_msg = None



    def _callback(self, msg: JointState):
        # Guardar última lectura
        self.last_msg = msg
        if self.initial_angles is  None:
            self.posicionEslabonesAngulos(self.last_msg)
            self.initial_angles=self.angles
            self.initial_positions=self.positions
            #print(" estamos dentro del _callbak primero :",self.initial_angles)
            # print(" estamos dentro del _callbak primero :",self.initial_positions)



    def posicionEslabonesAngulos(self, msg: JointState):
        # Procesa el mensaje /joint_states para reconstruir la pose de cada pierna
        for leg, joints in self.legs_joints.items():
            try:
                # Obtener ángulos actuales desde el mensaje
                theta1 = msg.position[msg.name.index(joints[0])]
                theta2 = msg.position[msg.name.index(joints[1])]
                theta3 = msg.position[msg.name.index(joints[2])]
            except ValueError:
                print(f"[Procesador] Articulaciones faltantes en joint_states para {leg}")
                continue

            # Posiciones base desde URDF
            p_base = self.joint_origins[joints[0]]
            p_joint1 = self.joint_origins[joints[1]]
            p_joint2 = self.joint_origins[joints[2]]
            p_foot = self.joint_origins[joints[3]]

            # Aplicación de cinemática directa usando matrices homogéneas
            T1 = GeometriaRobot.matriz_homogenea_y(theta1, p_base)
            T2 = GeometriaRobot.matriz_homogenea_x(theta2, p_joint1)
            T3 = GeometriaRobot.matriz_homogenea_x(theta3, p_joint2)

            T12 = T1 @ T2
            T_final = T12 @ T3

            # Calcula posiciones intermedias y final del pie
            pos_joint1_CentroTorso = T1 @ np.append(p_joint1, 1.0)
            pos_joint2_CentroTorso = T12 @ np.append(p_joint2, 1.0)
            pos_foot_CentroTorso = T_final @ np.append(p_foot, 1.0)

            # Almacena los resultados para uso posterior
            self.angles[leg] = [theta1, theta2, theta3]
            self.positions[leg] = [
                p_base,
                pos_joint1_CentroTorso[:3],
                pos_joint2_CentroTorso[:3],
                pos_foot_CentroTorso[:3]
            ]
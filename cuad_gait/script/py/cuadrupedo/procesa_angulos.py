#!/usr/bin/env python3
import numpy as np
from sensor_msgs.msg import JointState
from cuadrupedo.GeometriaRobot import GeometriaRobot


class ProcesadorDeAngulos:
    def __init__(self, node, joint_origins, legs_joints):
        self.node = node
        self.joint_origins = joint_origins      # Posiciones xyz del URDF
        self.legs_joints = legs_joints          # Diccionario de articulaciones por pierna
        self.angles = {}                        # Ángulos actuales por pierna
        self.positions = {}                     # Posiciones espaciales de las articulaciones

        # Estados iniciales
        self.initial_angles = None
        self.initial_positions = None
        self.t0_sim = None
        self.t_last_sim = None

        # Último mensaje almacenado
        self._last_msg = None


    # -------------------------------------------------------------
    # NUEVA FUNCIÓN → obtiene los ángulos θ1, θ2, θ3 desde JointState
    # -------------------------------------------------------------
    def obtener_angulos(self, msg: JointState) -> dict:
        """
        Extrae los ángulos de cada pierna desde el mensaje /joint_states.
        Retorna un diccionario {leg: [θ1, θ2, θ3]}.
        """
        angulos = {}
        for leg, joints in self.legs_joints.items():
            try:
                theta1 = msg.position[msg.name.index(joints[0])]
                theta2 = msg.position[msg.name.index(joints[1])]
                theta3 = msg.position[msg.name.index(joints[2])]
                angulos[leg] = [theta1, theta2, theta3]
            except ValueError:
                print(f"[Procesador] Articulaciones faltantes en joint_states para {leg}")
                continue
        return angulos


    # -------------------------------------------------------------
    # FUNCION MODIFICADA → recibe los ángulos en lugar del mensaje
    # -------------------------------------------------------------
    def posicionEslabonesAngulos(self, angulos: dict):
        """
        Calcula la posición espacial de cada articulación usando cinemática directa,
        a partir de los ángulos proporcionados.
        """
        for leg, thetas in angulos.items():
            theta1, theta2, theta3 = thetas
            joints = self.legs_joints[leg]

            # Posiciones base desde URDF
            p_base = self.joint_origins[joints[0]]
            p_joint1 = self.joint_origins[joints[1]]
            p_joint2 = self.joint_origins[joints[2]]
            p_foot = self.joint_origins[joints[3]]

            # Cinemática directa con matrices homogéneas
            T1 = GeometriaRobot.matriz_homogenea_y(theta1, p_base)
            T2 = GeometriaRobot.matriz_homogenea_x(theta2, p_joint1)
            T3 = GeometriaRobot.matriz_homogenea_x(theta3, p_joint2)

            T12 = T1 @ T2
            T123 = T12 @ T3
  
            # Posiciones intermedias y final del pie en el marco torso
            pos_joint1_CentroTorso = T1 @ np.append(p_joint1, 1.0)
            pos_joint2_CentroTorso = T12 @ np.append(p_joint2, 1.0)
            pos_foot_CentroTorso = T123 @ np.append(p_foot, 1.0)


            # Almacenar resultados
            self.angles[leg] = [theta1, theta2, theta3]
            self.positions[leg] = [
                p_base,
                pos_joint1_CentroTorso[:3],
                pos_joint2_CentroTorso[:3],
                pos_foot_CentroTorso[:3]
            ]


    # -------------------------------------------------------------
    # CALLBACK MODIFICADO → usa las dos funciones anteriores
    # -------------------------------------------------------------
    
    
    
    
    def _callback(self, msg: JointState):
        self._last_msg = msg
    
    
    def actualizar_estado_actual(self):
        if self._last_msg is None:
            return False

        angulos = self.obtener_angulos(self._last_msg)
        self.posicionEslabonesAngulos(angulos)

        if self.initial_positions is None:
            self.initial_angles = self.angles.copy()
            self.initial_positions = self.positions.copy()
            print("✅ Postura inicial registrada")

        return True

    
    
    # def _callback(self, msg: JointState):
    #     """
    #     Llamado cada vez que llega un mensaje de /joint_states.
    #     Al primer mensaje, calcula los ángulos y posiciones iniciales.
    #     """
    #     self.last_msg = msg
    #     angulos = self.obtener_angulos(msg)               # Paso 1: leer ángulos
    #     self.posicionEslabonesAngulos(angulos) 
    #     if self.initial_positions is None:
    #         angulos = self.obtener_angulos(msg)               # Paso 1: leer ángulos
    #         self.posicionEslabonesAngulos(angulos)            # Paso 2: calcular posiciones
    #         self.initial_angles = self.angles
    #         self.initial_positions = self.positions

    #         print("✅ Postura inicial registrada (ángulos + posiciones).")
            
    
    # ## falta generar una función que actualice los ángulos y posiciones


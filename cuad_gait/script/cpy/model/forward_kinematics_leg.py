#!/usr/bin/env python3
"""
Cinemática directa de una pierna de robot cuadrúpedo.

Integra:
- RobotConfig  (estructura lógica)
- URDFLoader   (geometría física)
- Transformaciones (álgebra SE(3))

No depende de ROS.
"""

import numpy as np
from typing import Dict, List

from model.transformaciones import Transformaciones as Tf
from adaptar.conf_robot import RobotConfig
from adaptar.urdf_loader import URDFLoader


class ForwardKinematicsLeg:
    """
    Implementa la cinemática directa para una pierna 3-DOF.
    """

    def __init__(
        self,
        robot_config: RobotConfig,
        urdf_loader: URDFLoader,
        leg_name: str
    ):
        """
        Parámetros
        ----------
        robot_config : RobotConfig
            Mapeo lógico de joints por pierna.
        urdf_loader : URDFLoader
            Proporciona los orígenes de joints desde URDF.
        leg_name : str
            Nombre de la pierna (ej. 'ade_iz').
        """

        self.leg_name = leg_name

        # joints ordenados de la pierna
        self.leg_joints: List[str] = robot_config.get_legs_joints()[leg_name]

        # orígenes geométricos (URDF)
        self.joint_origins: Dict[str, np.ndarray] = urdf_loader.listado_vector_final_joints

        # extraer vectores fijos:Tener en cuenta que le pasamso nombre de las articuaciones
        # Cada ariculación une dos segmentos, S1-A-S2, el vector Va de S2 a S1, teniendo 
        # en cuenta que S1 es el parent y S2 es el child, acá el vector va del sistema 
        # S2 y va a finaliza en S1, ahora si lo vemos caso contrario, entonces Es un vector 
        # que va de S1 y llega a S2, pero ya traye el signo negativo.
        self.p_hip   = self.joint_origins[self.leg_joints[0]] #Torso-Cadera. Mide de la cadera al torso.
        self.p_thigh = self.joint_origins[self.leg_joints[1]] #Cadera-Antebraz. Mide del Antebraz a la Cadera.
        self.p_shank = self.joint_origins[self.leg_joints[2]] #Antebraz-Brazo. Mide del Brazo al Antebraz.
        self.p_foot  = self.joint_origins[self.leg_joints[3]] #Brazo-pie. Mide del pie al Brazo.

    # --------------------------------------------------
    # Cinemática directa
    # --------------------------------------------------
    
    
    
    
    def compute(self, theta: List[float]) -> Dict[str, np.ndarray]:
        """
        Calcula la cinemática directa de la pierna.

        Parámetros
        ----------
        theta : list[float]
            [theta_hip, theta_thigh, theta_shank] en radianes.

        Retorna
        -------
        dict[str, np.ndarray]
            Posiciones 3D de:
            - hip
            - thigh
            - shank
            - foot
        """

        theta_hip, theta_thigh, theta_shank = theta

        # Transformaciones homogéneas
        T_hip   = Tf.Ty(theta_hip,   self.p_hip) # Con la multiplicación del vector Cad-Antebraz,da  la posición del final de la cadera(inici de antebrazo) respecto al torso.
        T_thigh = Tf.Tx(theta_thigh, self.p_thigh)
        T_shank = Tf.Tx(theta_shank, self.p_shank)

        # Composición
        T_hip_thigh = Tf.compose(T_hip, T_thigh) #Con la mult del vector Ant-braz,da  la pos final del Antebraz(inici de brazo) respecto al torso.
        T_total     = Tf.compose(T_hip_thigh, T_shank) #Con la mult del vector braz-pie,da  la pos final del brazo(inici de pie) respecto al torso.

        # Evaluación de puntos
        p_hip   = self.p_hip
        p_thigh = Tf.aplicar(T_hip,   self.p_thigh)
        p_shank = Tf.aplicar(T_hip_thigh, self.p_shank)
        p_foot  = Tf.aplicar(T_total, self.p_foot)

        return {
            "hip":   p_hip,
            "thigh": p_thigh,
            "shank": p_shank,
            "foot":  p_foot
        }

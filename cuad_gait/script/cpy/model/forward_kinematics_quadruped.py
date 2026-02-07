#!/usr/bin/env python3
from __future__ import annotations
from typing import Dict, List

from model.forward_kinematics_leg import ForwardKinematicsLeg


class ForwardKinematicsQuadruped:
    """
    Orquestador de cinemática directa para robot cuadrúpedo.

    - Reutiliza la cinemática directa de una pierna.
    - Coordina las cuatro piernas.
    - No introduce modelo geométrico adicional.
    """

    def __init__(self, fk_legs: Dict[str, ForwardKinematicsLeg]):
        """
        Parámetros
        ----------
        fk_legs : dict[str, ForwardKinematicsLeg]
            Diccionario con una instancia FK por pierna:
            {
                'ade_iz': ForwardKinematicsLeg(...),
                'ade_de': ForwardKinematicsLeg(...),
                'back_iz': ForwardKinematicsLeg(...),
                'back_de': ForwardKinematicsLeg(...)
            }
        """
        self.fk_legs = fk_legs

    def compute(self,
                joint_angles: Dict[str, List[float]]
                ) -> Dict[str, Dict[str, object]]:
        """
        Calcula la cinemática directa para todas las piernas.

        Parámetros
        ----------
        joint_angles : dict[str, list[float]]
            Ángulos articulares por pierna:
            {
                'ade_iz': [θ1, θ2, θ3],
                'ade_de': [θ1, θ2, θ3],
                ...
            }

        Retorna
        -------
        dict[str, dict]
            Posiciones 3D de cada eslabón por pierna:
            {
                'ade_iz': {
                    'hip':   np.ndarray,
                    'thigh': np.ndarray,
                    'shank': np.ndarray,
                    'foot':  np.ndarray
                },
                ...
            }
        """

        if not joint_angles:
            return {}

        posiciones_totales: Dict[str, Dict[str, object]] = {}

        for leg, theta in joint_angles.items():
            if leg not in self.fk_legs:
                continue

            posiciones_totales[leg] = self.fk_legs[leg].compute(theta)

        return posiciones_totales

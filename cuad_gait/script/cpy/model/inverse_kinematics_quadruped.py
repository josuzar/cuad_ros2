#!/usr/bin/env python3
from __future__ import annotations
import numpy as np
from typing import Dict, List

from model.inverse_kinematics_leg import InverseKinematicsLegged


class InverseKinematicsQuadruped:
    """
    Orquestador de cinemática inversa para robot cuadrúpedo.

    - Reutiliza la cinemática inversa de una pierna.
    - No contiene modelo matemático adicional.
    - Coordina las cuatro piernas mediante diccionarios.
    """

    def __init__(self, ik_leg: InverseKinematicsLegged):
        """
        Parámetros
        ----------
        ik_leg : InverseKinematicsLegged
            Instancia de cinemática inversa por pierna.
        """
        self.ik_leg = ik_leg

    def solve(self, targets: Dict[str, np.ndarray]) -> Dict[str, List[float]]:
        """
        Calcula la cinemática inversa para todas las piernas.

        Parámetros
        ----------
        targets : dict[str, np.ndarray]
            Diccionario de objetivos por pierna:
            {
                'back_iz': [x, y, z],
                'back_de': [x, y, z],
                'ade_iz': [x, y, z],
                'ade_de': [x, y, z]
            }
        Retorna
        -------
        dict[str, list[float]]
            Ángulos articulares por pierna:
            {
                'ade_iz': [θ1, θ2, θ3],
                ...
            }
        """

        if not targets:
            return {}

        angulos_totales: Dict[str, List[float]] = {}

        for leg, target in targets.items():
            resultado = self.ik_leg.pierna(leg, target)

            # Se asume que pierna() retorna [θ1, θ2, θ3]
            if resultado:
                angulos_totales[leg] = resultado

        return angulos_totales

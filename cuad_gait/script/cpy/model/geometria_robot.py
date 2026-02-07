#!/usr/bin/env python3
import numpy as np
import math


class GeometriaRobot:
    """
    Operaciones geométricas usadas en cinemática de robots.
    No contiene matrices homogéneas.
    """

    @staticmethod
    def distancia_xyz(p1: np.ndarray, p2: np.ndarray) -> float:
        return float(np.linalg.norm(p2 - p1))

    @staticmethod
    def distancia_xz(p1: np.ndarray, p2: np.ndarray) -> float:
        dx = float(p2[0] - p1[0])
        dz = float(p2[2] - p1[2])
        return math.hypot(dx, dz)

    @staticmethod
    def angulo_por_ley_del_coseno(a: float, b: float, c: float) -> float:
        """
        Retorna el ángulo opuesto al lado a.
        """
        cos_val = (b**2 + c**2 - a**2) / (2 * b * c)
        cos_val = max(-1.0, min(1.0, cos_val))
        return math.acos(cos_val)

#!/usr/bin/env python3
"""
Álgebra de transformaciones homogéneas SE(3).

Incluye:
- Rotaciones elementales Tx, Ty, Tz
- Composición de transformaciones
- Aplicación a puntos

Matemática pura, sin semántica de robot.
"""

import numpy as np
import math


class Transformaciones:
    """
    Operadores matemáticos generales para cinemática.
    No dependen del robot.
    """

    # -------------------------
    # Rotaciones elementales
    # -------------------------
    @staticmethod
    def _precalc(theta, xyz):
        c, s = math.cos(theta), math.sin(theta)
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        return c, s, x, y, z

    @staticmethod
    def Tx(theta, xyz):
        """Rotación roll (X) + traslación."""
        c, s, x, y, z = Transformaciones._precalc(theta, xyz)
        return np.array([
            [1.0, 0.0, 0.0, x],
            [0.0,  c, -s,  y],
            [0.0,  s,  c,  z],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)

    @staticmethod
    def Ty(theta, xyz):
        """Rotación pitch / avance (Y) + traslación."""
        c, s, x, y, z = Transformaciones._precalc(theta, xyz)
        return np.array([
            [ c, 0.0,  s,  x],
            [0.0, 1.0, 0.0, y],
            [-s, 0.0,  c,  z],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)

    @staticmethod
    def Tz(theta, xyz):
        """Rotación yaw (Z) + traslación."""
        c, s, x, y, z = Transformaciones._precalc(theta, xyz)
        return np.array([
            [ c, -s, 0.0, x],
            [ s,  c, 0.0, y],
            [0.0, 0.0, 1.0, z],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)

    # -------------------------
    # Álgebra homogénea
    # -------------------------
    @staticmethod
    def identidad():
        return np.eye(4, dtype=float)
    
    @staticmethod
    def norma3(v: np.ndarray) -> float:
        return float(np.linalg.norm(v))

    @staticmethod
    def compose(*Ts):
        """
        Producto encadenado:
        T = T1 @ T2 @ ... @ Tn
        """
        T = Transformaciones.identidad()
        for Ti in Ts:
            T = T @ Ti
        return T

    @staticmethod
    def aplicar(T, p):
        """
        Aplica transformación homogénea a punto 3D.
        """
        p_h = np.array([p[0], p[1], p[2], 1.0], dtype=float)
        p_t = T @ p_h
        return p_t[:3]

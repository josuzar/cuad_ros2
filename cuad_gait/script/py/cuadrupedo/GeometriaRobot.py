#!/usr/bin/env python3
import numpy as np
import math


class GeometriaRobot:
    @staticmethod
    def _precalcular(theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return c, s, x, y, z

    @staticmethod
    def matriz_homogenea_x(theta, xyz):
        c, s, x, y, z = GeometriaRobot._precalcular(theta, xyz)
        return np.array([
            [ 1,  0,  0, x],
            [ 0,  c, -s, y],
            [ 0,  s,  c, z],
            [ 0,  0,  0, 1]
        ])

    @staticmethod
    def matriz_homogenea_y(theta, xyz):
        c, s, x, y, z = GeometriaRobot._precalcular(theta, xyz)
        return np.array([
            [ c, 0,  s, x],
            [ 0, 1,  0, y],
            [-s, 0,  c, z],
            [ 0, 0,  0, 1]
        ])

    @staticmethod
    def matriz_homogenea_z(theta, xyz):
        c, s, x, y, z = GeometriaRobot._precalcular(theta, xyz)
        return np.array([
            [ c, -s,  0, x],
            [ s,  c,  0, y],
            [ 0,  0,  1, z],
            [ 0,  0,  0, 1]
        ])

    @staticmethod
    def distancia_xz(p1, p2):
        dx = p2[0] - p1[0]
        dz = p2[2] - p1[2]
        return math.sqrt(dx**2 + dz**2)

    @staticmethod
    def distancia_xyz(p1, p2):
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        dz = p2[2] - p1[2]
        return math.sqrt(dx**2 + dy**2 + dz**2)

    @staticmethod
    def calcular_angulo__coseno(a, b, c):
        try:
            cos_angulo = (b**2 + c**2 - a**2) / (2 * b * c)
            return math.acos(cos_angulo)
        except ValueError:
            raise ValueError("Los lados no forman un triángulo válido.")
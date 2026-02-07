#!/usr/bin/env python3
import math
class JointPositionGenerator:
    t: float  #por cada ejecución debo suponer que avanza un milisegundo
    joint: float
    def __init__(self):
        self.t = 0.0
        self.joint = 0.0
        self.joint_total = []
    
    def update_positions(self):
        # Simula que cada llamada avanza 1 ms.
        # self.t = 1 / 1000  # Incremento de 1 ms
        # Cálculo sencillo: mueve el joint con una función cosenoidal.
        # self.joint = -0.3 * math.cos(2 * math.pi * self.t / 1) + 0.3
        self.joint=0.4
        # Actualiza la lista de posiciones (ajusta según tus joints reales)
        self.joint_total = [
            0.0, -self.joint, self.joint,   # Grupo 1
            0.0, 0.0, 0.0,                  # Grupo 2
            0.0, 0.0, 0.0,                  # Grupo 3
            0.0, -self.joint, self.joint     # Grupo 4
        ]
        return self.joint_total
#!/usr/bin/env python3
import rclpy
import numpy as np
from enum import Enum

# IMPORTAMOS LA CLASE BASE QUE ACABAS DE CREAR
# Asumiendo que están en la misma carpeta o paquete python correctamente instalado
from quadruped_base import QuadrupedBase 

# Definimos los estados posibles del robot
class RobotState(Enum):
    INIT = 0
    STAND = 1
    TROT = 2

class LocomotionNode(QuadrupedBase):
    """
    Este nodo HEREDA toda la configuración de QuadrupedBase.
    Aquí solo nos preocupamos por MOVER las patas.
    """
    def __init__(self):
        # 1. Inicializa la base (Carga URDF, IK, etc.)
        super().__init__('locomotion_node')
        
        # 2. Configuración de la Marcha
        self.state = RobotState.INIT
        self.t = 0.0
        self.freq_trote = 2.0  # Hz
        self.altura_paso = 0.05 # Metros
        self.largo_paso = 0.00  # Metros (0 = trotar en el sitio)

        # 3. Timer del Bucle de Control (50 Hz = 0.02s)
        self.timer = self.create_timer(0.02, self.control_loop)
        
        self.get_logger().info("LOCOMOTION: Iniciado. Pasando a STAND.")
        self.state = RobotState.STAND

    def control_loop(self):
        """ Bucle principal: Se ejecuta 50 veces por segundo """
        
        # --- ESTADO 1: STAND (Quieto) ---
        if self.state == RobotState.STAND:
            # Enviamos siempre la posición HOME calculada en la base
            # Esto mantiene al robot rígido y corrige si algo lo empuja
            angulos = self.ik_solver.solve(self.pies_home)
            self.enviar_angulos.publish(angulos)
            
            # (Aquí podrías poner un condicional para cambiar a TROT)
            # if self.alguna_variable_joystick: self.state = RobotState.TROT

        # --- ESTADO 2: TROT (Moviéndose) ---
        elif self.state == RobotState.TROT:
            # 1. Calcular dónde deben estar los pies en este instante 't'
            pies_objetivo = self.calcular_curvas_trote(self.t)
            
            # 2. Calcular Ángulos (IK)
            angulos = self.ik_solver.solve(pies_objetivo)
            
            # 3. Publicar
            if angulos:
                self.enviar_angulos.publish(angulos)
            
            # 4. Avanzar el tiempo
            self.t += 0.02

    def calcular_curvas_trote(self, t_actual):
        """ 
        Genera la trayectoria de cada pata basándose en self.pies_home 
        """
        next_pies = {}
        
        # Para cada pata...
        for leg_name, pos_home in self.pies_home.items():
            # pos_home es [x, y, z] iniciales
            
            # Definir fases: Diagonales juntas
            # Pata 1 y 4 (fase 0), Pata 2 y 3 (fase PI)
            if leg_name in ['ade_iz', 'back_de']:
                fase = 0.0
            else:
                fase = np.pi # Desfasadas 180 grados

            # Argumento del seno
            omega = 2 * np.pi * self.freq_trote * t_actual + fase
            
            # Calcular offsets (Senoide simple para empezar)
            # Solo levantamos la pata si el seno es positivo
            seno_val = np.sin(omega)
            
            offset_z = 0.0
            if seno_val > 0:
                offset_z = seno_val * self.altura_paso

            # Crear nueva posición
            next_pies[leg_name] = np.array([
                pos_home[0],            # X (Añadir movimiento adelante aquí luego)
                pos_home[1],            # Y
                pos_home[2] + offset_z  # Z (Arriba/Abajo)
            ])
            
        return next_pies

def main():
    rclpy.init()
    node = LocomotionNode() # Ejecutamos el HIJO
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
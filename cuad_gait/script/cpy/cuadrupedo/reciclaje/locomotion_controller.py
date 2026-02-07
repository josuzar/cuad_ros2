import rclpy
from rclpy.node import Node
import numpy as np
import time
from rclpy.parameter import Parameter



# Importaciones de TU estructura
# --- Clases propias ---
from planning.sim_time_monitor import SimTimeMonitor
from adaptar.conf_robot import RobotConfig
from adaptar.urdf_loader import URDFLoader

from planning.gait_phase_trot import GaitPhaseTrot
# from planning.trajectory_trot import TrajectoryTrot


# from model.inverse_kinematics_quadruped import InverseKinematicsQuadruped
# from model.forward_kinematics_quadruped import ForwardKinematicsQuadruped

from control.JointCommandPublisher import JointCommandPublisher

class LocomotionNode(Node):
    def __init__(self):
        super().__init__('locomotion_node')
        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])
        
  # --- Parámetros de marcha ---
        self.declare_parameter('T', 1.0)
        self.declare_parameter('tb', 0.5)
        self.declare_parameter('As', 0.05)
        self.declare_parameter('Ab', 0.0)
        self.declare_parameter('D', 0.0)

  # --- Configuración del robot ---
        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.joints_map = self.config.get_legs_joints()

        self.urdf = URDFLoader(
            pkg='cuad_description',
            urdf_file='descripcion_robot_modelo_contacto_geometria.urdf.urdf',
            joints_map=self.joints_map
        )
        
        self.sim_tiempo = SimTimeMonitor(self)

        
        # 1. Configuración de Frecuencia (250Hz acordado)
        self.freq = 250.0
        self.dt = 1.0 / self.freq
        
        # 2. Inicializar Módulos
        # self.gait = GaitPhaseTrot(self)
        # self.ik_solver = InverseKinematicsQuadruped(self) # Asegúrate que tu clase se llame así
        self.publisher = JointCommandPublisher(self)
        
        # 3. Estado Inicial
        # Posiciones "Home" de las patas [FL, FR, RL, RR] relativas al hombro/cuerpo
        # self.nominal_foot_pos = np.array([
        #     [ 0.2,  0.15, -0.3], # FL
        #     [ 0.2, -0.15, -0.3], # FR
        #     [-0.2,  0.15, -0.3], # RL
        #     [-0.2, -0.15, -0.3]  # RR
        # ])
        # self.current_foot_pos = self.nominal_foot_pos.copy()
        
        # Velocidad Deseada (Esto lo conectarás al joystick luego)
        self.cmd_vel = np.array([0.15, 0.0, 0.0]) # 0.15 m/s hacia adelante
        
        # 4. Timer Principal
        self.start_time = time.time()
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Locomotion Node Iniciado a 250Hz")

    def control_loop(self):
        # A. Tiempo Actual
        now = time.time() - self.start_time
        
        # B. Obtener Fase (Suelo o Aire)
        is_contact, progress = self.gait.get_leg_states(now)
        
        target_positions = []
        
        for i in range(4):
            if not is_contact[i]:
                # --- FASE SWING (Aire) ---
                # Calculamos donde debe aterrizar el pie
                # Predicción simple: Posición Nominal + (Velocidad * Tiempo de stance / 2)
                swing_time = self.gait.cycle_time * (1 - self.gait.stance_ratio)
                offset = self.cmd_vel * swing_time * 0.5
                
                start = self.current_foot_pos[i] # Donde está ahora (quizás necesites guardar el lift-off real)
                # Simplificación: Volver a calcular start desde nominal para evitar deriva en pruebas
                start_nominal = self.nominal_foot_pos[i] - offset 
                end_nominal   = self.nominal_foot_pos[i] + offset
                
                #pos = get_swing_trajectory(progress[i], start_nominal, end_nominal, lift_height=0.08)
                self.current_foot_pos[i] = pos # Actualizamos memoria
                
            else:
                # --- FASE STANCE (Suelo) ---
                # Movemos el pie hacia atrás linealmente
                self.current_foot_pos[i][0] -= self.cmd_vel[0] * self.dt
                self.current_foot_pos[i][1] -= self.cmd_vel[1] * self.dt
                pos = self.current_foot_pos[i]

            target_positions.append(pos)

        # C. Resolver IK
        # Asumiendo que tu IK recibe una lista de 4 puntos y devuelve 12 ángulos
        joint_angles = self.ik_solver.solve(target_positions)
        
        # D. Publicar
        self.publisher.publish_commands(joint_angles)

def main(args=None):
    rclpy.init(args=args)
    node = LocomotionNode()
    rclpy.spin(node)
    rclpy.shutdown()
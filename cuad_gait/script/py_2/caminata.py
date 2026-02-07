#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
import tf_transformations
from ament_index_python.packages import get_package_share_directory
import os
import yaml
import math
from tf2_ros import Buffer, TransformListener
from collections import OrderedDict

# ---------------------------
# Módulo: Kinematic Utilities
# ---------------------------
class KinematicUtils:
    """Clase estática con funciones matemáticas para cálculos cinemáticos"""
    
    @staticmethod
    def calculate_distance(p1, p2):
        return math.sqrt((p1.y - p2.y)**2 + (p1.z - p2.z)**2)

    @staticmethod
    def calculate_angle(a, b, c, la, lb):
        dot_product = (b.y - a.y)*(c.y - b.y) + (b.z - a.z)*(c.z - b.z)
        return math.acos(dot_product / (la * lb))

    @staticmethod
    def quaternion_to_euler(quaternion):
        return tf_transformations.euler_from_quaternion([
            quaternion.x, quaternion.y, quaternion.z, quaternion.w
        ])

# ---------------------------
# Módulo: TF Manager
# ---------------------------
class TFManager:
    """Maneja todas las transformaciones de coordenadas"""
    
    def __init__(self, node):
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
    
    def get_transform(self, source, target):
        try:
            return self.tf_buffer.lookup_transform(source, target, rclpy.time.Time())
        except Exception as e:
            raise RuntimeError(f"Transform error {source} to {target}: {str(e)}")

# ---------------------------
# Módulo: Leg Controller
# ---------------------------
class LegController:
    """Controlador individual para cada pierna del robot"""
    
    __slots__ = ['name', 'links', 'tf_manager', 'lengths', 'initial_angles', 'initial_position']
    
    def __init__(self, name, links, tf_manager):
        self.name = name
        self.links = links
        self.tf_manager = tf_manager
        self.lengths = {'l0': 0.0, 'l1': 0.0, 'l2': 0.0}
        self.initial_angles = {'alpha': 0.0, 'theta': 0.0}
        self.initial_position = {'y': 0.0, 'z': 0.0}

    def initialize(self, base_frame):
        """Calcula parámetros iniciales de la pierna"""
        transforms = self._get_initial_transforms(base_frame)
        self._calculate_kinematic_parameters(transforms)
        
    def _get_initial_transforms(self, base_frame):
        return {
            'cadera': self.tf_manager.get_transform(base_frame, self.links[0]),
            'antebrazo': self.tf_manager.get_transform(base_frame, self.links[1]),
            'brazo': self.tf_manager.get_transform(base_frame, self.links[2]),
            'pie': self.tf_manager.get_transform(base_frame, self.links[3])
        }

    def _calculate_kinematic_parameters(self, transforms):
        # Cálculo de longitudes
        points = {k: v.transform.translation for k, v in transforms.items()}
        self.lengths['l0'] = KinematicUtils.calculate_distance(points['cadera'], points['antebrazo'])
        self.lengths['l1'] = KinematicUtils.calculate_distance(points['antebrazo'], points['brazo'])
        self.lengths['l2'] = KinematicUtils.calculate_distance(points['brazo'], points['pie'])
        
        # Cálculo de ángulos iniciales
        self.initial_angles['alpha'] = math.pi - KinematicUtils.calculate_angle(
            points['cadera'], points['antebrazo'], points['brazo'],
            self.lengths['l0'], self.lengths['l1']
        )
        
        self.initial_angles['theta'] = math.pi - KinematicUtils.calculate_angle(
            points['antebrazo'], points['brazo'], points['pie'],
            self.lengths['l1'], self.lengths['l2']
        )
        
        # Guardar posición inicial
        self.initial_position = {
            'y': points['pie'].y,
            'z': points['pie'].z
        }

    def calculate_inverse_kinematics(self, target_y, target_z):
        """Cinemática inversa para posición objetivo"""
        dy = target_y - self.initial_position['y']
        dz = target_z - self.initial_position['z']
        
        l3 = math.sqrt(dy**2 + dz**2)
        theta = math.acos((self.lengths['l1']**2 + self.lengths['l2']**2 - l3**2) / 
                       (2 * self.lengths['l1'] * self.lengths['l2']))
        
        alpha = math.asin(dz / (self.lengths['l0'] + self.lengths['l1'] * math.cos(theta)))
        
        return {
            'alpha': alpha - self.initial_angles['alpha'],
            'theta': self.initial_angles['theta'] - theta
        }

# ---------------------------
# Módulo: Gait Manager
# ---------------------------
class GaitManager:
    """Genera trayectorias para diferentes tipos de marcha"""
    
    def __init__(self, legs):
        self.legs = legs
        self.step_height = 0.1
        self.step_length = 0.15
        self.phase = 0.0
    
    def update_phase(self, delta_time, speed_factor=1.0):
        self.phase = (self.phase + delta_time * speed_factor) % (2 * math.pi)
    
    def generate_trot_trajectory(self, leg_name):
        """Trayectoria para marcha trot"""
        phase_offset = math.pi if 'iz' in leg_name else 0.0
        y_offset = math.cos(self.phase + phase_offset) * self.step_length
        z_offset = abs(math.sin(self.phase + phase_offset)) * self.step_height
        
        return {
            'y': self.legs[leg_name].initial_position['y'] + y_offset,
            'z': self.legs[leg_name].initial_position['z'] + z_offset
        }

# ---------------------------
# Módulo Principal: Robot Controller
# ---------------------------
class QuadrupedController(Node):
    def __init__(self):
        super().__init__('quadruped_controller')
        # Configuración inicial
        self.declare_parameters(
            namespace='',
            parameters=[
                ('control_frequency', 10.0),
                ('step_height', 0.1),
                ('step_length', 0.15)
            ]
        )
        
        # Inicializar subsistemas
        self.tf_manager = TFManager(self)
        self.leg_controllers = self._initialize_legs()
        self.gait_manager = GaitManager(self.leg_controllers)
        
        # Temporizador principal
        control_period = 1.0 / self.get_parameter('control_frequency').value
        self.create_timer(control_period, self.control_cycle)
    
    def _initialize_legs(self):
        """Carga configuración e inicializa las piernas"""
        config = self._load_configuration()
        legs = OrderedDict()
        
        for leg_name, links in config.items():
            if leg_name == 'base':
                continue
                
            controller = LegController(leg_name, links, self.tf_manager)
            try:
                controller.initialize(config['base'])
                legs[leg_name] = controller
                self.get_logger().info(f"Pierna {leg_name} inicializada")
            except Exception as e:
                self.get_logger().error(f"Error inicializando {leg_name}: {str(e)}")
        
        return legs
    
    def _load_configuration(self):
        """Carga la configuración desde YAML"""
        package_name = "cuad_gait"
        config_path = os.path.join(
            get_package_share_directory(package_name),
            "config",
            "links_maps.yaml"
        )
        
        try:
            with open(config_path, 'r') as f:
                return yaml.safe_load(f)['ros_parameters']['links_map']
        except Exception as e:
            self.get_logger().error(f"Error cargando configuración: {str(e)}")
            rclpy.shutdown()
    
    def control_cycle(self):
        """Bucle principal de control"""
        # Actualizar parámetros de la marcha
        self.gait_manager.step_height = self.get_parameter('step_height').value
        self.gait_manager.step_length = self.get_parameter('step_length').value
        self.gait_manager.update_phase(1.0/self.get_parameter('control_frequency').value)
        
        # Calcular y aplicar ángulos
        for leg_name, controller in self.leg_controllers.items():
            target = self.gait_manager.generate_trot_trajectory(leg_name)
            angles = controller.calculate_inverse_kinematics(target['y'], target['z'])
            self._publish_joint_angles(leg_name, angles)
    
    def _publish_joint_angles(self, leg_name, angles):
        """Simulación de publicación de ángulos (implementar según hardware real)"""
        self.get_logger().info(
            f"{leg_name}: α={math.degrees(angles['alpha']):.1f}°, θ={math.degrees(angles['theta']):.1f}°",
            throttle_duration_sec=1.0
        )



# ---------------------------
# Trayectoria de impulso
# ---------------------------

class GaitManager:
    def generate_thrust_trajectory(self, leg_name):
        """Trayectoria parabólica para fase de impulso"""
        if self.phase < math.pi:
            y = self.legs[leg_name].initial_position['y'] + math.sin(self.phase) * self.step_length
            z = self.legs[leg_name].initial_position['z'] + abs(math.cos(self.phase)) * self.step_height
        else:
            y = self.legs[leg_name].initial_position['y']
            z = self.legs[leg_name].initial_position['z']
        
        return {'y': y, 'z': z}
    
# ---------------------------
# Trayectoria de balanceo
# ---------------------------   
class GaitManager:
    def generate_swing_trajectory(self, leg_name):
        """Trayectoria suave para fase de balanceo"""
        t = self.phase / (2 * math.pi)
        y = self.legs[leg_name].initial_position['y'] + (1 - math.cos(2 * math.pi * t)) * self.step_length
        z = self.legs[leg_name].initial_position['z'] + math.sin(math.pi * t)) * self.step_height
        
        return {'y': y, 'z': z}
    
# ---------------------------
# Fusión 
# ---------------------------  

class GaitManager:
    def __init__(self, legs):
        self.legs = legs
        self.step_height = 0.1
        self.step_length = 0.15
        self.phase = 0.0

    def update_phase(self, delta_time, speed_factor=1.0):
        self.phase = (self.phase + delta_time * speed_factor) % (2 * math.pi)

    def generate_trot_trajectory(self, leg_name):
        phase_offset = math.pi if 'iz' in leg_name else 0.0
        y_offset = math.cos(self.phase + phase_offset) * self.step_length
        z_offset = abs(math.sin(self.phase + phase_offset)) * self.step_height
        return {
            'y': self.legs[leg_name].initial_position['y'] + y_offset,
            'z': self.legs[leg_name].initial_position['z'] + z_offset
        }

    def generate_thrust_trajectory(self, leg_name):
        if self.phase < math.pi:
            y = self.legs[leg_name].initial_position['y'] + math.sin(self.phase) * self.step_length
            z = self.legs[leg_name].initial_position['z'] + abs(math.cos(self.phase)) * self.step_height
        else:
            y = self.legs[leg_name].initial_position['y']
            z = self.legs[leg_name].initial_position['z']
        return {'y': y, 'z': z}

    def generate_swing_trajectory(self, leg_name):
        t = self.phase / (2 * math.pi)
        y = self.legs[leg_name].initial_position['y'] + (1 - math.cos(2 * math.pi * t)) * self.step_length
        z = self.legs[leg_name].initial_position['z'] + math.sin(math.pi * t) * self.step_height
        return {'y': y, 'z': z}




# ---------------------------
# Punto de entrada principal
# ---------------------------
def main():
    rclpy.init()
    controller = QuadrupedController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
#!/usr/bin/env python3
import os
import xml.etree.ElementTree as ET
import numpy as np
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from marker_publisher import MarkerPublisher
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml
from tf2_ros import Buffer, TransformListener




class DirectKinematicsNode(Node):
    def __init__(self):
        super().__init__('node_marcha')
        self.declare_parameter('A', 0.05)               # A : Amplitud
        self.declare_parameter('tb', 0.25)              # tb: tiempo de balanceo
        self.declare_parameter('L', 0.00)               # L : Longitud
        self.declare_parameter('pr',0.0)                # pr: Prondundida de impulso
        self.declare_parameter('rp', 0.0)               # rt: Rotación de pie
        self.declare_parameter('cd',1.0)                # cd: Ir a la Derecha
        self.declare_parameter('ci',1.0)                # ci: Ir a la izquierda

        self.config = RobotConfig("joints_maps.yaml", "links_maps_2.yaml")
        self.joints_map = self.config.get_legs_joints()
        self.links_map = self.config.get_links()
        print(self.links_map['extremidades'])  # 
        print(self.joints_map)

        # Inicializar subsistemas
        self.tf_manager = TFManager(self)
        #Inicializa extremidad
        # Iniciar temporizador para crear extremidades tras breve espera
        self.gestor_extremidades = GestorExtremidades(
            self,
            self.links_map,
            self.tf_manager,
            callback_on_ready=self.on_extremidades_inicializadas
        )


    def on_extremidades_inicializadas(self):
        self.get_logger().info("Callback: Extremidades listas, mostrando posiciones.")
        for nombre, extremidad in self.gestor_extremidades.extremidades.items():
            self.get_logger().info(f"▣ {nombre}")
            for link, pos in extremidad.get_todas_posiciones().items():
                x, y, z = pos
                self.get_logger().info(f"    ↳ {link}: x={x:.3f}, y={y:.3f}, z={z:.3f}")






class GestorExtremidades:
    def __init__(self, node, links_map, tf_manager, callback_on_ready=None):
        self.node = node
        self.links_map = links_map
        self.tf_manager = tf_manager
        self.extremidades = {}
        self.callback_on_ready = callback_on_ready
        self.timer = self.node.create_timer(0.0001, self._init_extremidades)

    def _init_extremidades(self):
        try:
            completadas = 0
            total = len(self.links_map["extremidades"])

            for nombre, lista_links in self.links_map["extremidades"].items():
                try:
                    self.extremidades[nombre] = Extremidad(lista_links, self.tf_manager)
                    self.node.get_logger().info(f"[{nombre}] inicializada correctamente.")
                    completadas += 1
                except Exception as e:
                    self.node.get_logger().warn(f"Esperando TF... {e}")
       
            if completadas == total:
                self.timer.cancel()
                self.node.get_logger().info("✅ Todas las extremidades están listas.")
                if self.callback_on_ready:
                    self.callback_on_ready()
                    
        except Exception as e:
           self.node.get_logger().error(f"Error al inicializar extremidades: {e}")

    def get(self, nombre):
        return self.extremidades.get(nombre, None)



class Extremidad:
    """Maneja las posiciones iniciales de cada eslabón de la extremidad."""

    def __init__(self, lista_links, tf_manager):
        self.lista_links = lista_links  # ['torso_cadera', 'cadera_antebrazo', ...]
        self.tf_manager = tf_manager
        self.posiciones = {}  # Diccionario con posiciones por eslabón

        # Intentamos obtener todos los transform
        for link in lista_links:
            if self.tf_manager.can_transform("base_link", link):
                tf = self.tf_manager.get_transform("base_link", link)
                self.posiciones[link] = np.array([
                    tf.transform.translation.x,
                    tf.transform.translation.y,
                    tf.transform.translation.z
                ])
            else:
                raise RuntimeError(f"[{link}] TF no disponible")

    def get_posicion(self, link_name):
        return self.posiciones.get(link_name, None)

    def get_todas_posiciones(self):
        return self.posiciones


# Clase para cargar las posiciones de cada pie y guardarlas. y cambiarlas.

class TFManager:
    """Maneja todas las transformaciones de coordenadas"""
    
    def __init__(self, node):
        self.node = node
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)

    def get_transform(self, source, target):

        try:
            return self.tf_buffer.lookup_transform(source, target, rclpy.time.Time())
        except Exception as e:
            print("No existo ")
            raise RuntimeError(f"Transform error {source} to {target}: {str(e)}")

    def can_transform(self, source, target):
        return self.tf_buffer.can_transform(source, target, rclpy.time.Time())
        

# Se carga los archivos yamls de joints y links
class RobotConfig:
    def __init__(self, file_joints,file_links):

        package_name = "cuad_gait"
        path_joints = os.path.join(
            get_package_share_directory(package_name),
            "config",
            file_joints
        )
        path_links = os.path.join(
            get_package_share_directory(package_name),
            "config",
            file_links
        )
        with open(path_joints) as f:
            data_joints = yaml.safe_load(f)
        with open(path_links) as f:
            data_link = yaml.safe_load(f)
        self.joints = data_joints['ros_parameters']['joints_map']
        self.links       = data_link['ros_parameters']['links_map']

    def get_legs_joints(self): return self.joints
    def get_links(self):       return self.links




def main(args=None):
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()









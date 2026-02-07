#!/usr/bin/env python3  
# # Especifica que el script se ejecuta usando Python 3

# Importación de librerías necesarias
import os  # Manejo del sistema operativo (rutas, archivos)
import xml.etree.ElementTree as ET  # Lectura y análisis de archivos XML (URDF)
import numpy as np  # Operaciones numéricas y matriciales

# Importación de ROS 2 y mensajes específicos
import rclpy  # Biblioteca ROS 2 para Python
from rclpy.node import Node  # Clase base para crear nodos ROS 2
from sensor_msgs.msg import JointState  # Mensaje ROS estándar con estados articulares
from ament_index_python.packages import get_package_share_directory  # Obtención de rutas de paquetes ROS 2

# Clase principal del nodo que realiza cinemática directa
class DirectKinematicsNode(Node):
    def __init__(self):
        # Inicializa el nodo ROS 2 con el nombre 'direct_kinematics_node'
        super().__init__('direct_kinematics_node')

        # Diccionario con articulaciones (pares padre-hijo) para cada extremidad del robot cuadrúpedo
        self.joint_pairs = {
            'back_iz': ['torso_cadera_back_iz', 'cadera_antebrazo_back_iz'],  # Extremidad trasera izquierda
            'back_de': ['torso_cadera_back_de', 'cadera_antebrazo_back_de'],  # Extremidad trasera derecha
            'ade_iz':  ['torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz'],    # Extremidad delantera izquierda
            'ade_de':  ['torso_cadera_ade_de', 'cadera_antebrazo_ade_de'],    # Extremidad delantera derecha
        }

        # Carga posiciones XYZ iniciales de articulaciones desde el URDF
        self.joints_xyz = self.load_joints_xyz()

        # Muestra en consola los valores cargados para verificar visualmente
        print(self.joints_xyz)

        # Suscripción al tópico '/joint_states' para obtener posiciones actuales de articulaciones
        self.create_subscription(JointState, '/joint_states', self.cb_joint_states, 10)

    # Función que carga posiciones iniciales XYZ desde el URDF
    def load_joints_xyz(self):
        package_name = "cuad_description"  # Paquete ROS donde se encuentra el archivo URDF
        urdf_filename = "descripcion_robot.urdf"  # Nombre del archivo URDF del robot

        # Construye la ruta absoluta al archivo URDF usando funciones ROS 2
        urdf_path = os.path.join(
            get_package_share_directory(package_name), "description/urdf", urdf_filename
        )

        # Lee y procesa el archivo XML (URDF)
        tree = ET.parse(urdf_path)  # Carga archivo URDF
        root = tree.getroot()       # Obtiene raíz del XML (URDF)

        joints = []  # Inicializa lista vacía para almacenar posiciones de articulaciones

        # Itera sobre todas las articulaciones en el archivo URDF
        for joint in root.findall('joint'):
            name = joint.get('name')  # Obtiene nombre de la articulación
            origin = joint.find('origin')  # Obtiene etiqueta 'origin' (posición relativa)

            xyz = [0.0, 0.0, 0.0]  # Valores por defecto si no existe 'origin'

            if origin is not None:
                # Si existe origen, extrae y convierte a números flotantes los valores XYZ
                xyz = [float(x) for x in origin.get('xyz', '0 0 0').split()]

            joints.append((name, xyz))  # Guarda tupla (nombre, posición XYZ)

        # Asigna cada articulación a una extremidad numérica (1 a 4)
        extremidad_map = {
            'torso_cadera_back_iz': 1,
            'cadera_antebrazo_back_iz': 1,
            'torso_cadera_back_de': 2,
            'cadera_antebrazo_back_de': 2,
            'torso_cadera_ade_iz': 3,
            'cadera_antebrazo_ade_iz': 3,
            'torso_cadera_ade_de': 4,
            'cadera_antebrazo_ade_de': 4,
        }

        # Inicializa diccionario para guardar posiciones por extremidad
        joints_xyz = {i: [] for i in range(1, 5)}

        # Asigna posiciones XYZ a la extremidad correspondiente
        for name, xyz in joints:
            if name in extremidad_map:
                joints_xyz[extremidad_map[name]].append(xyz)
        print(joints_xyz)
        # Convierte listas a arreglos NumPy para optimizar operaciones numéricas
        for k in joints_xyz:
            joints_xyz[k] = np.array(joints_xyz[k])
        # Retorna diccionario con posiciones XYZ iniciales agrupadas por extremidades
        return joints_xyz

    # Callback ejecutado al recibir nuevos mensajes del tópico '/joint_states'
    def cb_joint_states(self, msg: JointState):
        print(msg)
        # Itera sobre cada extremidad y sus articulaciones padre-hijo
        for leg, [joint_parent, joint_child] in self.joint_pairs.items():
            try:
                # Obtiene índice del joint_parent en la lista recibida
                idx = msg.name.index(joint_parent)
                theta = msg.position[idx]  # Obtiene ángulo actual del joint_parent
            except ValueError:
                # Si no está presente en el mensaje, genera advertencia y salta iteración
                self.get_logger().warn(f"No está {joint_parent} en joint_states")
                continue

            # Índice numérico de extremidad actual (1-4)
            leg_idx = {'back_iz':1, 'back_de':2, 'ade_iz':3, 'ade_de':4}[leg]

            # Posición XYZ original del joint padre en sistema global (torso)
            p_parent = self.joints_xyz[leg_idx][0]

            # Posición local del joint hijo, se añade '1.0' para transformación homogénea
            p_child_local = np.append(self.joints_xyz[leg_idx][1], 1.0)

            # Calcula matriz homogénea de transformación con ángulo y posición del joint padre
            T = self.matriz_homogenea(theta, p_parent)

            # Calcula posición global del joint hijo multiplicando matriz homogénea por posición local
            p_global = T @ p_child_local

            # Publica en log la posición global calculada (x,y,z) del joint hijo
            self.get_logger().info(
                f"[{leg}] {joint_child} en torso: x={p_global[0]:.5f}, y={p_global[1]:.5f}, z={p_global[2]:.5f} | theta={theta:.5f}"
            )

    # Método que construye la matriz homogénea de transformación (rotación sobre eje Y y traslación)
    def matriz_homogenea(self, theta, xyz):
        c, s = np.cos(theta), np.sin(theta)  # Calcula coseno y seno del ángulo theta
        x, y, z = xyz  # Descompone traslación XYZ en variables separadas

        # Retorna matriz homogénea 4x4 de rotación sobre eje Y y traslación (x,y,z)
        return np.array([
            [ c, 0,  s, x],
            [ 0, 1,  0, y],
            [-s, 0,  c, z],
            [ 0, 0,  0, 1]
        ])

# Función principal ejecutada al correr el script directamente
def main(args=None):
    rclpy.init(args=args)  # Inicializa ROS 2
    node = DirectKinematicsNode()  # Crea instancia del nodo
    rclpy.spin(node)  # Mantiene el nodo en ejecución continua
    node.destroy_node()  # Limpia nodo al finalizar
    rclpy.shutdown()  # Apaga ROS 2 de forma segura

# Condición que verifica si se ejecuta como programa principal
if __name__ == '__main__':
    main()  # Ejecuta función principal

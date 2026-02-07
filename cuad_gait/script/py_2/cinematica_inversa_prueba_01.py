#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from xml.etree import ElementTree as ET
from ament_index_python.packages import get_package_share_directory
import os
from tf2_ros import Buffer, TransformListener
import subprocess



class Cinematica(Node):
    def __init__(self):
        super().__init__('cinemática_inversa')
        
        package_name = "cuad_gait"
        yaml_filename = "configuracion_extremidades.yaml"
        yaml_path = os.path.join(get_package_share_directory(package_name), "config", yaml_filename)

        #################################################################################
        ############   Todo esto debe de ser leído desde un parametros de ROS2   ########
        #################################################################################
        self.joints_map = self.load_joints_map(yaml_path)
        if not self.joints_map:
            self.get_logger().error("No se pudo cargar el mapa de links desde el archivo YAML.")
            return
        # Imprimir el mapa de links cargado( Remplazar luego con parametros.)
        self.get_logger().info("📌 Links Map cargado desde YAML:")
        for key, links in self.joints_map.items():
            self.get_logger().info(f"{key}: {links}")
        ################################################################################
        ################################################################################
        # Obtener el URDF desde el nodo correcto
        urdf_string = self.get_robot_description()
        if not urdf_string:
            self.get_logger().error("No se pudo obtener el URDF del robot.")
            return
        self.get_logger().info("URDF obtenido correctamente.")

        ################################################################################
        # Parsear el URDF y extraer joints y links
        self.urdf_root = ET.fromstring(urdf_string)
        self.get_urdf_links_and_joints()

        ################################################################################
        # Crear un buffer y listener para obtener transformaciones de los links
        self.tf_buffer = Buffer()  #Espacio de memoria para tf2_ros
        self.tf_listener = TransformListener(self.tf_buffer, self) # actualización del buffer por cada cambio 

        ################################################################################
        # Ejecutar consulta de transformaciones tras un tiempo de espera
        #self.timer = self.create_timer(2.0, self.get_transforms)



####   Funciones   
    ### Acá conseguimos todo el  URDF
    def get_robot_description(self):
        """Obtiene el URDF desde /robot_state_publisher usando ros2 param get."""
        try:
            result = subprocess.run(
                ["ros2", "param", "get", "/robot_state_publisher", "robot_description"],
                capture_output=True, text=True
            )
            if result.returncode == 0:
                urdf_string = result.stdout.split(":", 1)[1].strip()  # Obtener solo el contenido del URDF
                return urdf_string
            else:
                self.get_logger().warn("No se pudo obtener el URDF con ros2 param get.")
                return None
        except Exception as e:
            self.get_logger().error(f"Error ejecutando ros2 param get: {str(e)}")
            return None


    def get_urdf_links_and_joints(self):
        """Obtiene los nombres de los links y articulaciones desde el URDF."""
        self.joints = []
        self.links = []

        for joint in self.urdf_root.findall('joint'):
            self.joints.append(joint.attrib['name'])
            print(joint.attrib['name'])

        for link in self.urdf_root.findall('link'):
            self.links.append(link.attrib['name'])

        self.get_logger().info(f'Joints encontrados: {self.joints}')
        self.get_logger().info(f'Links encontrados: {self.links}')
    


def main():
    rclpy.init()
    node = Cinematica()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

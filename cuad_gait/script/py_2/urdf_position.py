#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from xml.etree import ElementTree as ET
import subprocess
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
import tf_transformations
from ament_index_python.packages import get_package_share_directory
import os
import yaml

class URDFPoseExtractor(Node):
    def __init__(self):
        super().__init__('urdf_pose_extractor')

        package_name = "cuad_gait"
        yaml_filename = "joints_maps.yaml"
        yaml_path = os.path.join(get_package_share_directory(package_name), "config", yaml_filename)
    
    
        # Leer archivo YAML con la configuración de extremidades
      
      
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
        self.timer = self.create_timer(2.0, self.get_transforms)

        

    def load_joints_map(self, file_path):
        """Carga el mapa de links desde un archivo YAML."""
        print(file_path)
        if not os.path.exists(file_path):
            self.get_logger().error(f"El archivo {file_path} no existe.")
            return None

        try:
            with open(file_path, 'r') as file:
                yaml_data = yaml.safe_load(file)
            print(yaml_data)
            return yaml_data.get('ros_parameters', {}).get('joints_map', {})

        except Exception as e:
            self.get_logger().error(f"Error al leer el archivo YAML: {str(e)}")
            return None
        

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
            print(link.attrib['name'])

        self.get_logger().info(f'Joints encontrados: {self.joints}')
        self.get_logger().info(f'Links encontrados: {self.links}')

    def get_transforms(self):
        """Obtiene la posición y orientación de los joints en el espacio."""
        base_link = "base_link"  # Asegúrate de que el nombre es correcto en tu URDF

        self.get_logger().info("\n📌 Posiciones y Orientaciones de las Articulaciones:")
        for link in self.links:
            print(link)
            try:
                transform = self.tf_buffer.lookup_transform(base_link, link, rclpy.time.Time())
                print(transform)
                self.print_transform(link, transform)
                
            except Exception as e:
                self.get_logger().warn(f"No se encontró transformación para {link}: {str(e)}")
                
    def quaternion_to_euler(self, quaternion):
        """
        Convierte un cuaternión a ángulos de Euler (roll, pitch, yaw).
        :param quaternion: Un objeto con atributos x, y, z, w (de un TransformStamped)
        :return: (roll, pitch, yaw) en radianes
        """
        # Extraer los valores del cuaternión
        x = quaternion.x
        y = quaternion.y
        z = quaternion.z
        w = quaternion.w

        # Convertir cuaternión a (roll, pitch, yaw)
        roll, pitch, yaw = tf_transformations.euler_from_quaternion([x, y, z, w])

        return roll, pitch, yaw

    def print_transform(self, link_name, transform: TransformStamped):
        """Imprime la posición y orientación de un link en el espacio."""
        quaternion = transform.transform.rotation
        roll, pitch, yaw = self.quaternion_to_euler(quaternion)

        self.get_logger().info(f"\n🔹 Link: {link_name}")
        self.get_logger().info(f"  - 📍 Posición (x, y, z): {transform.transform.translation.x}, "
                               f"{transform.transform.translation.y}, {transform.transform.translation.z}")
        self.get_logger().info(f"  - 🔄 Orientación (x, y, z, w): {transform.transform.rotation.x}, "
                               f"{transform.transform.rotation.y}, {transform.transform.rotation.z}, "
                               f"{transform.transform.rotation.w}")
        self.get_logger().info(f"  - 🔄 Angulo Euler (roll, pitch, yaw): {roll}, {pitch}, {yaw}, ")

def main():
    rclpy.init()
    node = URDFPoseExtractor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

##tuve que actualizar 
# pip install --upgrade transforms3d

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from xml.etree import ElementTree as ET
import subprocess
from sensor_msgs.msg import JointState

class URDFInspector(Node):
    def __init__(self):
        super().__init__('urdf_inspector')

        # Obtener el URDF desde el nodo correcto usando subprocess
        urdf_string = self.get_robot_description()

        if not urdf_string:
            self.get_logger().error("No se pudo obtener el URDF del robot.")
            return

        self.get_logger().info("URDF obtenido correctamente.")
        
        # URParsear el DF y extraer joints y links
        self.urdf_root = ET.fromstring(urdf_string)
        self.get_urdf_links_and_joints()

        # Suscribirse a /joint_states para obtener las posiciones de los joints
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

    def get_robot_description(self):
        """Obtiene el URDF desde /robot_state_publisher usando ros2 param show."""
        try:
            result = subprocess.run(
                ["ros2", "param", "get", "/robot_state_publisher", "robot_description"],
                capture_output=True, 
                text=True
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

        for link in self.urdf_root.findall('link'):
            self.links.append(link.attrib['name'])

        self.get_logger().info(f'Joints encontrados: {self.joints}')
        self.get_logger().info(f'Links encontrados: {self.links}')

    def joint_state_callback(self, msg):
        """Callback que recibe los estados de los joints en tiempo real."""
        self.get_logger().info("Estado de Joints:")
        for name, position in zip(msg.name, msg.position):
            self.get_logger().info(f"  {name}: {position}")

def main():
    rclpy.init()
    node = URDFInspector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

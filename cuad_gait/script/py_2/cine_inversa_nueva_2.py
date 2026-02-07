#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import os
import yaml
import math
import numpy as np
from tf2_ros import Buffer, TransformListener
from ament_index_python.packages import get_package_share_directory
from marker_publisher import MarkerPublisher


class URDFPoseExtractor(Node):

    def __init__(self):
        super().__init__('simple_urdf_pose_extractor')

        self.package_name = "cuad_gait"
        self.yaml_filename = "links_maps.yaml"
        yaml_path = os.path.join(
            get_package_share_directory(self.package_name), "config", self.yaml_filename)

        self.links_map = self.load_links_map(yaml_path)
        if not self.links_map:
            self.get_logger().error("No se pudo cargar el mapa de links desde YAML.")
            return

        self.extremidades = [self.links_map[key]
                             for key in self.links_map if key != 'base']

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.marker_publisher = MarkerPublisher()
        self.d = np.array([0.1, 0.0, 0.0])

        self.timer_transforms = self.create_timer(0.1, self.get_transforms)
        self.timer_trayectoria = self.create_timer(0.1, self.trayectoria)
        self.timer_angulos = self.create_timer(0.1, self.calcular_angulos)

    def get_transforms(self):
        base = "base_link"
        extremidad = self.extremidades[0]  # primera extremidad

        try:
            self.puntos = [
                self.to_array(self.tf_buffer.lookup_transform(
                    base, joint, rclpy.time.Time())) for joint in extremidad
            ]
        except Exception as e:
            self.get_logger().warn(f"Transformación fallida: {str(e)}")

    def trayectoria(self):
        if hasattr(self, 'puntos'):
            self.D_target = self.puntos[3] + self.d
            self.publish_markers()

    def calcular_angulos(self):
        if not hasattr(self, 'D_target'):
            return

        p0, p1 = self.puntos[0], self.puntos[1]
        vector_objetivo = self.D_target - p0

        distancia_objetivo = np.linalg.norm(
            vector_objetivo[[0, 2]])  # distancia XZ
        distancia_actual = np.linalg.norm(p1[[0, 2]] - p0[[0, 2]])

        alfa = math.atan2(vector_objetivo[0], vector_objetivo[2])
        beta = math.acos(distancia_actual / distancia_objetivo)
        self.theta_1 = -(math.pi/2 - alfa - beta)

        self.get_logger().info(
            f"Ángulo theta_1 calculado: {math.degrees(self.theta_1):.2f}°")

    def publish_markers(self):
        self.marker_publisher.publish_marker(
            self.D_target[0], self.D_target[1], self.D_target[2], 0.01, 0)

    def load_links_map(self, file_path):
        if not os.path.exists(file_path):
            self.get_logger().error(f"Archivo no existe: {file_path}")
            return None
        try:
            with open(file_path, 'r') as file:
                yaml_data = yaml.safe_load(file)
            return yaml_data.get('ros_parameters', {}).get('links_map', {})
        except Exception as e:
            self.get_logger().error(f"Error YAML: {str(e)}")
            return None

    @staticmethod
    def to_array(transform):
        t = transform.transform.translation
        return np.array([t.x, t.y, t.z])


def main():
    rclpy.init()
    node = URDFPoseExtractor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

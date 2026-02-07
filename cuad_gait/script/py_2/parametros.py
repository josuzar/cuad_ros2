#!/usr/bin/env python3

import os
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
import yaml
from rclpy.parameter import Parameter

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node', allow_undeclared_parameters=True)
        print("hola")

        package_name = "cuad_gait"
        yaml_filename = "configuracion_extremidades.yaml"
        yaml_path = os.path.join(get_package_share_directory(package_name), "config", yaml_filename)

        # Verificar si la ruta del YAML es correcta
        if not os.path.exists(yaml_path):
            self.get_logger().error(f"Archivo YAML no encontrado: {yaml_path}")
            return

        # Declarar parámetros correctamente
        self.declare_parameter('ros_parameters.joints_map.base', "")
        self.declare_parameter('ros_parameters.joints_map.back_iz', [""])
        self.declare_parameter('ros_parameters.joints_map.back_de', [""])
        self.declare_parameter('ros_parameters.joints_map.ade_de', [""])
        self.declare_parameter('ros_parameters.joints_map.ade_iz', [""])

        # Cargar parámetros desde el YAML
        self.load_parameters(yaml_path)

    def load_parameters(self, yaml_path):
        """ Carga los parámetros del archivo YAML y los asigna correctamente al nodo """
        with open(yaml_path, 'r') as file:
            yaml_content = yaml.safe_load(file)

        if 'ros_parameters' not in yaml_content or 'joints_map' not in yaml_content['ros_parameters']:
            self.get_logger().error("Estructura incorrecta en YAML")
            return

        parameters_list = []
        for param, value in yaml_content['ros_parameters']['joints_map'].items():
            param_name = f'ros_parameters.joints_map.{param}'
            if isinstance(value, list):
                param_obj = Parameter(param_name, Parameter.Type.STRING_ARRAY, value)
            else:
                param_obj = Parameter(param_name, Parameter.Type.STRING, value)

            parameters_list.append(param_obj)
            

            # 🔥 Verificación después de asignar
            self.get_logger().info(f"Asignado {param_name}: {param_obj.value}")

        # 🔥 IMPORTANTE: Usamos `set_parameters()` de manera explícita
        print("lista de parametros", parameters_list)
        self.set_parameters(parameters_list)
        

        # 🔥 Volvemos a obtener los parámetros después de asignarlos
        self.get_logger().info("Parámetros finales después de asignación:")
        for param in parameters_list:
            self.get_logger().info(f"{param.name} = {self.get_parameter(param.name).value}")
            print("si")

    def log_parameters(self):
        """ Muestra los parámetros almacenados en el nodo """
        print("log_parameters_texto")
        try:
            base = self.get_parameter('ros_parameters.joints_map.base').value
            back_iz = self.get_parameter('ros_parameters.joints_map.back_iz').value
            back_de = self.get_parameter('ros_parameters.joints_map.back_de').value
            ade_de = self.get_parameter('ros_parameters.joints_map.ade_de').value
            ade_iz = self.get_parameter('ros_parameters.joints_map.ade_iz').value

            self.get_logger().info(f'Base: {base}')
            self.get_logger().info(f'Back Iz: {back_iz}')
            self.get_logger().info(f'Back De: {back_de}')
            self.get_logger().info(f'Ade De: {ade_de}')
            self.get_logger().info(f'Ade Iz: {ade_iz}')
        except Exception as e:
            self.get_logger().error(f"Error al leer parámetros: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = MyNode()
    node.log_parameters()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, TransformException
import time

class QuadrupedController(Node):
    def __init__(self):
        super().__init__('Controlador_cuadrupedo')
        print("Se inicia el nodo quadruped_controller")

        # Inicializar el buffer y listener de TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Nombre de los marcos de referencia
        self.target_frame = "base_link"
        self.source_frame = "cadera_back_iz"

        # Esperar hasta que la transformación esté disponible antes de llamar lookup_transform
        self.wait_for_transform()

    def wait_for_transform(self):
        """ Espera activamente hasta que la transformación esté disponible """
        print("Esperando transformación...")

        timeout = 10  # Tiempo máximo de espera en segundos
        start_time = time.time()

        while rclpy.ok():
            if self.tf_buffer.can_transform(self.target_frame, self.source_frame, rclpy.time.Time()):
                self.get_tf()
                return
            elif time.time() - start_time > timeout:
                print("Tiempo de espera agotado. No se encontró la transformación.")
                return
            
            self.get_logger().warn(f"Transformación {self.target_frame} -> {self.source_frame} aún no está disponible. Esperando...")
            time.sleep(0.5)  # Pequeña pausa antes de reintentar

    def get_tf(self):
        """ Función que intenta obtener la transformación """
        print("Obteniendo transformación...")
        try:
            transform = self.tf_buffer.lookup_transform(self.target_frame, self.source_frame, rclpy.time.Time())
            self.get_logger().info(f"Transformación recibida: {transform}")
            self.a = transform  # Guardar la transformación en un atributo
        except TransformException as e:
            self.get_logger().warn(f"No se encontró transformación {self.target_frame} -> {self.source_frame}, reintentando...")

def main():
    rclpy.init()
    controller = QuadrupedController()
    try:
        rclpy.spin(controller)  # Mantener el nodo en ejecución
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

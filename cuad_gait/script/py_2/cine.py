#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import TransformStamped
import time

class QuadrupedController(Node):
    def __init__(self):
        super().__init__('Controlador_cuadrupedo')
        print("se inicia el nodo quadruped_controller")
        self.i=0
        self.j=0
        self.h=0
        # Inicializar el buffer y listener de TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Nombre de los marcos de referencia
        self.target_frame = "base_link"
        self.source_frame = "cadera_back_iz"
       # self.get_tf()
        self.timer1 = self.create_timer(0.0001, self.get_tf1)  # Carga el el primer 
        


    # def get_tf(self):

    #     if 1==1 : 
    #         print("a")
    #     try:
    #         # Usar el tiempo actual para la consulta
    #         now = rclpy.time.Time()
    #         transform = self.tf_buffer.lookup_transform(
    #             self.target_frame,
    #             self.source_frame,
    #             now
    #         )
            
    #         self.get_logger().info(f"Transformación obtenida: {transform}")
    #         self.timer.cancel()  # Detener el timer al obtener la transformación
    #         print(self.tf_buffer.can_transform(self.target_frame, self.source_frame, rclpy.time.Time()))

    #     except TransformException as e:
    #         self.get_logger().warn(f"Error al obtener transformación: {str(e)}")


    def get_tf1(self):
        self.i=self.i+1
        print(self.i, " get_tf inicializa")
        now = rclpy.time.Time()
        if  self.tf_buffer.can_transform(self.target_frame, self.source_frame, rclpy.time.Time()) :
           # Usar el tiempo actual para la consulta
            print("Está cargado la función timer, Apartir de este momento empieza a publicar")
            self.get_logger().info(f"Transformación obtenida:")
            self.timer1.cancel()  # Detener el timer al obtener la transformación
            self.get_tf_publicar()   
            # self.timer2 = self.create_timer(0.0001, self.get_tf_publicar)  # Intento cada 1ms
        else :
            print("Aún no carga la función que publicas los tf2s")

    def get_tf_publicar(self):
        self.j=self.j+1
        print(self.j, "publicando de inmediato")
        now = rclpy.time.Time()
        if  self.tf_buffer.can_transform(self.target_frame, self.source_frame, rclpy.time.Time()) :
           # Usar el tiempo actual para la consulta
            

            transform2 = self.tf_buffer.lookup_transform(
                "base_link",
                "cadera_back_iz",
                now
            )
            print(transform2)

           
            self.get_logger().info(f"Transformación obtenida: {transform2}")
            # self.timer2.cancel()
            print(self.tf_buffer.can_transform(self.target_frame, self.source_frame, rclpy.time.Time()))
        else :
            print("no consiguió leer la transformación")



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


# Llamar a la función


if __name__ == '__main__':
    main()

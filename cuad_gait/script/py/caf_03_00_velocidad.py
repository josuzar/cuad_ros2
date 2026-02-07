#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import TwistStamped

class PIDVelocidad(Node):
    def __init__(self):
        super().__init__('pid_velocidad')
        
        # Declarar el parámetro 'D' en el nodo (si aún no lo has hecho)
        self.declare_parameter('D', 0.00)  # Valor inicial de D

        # Leer el parámetro D
        self.D = self.get_parameter('D').value  # Usar el valor declarado de D

        # Ganancias PID (ajusta según lo necesario)
        self.Kp = 1.0  # Proporcional
        self.Ki = 0.1  # Integral
        self.Kd = 0.05  # Derivativo

        # Velocidad deseada (objetivo) en m/s
        self.setpoint = 0.1  # Velocidad deseada para el robot (puedes ajustarlo según necesites)

        # Variables del PID
        self.integral = 0.0
        self.prev_error = 0.0

        # Inicialización de la velocidad medida
        self.current_velocity = 0.0  # Velocidad medida (inicialmente 0)

        # Suscripción a la velocidad medida (torso_speed)
        self.create_subscription(
            Float32, '/torso_speed', self.callback, 10
        )

        # Publicador del valor de D ajustado por PID
        self.pub = self.create_publisher(Float32, '/D_control', 10)

        # Publicador de velocidad completa
        self.pub_vel = self.create_publisher(TwistStamped, '/torso_vel', 10)

        # Temporizador para el ciclo de actualización
        self.create_timer(0.1, self.pid_update)  # 10 Hz, actualizar cada 100ms

    def callback(self, msg: Float32):
        # Esta función se llama cuando recibimos la velocidad medida
        self.current_velocity = msg.data

    def pid_update(self):
        # Verificar si current_velocity está disponible
        if self.current_velocity is None:
            self.get_logger().warn("Velocidad medida aún no disponible")
            return
        
        # Controlador PID
        error = self.setpoint - self.current_velocity
        self.integral += error * 0.1  # el intervalo de tiempo es 0.1 segundos
        derivative = (error - self.prev_error) / 0.1  # diferencia entre el error actual y el previo

        # Salida del PID
        pid_output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative

        # Guardar el error actual para la siguiente iteración
        self.prev_error = error

        # Ajustar el valor de D (desplazamiento) con la salida del PID
        self.D += pid_output

        # Asegurarse de que D no sea negativo
        self.D = max(0.0, self.D)

        # Publicar el valor ajustado de D (desplazamiento)
        control_msg = Float32()
        control_msg.data = self.D
        self.pub.publish(control_msg)

        # Actualizar el parámetro de ROS 2 con el nuevo valor de D
        self.set_parameters([rclpy.parameter.Parameter('D', rclpy.Parameter.Type.DOUBLE, self.D)])

        # Mostrar la velocidad y el valor de D ajustado
        self.get_logger().info(f"Velocidad: {self.current_velocity:.3f} m/s, PID Salida: {pid_output:.3f}, D: {self.D:.3f}")

        # Publicar velocidad completa (ajustando la velocidad lineal)
        vel_msg = TwistStamped()
        vel_msg.header.stamp = self.get_clock().now().to_msg()

        # Usar D para controlar la velocidad en dirección x
        vel_msg.twist.linear.x = self.D  # Aquí usamos D como la velocidad de avance (ajustado por PID)

        # Publicar el mensaje de velocidad
        self.pub_vel.publish(vel_msg)

def main(args=None):
    rclpy.init(args=args)
    pid_node = PIDVelocidad()
    rclpy.spin(pid_node)
    pid_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

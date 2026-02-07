#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

class JointPIDController(Node):
    def __init__(self):
        super().__init__('joint_pid_controller')

        # Nombre del joint que quieres controlar (índice 0 en tu controlador)
        self.joint_name = 'antebrazo_brazo_back_iz'
        self.joint_index = None  # Se encuentra dinámicamente al inicio

        # Parámetros PID
        self.kp = 1.0
        self.ki = 1.0
        self.kd = 0.0

        # Variables de estado
        self.error_sum = 0.00
        self.last_error = 0.0
        self.last_time = self.get_clock().now()

        self.setpoint = 0.1 # Posición deseada en radianes

        # Subscripción al estado de las articulaciones
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10)

        # Publicador de esfuerzos al controlador
        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/joint_effort_test_controller/commands',
            10)

    def joint_state_callback(self, msg):
        # Buscar el índice del joint solo una vez
        if self.joint_index is None:
            if self.joint_name in msg.name:
                self.joint_index = msg.name.index(self.joint_name)
            else:
                return

        current_position = msg.position[self.joint_index]
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        error = self.setpoint - current_position
        self.error_sum += error * dt
        d_error = (error - self.last_error) / dt if dt > 0 else 0.0
        self.last_error = error

        # Cálculo PID
        effort = self.kp * error + self.ki * self.error_sum + self.kd * d_error

        # Publicar esfuerzo solo para esta articulación (índice 1 es otro joint)
        msg_out = Float64MultiArray()
        msg_out.data = [0.0, effort]  # [para cadera, para antebrazo]
        self.publisher.publish(msg_out)

def main(args=None):
    rclpy.init(args=args)
    node = JointPIDController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

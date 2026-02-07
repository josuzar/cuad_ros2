#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from time import sleep
from subprocess import run

class RobotControlNode(Node):
    def __init__(self):
        super().__init__('robot_control_node')

        # Crear publicador
        self.pub = self.create_publisher(JointTrajectory, '/joint_group_effort_controller/joint_trajectory', 10)

        # Ejecutar el primer comando para mover las articulaciones
        self.get_logger().info("Ejecutando movimiento de las articulaciones...")
        self.publish_trajectory()

        # Crear un temporizador para esperar 2 segundos
        self.create_timer(1.0, self.teleport_robot)  # Después de 2 segundos, teletransportar el robot

    def publish_trajectory(self):
        """Función para publicar la trayectoria de las piernas del robot"""
        trajectory = JointTrajectory()

        # Establecer el encabezado
        trajectory.header.stamp.sec = 0
        trajectory.header.stamp.nanosec = 0
        trajectory.header.frame_id = ''

        # Establecer los nombres de las articulaciones
        trajectory.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz',
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de',
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz',
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]

        # Establecer los puntos de la trayectoria
        point = JointTrajectoryPoint()
        point.positions = [
            0.0, 0.2, -0.5,  
            0.0, 0.2, -0.5,
            0.0, 0.2, -0.5,
            0.0, 0.2, -0.5
        ]
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 0

        trajectory.points.append(point)

        # Publicar el mensaje
        self.get_logger().info("Publicando trayectoria...")
        self.pub.publish(trajectory)

    def teleport_robot(self):
        """Función para teletransportar el robot a la posición especificada"""
        self.get_logger().info("Teletransportando el robot...")
        command = [
            'gz', 'model', '-m', 'Cuad_dog', '-x', '0.0', '-y', '0.0', '-z', '0.23',
            '-R', '0.0', '-P', '0.0', '-Y', '0.0'
        ]
        run(command)  # Ejecutar el comando con subprocess


def main(args=None):
    rclpy.init(args=args)

    # Crear el nodo y ejecutarlo
    robot_control_node = RobotControlNode()

    # Mantener el nodo activo
    rclpy.spin(robot_control_node)

    # Cerrar el nodo al finalizar
    robot_control_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

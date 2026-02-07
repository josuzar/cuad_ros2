#!/usr/bin/env python3
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from joint_position_generator import JointPositionGenerator

class RobotMarcha(Node):
    def __init__(self):
        super().__init__('marcha_comando')
        self.publisher_ = self.create_publisher(
            JointTrajectory,
            '/joint_group_effort_controller/joint_trajectory',
            10
        )
        self.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz', 
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de', 
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz', 
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]
        # Instancia la clase que genera las posiciones
        self.generator = JointPositionGenerator()
        # Crea dos timers:
        # Uno que actualiza la posición cada 1ms
        self.timer_1ms = self.create_timer(0.001, self.callback_timer_1ms)
        # Otro que publica cada 10ms
        self.timer_5ms = self.create_timer(0.01, self.callback_bucle_timer_5ms)
        self.i=0

    
    def callback_timer_1ms(self):
        self.generator.update_positions() 
        print("hola timer _ 1ms")

    def callback_bucle_timer_5ms(self):
        # Prepara el mensaje de trayectoria
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec= 0
        point = JointTrajectoryPoint()
        point.positions = self.generator.joint_total
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 25000000  # 25ms
        msg.points = [point]
        # Publica el mensaje
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotMarcha()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

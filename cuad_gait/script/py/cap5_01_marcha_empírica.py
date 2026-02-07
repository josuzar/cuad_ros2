#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class RobotMarcha(Node):
    def __init__(self):
        super().__init__('marcha_empirica')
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

        self.paso1=[
                        0.0, 0.254, -0.1135, 
                        0.0, -0.130, -0.07,
                        0.0, -0.135, -0.038,
                        0.0, 0.319, -0.1245
                    ]
        self.paso2=[
                        0.0, -0.130, -0.07,
                        0.0, 0.254, -0.1135, 
                        0.0, 0.319, -0.1245,
                        0.0, -0.135, -0.038
                    ]
        self.i=0       
        self.timer_5ms = self.create_timer(1.0, self.callback_bucle_timer_1s)


    

    def callback_bucle_timer_1s(self):
        # Prepara el mensaje de trayectoria
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec= 0
        point = JointTrajectoryPoint()
        if (self.i==0):
            point.positions = self.paso1
            # print(point.positions)
            self.i=1
        else:
            point.positions = self.paso2    
            self.i=0    
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 0  # 25ms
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

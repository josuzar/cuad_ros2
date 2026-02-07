import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class JointTrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('joint_trajectory_publisher')
        # Publicador al tópico
        self.publisher_ = self.create_publisher(JointTrajectory, '/joint_group_effort_controller/joint_trajectory', 10)

        # Crear y publicar el mensaje
        self.publish_trajectory()

    def publish_trajectory(self):
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = ''
        msg.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz',
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de',
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz',
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]

        point = JointTrajectoryPoint()
        point.positions = [
            0.0, 0.0, -0.5,
            0.0, 0.0, -0.5,
            0.0, 0.0, -0.5,
            0.0, 0.0, -0.5
        ]
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 0

        msg.points = [point]

        self.publisher_.publish(msg)
        self.get_logger().info("Mensaje publicado en /joint_group_effort_controller/joint_trajectory")

def main(args=None):
    rclpy.init(args=args)
    node = JointTrajectoryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
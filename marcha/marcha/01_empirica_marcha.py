import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class JointTrajectoryPublisher(Node):
    
    def __init__(self):
        self.i=0.5
        super().__init__('marcha_comando')
        
        self.publisher_ = self.create_publisher(JointTrajectory, '/joint_group_effort_controller/joint_trajectory', 10)
        timer_period = 1.0  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.joint_names = [
              'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz', 
              'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de', 
              'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz', 
              'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
              ]
    
    def timer_callback(self):
        msg = JointTrajectory()
        # msg.header.stamp = self.get_clock().now().to_msg()
        self.i=-self.i
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.stamp.nanosec
        msg.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        point.positions = [
            0.0, 0.0, self.i,
            0.0, 0.0, self.i,
            0.0, 0.0, self.i,
            0.0, 0.0, self.i
        ]
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 0
        msg.points = [point]
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing joint trajectory')

def main(args=None):
    rclpy.init(args=args)
    marcha_comando = JointTrajectoryPublisher()
    rclpy.spin(marcha_comando)
    marcha_comando.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

    
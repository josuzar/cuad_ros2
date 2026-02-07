import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class JointStateSubscriber(Node):

    def __init__(self):
        super().__init__('joint_state_subscriber')
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10)
        self.subscription  # prevent unused variable warning

    def joint_state_callback(self, msg):
        # Buscar la articulación que te interesa
        joint_name = 'torso_cadera_back_iz'  # Cambia esto por el nombre de la articulación que te interesa
        if joint_name in msg.name:
            index = msg.name.index(joint_name)
            position = msg.position[index]
            velocity = msg.velocity[index]
            self.get_logger().info(f'Joint: {joint_name}, Position: {position}, Velocity: {velocity}')
        else:
            self.get_logger().warn(f'Joint {joint_name} not found in joint states')

def main(args=None):
    rclpy.init(args=args)
    joint_state_subscriber = JointStateSubscriber()
    rclpy.spin(joint_state_subscriber)
    joint_state_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
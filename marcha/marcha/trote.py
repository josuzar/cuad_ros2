import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import math

class JointTrajectoryPublisher(Node):
    def __init__(self):
        self.posfija=0.4
        self.t1=-0.3
        self.t=0.0
        self.t2=0.3
        self.i=0
        super().__init__('marcha_comando')
        self.publisher_ = self.create_publisher(JointTrajectory, '/joint_group_effort_controller/joint_trajectory', 10)
        
        # Suscriptor del estado de las articulaciones
        # self.subscription = self.create_subscription(
        #     JointState,
        #     '/joint_states',
        #     self.joint_state_callback,
        #     10
        # )

        timer_period = 0.01 # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz', 
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de', 
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz', 
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]
        self.target_joint_name = 'torso_cadera_back_iz'
        self.jooints=[]
        self.current_joint_velocity = None


    def timer_callback(self):

        self.i += 1
        #print(f"Iteración: {self.i}")
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()

  
        self.t = self.i /100
          # Simula 1 ms por ejecución
        self.joint = -0.3 * math.cos(2 * math.pi * self.t / 1)+0.3
        #print(self.t)
        #print(self.joint )
        self.t1=self.joint

 

        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec= 0
        msg.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        self.joints = [
            0.0, -self.t1, self.t1,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, -self.t1, self.t1
        ]
        point.positions=self.joints
        #print(point.positions)
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 25000000


        msg.points = [point]
        self.publisher_.publish(msg)
        # self.get_logger().info('Publishing joint trajectory')
        # if self.current_joint_velocity is not None:
        #     self.get_logger().info(f"Velocidad actual de {self.target_joint_name}: {self.current_joint_velocity}")


    # def joint_state_callback(self, msg):
    #     if self.target_joint_name in msg.name:
    #         idx = msg.name.index(self.target_joint_name)
    #         if idx < len(msg.velocity):
    #             if math.isnan(msg.velocity[idx]):
    #                 self.get_logger().warn(f"Recibido valor nan en la velocidad de {self.target_joint_name}")
    #             else:
    #                 self.current_joint_velocity = msg.velocity[idx]
    #         else:
    #             self.get_logger().warn(f"No se encontró velocidad para {self.target_joint_name} en joint_states")


def main(args=None):
    rclpy.init(args=args)
    marcha_comando = JointTrajectoryPublisher()
    rclpy.spin(marcha_comando)
    marcha_comando.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()





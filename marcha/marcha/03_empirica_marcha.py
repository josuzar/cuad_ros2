import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import math




# Clase dedicada a generar las posiciones de los joints
class JointPositionGenerator:
    t: float  #por cada ejecución debo suponer que avanza un milisegundo
    joint: float
    def __init__(self):
        self.t = 0
        self.joint = 0
        self.joint_total=[]
    
    def update_positions(self):
        self.t += 1 / 1000  # Simula 1 ms por ejecución
        self.joint = -0.3 * math.cos(2 * math.pi * self.t / 1)+0.3

        # Retorna la lista de posiciones para cada joint
        self.joint_total=[
            0.0, -self.joint, self.joint,   # Por ejemplo, para el primer grupo de joints
            0.0, 0.0, 0.0,                  # Para el segundo grupo (ajusta según tus necesidades)
            0.0, 0.0, 0.0,                  # Tercer grupo
            0.0, -self.joint, self.joint    # Cuarto grupo
        ]
        return self.joint_total


# Clase que se encarga de publicar la trayectoria
class Robot_marcha(Node):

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
        self.target_joint_name = 'torso_cadera_back_iz'
        # self.current_joint_velocity = None
        self.generator = JointPositionGenerator()
        self.timer_1ms = self.create_timer(0.001, self.callback_timer_1ms)
        self.timer_5ms = self.create_timer(0.01, self.callback_bucle_timer_5ms)
        self.i=0
    
    def callback_timer_1ms(self):
        self.generator.update_positions() 


    def callback_bucle_timer_5ms(self):
        # Genera las posiciones utilizando la clase separada
        # Prepara el mensaje de trayectoria
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec= 0
        point = JointTrajectoryPoint()
        point.positions = self.generator.joint_total
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 25000000

        msg.points = [point]
        # Publica el mensaje
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = Robot_marcha()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

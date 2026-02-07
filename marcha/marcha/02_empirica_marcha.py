import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import math

# Clase dedicada a generar las posiciones de los joints
class JointPositionGenerator:
    
    def __init__(self, posfija=0.4):
        self.posfija = posfija
        self.t1 = -0.3
        self.t2 = 0.3

    def update_positions(self):
        # Lógica para alternar entre dos posiciones
        if self.t1 == 0:
            self.t1 = -self.posfija
            self.t2 = self.posfija
        else:
            self.t1 = 0.0
            self.t2 = 0.0

        # Retorna la lista de posiciones para cada joint
        return [
            0.0, self.t1, self.t2,   # Por ejemplo, para el primer grupo de joints
            0.0, 0.0, 0.0,           # Para el segundo grupo (ajusta según tus necesidades)
            0.0, 0.0, 0.0,           # Tercer grupo
            0.0, self.t1, self.t2    # Cuarto grupo
        ]

# Clase que se encarga de publicar la trayectoria
class JointTrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('marcha_comando')
        self.publisher_ = self.create_publisher(
            JointTrajectory,
            '/joint_group_effort_controller/joint_trajectory',
            10
        )
        
        # Suscriptor del estado de las articulaciones
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.timer = self.create_timer(0.5, self.timer_callback)

        self.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz', 
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de', 
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz', 
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]
        self.target_joint_name = 'torso_cadera_back_iz'
        self.current_joint_velocity = None

        # Instancia del generador de posiciones
        self.position_generator = JointPositionGenerator()

    def timer_callback(self):
        # Genera las posiciones utilizando la clase separada
        positions = self.position_generator.update_positions()

        # Prepara el mensaje de trayectoria
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 250000000

        msg.points = [point]

        # Publica el mensaje
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing joint trajectory')

        if self.current_joint_velocity is not None:
            self.get_logger().info(f"Velocidad actual de {self.target_joint_name}: {self.current_joint_velocity}")

    def joint_state_callback(self, msg):
        if self.target_joint_name in msg.name:
            idx = msg.name.index(self.target_joint_name)
            if idx < len(msg.velocity):
                if math.isnan(msg.velocity[idx]):
                    self.get_logger().warn(f"Recibido valor nan en la velocidad de {self.target_joint_name}")
                else:
                    self.current_joint_velocity = msg.velocity[idx]
            else:
                self.get_logger().warn(f"No se encontró velocidad para {self.target_joint_name} en joint_states")

def main(args=None):
    rclpy.init(args=args)
    node = JointTrajectoryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

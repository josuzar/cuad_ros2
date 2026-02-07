import rclpy
from rclpy.node import Node

class MiNodo(Node):
    def __init__(self):
        super().__init__('mi_nodo')
        # Timer que se ejecuta cada 0.5 segundos
        self.timer1 = self.create_timer(0.5, self.callback_timer1)
        # Timer que se ejecuta cada 1 segundo
        self.timer2 = self.create_timer(1.0, self.callback_timer2)

    def callback_timer1(self):
        self.get_logger().info('Callback del Timer 1: cada 0.5 segundos')

    def callback_timer2(self):
        self.get_logger().info('Callback del Timer 2: cada 1 segundo')

def main(args=None):
    rclpy.init(args=args)
    nodo = MiNodo()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

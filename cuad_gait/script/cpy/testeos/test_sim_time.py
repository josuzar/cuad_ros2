#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from planning.sim_time_monitor import SimTimeMonitor   # importa tu clase


class SimTimeTestNode(Node):

    def __init__(self):
        super().__init__('sim_time_test_node')

        # IMPORTANTE: usar tiempo simulado
        self.set_parameters([
            rclpy.parameter.Parameter(
                'use_sim_time',
                rclpy.Parameter.Type.BOOL,
                True
            )
        ])

        self.sim_time = SimTimeMonitor(self)

        # Timer rápido (no impone Hz al reloj)
        self.timer = self.create_timer(0.001, self.loop)

        self.get_logger().info("🧪 SimTimeTestNode iniciado")

    def loop(self):
        t = self.sim_time.tick()
        if t is not None:
            self.get_logger().info(f"⏱️ Tiempo simulado acumulado: {t:.6f} s")
        


def main():
    rclpy.init()
    node = SimTimeTestNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

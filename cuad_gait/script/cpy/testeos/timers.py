#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import time

from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from planning.sim_time_monitor import SimTimeMonitor   # importa tu clase


class TimeMonitorNode(Node):
    """
    Mide y compara:
    - Tiempo SIMULADO (Gazebo /clock)
    - Tiempo WALL (timer ROS 2)
    - Frecuencia real de ambos
    """

    def __init__(self):
        super().__init__('time_monitor_node')
        self.set_parameters([
            rclpy.parameter.Parameter(
                'use_sim_time',
                rclpy.Parameter.Type.BOOL,
                True
            )
        ])
        self.sim_time = SimTimeMonitor(self)
        # ----------------------------
        # Usar tiempo simulado
        # ----------------------------
        self.set_parameters([
            rclpy.parameter.Parameter(
                'use_sim_time',
                rclpy.Parameter.Type.BOOL,
                True
            )
        ])

        # ----------------------------
        # Variables WALL TIME
        # ----------------------------
        self.wall_t0 = time.time()
        self.wall_last = self.wall_t0
        self.wall_ticks = 0
        

        # ----------------------------
        # Variables SIM TIME
        # ----------------------------
        self.sim_t0 = None
        self.sim_last = None
        self.sim_ticks = 0
    

        # ----------------------------
        # TIMER ROS 2 (wall-time driven)
        # ----------------------------
        self.timer = self.create_timer(0.001, self.timer_cb)  # 1 ms

        # ----------------------------
        # QoS CORRECTO PARA /clock
        # ----------------------------
        clock_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.create_subscription(
            Clock,
            '/clock',
            self.clock_cb,
            clock_qos
        )

        self.get_logger().info("⏱️ Monitor de tiempo y frecuencia iniciado")

    # ============================================================
    # TIMER WALL
    # ============================================================
    def timer_cb(self):
        now = time.time()
        dt = now - self.wall_last
        self.wall_last = now-self.wall_t0 
        self.wall_ticks += 1


        
        # Reporte cada 1 segundo real
        if now - self.wall_t0 >= 1.0:
            freq = self.wall_ticks / (now - self.wall_t0)
            self.get_logger().info(
                f"[WALL ] freq ≈ {freq:7.1f} Hz"
            )
            self.wall_t0 = now
            self.wall_ticks = 0
        print("t0 inicial: ",self.wall_t0)
        print("tiempo inicial gazebo :", self.sim_time._t0_s )
        print("timer de wall                1:  " ,self.wall_last)
        print("timer de tick wall           1:  " ,self.wall_ticks)
        print("tiempo de Gazebo en timer    1:  ",self.sim_time.tick())
        # self.get_logger().info("🧪 Resultado del callback: {}".format(self.wall_ticks))

    # ============================================================
    # CLOCK SIMULADO (Gazebo)
    # ============================================================
    def clock_cb(self, msg: Clock):
        now_sim = msg.clock.sec + msg.clock.nanosec * 1e-9

        # Inicialización
        if self.sim_t0 is None:
            self.sim_t0 = now_sim
            self.sim_last = now_sim
            self.sim_t0= self.sim_time._t0_s        
            return

        dt_sim = now_sim - self.sim_last
        if dt_sim <= 0.0:
            return

        self.sim_last = now_sim
        self.sim_ticks += 1

        sim_elapsed = now_sim - self.sim_t0

        # Reporte cada 1 segundo SIMULADO
        # if sim_elapsed >= 1.0:
        #     freq_sim = self.sim_ticks / sim_elapsed
        #     self.get_logger().info(
        #         f"[CLOCK] sim_time = {sim_elapsed:6.3f} s | freq ≈ {freq_sim:7.1f} Hz"
        #     )
        #     self.sim_t0 = now_sim
        #     self.sim_ticks = 0
        print("El tiempo de gazebo en topic 2:  ", sim_elapsed)
                


def main():
    rclpy.init()
    node = TimeMonitorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

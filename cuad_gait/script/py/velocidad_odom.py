#!/usr/bin/env python3
import rclpy, numpy as np
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener

from cuadrupedo.timesimulacion import SimTimeMonitor  # Asegúrate de importar la clase



class TorsoVel(Node):
    def __init__(self):
        super().__init__('torso_velocity')
        self.pub = self.create_publisher(TwistStamped, '/torso_vel', 10)
        self.pub_mod = self.create_publisher(Float32, '/torso_speed', 10)

        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)

        self.prev_t = None
        self.prev_p = None

        self.v_buffer = []  # ← aquí se inicializa el buffer

        self.sim_time = SimTimeMonitor(self)

        self.create_timer(0.1, self.step)  # 10 Hz (no 100 Hz)

    def step(self):
        try:
            tr = self.tf_buf.lookup_transform("odom", "base_link", rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"No TF: {e}")
            return

        p = np.array([tr.transform.translation.x,
                      tr.transform.translation.y,
                      0.0])
        t = self.sim_time._clock.now().nanoseconds * 1e-9

        if self.prev_t is not None:
            v = (p - self.prev_p) / (t - self.prev_t)
            v_mod = np.linalg.norm(v)

            # Agregar al buffer y mantener longitud fija
            self.v_buffer.append(v_mod)
            if len(self.v_buffer) > 20:
                self.v_buffer.pop(0)
            v_avg = np.mean(self.v_buffer)

            print(f"t = {t:.2f} s, |v| = {v_mod:.4f} m/s, ⟨v⟩ = {v_avg:.4f} m/s")

            # Publicar Twist completo
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = v
            self.pub.publish(msg)

            # Publicar velocidad promedio suavizada
            self.pub_mod.publish(Float32(data=v_avg))

        self.prev_p, self.prev_t = p, t

def main(args=None):
    rclpy.init(args=args)
    node = TorsoVel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

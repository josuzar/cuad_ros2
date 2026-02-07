#!/usr/bin/env python3
import rclpy
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener

from scipy.signal import iirnotch, lfilter
from cuadrupedo.timesimulacion import SimTimeMonitor  # Asegúrate de importar la clase

class TorsoVelFiltered(Node):
    def __init__(self):
        super().__init__('torso_velocity_notch')

        # Publicadores
        self.pub_raw = self.create_publisher(TwistStamped, '/torso_vel_raw', 10)
        self.pub_filt = self.create_publisher(TwistStamped, '/torso_vel_filtered', 10)
        self.pub_mod = self.create_publisher(Float32, '/torso_speed_filtered', 10)

        # TF
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)

        self.prev_t = None
        self.prev_p = None

        # --- Diseño de notch filters ---
        Fs = 10.0   # Hz (tu timer es 0.1s → 10 Hz)

        # Notch en 1 Hz
        f0_1 = 0.5
        Q1 = 30.0
        b1, a1 = iirnotch(f0_1, Q1, Fs)

        # Notch en 2 Hz (armónico)
        f0_2 = 1.0
        Q2 = 30.0
        b2, a2 = iirnotch(f0_2, Q2, Fs)

        # Coeficientes combinados: aplicamos secuencialmente
        self.filters = [
            (b1, a1, np.zeros(max(len(a1), len(b1)) - 1)),  # para X
            (b1, a1, np.zeros(max(len(a1), len(b1)) - 1)),  # para Y
            (b2, a2, np.zeros(max(len(a2), len(b2)) - 1)),  # para X
            (b2, a2, np.zeros(max(len(a2), len(b2)) - 1))   # para Y
        ]

        # Buffer para suavizar las velocidades
        self.v_buffer = []

        # Crear el timer para el ciclo de actualización
        self.create_timer(0.1, self.step)  # 10 Hz

        # Usamos SimTimeMonitor para asegurar que el tiempo simulado se usa correctamente
        self.sim_time = SimTimeMonitor(self)

    def apply_filters(self, value, idx_pair):
        """Aplica los dos notch en cascada a value (X o Y)."""
        # idx_pair = (0,2) para X ; (1,3) para Y
        for idx in idx_pair:
            b, a, zi = self.filters[idx]
            value_out, zi = lfilter(b, a, [value], zi=zi)
            self.filters[idx] = (b, a, zi)  # guardar nuevo estado
            value = float(value_out)
        return value

    def step(self):
        try:
            tr = self.tf_buf.lookup_transform("odom", "base_link", rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"No TF: {e}")
            return

        # Solo XY, anulamos Z
        p = np.array([tr.transform.translation.x,
                      tr.transform.translation.y,
                      0.0])
        t = self.sim_time._clock.now().nanoseconds * 1e-9

        if self.prev_t is not None:
            dt = t - self.prev_t
            if dt <= 0:
                return

            v_xy = (p - self.prev_p) / dt  # vector [vx, vy]
            vx, vy = v_xy[0], v_xy[1]

            # --- Filtrar con notch 1 Hz y 2 Hz ---
            vx_f = self.apply_filters(vx, (0, 2))
            vy_f = self.apply_filters(vy, (1, 3))

            # Agregar al buffer y mantener longitud fija
            self.v_buffer.append(np.linalg.norm([vx_f, vy_f]))
            if len(self.v_buffer) > 20:  # Mantener 20 valores
                self.v_buffer.pop(0)
            v_avg = np.mean(self.v_buffer)

            # Publicar velocidad cruda
            msg_raw = TwistStamped()
            msg_raw.header.stamp = self.get_clock().now().to_msg()
            msg_raw.twist.linear.x = vx
            msg_raw.twist.linear.y = vy
            msg_raw.twist.linear.z = 0.0
            self.pub_raw.publish(msg_raw)

            # Publicar velocidad filtrada
            msg_filt = TwistStamped()
            msg_filt.header.stamp = self.get_clock().now().to_msg()
            msg_filt.twist.linear.x = vx_f
            msg_filt.twist.linear.y = vy_f
            msg_filt.twist.linear.z = 0.0
            self.pub_filt.publish(msg_filt)

            # Publicar la magnitud filtrada (promedio)
            self.pub_mod.publish(Float32(data=v_avg))

            # Imprimir en el log
            self.get_logger().info(
                f"|v|={v_avg:.4f}"
            )

        self.prev_p, self.prev_t = p, t


def main(args=None):
    rclpy.init(args=args)
    node = TorsoVelFiltered()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

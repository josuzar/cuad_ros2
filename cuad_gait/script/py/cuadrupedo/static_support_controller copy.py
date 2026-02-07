#!/usr/bin/env python3
import math
import numpy as np

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Empty


def quat_to_yaw(q):
    """Yaw (Z) from quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def wrap_to_pi(a):
    """Wrap angle to [-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class StaticSupportController(Node):
    """
    Control mínimo ANTI-PATINAJE en apoyo completo (pasivo / disipativo) + "carga diferencial":
      - Disipación horizontal: Fx = -dx*vx, Fy = -dy*vy, Mz = -dpsi*wz
      - Carga diferencial (proxy de Fn): redistribuye torque entre patas según (vx, vy)
        para aumentar "agarre" en la dirección opuesta al deslizamiento.

    IMPORTANTE:
    - Con solo 4 joints de cadera, no siempre puedes generar fuerzas tangenciales reales.
    - La carga diferencial a veces ayuda a "morder" el suelo si tu cinemática permite
      modificar el reparto de normales (Fn) indirectamente.

    Publica un Float64MultiArray con 4 esfuerzos, en orden:
      [FR, FL, RR, RL]  (debe coincidir con tu controller YAML)
    """

    def __init__(self):
        super().__init__('static_support_controller')

        # ------------------------
        # Parámetros configurables
        # ------------------------
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('command_topic', '/effort_controller/commands')

        self.declare_parameter('joint_names', [
            'torso_cadera_ade_de',  # FR
            'torso_cadera_ade_iz',  # FL
            'torso_cadera_back_de', # RR
            'torso_cadera_back_iz'  # RL
        ])

        # Damping gains (anti-patinaje)
        self.declare_parameter('dx', 60.0)
        self.declare_parameter('dy', 80.0)
        self.declare_parameter('dpsi', 25.0)

        # (Opcional) términos de posición (NO recomendado en 4 apoyos)
        self.declare_parameter('use_position_terms', False)
        self.declare_parameter('kx', 0.0)
        self.declare_parameter('ky', 0.0)
        self.declare_parameter('kpsi', 0.0)

        # Saturations para u=[Fx,Fy,Mz]
        self.declare_parameter('Fx_max', 30.0)
        self.declare_parameter('Fy_max', 30.0)
        self.declare_parameter('Mz_max', 15.0)

        # Saturación por joint
        self.declare_parameter('tau_max', 20.0)

        # Deadbands (evita ruido odom)
        self.declare_parameter('vx_deadband', 0.03)
        self.declare_parameter('vy_deadband', 0.03)
        self.declare_parameter('wz_deadband', 0.02)

        # Control rate
        self.declare_parameter('dt', 0.01)

        # Enable/disable
        self.declare_parameter('enabled', True)

        # Low-pass on commands (0..1). 0 = sin filtro, 1 = muy lento
        self.declare_parameter('cmd_filter_alpha', 0.2)

        # Matriz B (4x3) como lista plana (12 floats) para evitar nested list TypeError
        self.declare_parameter('B_flat', [
            0.0,  1.0,  1.0,  # FR
            0.0, -1.0,  1.0,  # FL
            0.0,  1.0, -1.0,  # RR
            0.0, -1.0, -1.0   # RL
        ])

        # ------------------------
        # NUEVO: CARGA DIFERENCIAL (proxy Fn) segun deslizamiento
        # ------------------------
        # Ganancia principal de "carga" (sube esto si no hace nada)
        self.declare_parameter('kz', 200.0)

        # Limitador de cuánto se redistribuye por pata
        self.declare_parameter('dz_max', 15.0)

        # Mezcla entre el torque "B@u" y la carga diferencial.
        # 0.0 -> solo B@u, 1.0 -> solo carga diferencial, 0.5 -> mezcla
        self.declare_parameter('load_mix', 0.7)

        # Si quieres desactivar rápido esta parte:
        self.declare_parameter('enable_load_redistribution', True)

        # ------------------------
        # Leer parámetros
        # ------------------------
        self.odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.command_topic = self.get_parameter('command_topic').get_parameter_value().string_value
        self.joint_names = list(self.get_parameter('joint_names').value)

        self.dx = float(self.get_parameter('dx').value)
        self.dy = float(self.get_parameter('dy').value)
        self.dpsi = float(self.get_parameter('dpsi').value)

        self.use_position_terms = bool(self.get_parameter('use_position_terms').value)
        self.kx = float(self.get_parameter('kx').value)
        self.ky = float(self.get_parameter('ky').value)
        self.kpsi = float(self.get_parameter('kpsi').value)

        self.Fx_max = float(self.get_parameter('Fx_max').value)
        self.Fy_max = float(self.get_parameter('Fy_max').value)
        self.Mz_max = float(self.get_parameter('Mz_max').value)
        self.tau_max = float(self.get_parameter('tau_max').value)

        self.vx_db = float(self.get_parameter('vx_deadband').value)
        self.vy_db = float(self.get_parameter('vy_deadband').value)
        self.wz_db = float(self.get_parameter('wz_deadband').value)

        self.dt = float(self.get_parameter('dt').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        self.alpha = float(self.get_parameter('cmd_filter_alpha').value)
        self.alpha = min(max(self.alpha, 0.0), 1.0)

        B_flat = list(self.get_parameter('B_flat').value)
        if len(B_flat) != 12:
            raise ValueError("B_flat must have 12 floats (4x3 flattened).")
        self.B = np.array(B_flat, dtype=float).reshape((4, 3))

        # Carga diferencial
        self.kz = float(self.get_parameter('kz').value)
        self.dz_max = float(self.get_parameter('dz_max').value)
        self.load_mix = float(self.get_parameter('load_mix').value)
        self.load_mix = min(max(self.load_mix, 0.0), 1.0)
        self.enable_load = bool(self.get_parameter('enable_load_redistribution').value)

        # ------------------------
        # Estado
        # ------------------------
        self.odom = None

        self.x0 = None
        self.y0 = None
        self.psi0 = None

        self.tau_filt = np.zeros(4, dtype=float)

        # ------------------------
        # ROS I/O
        # ------------------------
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        self.cmd_pub = self.create_publisher(Float64MultiArray, self.command_topic, 10)
        self.create_service(Empty, '~/reset_reference', self.reset_reference_srv)
        self.timer = self.create_timer(self.dt, self.control_loop)

        # ------------------------
        # Logs
        # ------------------------
        self.get_logger().info("StaticSupportController listo (ANTI-PATINAJE + CARGA DIFERENCIAL).")
        self.get_logger().info(f"  Odom: {self.odom_topic}")
        self.get_logger().info(f"  Cmd : {self.command_topic}")
        self.get_logger().info(f"  Joints order: {self.joint_names}")
        self.get_logger().info(f"  use_position_terms: {self.use_position_terms}")
        self.get_logger().info(f"  enable_load_redistribution: {self.enable_load}")
        self.get_logger().info(f"  kz={self.kz}, dz_max={self.dz_max}, load_mix={self.load_mix}")
        self.get_logger().info("Servicio: ~/reset_reference (std_srvs/Empty) para fijar x0,y0,psi0 a la pose actual.")
        self.get_logger().info(f"  B=\n{self.B}")

    def odom_cb(self, msg: Odometry):
        self.odom = msg

        if self.x0 is None:
            self.x0 = msg.pose.pose.position.x
            self.y0 = msg.pose.pose.position.y
            self.psi0 = quat_to_yaw(msg.pose.pose.orientation)
            self.get_logger().info(
                f"Referencia inicial fijada: x0={self.x0:.3f}, y0={self.y0:.3f}, psi0={self.psi0:.3f} rad"
            )

    def reset_reference_srv(self, request, response):
        if self.odom is None:
            self.get_logger().warn("No hay odom aún; no puedo resetear referencia.")
            return response

        self.x0 = self.odom.pose.pose.position.x
        self.y0 = self.odom.pose.pose.position.y
        self.psi0 = quat_to_yaw(self.odom.pose.pose.orientation)
        self.get_logger().info(
            f"Referencia reseteada: x0={self.x0:.3f}, y0={self.y0:.3f}, psi0={self.psi0:.3f} rad"
        )
        return response

    @staticmethod
    def clamp(v, vmax):
        return max(-vmax, min(vmax, v))

    @staticmethod
    def deadband(v, db):
        return 0.0 if abs(v) < db else v

    def _compute_load_redistribution(self, vx, vy):
        """
        Proxy de redistribución de carga (Fn):
          - Si vx > 0 (se va hacia +x), carga atrás (RR, RL) y descarga adelante (FR, FL)
          - Si vy > 0 (se va hacia +y), carga derecha (FR, RR) y descarga izquierda (FL, RL)

        Retorna tau_load (4,) en orden [FR, FL, RR, RL]
        """
        # Diferenciales por eje
        dz_front = -self.kz * vx
        dz_back  =  self.kz * vx

        dz_left  = -self.kz * vy
        dz_right =  self.kz * vy

        # Limitar (muy importante)
        dz_front = self.clamp(dz_front, self.dz_max)
        dz_back  = self.clamp(dz_back,  self.dz_max)
        dz_left  = self.clamp(dz_left,  self.dz_max)
        dz_right = self.clamp(dz_right, self.dz_max)

        # Reparto a patas
        # FR = front + right
        # FL = front + left
        # RR = back  + right
        # RL = back  + left
        tau_load = np.array([
            dz_front + dz_right,  # FR
            dz_front + dz_left,   # FL
            dz_back  + dz_right,  # RR
            dz_back  + dz_left,   # RL
        ], dtype=float)

        return np.clip(tau_load, -self.tau_max, self.tau_max)

    def control_loop(self):
        if not self.enabled:
            return
        if self.odom is None:
            return

        # Estado
        x = self.odom.pose.pose.position.x
        y = self.odom.pose.pose.position.y
        psi = quat_to_yaw(self.odom.pose.pose.orientation)

        vx = self.odom.twist.twist.linear.x
        vy = self.odom.twist.twist.linear.y
        wz = self.odom.twist.twist.angular.z

        # Deadband
        vx = self.deadband(vx, self.vx_db)
        vy = self.deadband(vy, self.vy_db)
        wz = self.deadband(wz, self.wz_db)

        # Referencias (solo por si activas términos de posición)
        if self.x0 is None:
            self.x0, self.y0, self.psi0 = x, y, psi
        ex = (x - self.x0)
        ey = (y - self.y0)
        epsi = wrap_to_pi(psi - self.psi0)

        # ------------------------
        # Control pasivo (disipativo) en XY + yaw
        # ------------------------
        Fx = -self.dx * vx
        Fy = -self.dy * vy
        Mz = -self.dpsi * wz

        if self.use_position_terms:
            Fx += -self.kx * ex
            Fy += -self.ky * ey
            Mz += -self.kpsi * epsi

        Fx = self.clamp(Fx, self.Fx_max)
        Fy = self.clamp(Fy, self.Fy_max)
        Mz = self.clamp(Mz, self.Mz_max)

        u = np.array([Fx, Fy, Mz], dtype=float)

        # Torque base
        tau_base = self.B @ u
        tau_base = np.clip(tau_base, -self.tau_max, self.tau_max)

        # ------------------------
        # NUEVO: carga diferencial (proxy Fn)
        # ------------------------
        if self.enable_load:
            tau_load = self._compute_load_redistribution(vx, vy)
            # Mezcla
            tau = (1.0 - self.load_mix) * tau_base + self.load_mix * tau_load
        else:
            tau = tau_base

        # Saturación final + filtro
        tau = np.clip(tau, -self.tau_max, self.tau_max)
        self.tau_filt = (1.0 - self.alpha) * tau + self.alpha * self.tau_filt

        # Publicar
        msg = Float64MultiArray()
        msg.data = self.tau_filt.tolist()
        self.cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = StaticSupportController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

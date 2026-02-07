#!/usr/bin/env python3
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Pose, Point
from rclpy.node import Node


class ZMPProjectorDynamic:
    """
    ZMP con filtrado y rastro (RViz2):
      - Punto ZMP actual (SPHERE)
      - Rastro ZMP (LINE_STRIP)

    Mejora: derivación robusta (vel/acc filtradas) + fallback cuasi-estático.
    Convención ejes (tu robot):
        X: lateral
        Y: longitudinal (cabeza / pitch)
        Z: vertical

    Referencias: Kajita (ZMP/LIPM), Siciliano & Khatib (diferenciación numérica y filtrado).
    """

    def __init__(self,
                 node: Node,
                 com_function,                   # retorna CoM en base_link: np.array([x,y,z])
                 frame_world: str = "odom",
                 topic: str = "/zmp_marker_array",
                 max_trace_len: int = 800,
                 axis_lat: int = 0,              # X lateral
                 axis_fwd: int = 1,              # Y longitudinal
                 axis_up: int = 2,               # Z vertical
                 mode: str = "dynamic_lateral",  # "quasi_static" | "dynamic_lateral" | "dynamic_xy"
                 tau_vel: float = 0.08,          # [s] LPF velocidad
                 tau_acc: float = 0.12,          # [s] LPF aceleración
                 accel_limit: float = 25.0,      # [m/s^2] límite para evitar ZMP disparado
                 dt_min: float = 1e-4,
                 dt_max: float = 0.05,
                 trace_decim: int = 1):
        self._n = node
        self._com_fn = com_function
        self.frame = str(frame_world)
        self.pub = self._n.create_publisher(MarkerArray, topic, 10)

        # Ejes según tu convención
        self.ax_lat = int(axis_lat)
        self.ax_fwd = int(axis_fwd)
        self.ax_up  = int(axis_up)

        self.mode = str(mode)
        self.g = 9.81

        # Parámetros de filtrado
        self.tau_vel = float(tau_vel)
        self.tau_acc = float(tau_acc)
        self.accel_limit = float(accel_limit)
        self.dt_min = float(dt_min)
        self.dt_max = float(dt_max)

        # Estado para derivación robusta
        self._t_prev = None
        self._p_prev = None
        self._p_filt = None
        self._v_prev = np.zeros(3)
        self._v_filt = np.zeros(3)
        self._a_filt = np.zeros(3)

        # ---------- Markers ----------
        self._ma = MarkerArray()

        # Punto ZMP
        self._mk_zmp = Marker()
        self._mk_zmp.ns = "zmp"
        self._mk_zmp.id = 500
        self._mk_zmp.type = Marker.SPHERE
        self._mk_zmp.action = Marker.ADD
        self._mk_zmp.pose.orientation.w = 1.0
        self._mk_zmp.scale.x = 0.001
        self._mk_zmp.scale.y = 0.001
        self._mk_zmp.scale.z = 0.001
        self._mk_zmp.color.r = 1.0
        self._mk_zmp.color.g = 0.0
        self._mk_zmp.color.b = 0.0
        self._mk_zmp.color.a = 1.0

        # Rastro
        self._zmp_trace_pts = []
        self._max_trace_len = int(max_trace_len)
        self._trace_decim = max(1, int(trace_decim))
        self._trace_count = 0

        self._mk_zmp_trace = Marker()
        self._mk_zmp_trace.ns = "zmp_trace"
        self._mk_zmp_trace.id = 501
        self._mk_zmp_trace.type = Marker.LINE_STRIP
        self._mk_zmp_trace.action = Marker.ADD
        self._mk_zmp_trace.pose.orientation.w = 1.0
        self._mk_zmp_trace.scale.x = 0.001
        self._mk_zmp_trace.color.r = 1.0
        self._mk_zmp_trace.color.g = 0.3
        self._mk_zmp_trace.color.b = 0.3
        self._mk_zmp_trace.color.a = 1.0

        # Para logs controlados
        self._warn_last_t = 0.0

    # ----------------------------
    # Quaternion -> R (mundo <- cuerpo)
    # ----------------------------
    @staticmethod
    def quat_to_R(q):
        w, x, y, z = q.w, q.x, q.y, q.z
        return np.array([
            [1 - 2*(y*y + z*z),     2*(x*y - z*w),     2*(x*z + y*w)],
            [    2*(x*y + z*w), 1 - 2*(x*x + z*z),     2*(y*z - x*w)],
            [    2*(x*z - y*w),     2*(y*z + x*w), 1 - 2*(x*x + y*y)]
        ], dtype=float)

    @staticmethod
    def _lpf(prev: np.ndarray, x: np.ndarray, dt: float, tau: float) -> np.ndarray:
        """Filtro paso-bajo 1er orden: y = y + alpha(x-y), alpha = dt/(tau+dt)."""
        if tau <= 0.0:
            return x
        alpha = dt / (tau + dt)
        return prev + alpha * (x - prev)

    def _should_warn(self, t_now: float, period: float = 0.5) -> bool:
        if (t_now - self._warn_last_t) > period:
            self._warn_last_t = t_now
            return True
        return False

    # ----------------------------
    # Paso principal
    # ----------------------------
    def publish(self, pose_world_of_base: Pose, stamp_msg=None):
        # 1) CoM en base_link
        p_com_body = self._com_fn()
        if p_com_body is None:
            return

        # 2) Transformación a mundo (odom)
        t_wb = np.array([
            pose_world_of_base.position.x,
            pose_world_of_base.position.y,
            pose_world_of_base.position.z
        ], dtype=float)
        R_wb = self.quat_to_R(pose_world_of_base.orientation)
        p_w = R_wb @ p_com_body + t_wb

        # 3) Tiempo (sincronizable con /odom)
        if stamp_msg is None:
            t_now = self._n.get_clock().now().nanoseconds * 1e-9
            stamp_vis = self._n.get_clock().now().to_msg()
        else:
            # stamp_msg es builtin_interfaces/Time: sec + nanosec
            t_now = float(stamp_msg.sec) + 1e-9 * float(stamp_msg.nanosec)
            stamp_vis = stamp_msg

        # Inicialización del filtro
        if self._t_prev is None:
            self._t_prev = t_now
            self._p_prev = p_w.copy()
            self._p_filt = p_w.copy()
            return

        dt = t_now - self._t_prev

        # dt inválido
        if dt < self.dt_min or dt > self.dt_max:
            self._t_prev = t_now
            self._p_prev = p_w.copy()
            self._p_filt = p_w.copy()
            self._v_prev = np.zeros(3)
            self._v_filt = np.zeros(3)
            self._a_filt = np.zeros(3)
            if self._should_warn(t_now):
                self._n.get_logger().warn(f"[ZMP] dt inválido ({dt:.6f}s). Reset de filtros.")
            return

        # 4) Filtrado de posición
        self._p_filt = self._lpf(self._p_filt, p_w, dt, tau=0.05)

        # 5) Velocidad + filtro
        v_raw = (self._p_filt - self._p_prev) / dt
        self._v_filt = self._lpf(self._v_filt, v_raw, dt, self.tau_vel)

        # 6) Aceleración + filtro
        a_raw = (self._v_filt - self._v_prev) / dt
        self._a_filt = self._lpf(self._a_filt, a_raw, dt, self.tau_acc)

        # actualizar memoria
        self._t_prev = t_now
        self._p_prev = self._p_filt.copy()
        self._v_prev = self._v_filt.copy()

        # 7) ZMP (base cuasi-estática)
        zmp = self._p_filt.copy()
        zmp[self.ax_up] = 0.0

        # 8) Dinámico con compuerta
        if np.abs(self._a_filt[self.ax_lat]) > self.accel_limit or np.abs(self._a_filt[self.ax_fwd]) > self.accel_limit:
            if self._should_warn(t_now):
                self._n.get_logger().warn(
                    f"[ZMP] acc alta (lat={self._a_filt[self.ax_lat]:.2f}, fwd={self._a_filt[self.ax_fwd]:.2f}) "
                    f"-> fallback cuasi-estático."
                )
        else:
            zc = float(max(0.01, self._p_filt[self.ax_up]))
            if self.mode == "dynamic_lateral":
                zmp[self.ax_lat] = self._p_filt[self.ax_lat] - (zc / self.g) * self._a_filt[self.ax_lat]
            elif self.mode == "dynamic_xy":
                zmp[self.ax_lat] = self._p_filt[self.ax_lat] - (zc / self.g) * self._a_filt[self.ax_lat]
                zmp[self.ax_fwd] = self._p_filt[self.ax_fwd] - (zc / self.g) * self._a_filt[self.ax_fwd]

        # 9) Rastro
        self._trace_count += 1
        if (self._trace_count % self._trace_decim) == 0:
            pt = Point(x=float(zmp[0]), y=float(zmp[1]), z=float(zmp[2]))
            self._zmp_trace_pts.append(pt)
            if len(self._zmp_trace_pts) > self._max_trace_len:
                self._zmp_trace_pts.pop(0)

        # 10) Publicación markers usando el MISMO stamp del /odom
        self._ma.markers.clear()

        mk = self._mk_zmp
        mk.header.frame_id = self.frame
        mk.header.stamp = stamp_vis
        mk.pose.position.x = float(zmp[0])
        mk.pose.position.y = float(zmp[1])
        mk.pose.position.z = float(zmp[2])
        self._ma.markers.append(mk)

        mk_tr = self._mk_zmp_trace
        mk_tr.header.frame_id = self.frame
        mk_tr.header.stamp = stamp_vis
        mk_tr.points = self._zmp_trace_pts
        self._ma.markers.append(mk_tr)

        self.pub.publish(self._ma)

        self._n.get_logger().info(
            f"[ZMP-{self.mode}] z=({zmp[0]:.3f},{zmp[1]:.3f}) | "
            f"a_lat(x)={self._a_filt[self.ax_lat]:.2f} m/s², a_fwd(y)={self._a_filt[self.ax_fwd]:.2f} m/s²"
        )

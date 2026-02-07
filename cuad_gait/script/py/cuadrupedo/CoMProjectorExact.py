#!/usr/bin/env python3
import numpy as np
import copy  # <<< AÑADIDO: para deepcopy al publicar MarkerArray
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Pose
from cuadrupedo.GeometriaRobot import GeometriaRobot as G
from nav_msgs.msg import Odometry


class CoMProjector:
    """
    CoM exacto (en marco cuerpo) y visualización en marco mundo sin TF2.
    Proyección al plano Z=0 del mundo y distancia ⟂ a la línea de soporte.

    Entradas:
      - proc: entrega ángulos articulares y posiciones de pies en base_link.
      - gen:  fases de marcha (para elegir patas en soporte).
      - U:    datos inerciales (masas y CoM de cada link).
      - jm/JO: mapeo y orígenes de juntas.

    En publish(...), debes pasar la pose del torso en el mundo (Pose de /odom).
    """

    __slots__ = (
        "_n", "proc", "gen", "U", "jm", "JO",
        "axis_up_body", "axis_up_world",
        "frame_base", "frame_world",
        "pub_com_full", "pub_com_only",
        "_vec4", "_ma",
        "_m_com3d", "_m_line", "_m_com2d", "_m_err", "_m_proj",
        "_ptA", "_ptB", "_ptP1", "_ptP2",
        "_tmp_gnd", "_tmp_line"
    )

    def __init__(self, node, procesador,
                 generador_tray,
                 urdf_inert,
                 joints_map,
                 joint_origins,
                 axis_up_body=2,            # Z del cuerpo (base_link)
                 axis_up_world=2,           # Z del mundo (odom)
                 frame_base="base_link",    # cálculo cinemático
                 frame_world="odom",        # visualización y proyección
                 topic_full="visualization_marker_array_com_full"):

        # Referencias
        self._n  = node
        self.proc = procesador
        self.gen  = generador_tray
        self.U    = urdf_inert
        self.jm   = joints_map
        self.JO   = joint_origins

        # Marcos y ejes
        self.axis_up_body  = int(axis_up_body)
        self.axis_up_world = int(axis_up_world)
        self.frame_base    = str(frame_base)
        self.frame_world   = str(frame_world)

        # Publishers
        self.pub_com_full = self._n.create_publisher(MarkerArray, topic_full, 10)

        # Buffers/preasignaciones
        self._vec4 = np.zeros(4, dtype=float)      # [x y z 1]
        self._ma   = MarkerArray()
        self._tmp_gnd  = np.zeros(3, dtype=float)
        self._tmp_line = np.zeros(3, dtype=float)

        # Points reutilizables
        self._ptA  = Point()
        self._ptB  = Point()
        self._ptP1 = Point()
        self._ptP2 = Point()

        # --- Markers reutilizables ---
        m = Marker()
        m.ns = "com_3d"; m.id = 303
        m.type = Marker.SPHERE; m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.0, 1.0
        self._m_com3d = m

        m = Marker()
        m.ns = "support_line"; m.id = 300
        m.type = Marker.LINE_STRIP; m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.002
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 0.2, 1.0
        self._m_line = m

        m = Marker()
        m.ns = "com_exact"; m.id = 301
        m.type = Marker.SPHERE; m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 0.2, 1.0
        self._m_com2d = m

        m = Marker()
        m.ns = "com_error"; m.id = 302
        m.type = Marker.LINE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.002
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        self._m_err = m

        m = Marker()
        m.ns = "com_only"; m.id = 2
        m.type = Marker.SPHERE; m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.02
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.0, 1.0, 1.0
        self._m_proj = m

    # ---------- Utils ----------
    @staticmethod
    def _set_point(pt: Point, v3):
        pt.x, pt.y, pt.z = float(v3[0]), float(v3[1]), float(v3[2])

    def _project_ground_world_into(self, p_src, p_dst):
        """Z=0 en marco mundo."""
        p_dst[0] = float(p_src[0]); p_dst[1] = float(p_src[1]); p_dst[2] = float(p_src[2])
        p_dst[self.axis_up_world] = 0.0
        return p_dst

    @staticmethod
    def _closest_on_segment2D_into(p, a, b, out):
        """Proyección 2D de p sobre segmento a–b; escribe en out (z=0)."""
        Ax, Ay = float(a[0]), float(a[1])
        Bx, By = float(b[0]), float(b[1])
        Px, Py = float(p[0]), float(p[1])
        ABx, ABy = (Bx - Ax), (By - Ay)
        den = ABx*ABx + ABy*ABy
        if den <= 1e-12:
            out[0], out[1], out[2] = Ax, Ay, 0.0
            return out
        t = ((Px - Ax)*ABx + (Py - Ay)*ABy) / den
        if t < 0.0: t = 0.0
        elif t > 1.0: t = 1.0
        out[0], out[1], out[2] = Ax + t*ABx, Ay + t*ABy, 0.0
        return out

    @staticmethod
    def _quat_to_R(q):
        """Convierte geometry_msgs/Quaternion a matriz R 3x3."""
        w, x, y, z = q.w, q.x, q.y, q.z
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
            [2*(x*y + z*w), 1-2*(x*x+z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w), 2*(y*z + x*w), 1-2*(x*x+y*y)]
        ], dtype=float)

    # ---------- Cinemática geométrica (en base_link) ----------
    def _T_links_leg(self, leg):
        """Devuelve T1 (muslo), T12 (pierna), T123 (pie) en marco torso."""
        θ1, θ2, θ3 = self.proc.angles[leg]

        j0, j1, j2 = self.jm[leg][0], self.jm[leg][1], self.jm[leg][2]
        p0, p1, p2 = self.JO[j0], self.JO[j1], self.JO[j2]
        T1  = G.matriz_homogenea_y(θ1, p0)
        T2  = G.matriz_homogenea_x(θ2, p1)
        T3  = G.matriz_homogenea_x(θ3, p2)
        T12 = T1 @ T2
        T123= T12 @ T3

        return T1, T12, T123

    def _com_exact(self):
        """CoM exacto en marco del torso (base_link)."""
        if not self.proc.angles:
            return None
        num = np.zeros(3, dtype=float); M = 0.0

        # Torso
        if getattr(self.U, "base_link", None) in self.U.inertials:
            d0 = self.U.inertials[self.U.base_link]
            m0 = float(d0['m']); c0 = d0['com']
            num += m0 * c0; M += m0

        # Piernas
        v4 = self._vec4
        v4[3] = 1.0
        for leg in self.jm.keys():
            try:
                T1, T12, T123 = self._T_links_leg(leg)
            except KeyError:
                continue
            j_hip, j_knee, j_ank = self.jm[leg][0], self.jm[leg][1], self.jm[leg][2]
            l_th = self.U.joint_child.get(j_hip,  None)
            l_sh = self.U.joint_child.get(j_knee, None)
            l_ft = self.U.joint_child.get(j_ank,  None)

            if l_th in self.U.inertials:
                m = float(self.U.inertials[l_th]['m'])
                c = self.U.inertials[l_th]['com']
                v4[:3] = c
                num += m * (T1 @ v4)[:3]
                M += m

            if l_sh in self.U.inertials:
                m = float(self.U.inertials[l_sh]['m']); c = self.U.inertials[l_sh]['com']
                v4[:3] = c; num += m * (T12 @ v4)[:3];  M += m
            if l_ft in self.U.inertials:
                m = float(self.U.inertials[l_ft]['m']); c = self.U.inertials[l_ft]['com']
                v4[:3] = c; num += m * (T123 @ v4)[:3]; M += m

        return None if M <= 0.0 else (num / M)

    # ---------- Lógica de soporte ----------
    def _legs_in_support(self, t: float):
        T = self.gen.periodo; tbT = self.gen.tb * T
        return sorted(
            self.gen.phase.keys(),
            key=lambda leg: (((t + self.gen.phase[leg]) % T) - tbT) if ((t + self.gen.phase[leg]) % T) >= tbT else -1e3,
            reverse=True
        )[:2]

    # ---------- Publicaciones (requiere pose del torso en mundo) ----------
    def publish(self, t_now: float, pose_world_of_base: Pose):
        """
        t_now: tiempo actual para fases de soporte.
        pose_world_of_base: geometry_msgs/Pose del torso en el mundo (e.g., /odom.pose.pose).
        """
        if t_now is None or not self.proc.positions or pose_world_of_base is None:
            return None

        legs_sup = self._legs_in_support(t_now)
        if len(legs_sup) != 2:
            return None

        # Pies en 3D en marco torso
        a3_body = self.proc.positions[legs_sup[0]][3]
        b3_body = self.proc.positions[legs_sup[1]][3]

        # CoM en marco torso
        p_com_body = self._com_exact()
        if p_com_body is None:
            return None

        # Transformación base_link -> mundo desde la pose entrante
        t = np.array([pose_world_of_base.position.x,
                      pose_world_of_base.position.y,
                      pose_world_of_base.position.z], dtype=float)
        R = self._quat_to_R(pose_world_of_base.orientation)

        # Transformar a mundo
        p_com_w = R @ p_com_body + t
        a3_w    = R @ a3_body      + t
        b3_w    = R @ b3_body      + t

        # Proyecciones al suelo del mundo
        A_w2d = self._project_ground_world_into(a3_w, self._tmp_gnd)
        B_w2d = self._project_ground_world_into(b3_w, self._tmp_line)
        A = np.array(A_w2d, copy=True); B = np.array(B_w2d, copy=True)

        p_gnd_w  = self._project_ground_world_into(p_com_w, self._tmp_gnd)
        p_line_w = self._closest_on_segment2D_into(p_gnd_w, A, B, self._tmp_line)

        # Error ⟂
        dx = float(p_gnd_w[0] - p_line_w[0]); dy = float(p_gnd_w[1] - p_line_w[1])
        err = (dx*dx + dy*dy) ** 0.5

        # Construcción MarkerArray
        stamp = self._n.get_clock().now().to_msg()
        self._ma.markers.clear()

        def _set_header(mk: Marker):
            mk.header.frame_id = self.frame_world
            mk.header.stamp = stamp

        mk = self._m_com3d
        _set_header(mk)
        mk.pose.position.x = float(p_com_w[0])
        mk.pose.position.y = float(p_com_w[1])
        mk.pose.position.z = float(p_com_w[2])
        self._ma.markers.append(copy.deepcopy(mk))  # <<< CLAVE (deepcopy)

        mk = self._m_line
        _set_header(mk)
        self._set_point(self._ptA, A); self._set_point(self._ptB, B)
        mk.points = [self._ptA, self._ptB]
        self._ma.markers.append(copy.deepcopy(mk))  # <<< CLAVE (deepcopy)

        mk = self._m_com2d
        _set_header(mk)
        mk.pose.position.x = float(p_gnd_w[0])
        mk.pose.position.y = float(p_gnd_w[1])
        mk.pose.position.z = float(p_gnd_w[2])
        self._ma.markers.append(copy.deepcopy(mk))  # <<< CLAVE (deepcopy)

        mk = self._m_err
        _set_header(mk)
        self._set_point(self._ptP1, p_line_w); self._set_point(self._ptP2, p_gnd_w)
        mk.points = [self._ptP1, self._ptP2]
        self._ma.markers.append(copy.deepcopy(mk))  # <<< CLAVE (deepcopy)

        self.pub_com_full.publish(self._ma)
        self._n.get_logger().info(f"[CoM exacto @ {self.frame_world}] dist⊥ a diagonal = {err:.4f} m")

        return p_com_w, np.array(p_gnd_w, copy=True), np.array(p_line_w, copy=True), err

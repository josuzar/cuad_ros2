#!/usr/bin/env python3
"""
Este script implementa un nodo de ROS2 para controlar la marcha de un robot cuadrúpedo.
Gestiona la cinemática directa e inversa, la generación de trayectorias para los pies
y el envío de comandos a las articulaciones del robot para producir un movimiento de trote.
Utiliza el tiempo de simulación para sincronizar el movimiento.
"""
import os
import xml.etree.ElementTree as ET
import numpy as np
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml
from typing import Dict, List
from rclpy.parameter import Parameter
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy


class DirectKinematicsNode(Node):
    """
    Clase principal que implementa el nodo de ROS2 para la marcha del robot.
    
    Orquesta la inicialización de todos los componentes, incluyendo la carga de 
    configuración, el análisis del URDF, los cálculos de cinemática y la generación
    de trayectorias. Contiene el bucle de control principal (`loop_marcha`) que se
    ejecuta periódicamente para actualizar el estado del robot y enviar nuevos 
    comandos de articulación.
    """
    def __init__(self):
        super().__init__('node_marcha')
          # Asegurar uso de tiempo simulado
        if not self.has_parameter('use_sim_time'):
             self.declare_parameter('use_sim_time', True)
        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])

        self.declare_parameter('A', 0.05)               # A : Amplitud
        self.declare_parameter('tb', 0.25)              # tb: tiempo de balanceo
        self.declare_parameter('L', 0.00)               # L : Longitud
        self.declare_parameter('pr',0.0)                # pr: Prondundida de impulso
        self.declare_parameter('rp', 0.0)               # rt: Rotación de pie
        self.declare_parameter('cd',1.0)                # cd: Ir a la Derecha
        self.declare_parameter('ci',1.0)                # ci: Ir a la izquierda

        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.links_map = self.config.get_links_map()
        self.joints_map = self.config.get_legs_joints()
        self.urdf = URDFLoader(pkg= 'cuad_description', urdf_file = 'descripcion_robot.urdf', joints_map  = self.joints_map)
        print(self.urdf._compute_offsets(self.joints_map))
        self.procesador = ProcesadorDeAngulos(
            node=self,
            joint_origins=self.urdf.joint_origins,
            legs_joints=self.joints_map
        )
        
        self.sim_tiempo=SimTimeMonitor(self)

        self.create_subscription(
            JointState,
            '/joint_states',
            self.procesador._callback,
            10
        )

        self.trayectoria = GeneradorTrayectoria(
            self.procesador,
            self.sim_tiempo,
            periodo=10.0,   # antes amplitud, ahora el parámetro clave
            tb=0.4,        # tiempo de balanceo
            D=0.10,        # distancia hacia adelante
            As=0.03,       # altura en swing
            Ab=0.0,        # altura en balance
            axis_fwd=1,    # eje de avance
            axis_up=2      # eje vertical
        )
        self.marker_pub = FootTargetsMarker(self, frame_id="base_link", scale=0.02)       
       
        self.timerr=0.005
        self.create_timer(self.timerr, self.loop_marcha)  # cada 5 ms

        # En __init__ de DirectKinematicsNode (después de cargar urdf, maps y crear self.procesador):
        self.ik = InverseKinematicsLegged(self.joints_map,
                                        self.urdf.joint_origins,
                                        self.urdf.link_offsets)

        self.pub_cmd = JointCommandPublisher(self,
                                            self.joints_map,
                                            topic="/joint_group_effort_controller/joint_trajectory",
                                            dt_s=self.timerr,   # 0.005
                                            n_interp=3)
        
    def loop_marcha(self):
         self.sim_tiempo.tick()  # Actualiza el tiempo simulado
         objetivos = self.trayectoria.get_target_positions() # Debe de generar las posiciones de las trayectorias
         self.marker_pub.publish_targets(objetivos)         # Genera objetivos y publícalos

         # IK solo cuando haya data inicial y objetivos
         if objetivos and self.procesador.positions:
            ang = self.ik.solve(objetivos, self.procesador.positions)
            if ang:
                self.pub_cmd.publish(ang)         

class SimTimeMonitor:
    """
    Gestiona el tiempo de simulación de ROS2 (`use_sim_time`).
    
    Esta clase encapsula la lógica para obtener el tiempo actual del reloj de 
    simulación, calcular el tiempo total transcurrido desde el inicio y 
    garantizar que el tiempo solo avance. Su objetivo es proporcionar una 
    fuente de tiempo consistente y fiable para la generación de trayectorias, 
    evitando problemas con pausas o retrocesos en la simulación.
    """
    def __init__(self, node: Node):
        self._node = node
        self._clock = node.get_clock()
        self._log = node.get_logger()

        self._t0_s = None
        self._t_last_s = None

    def reset(self):
        """Permite rearmar el conteo (p.ej., al reiniciar la sim)."""
        self._t0_s = None
        self._t_last_s = None

    def tick(self):
        """
        Llamar desde un timer: actualiza tiempos y llama step_callback(dt_total_s).
        Retorna el último tiempo simulado (ns) o None si aún no inicializa.
        """
        now_sim = self._clock.now()
        t_sim_s = now_sim.nanoseconds * 1e-9

        # Primera pasada: fijar referencias
        if self._t0_s is None:
            print("dentro de _t0_s")
            self._t0_s = t_sim_s
            self._t_last_s = 0.0  # empieza en cero

            return None

        dt_total_s = t_sim_s - self._t0_s
 

        self._log.info(f"⏳ Desde t0 → Sim: {dt_total_s:.9f}s")

        # Solo si avanzó el tiempo simulado (evita repetir en pausas o retrocesos)
        if self._t_last_s is None or t_sim_s > self._t_last_s:
            self._t_last_s = round(dt_total_s, 6)
            print("Print último tiempo tick self._t_last_s",self._t_last_s)
        return self._t_last_s

class RobotConfig:
    """
    Clase de utilidad para cargar la configuración estática del robot desde archivos YAML.
    
    Se encarga de localizar y parsear los archivos que definen los mapas de 
    articulaciones (`joints_map`) y eslabones (`links_map`), desacoplando la 
    configuración del código principal.
    """
    def __init__(self, pkg: str, file_joints: str, file_links: str):
        base_path = get_package_share_directory(pkg)

        path_joints = os.path.join(base_path, "config", file_joints)
        path_links  = os.path.join(base_path, "config", file_links)

        with open(path_joints, 'r') as f:
            data_j = yaml.safe_load(f)
        with open(path_links, 'r') as f:
            data_l = yaml.safe_load(f)

        self.joints_map = data_j['ros_parameters']['joints_map']
        self.links_map  = data_l['ros_parameters']['links_map']

    def get_legs_joints(self) -> Dict[str, List[str]]:
        return self.joints_map

    def get_links_map(self) -> Dict[str, List[str]]:
        return self.links_map

class URDFLoader:
    """
    Analiza (parsea) el archivo URDF del robot para extraer información geométrica esencial.
    
    Principalmente, obtiene las coordenadas de origen de cada articulación (`joint_origins`)
    y calcula las longitudes y ángulos de desfase de los eslabones de cada pierna 
    (`link_offsets`). Esta información es fundamental para los cálculos de cinemática
    directa e inversa.
    """
    def __init__(self, pkg: str, urdf_file: str, joints_map: dict[str, list[str]]):
        path = os.path.join(
            get_package_share_directory(pkg),
            "description/urdf",
            urdf_file
        )
        self.joint_origins = self._load_origins(path) 
        self.link_offsets  = self._compute_offsets(joints_map)
    def _load_origins(self, urdf_path: str) -> dict[str, np.ndarray]:
        tree = ET.parse(urdf_path)
        root = tree.getroot()
        origins = {}
        for j in root.findall('joint'):
            name   = j.get('name')
            xyz    = j.find('origin').get('xyz', '0 0 0')
            origins[name] = np.fromstring(xyz, sep=' ')
        return origins

    def _compute_offsets(self, joints_map: dict[str, list[str]]
                        ) -> dict[str, list[float]]:
        offsets = {}
        for leg, js in joints_map.items():
            p0 = self.joint_origins[js[1]]  # joint_cadera
            p1 = self.joint_origins[js[2]]  # joint_antebrazo
            p2 = self.joint_origins[js[3]]  # joint_brazo
            θ1 = math.atan(p1[2]/ p1[1])
            θ2 = math.atan(p2[2]/ p2[1])
            l0 = np.linalg.norm(p0)            
            l1 = np.linalg.norm(p1)
            l2 = np.linalg.norm(p2)
            offsets[leg] = [θ1, θ2, l1, l2, l0]
        return offsets

class ProcesadorDeAngulos:
    """
    Procesa los mensajes `JointState` para calcular la cinemática directa del robot.
    
    Se suscribe al tópico `/joint_states` para recibir los ángulos actuales de las
    articulaciones. Con estos datos, calcula las posiciones 3D resultantes de cada
    eslabón y del pie en el sistema de coordenadas del torso. Además, guarda la pose 
    inicial del robot para usarla como referencia en la generación de trayectorias.
    """
    def __init__(self, node, joint_origins, legs_joints):
        self.node = node
        self.joint_origins = joint_origins  # Posiciones xyz del URDF
        self.legs_joints = legs_joints      # Diccionario de articulaciones por pierna
        self.angles = {}                    # Ángulos actuales por pierna
        self.positions = {}                 # Posiciones espaciales de las articulaciones.
       
        # Estados iniciales
        self.initial_angles = None
        self.initial_positions = None
        self.t0_sim = None
        self.t_last_sim = None

  
        # Último mensaje almacenado
        self._last_msg = None

    def _callback(self, msg: JointState):
        # Guardar última lectura
        self.last_msg = msg
        if self.initial_angles is  None:
            self.posicionEslabonesAngulos(self.last_msg)
            self.initial_angles=self.angles
            self.initial_positions=self.positions
            #print(" estamos dentro del _callbak primero :",self.initial_angles)
            # print(" estamos dentro del _callbak primero :",self.initial_positions)

    def posicionEslabonesAngulos(self, msg: JointState):
        # Procesa el mensaje /joint_states para reconstruir la pose de cada pierna
        for leg, joints in self.legs_joints.items():
            try:
                # Obtener ángulos actuales desde el mensaje
                theta1 = msg.position[msg.name.index(joints[0])]
                theta2 = msg.position[msg.name.index(joints[1])]
                theta3 = msg.position[msg.name.index(joints[2])]
            except ValueError:
                print(f"[Procesador] Articulaciones faltantes en joint_states para {leg}")
                continue

            # Posiciones base desde URDF
            p_base = self.joint_origins[joints[0]]
            p_joint1 = self.joint_origins[joints[1]]
            p_joint2 = self.joint_origins[joints[2]]
            p_foot = self.joint_origins[joints[3]]

            # Aplicación de cinemática directa usando matrices homogéneas
            T1 = GeometriaRobot.matriz_homogenea_y(theta1, p_base)
            T2 = GeometriaRobot.matriz_homogenea_x(theta2, p_joint1)
            T3 = GeometriaRobot.matriz_homogenea_x(theta3, p_joint2)

            T12 = T1 @ T2
            T_final = T12 @ T3

            # Calcula posiciones intermedias y final del pie
            pos_joint1_CentroTorso = T1 @ np.append(p_joint1, 1.0)
            pos_joint2_CentroTorso = T12 @ np.append(p_joint2, 1.0)
            pos_foot_CentroTorso = T_final @ np.append(p_foot, 1.0)

            # Almacena los resultados para uso posterior
            self.angles[leg] = [theta1, theta2, theta3]
            self.positions[leg] = [
                p_base,
                pos_joint1_CentroTorso[:3],
                pos_joint2_CentroTorso[:3],
                pos_foot_CentroTorso[:3]
            ]

class GeneradorTrayectoria:
    """
    Genera las trayectorias deseadas para los pies del robot en el espacio cartesiano.
    
    Utiliza el tiempo de simulación y un patrón de movimiento paramétrico (definido 
    en `PatronTiempo`) para calcular la posición objetivo (x, y, z) de cada pie 
    en cada instante. Define el desfase temporal (`phase`) entre las patas para 
    lograr un patrón de marcha específico (ej. trote, donde las patas diagonales 
    se mueven en sincronía).
    """
    def __init__(
        self,
        procesador: ProcesadorDeAngulos,   # posiciones iniciales de pies (URDF)
        sim_time: SimTimeMonitor,          # tiempo simulado ROS2/Gazebo
        periodo: float = 1.0,              # ciclo total T [s]
        tb: float = 0.4,                   # fracción de balanceo dentro del ciclo
        D: float = 0.10,                   # longitud de paso (avance total)
        As: float = 0.03,                  # altura de despeje en balanceo
        Ab: float = 0.0,                   # hundimiento en apoyo
        axis_fwd: int = 1,                 # eje de avance (ej. Y=1)
        axis_up: int = 2                   # eje vertical (ej. Z=2)
    ):

        self.procesador = procesador
        self.sim_time = sim_time

        self.patron     = PatronTiempo(T=periodo, tb=tb, D=D, As=As, Ab=Ab,
                                       axis_fwd=axis_fwd, axis_up=axis_up)
        self.phase = {'ade_iz':0.0, 
                      'back_de':0.0,
                      'ade_de':periodo*0.5, 
                      'back_iz':periodo*0.5}   # inicia desde la parte central arriba y el otro desde abajo punto de inicio
        
    def get_target_positions(self) -> dict[str, np.ndarray]:
        """
        Retorna las posiciones objetivo para cada pie, aplicando movimiento sinusoidal
        adelante–atrás respecto a la posición inicial.
        """
        if self.procesador.initial_positions is None or self.sim_time._t_last_s is None:
            return {}
        t = self.sim_time._t_last_s  # tiempo simulado actual
        objetivos = {}

        for leg, pos_inicial in self.procesador.initial_positions.items():
                    p0 = pos_inicial[3].copy()
                    objetivos[leg] = self.patron.pose(p0, t, self.phase.get(leg, 0.0))
        return objetivos

class PatronTiempo:
    """
    Define el patrón matemático paramétrico para la trayectoria de un solo pie.
    
    Esta clase es 'sin estado' (stateless): dada una posición inicial y un tiempo `t`, 
    calcula el desplazamiento del pie. Separa el movimiento en dos fases:
    - Balanceo (`fb`, swing phase): el pie se eleva y avanza usando una trayectoria 
      suave (minimum-jerk) y senoidal.
    - Impulso (`fi`, stance phase): el pie está en contacto con el suelo y se mueve 
      hacia atrás a velocidad constante.
    """
    def __init__(self,
                T=1.0,        # Periodo total del ciclo
                tb=0.4,       # Tiempo de balanceo (swing time)
                D=0.10,       # Desplazamiento hacia adelante
                As=0.03,      # Altura en swing
                Ab=0.0,       # Altura  de bajada
                axis_fwd=1,   # Índice eje de avance
                axis_up=2):   # Índice eje vertical
            
            # Asignación de parámetros
            # Tiempos
            self.T = T      # este es el periodo completo de la trayectoria Tb+Ti
            self.tb = tb   # porcentaje Tiempo de balanceo ]0;1[
                            # se tiene Ti: tiempo de impulso (Ti=1-Tb) 

            # Desplazamientos y alturas
            self.D = D
            self.As = As
            self.Ab = Ab

            # Ejes
            self.axF = axis_fwd
            self.axZ = axis_up        

    @staticmethod
    def _min_jerk(s: float) -> float: # De cero a uno suaviza la llegada y la partida
        # polinomio C^2: 10s^3 - 15s^4 + 6s^5 (Siciliano & Khatib, 2016)
       # return 10*s**3 - 15*s**4 + 6*s**5
       return s

    def fb(self, p0: np.ndarray, t_loc: float) -> np.ndarray:
        """Balanceo con t_loc ∈ [0, tb*T)."""
        s  = t_loc/(self.tb*self.T)          # 0 a 1
        sj = self._min_jerk(s)
        p  = p0.copy()
        p[self.axF] += -self.D/2 + self.D*sj                 # -D/2 → +D/2
        p[self.axZ] += self.As*np.sin(np.pi*sj)              # elevación suave
        return p

    def fi(self, p0: np.ndarray, t_loc: float) -> np.ndarray:
        """Impulso con t_loc ∈ [tb*T, T)."""
        Ti = (1.0 - self.tb)*self.T 
        s  = (t_loc - self.tb*self.T)/Ti    # 0..1
        p  = p0.copy()
        p[self.axF] += +self.D/2 - self.D*s                    # +D/2 → -D/2
        p[self.axZ] -= self.Ab                                 # hundimiento
        return p

    def pose(self, p0: np.ndarray, t: float, phase: float=0.0) -> np.ndarray:
        """Selector sin estado: usa (t+phase) mod T y decide fb o fi."""
        t_ciclo = (t + phase) % self.T  #Se actualiza según tiempo.

        # Selección de movimiento según fase
        if t_ciclo < self.tb * self.T:
            return self.fb(p0, t_ciclo)  # fase de balanceo
        else:
            return self.fi(p0, t_ciclo)  # fase de impulso

class FootTargetsMarker:
    """
    Clase de visualización que publica las posiciones objetivo de los pies como marcadores en RViz2.
    
    Toma un diccionario de posiciones objetivo y publica un `MarkerArray` que contiene
    una esfera de color para cada pie. Esto permite depurar y observar visualmente 
    hacia dónde se supone que debe moverse cada pie según el generador de trayectorias.
    La publicación como `MarkerArray` es más eficiente que enviar marcadores individuales.
    """
    _LEG_IDS = {
        "back_iz": 0,
        "back_de": 1,
        "ade_iz":  2,
        "ade_de":  3,
    }
    _LEG_COLORS = {
        "back_iz": (1.0, 0.0, 0.0),  # rojo
        "back_de": (0.0, 1.0, 0.0),  # verde
        "ade_iz":  (0.0, 0.0, 1.0),  # azul
        "ade_de":  (1.0, 1.0, 0.0),  # amarillo
    }

    def __init__(self, node: Node, frame_id: str = "base_link",
                 scale: float = 0.02, topic: str = "visualization_marker_array"): # Cambiado el topic por convención
        self._node = node
        self._frame_id = frame_id
        self._scale = scale
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL # Cuidado con esto, ver nota abajo
        )
        # --- CAMBIO PRINCIPAL: Publicar MarkerArray ---
        self._pub = node.create_publisher(MarkerArray, topic, qos_profile)
        # Limpia cualquier marcador previo (opcional)
        # self.clear_all() # DELETEALL no funciona con MarkerArray, se debe enviar un array vacío

    def clear_all(self):
        # Para limpiar, publica un MarkerArray con un solo marcador con acción DELETEALL.
        # Es una forma de decirle a RViz que borre todos los marcadores en el namespace de este publicador.
        marker = Marker()
        marker.action = Marker.DELETEALL
        
        marker_array = MarkerArray()
        marker_array.markers.append(marker)
        self._pub.publish(marker_array)

    def publish_targets(self, posiciones_objetivo: dict):
        """
        posiciones_objetivo: dict[str -> np.array([x,y,z])]
        Publica una esfera por pierna en la posición objetivo usando un MarkerArray.
        """
        if not posiciones_objetivo:
            return
            
        marker_array = MarkerArray()
        stamp = self._node.get_clock().now().to_msg() # Usar el mismo timestamp para todos

        for leg, p in posiciones_objetivo.items():
            if leg not in self._LEG_IDS:
                continue

            marker = Marker()
            marker.header.frame_id = self._frame_id
            marker.header.stamp = stamp # Mismo timestamp
            marker.ns = "foot_targets"
            marker.id = self._LEG_IDS[leg]
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(p[0])
            marker.pose.position.y = float(p[1])
            marker.pose.position.z = float(p[2])
            marker.pose.orientation.w = 1.0
            marker.scale.x = self._scale
            marker.scale.y = self._scale
            marker.scale.z = self._scale
            r, g, b = self._LEG_COLORS[leg]
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = 1.0
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 0

            # Añadir el marcador a la lista del array
            marker_array.markers.append(marker)

        # Publicar el array completo en un solo mensaje
        if marker_array.markers:
            self._pub.publish(marker_array)

class InverseKinematicsLegged:
    """
    Implementa el solucionador de cinemática inversa para una pierna de 3 grados de libertad (3-DOF).
    
    Dada una posición objetivo (x, y, z) para el pie en el sistema de coordenadas 
    del torso, esta clase calcula los ángulos de articulación (`theta1`, `theta2`, 
    `theta3`) necesarios para que el pie alcance dicha posición. Utiliza un 
    enfoque geométrico basado en la ley de cosenos y proyecciones en planos para
    resolver los ángulos.
    """
    def __init__(self, legs_joints: dict[str, list[str]],
                       joint_origins: dict[str, np.ndarray],
                       link_offsets: dict[str, list[float]]):
        """
        link_offsets[leg] = [offset_1, offset_2, l1, l2, l0]
        - l1: muslo, l2: pierna, l0: vector base (si lo usas)
        """
        self.legs_joints  = legs_joints
        self.joint_origins = joint_origins
        self.link_offsets = link_offsets

    @staticmethod
    def _clip_acos(x: float) -> float:
        return math.acos(max(-1.0, min(1.0, x)))

    @staticmethod
    def _dist_xz(p: np.ndarray) -> float:
        return math.hypot(float(p[0]), float(p[2]))

    @staticmethod
    def _dist_xyz(p: np.ndarray) -> float:
        return float(np.linalg.norm(p))

    @staticmethod
    def _Ty(theta: float, xyz: np.ndarray) -> np.ndarray:
        """Transformada homogénea: rotación en Y y traslación xyz del eje de la cadera."""
        c, s = math.cos(theta), math.sin(theta)
        x, y, z = map(float, xyz)
        return np.array([[ c, 0.,  s, x],
                         [0., 1., 0., y],
                         [-s, 0.,  c, z],
                         [0., 0., 0., 1.]], dtype=float)

    def solve(self,
              target_positions: dict[str, np.ndarray],
              current_positions: dict[str, list[np.ndarray]]
              ) -> dict[str, list[float]]:
        """
        target_positions[leg] = p_target (x,y,z) del pie en marco torso.
        current_positions[leg] = [p_hip, p_thigh, p_knee, p_foot] en marco torso (como generas en ProcesadorDeAngulos).
        return: {leg: [theta_1, theta_2, theta_3]} en radianes.
        """
        if not target_positions or not current_positions:
            return {}

        ang = {}
        for leg, p_target in target_positions.items():
            if leg not in current_positions or leg not in self.link_offsets:
                continue

            p_hip   = current_positions[leg][0]   # origen de cadera en marco torso
            p_thigh = current_positions[leg][1]   # posición del joint 1 transformado al torso

            off1, off2, l1, l2, _l0 = self.link_offsets[leg]

            # Vector cadera → objetivo (en marco torso)
            v_hip_tgt = p_target - p_hip
            d_xz      = self._dist_xz(v_hip_tgt)
            d_hip_th  = self._dist_xz(p_thigh - p_hip)

            # Ángulo de yaw relativo al eje Z (plano XZ)
            alpha = math.atan2(float(v_hip_tgt[0]), float(v_hip_tgt[2]))

            # Apertura lateral por geometría (protegiendo dominio)
            if d_xz < 1e-9 or d_hip_th <= 0.0:
                # Caso degenerado: mantener θ1 actual o 0.0
                theta1 = 0.0
            else:
                beta   = self._clip_acos(d_hip_th / d_xz)
                theta1 = (math.pi/2 + alpha - beta) if "de" in leg else -(math.pi/2 - alpha - beta)

            # Proyección al marco de cadera rotando -θ1
            T1   = self._Ty(-theta1, p_hip)
            v4   = np.append(v_hip_tgt, 1.0)
            vhip = (T1 @ v4)[:3]                 # vector objetivo en marco cadera
            v_th = (T1 @ np.append(p_thigh,1.0))[:3]  # posición del joint 1 en marco cadera
            v_seg= vhip - v_th                   # vector desde joint 1 al objetivo
            d    = self._dist_xyz(v_seg)

            # Ley de cosenos
            # phi_a: ángulo interno en el joint del muslo; phi_b: ángulo en el joint de la pierna
            phi_a = self._clip_acos((l1**2 + d**2 - l2**2) / (2*l1*d + 1e-12))
            phi_b = self._clip_acos((l1**2 + l2**2 - d**2) / (2*l1*l2 + 1e-12))

            # Ángulo polar en plano (Y,Z) del eslabón hacia el objetivo proyectado
            ang_abd = math.atan2(float(v_seg[1]), float(v_seg[2]))

            # Convención de tu derivación:
            theta2 = math.pi/2 - ang_abd - phi_a - off1
            theta3 = (off1 - off2) - phi_b

            ang[leg] = [theta1, theta2, theta3]

        return ang

class JointCommandPublisher:
    """
    Se encarga de publicar los comandos de articulación al controlador del robot.
    
    Recibe un diccionario con los ángulos calculados por la cinemática inversa y 
    los empaqueta en un mensaje `trajectory_msgs/JointTrajectory`, que es el 
    formato esperado por los controladores de `ros2_control`. Opcionalmente, puede 
    realizar una interpolación lineal simple entre el comando anterior y el actual
    para suavizar el movimiento y evitar comandos bruscos.
    """
    def __init__(self, node: rclpy.node.Node,
                       legs_joints: dict[str, list[str]],
                       topic: str = "/joint_group_effort_controller/joint_trajectory",
                       dt_s: float = 0.005,
                       leg_order: list[str] = None,
                       n_interp: int = 1):
        self._node = node
        self._pub  = node.create_publisher(JointTrajectory, topic, 10)
        self.dt_s  = float(dt_s)
        self.n_interp = max(1, int(n_interp))

        self.leg_order = leg_order or ['back_iz','back_de','ade_iz','ade_de']
        # Nombres de juntas: toma 3 primeras por pierna (la 4ª suele ser punto “foot/end”)
        self.joint_names = []
        for leg in self.leg_order:
            if leg in legs_joints:
                self.joint_names += legs_joints[leg][:3]

        self._last_flat = None

    def publish(self, angles: dict[str, list[float]]) -> None:
        if not angles:
            return

        # aplanar en el orden de juntas
        flat = []
        for leg in self.leg_order:
            flat += angles.get(leg, [0.0, 0.0, 0.0])

        msg = JointTrajectory()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.joint_names  = self.joint_names

        last = self._last_flat or flat
        for i in range(1, self.n_interp+1):
            alpha = i/float(self.n_interp)
            interp = [lv + (fv - lv)*alpha for lv, fv in zip(last, flat)]
            pt = JointTrajectoryPoint()
            pt.positions = interp
            pt.time_from_start.sec = 0
            pt.time_from_start.nanosec = int(self.dt_s * i * 1e9)
            msg.points.append(pt)

        self._pub.publish(msg)
        self._last_flat = flat

class GeometriaRobot:
    """
    Clase de utilidad que agrupa funciones geométricas estáticas.
    
    Proporciona métodos para crear matrices de transformación homogénea (para rotaciones
    y traslaciones 3D), calcular distancias entre puntos y resolver ángulos mediante 
    la ley de cosenos. Su propósito es centralizar y reutilizar cálculos matemáticos 
    comunes, manteniendo el código de cinemática más limpio y legible.
    """
    @staticmethod
    def _precalcular(theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return c, s, x, y, z

    @staticmethod
    def matriz_homogenea_x(theta, xyz):
        c, s, x, y, z = GeometriaRobot._precalcular(theta, xyz)
        return np.array([
            [ 1,  0,  0, x],
            [ 0,  c, -s, y],
            [ 0,  s,  c, z],
            [ 0,  0,  0, 1]
        ])

    @staticmethod
    def matriz_homogenea_y(theta, xyz):
        c, s, x, y, z = GeometriaRobot._precalcular(theta, xyz)
        return np.array([
            [ c, 0,  s, x],
            [ 0, 1,  0, y],
            [-s, 0,  c, z],
            [ 0, 0,  0, 1]
        ])

    @staticmethod
    def matriz_homogenea_z(theta, xyz):
        c, s, x, y, z = GeometriaRobot._precalcular(theta, xyz)
        return np.array([
            [ c, -s,  0, x],
            [ s,  c,  0, y],
            [ 0,  0,  1, z],
            [ 0,  0,  0, 1]
        ])

    @staticmethod
    def distancia_xz(p1, p2):
        dx = p2[0] - p1[0]
        dz = p2[2] - p1[2]
        return math.sqrt(dx**2 + dz**2)

    @staticmethod
    def distancia_xyz(p1, p2):
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        dz = p2[2] - p1[2]
        return math.sqrt(dx**2 + dy**2 + dz**2)

    @staticmethod
    def calcular_angulo__coseno(a, b, c):
        try:
            cos_angulo = (b**2 + c**2 - a**2) / (2 * b * c)
            return math.acos(cos_angulo)
        except ValueError:
            raise ValueError("Los lados no forman un triángulo válido.")

def main(args=None):
    """
    Función principal que inicializa el cliente de ROS2, crea una instancia
    del nodo de control de marcha y lo mantiene en ejecución.
    """
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
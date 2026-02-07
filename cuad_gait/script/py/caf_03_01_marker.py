#!/usr/bin/env python3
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

        self.trayectoria= GeneradorTrayectoria( self.procesador, self.sim_tiempo,amplitud=0.05, periodo=1.0)
        self.marker_pub = FootTargetsMarker(self, frame_id="base_link", scale=0.02)       
       
        self.timerr=0.005
        self.create_timer(self.timerr, self.loop_marcha)  # cada 50 ms


    def loop_marcha(self):
         self.sim_tiempo.tick()  # Actualiza el tiempo simulado
         posiciones = self.trayectoria.get_target_positions() # Debe de generar las posiciones de las trayectorias
         self.marker_pub.publish_targets(posiciones)         # Genera objetivos y publícalos




# Clase de tiempo de simulación

class SimTimeMonitor:
    """
    Encapsula el conteo de tiempo simulado usando rclpy.Clock.
    - Inicializa t0 y último tiempo en la primera invocación.
    - Calcula dt_sim (s) desde t0 (no el paso instantáneo).
    - Solo dispara el callback si el tiempo simulado avanzó.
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

# Clase que genere trayectorias


# Clase que publique como se ve la trayectoria.
# clase que siga la trayectoria. que se publica, buscando los ángulos necesarios.



class RobotConfig:
    """
    Carga únicamente la configuración estática de joints y links desde YAML.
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
    Parsea el URDF para extraer:
      • joint_origins: origen xyz de cada articulación.
      • link_offsets: ángulos y longitudes de eslabones por pierna.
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
    
    def __init__(self, procesador: ProcesadorDeAngulos, sim_time: SimTimeMonitor, amplitud=0.05, periodo=1.0):
        """
        :param procesador: instancia de ProcesadorDeAngulos con posiciones iniciales
        :param sim_time: instancia de SimTimeMonitor
        :param amplitud: desplazamiento máximo hacia adelante/atrás (m)
        :param periodo: tiempo total de un ciclo adelante–atrás (s)
        """
        self.procesador = procesador
        self.sim_time = sim_time
        self.amplitud = amplitud
        self.periodo = periodo


    def get_target_positions(self) -> dict:
        """
        Retorna las posiciones objetivo para cada pie, aplicando movimiento sinusoidal
        adelante–atrás respecto a la posición inicial.
        """
        if self.procesador.initial_positions is None:
            return {}

        t_sim_ciclico = self.sim_time._t_last_s % self.periodo
        print("periodo: ",self.periodo)
        print("Tiempo cíclico : ",t_sim_ciclico)
        
        fase = 2 * np.pi * t_sim_ciclico  / self.periodo



        
        desplazamiento = self.amplitud * np.sin(fase)  # adelante/atrás en eje Y

        posiciones_objetivo = {}





        for leg, pos_inicial in self.procesador.initial_positions.items():
            pie_inicial = pos_inicial[3].copy() # para hacer una copia y no solo apuntar a la misma dirección de memoria de pos_inicial[3]
            pie_objetivo = pie_inicial + np.array([0.0,  0.0 , desplazamiento])
            posiciones_objetivo[leg] = pie_objetivo
        return posiciones_objetivo # Estás son las posiciones que debo de pasar







class FootTargetsMarker:
    """
    Publica marcadores (esferas) en RViz2 para los puntos objetivo de cada pie.
    Usa un id fijo por pierna para permitir actualizaciones in-place.
    AHORA USA MarkerArray para una publicación eficiente.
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







class GeometriaRobot:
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
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()



#!/usr/bin/env python3
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from visualization_msgs.msg import Marker, MarkerArray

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
      
       # ---------- Prealocación ----------
        # Diccionario para acceso O(1) por pata y un MarkerArray estable
        self._markers = {}
        self._marker_array = MarkerArray()

        for leg, mid in self._LEG_IDS.items():
            m = Marker()
            m.header.frame_id = self._frame_id
            m.ns = "foot_targets"
            m.id = int(mid)
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = self._scale
            m.scale.y = self._scale
            m.scale.z = self._scale
            r, g, b = self._LEG_COLORS[leg]
            m.color.r = r
            m.color.g = g
            m.color.b = b
            m.color.a = 1.0
            # lifetime = 0 → persistente hasta nueva actualización
            m.lifetime.sec = 0
            m.lifetime.nanosec = 0

            self._markers[leg] = m
            self._marker_array.markers.append(m)  # mantener referencia estable
            
            
    def clear_all(self) -> None:
        """
        Borra todos los marcadores en RViz publicando un Marker con DELETEALL.
        """
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        arr = MarkerArray()
        arr.markers.append(delete_all)
        self._pub.publish(arr)



    def publish_targets(self, posiciones_objetivo: dict[str, np.ndarray]) -> None:
        """
        posiciones_objetivo: dict { leg: np.array([x, y, z]) } en el marco 'frame_id'.
        Actualiza en-place los Marker y publica el MarkerArray prealocado.
        """
        if not posiciones_objetivo:
            return

        stamp = self._node.get_clock().now().to_msg()

        # Actualiza solo las patas conocidas; ignora claves no mapeadas
        for leg, p in posiciones_objetivo.items():
            m = self._markers.get(leg, None)
            if m is None:
                continue
            m.header.stamp = stamp
            m.pose.position.x = float(p[0])
            m.pose.position.y = float(p[1])
            m.pose.position.z = float(p[2])

        # Publicación de todo el arreglo (objetos ya actualizados)
        self._pub.publish(self._marker_array)
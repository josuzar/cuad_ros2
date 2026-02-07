from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

class SupportLineMarker:
    def __init__(self, node, frame_id="base_link", topic="visualization_marker"):
        self._node = node
        self._pub  = node.create_publisher(Marker, topic, 10)
        self._frame_id = frame_id
        self._id = 100  # ID fijo

    def publish(self, p1, p2, width=0.002):
        m = Marker()
        m.header.frame_id = self._frame_id
        m.header.stamp = self._node.get_clock().now().to_msg()
        m.ns = "support_line"; m.id = self._id
        m.type = Marker.LINE_STRIP; m.action = Marker.ADD
        m.scale.x = width  # grosor de línea
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 0.0; 
        m.color.a = 0.5
        m.points = [Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2])),
                    Point(x=float(p2[0]), y=float(p2[1]), z=float(p2[2]))]
        self._pub.publish(m)
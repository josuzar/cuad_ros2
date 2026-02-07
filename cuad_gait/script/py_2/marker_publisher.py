#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from visualization_msgs.msg import Marker
from builtin_interfaces.msg import Duration

class MarkerPublisher(Node):
    def __init__(self, parent_node: Node, namespace='default_namespace'):
        self.node = parent_node
        self.namespace = namespace

      # Perfil de calidad de servicio compatible con RViz2
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )

        self.publisher = self.node.create_publisher(Marker, 'visualization_marker', qos_profile)

    def publish_marker(self, x, y, z, radius, marker_id, color=(0.0, 1.0, 0.0), namespace=None):
        now = self.node.get_clock().now()
        if now.nanoseconds == 0:
            self.node.get_logger().warn("⏳ Tiempo simulado no disponible. Esperando /clock...")
            return

        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = now.to_msg()
        marker.ns = namespace or self.namespace
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0

        marker.scale.x = marker.scale.y = marker.scale.z = radius * 2

        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 1.0

        marker.lifetime = Duration(sec=0)
        self.publisher.publish(marker)


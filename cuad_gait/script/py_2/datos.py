#!/usr/bin/env python3
import rclpy
from sensor_msgs.msg import JointState

def callback(msg):
    print("posición: ", msg.position)
    print("velocidad: ", msg.velocity)
    print("esfuerzo: ", msg.effort)

rclpy.init()
node = rclpy.create_node('joint_state_listener')
sub = node.create_subscription(JointState, '/joint_states', callback, 10)
rclpy.spin(node)

"""Operator-triggered finish gate measurement using Gazebo clock stamps."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def main():
    rclpy.init()
    node = Node('lap_timer')
    stamps = []
    def clock(msg):
        stamps[:] = [msg.clock.sec + msg.clock.nanosec * 1e-9]
    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    import threading
    worker = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    worker.start()
    try:
        for i in range(2):
            input('При пересечении створа вперёд нажми Enter: ')
            if not stamps:
                print('Нет /clock. Замер недействителен.')
                return
            sim, wall = stamps[0], time.monotonic()
            if i == 0:
                start, real_start = sim, wall
            else:
                print(f'Круг: {sim-start:.2f} с Gazebo, {wall-real_start:.2f} с по часам.')
    finally:
        rclpy.shutdown()
        worker.join()

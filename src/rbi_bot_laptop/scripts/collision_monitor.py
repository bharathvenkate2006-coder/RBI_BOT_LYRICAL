#!/usr/bin/env python3
"""Counts collisions of rbi_bot's body and arm in simulation, from Gazebo's contact sensors.

/collisions (String, JSON): number of collisions and what was hit. Contacts with the same thing count
once until they have been apart for one second.
"""
import json
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String


class Monitor(Node):
    def __init__(self):
        super().__init__('rbi_bot_collision_monitor')
        self.last, self.hits = {}, []
        self.pub = self.create_publisher(
            String, '/collisions', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Contacts, '/rbi_bot/contacts', self.on_contacts, 10)
        self.report()

    def report(self):
        self.pub.publish(String(data=json.dumps({'count': len(self.hits), 'hits': self.hits[-20:]})))

    def on_contacts(self, msg):
        for c in msg.contacts:
            pair = [c.collision1.name, c.collision2.name]
            pair.sort(key=lambda n: not n.startswith('rbi_bot::'))
            key, now = ' with '.join(pair), time.monotonic()
            if now - self.last.get(key, -9.0) > 1.0:
                self.hits.append(key)
                self.get_logger().error(f'COLLISION {len(self.hits)}: {key}')
                self.report()
            self.last[key] = now


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

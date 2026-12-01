#!/usr/bin/python3
import time
from gz.transport13 import Node
from gz.msgs10.double_pb2 import Double

node = Node()
wheels = ("fl", "fr", "rl", "rr")
drive_publishers = [node.advertise(f"/four_wheel/{wheel}/drive_nm", Double)
                    for wheel in wheels]
brake_publishers = [node.advertise(f"/four_wheel/{wheel}/brake_nm", Double)
                    for wheel in wheels]

try:
    while True:
        for publisher in drive_publishers:
            publisher.publish(Double(data=1.0))
        for publisher in brake_publishers:
            publisher.publish(Double(data=0.0))
        time.sleep(0.02)
except KeyboardInterrupt:
    for _ in range(5):
        for publisher in drive_publishers:
            publisher.publish(Double(data=0.0))
        time.sleep(0.02)

"""Network: delays commands and feedback. Usage: python3 delay_node.py 0.2"""
import sys, time
from collections import deque
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

class Delay(Node):
    def __init__(self, delay):
        super().__init__("delay_node")
        self.delay = delay
        self.queue = deque()
        for src, dst in [("/operator/cmd", "/remote/cmd"), ("/remote/state", "/operator/state")]:
            pub = self.create_publisher(Float64MultiArray, dst, 100)
            self.create_subscription(
                Float64MultiArray, src,
                lambda msg, pub=pub: self.queue.append((time.monotonic() + self.delay, pub, msg)), 100)
        self.create_timer(0.005, self.flush)

    def flush(self):
        while self.queue and self.queue[0][0] <= time.monotonic():
            _, pub, msg = self.queue.popleft()
            pub.publish(msg)

def main():
    rclpy.init()
    try:
        rclpy.spin(Delay(float(sys.argv[1]) if len(sys.argv) > 1 else 0.2))
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()

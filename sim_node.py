"""Remote side: MuJoCo gripper. In: /remote/cmd [close, lift]. Out: /remote/state [force, crushed, lifted]."""
import sys
import mujoco.viewer
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sim import Teleop

class Sim(Node):
    def __init__(self, kind):
        super().__init__("sim_node")
        self.env = Teleop(kind)          # delay is handled by delay_node
        self.cmd = [0.0, 0.0]
        self.viewer = mujoco.viewer.launch_passive(self.env.m, self.env.d)
        self.pub = self.create_publisher(Float64MultiArray, "/remote/state", 10)
        self.create_subscription(Float64MultiArray, "/remote/cmd", self.on_cmd, 10)
        self.create_timer(0.016, self.tick)

    def on_cmd(self, msg):
        self.cmd = list(msg.data)

    def tick(self):
        for _ in range(8):               # 8 x 2 ms
            force = self.env.step(*self.cmd)
        self.viewer.sync()
        self.pub.publish(Float64MultiArray(data=[
            force, float(self.env.peak > self.env.limit), float(self.env.lifted())]))

def main():
    rclpy.init()
    node = Sim(sys.argv[1] if len(sys.argv) > 1 else "soft")
    try:
        while rclpy.ok() and node.viewer.is_running():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.viewer.close()

if __name__ == "__main__":
    main()

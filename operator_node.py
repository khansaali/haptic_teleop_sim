"""Operator: keys c/v close/open, u/j up/down, q quit. Add 'none' to hide force. Linux terminal."""
import select, sys, termios, tty
import rclpy
from std_msgs.msg import Float64MultiArray

def main():
    show = "none" not in sys.argv
    rclpy.init()
    node = rclpy.create_node("operator_node")
    pub = node.create_publisher(Float64MultiArray, "/operator/cmd", 10)
    state = [0.0, 0.0, 0.0]
    node.create_subscription(Float64MultiArray, "/operator/state",
                             lambda m: state.__setitem__(slice(None), m.data), 10)
    close = lift = 0.0
    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if k == "q": break
                if k == "c": close = min(close + 0.001, 0.03)
                if k == "v": close = max(close - 0.001, 0.0)
                if k == "u": lift = min(lift + 0.01, 0.15)
                if k == "j": lift = max(lift - 0.01, 0.0)
            pub.publish(Float64MultiArray(data=[close, lift]))
            bar = "#" * int(state[0] * 5) if show else "(feedback off)"
            status = "CRUSHED" if state[1] else ("LIFTED" if state[2] else "")
            print(f"\rforce {bar:<50} {status:<8}", end="", flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)

if __name__ == "__main__":
    main()

"""Drive the gripper yourself.  C/V = close/open, U/J = up/down, R = reset.
Usage: python teleop.py soft 0.2 force   (object, one-way delay [s], force|none)"""
import sys, time
import mujoco.viewer
from sim import Teleop

kind = sys.argv[1] if len(sys.argv) > 1 else "soft"
delay = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
show = (sys.argv[3] if len(sys.argv) > 3 else "force") == "force"

try:  # optional gamepad vibration
    import pygame
    pygame.init()
    pad = pygame.joystick.Joystick(0)
except Exception:
    pad = None

close = lift = 0.0
reset = False

def key(code):
    global close, lift, reset
    k = chr(code) if code < 256 else ""
    if k == "C": close = min(close + 0.001, 0.03)
    if k == "V": close = max(close - 0.001, 0.0)
    if k == "U": lift = min(lift + 0.01, 0.15)
    if k == "J": lift = max(lift - 0.01, 0.0)
    if k == "R": reset = True

env = Teleop(kind, delay)
with mujoco.viewer.launch_passive(env.m, env.d, key_callback=key) as v:
    i = 0
    while v.is_running():
        t = time.time()
        if reset:
            mujoco.mj_resetData(env.m, env.d)
            env.cmd.extend([(0.0, 0.0)] * env.cmd.maxlen)
            env.fb.extend([0.0] * env.fb.maxlen)
            env.peak, close, lift, reset = 0.0, 0.0, 0.0, False
        for _ in range(8):
            force = env.step(close, lift)
        v.sync()
        i += 1
        if i % 6 == 0:
            if pad:
                pygame.event.pump()
                level = min(force / env.limit, 1.0) if show else 0.0
                pad.rumble(level, level, 150)
            bar = "#" * int(force * 5) if show else "(feedback off)"
            state = "CRUSHED" if env.peak > env.limit else ("LIFTED" if env.lifted() else "")
            print(f"\rforce {bar:<50} {state:<8}", end="", flush=True)
        time.sleep(max(0.0, 8 * env.m.opt.timestep - (time.time() - t)))

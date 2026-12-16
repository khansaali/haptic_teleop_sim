"""Shared MuJoCo model: a two-finger remote gripper with fingertip touch sensors."""
from collections import deque
import mujoco

# name: (solref time constant [softness], crush limit [N])
OBJECTS = {"soft": (0.02, 4.5), "stiff": (0.005, 9.0)}

XML = """
<mujoco>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <worldbody>
    <light pos="0 -0.5 1"/>
    <geom type="plane" size="0.5 0.5 0.1" rgba=".8 .8 .8 1"/>
    <body name="hand" pos="0 0 0.1" gravcomp="1">
      <joint name="lift" type="slide" axis="0 0 1" range="0 0.2" damping="50"/>
      <geom type="box" pos="0 0 0.06" size="0.07 0.02 0.01" mass="0.3"/>
      <body name="left" pos="-0.045 0 0" gravcomp="1">
        <joint name="left" type="slide" axis="1 0 0" range="0 0.03" damping="8"/>
        <geom type="box" size="0.005 0.015 0.05" mass="0.05" friction="1 0.02 0.001"/>
        <site name="left" type="box" size="0.006 0.016 0.051" rgba="0 0 0 0"/>
      </body>
      <body name="right" pos="0.045 0 0" gravcomp="1">
        <joint name="right" type="slide" axis="-1 0 0" range="0 0.03" damping="8"/>
        <geom type="box" size="0.005 0.015 0.05" mass="0.05" friction="1 0.02 0.001"/>
        <site name="right" type="box" size="0.006 0.016 0.051" rgba="0 0 0 0"/>
      </body>
    </body>
    <body name="object" pos="0 0 0.05">
      <freejoint/>
      <geom name="object" type="box" size="{half} 0.02 0.05" mass="0.2"
            solref="{solref} 1" priority="1" friction="1 0.02 0.001" rgba=".9 .4 .2 1"/>
    </body>
  </worldbody>
  <actuator>
    <position name="left" joint="left" kp="500" forcerange="-15 15"/>
    <position name="right" joint="right" kp="500" forcerange="-15 15"/>
    <position name="lift" joint="lift" kp="800" kv="60"/>
  </actuator>
  <sensor><touch site="left"/><touch site="right"/></sensor>
</mujoco>
"""

class Teleop:
    """delay is one-way [s]: applied to commands and again to feedback."""
    def __init__(self, kind="soft", delay=0.0, half=0.025):
        solref, self.limit = OBJECTS[kind]
        self.m = mujoco.MjModel.from_xml_string(XML.format(half=half, solref=solref))
        self.d = mujoco.MjData(self.m)
        n = int(delay / self.m.opt.timestep) + 1
        self.cmd = deque([(0.0, 0.0)] * n, maxlen=n)
        self.fb = deque([0.0] * n, maxlen=n)
        self.peak = 0.0

    def step(self, close, lift):
        """close: finger travel [m], lift: height [m]. Returns delayed force [N]."""
        self.cmd.append((close, lift))
        c, h = self.cmd[0]
        self.d.ctrl[:] = [c, c, h]
        mujoco.mj_step(self.m, self.d)
        force = float(self.d.sensordata.mean())
        self.peak = max(self.peak, force)
        self.fb.append(force)
        return self.fb[0]

    def lifted(self):
        return self.d.body("object").xpos[2] > 0.11

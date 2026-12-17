# haptic_teleop_sim
# Haptic Teleoperation Simulation (MuJoCo + ROS 2)

A small simulation study of how communication delay affects grasping with force feedback. An operator drives a two-finger gripper with fingertip touch sensors to lift soft or stiff objects without crushing them.

## Architecture

`operator_node` → `delay_node` → `sim_node` (MuJoCo), with force feedback returning through the delay. Force is shown as an on-screen bar; no haptic hardware is used.

## Setup (Ubuntu + ROS 2)

```bash
git clone https://github.com/khansaali/haptic_teleop_sim
cd haptic_teleop_sim
source /opt/ros/$ROS_DISTRO/setup.bash
pip install -r requirements.txt --break-system-packages
```

## Run with ROS 2

Use three terminals, sourcing ROS 2 in each.

```bash
python3 sim_node.py soft      # or: stiff
python3 delay_node.py 0.2     # one-way delay in seconds
python3 operator_node.py      # add "none" to hide feedback
```

Keys (operator terminal): `c`/`v` close/open, `u`/`j` up/down, `q` quit. Restart `sim_node` to reset.

If the window is transparent or shows EGL errors, use software rendering:

```bash
LIBGL_ALWAYS_SOFTWARE=1 python3 sim_node.py soft
```

## Run without ROS 2

```bash
python3 teleop.py soft 0.2 force   # interactive
python3 experiment.py              # batch study, writes results.csv and results.png
```

## Results (scripted operator, 30 trials per condition)

Success means the object was lifted without crushing it.

| Object, feedback | 0 s | 0.1 s | 0.2 s | 0.3 s | 0.4 s |
|---|---|---|---|---|---|
| Soft, force | 100% | 100% | 100% | 60% | 33% |
| Soft, none | 77% | 77% | 77% | 77% | 77% |
| Stiff, force | 100% | 100% | 100% | 100% | 100% |
| Stiff, none | 83% | 83% | 83% | 83% | 83% |

![Results](results.png)

In this model, delayed force feedback helps at short delays, but for soft objects it is worse than no feedback from 0.3 s.

## Limitations

- Results come from `experiment.py` (no ROS 2) with a scripted operator, not human participants.
- The operator's closing speed and estimation error are assumed values, adjusted after a first run; results depend on them.
- Simplified two-finger gripper and box objects; no real hardware or haptic device.

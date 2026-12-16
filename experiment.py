"""Batch study with a SCRIPTED operator model (not human data)."""
import csv
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sim import Teleop, OBJECTS

DELAYS = [0.0, 0.1, 0.2, 0.3, 0.4]   # one-way [s]
TRIALS = 30
TARGET = 2.5                         # force the operator aims for [N]

def trial(kind, delay, feedback, rng):
    half = 0.025 + rng.uniform(-0.002, 0.002)  # operator doesn't know exact size
    env = Teleop(kind, delay, half)
    speed = rng.uniform(0.003, 0.006)          # closing speed [m/s]
    react = rng.uniform(0.15, 0.3)             # reaction time [s]
    guess = 0.015 + TARGET / 500 + rng.normal(0, 0.003)  # vision-only estimate
    close = lift = 0.0
    stop_at = None
    dt = env.m.opt.timestep
    for i in range(int(14 / dt)):
        t = i * dt
        force = env.step(close, lift)
        if stop_at is None and feedback and force >= TARGET:
            stop_at = t + react
        done = t >= stop_at if stop_at is not None else (not feedback and close >= guess)
        if not done:
            close = min(close + speed * dt, 0.03)
        elif lift < 0.08:
            lift += 0.04 * dt
    crushed = env.peak > env.limit
    return env.lifted() and not crushed, env.peak, crushed

rows = []
for kind in OBJECTS:
    for feedback in (True, False):
        for delay in DELAYS:
            rng = np.random.default_rng(1)  # same trials across conditions
            r = np.array([trial(kind, delay, feedback, rng) for _ in range(TRIALS)], float)
            rows.append([kind, "force" if feedback else "none", delay, *r.mean(0).round(3)])
            print(rows[-1])

with open("results.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["object", "feedback", "delay_s", "success", "peak_force_N", "crushed"])
    w.writerows(rows)

fig, ax = plt.subplots(2, 2, figsize=(9, 6), sharex=True)
for col, kind in enumerate(OBJECTS):
    for fb in ("force", "none"):
        sel = [r for r in rows if r[0] == kind and r[1] == fb]
        ax[0, col].plot(DELAYS, [r[3] for r in sel], "o-", label=fb)
        ax[1, col].plot(DELAYS, [r[4] for r in sel], "o-", label=fb)
    ax[0, col].set_title(kind); ax[0, col].set_ylim(-0.05, 1.05)
    ax[1, col].axhline(OBJECTS[kind][1], ls="--", c="k")
    ax[1, col].set_xlabel("one-way delay [s]")
ax[0, 0].set_ylabel("success rate"); ax[1, 0].set_ylabel("peak force [N]"); ax[0, 0].legend()
plt.tight_layout(); plt.savefig("results.png", dpi=150)

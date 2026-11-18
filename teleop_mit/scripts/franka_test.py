#!/usr/bin/env python3
"""First motion tests for the Franka backend, through the same code path the teleop uses.

    python3 franka_test.py hold     # hold the current pose for 10 s
    python3 franka_test.py nudge    # hold, then 2 cm up and back down slowly
    python3 franka_test.py sweep    # hold, then +/-5 cm side to side; measures how far the arm lags
    python3 franka_test.py home     # move every joint slowly to Franka's ready pose (rescue / park)

Keep the activation device in hand. Gripper homing (fingers open and close) runs at startup.
"""
import sys
import time

import numpy as np

from UR.franka_core import FrankaPanda


class _Logger:
    def info(self, msg): print(f'[info] {msg}', flush=True)
    def warn(self, msg): print(f'[WARN] {msg}', flush=True)


class _Node:
    def get_logger(self): return _Logger()


def track_action(pose, max_v=0.05, max_w=0.3):
    # same layout the phone policy produces: pos, rotvec, gripper, track flag, rot lock, speeds
    return {'right': np.r_[pose[:3], pose[3:], 1, 1, 0, max_v, max_w]}


def run(env, seconds, action_fn, label):
    start, faults0 = time.time(), env._fault_count
    errs = []
    while time.time() - start < seconds:
        target = action_fn(time.time() - start)
        env.step(None if target is None else track_action(target))
        if target is not None:
            errs.append(np.linalg.norm(env._current_pose()[:3] - target[:3]))
    p = env._current_pose()[:3]
    track = f' | tracking error mean {np.mean(errs) * 1000:.1f} mm max {np.max(errs) * 1000:.1f} mm' if errs else ''
    print(f'[{label}] mode {env.robot_mode} | pos {np.round(p, 4)} | safety stops '
          f'{env._fault_count - faults0}{track}', flush=True)


def sweep(env, home, amplitude=0.05, freq=0.5, seconds=6.0):
    """Side-to-side sine on y; the lag is the time shift that best aligns actual with target."""
    t0, ts, tgt, act = time.time(), [], [], []
    faults0 = env._fault_count
    while time.time() - t0 < seconds:
        t = time.time() - t0
        ramp = min(1.0, t / 1.0, (seconds - t) / 1.0)   # fade in/out so start and end are gentle
        target = home.copy()
        target[1] += ramp * amplitude * np.sin(2 * np.pi * freq * t)
        env.step(track_action(target, max_v=0.3))
        ts.append(t); tgt.append(target[1]); act.append(env._current_pose()[1])
    ts, tgt, act = map(np.asarray, (ts, tgt, act))
    grid = np.arange(ts[0], ts[-1], 0.001)
    tgt_i, act_i = np.interp(grid, ts, tgt), np.interp(grid, ts, act)
    lags = np.arange(0, 300)   # ms
    errs = [np.mean((act_i[l:] - tgt_i[:len(grid) - l]) ** 2) for l in lags]
    best = int(lags[int(np.argmin(errs))])
    peak_err = np.max(np.abs(act_i - tgt_i)) * 1000
    print(f'[sweep +/-{amplitude * 100:.0f} cm @ {freq} Hz] arm lags its target by ~{best} ms '
          f'(includes ~5 ms of state reporting) | worst offset {peak_err:.1f} mm | safety stops '
          f'{env._fault_count - faults0}', flush=True)
    run(env, 1.0, lambda t: None, 'hold 1 s')


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'hold'
    ip = sys.argv[2] if len(sys.argv) > 2 else '192.168.1.1'
    env = FrankaPanda(_Node(), robot_ip=ip)
    try:
        home = env._current_pose()
        print(f'Start pose {np.round(home[:3], 4)}; mode {env.robot_mode}', flush=True)
        if mode == 'home':
            env.resetting, env._reset_started = True, time.time()
            print('Moving every joint to the ready pose (slow)...', flush=True)
            while env.resetting:
                env.step(None)
            print(f'[home] joints {np.round(env.joint_positions, 3)} | mode {env.robot_mode}', flush=True)
            return
        run(env, 2.0 if mode == 'sweep' else 10.0, lambda t: None, 'hold')
        if mode == 'nudge':
            up = home.copy()
            up[2] += 0.02
            # smooth 2 cm ramp over 2 s, hold 1 s, ramp back over 2 s, hold 1 s
            def ramp(t):
                if t < 2.0:
                    s = 0.5 - 0.5 * np.cos(np.pi * t / 2.0)
                elif t < 3.0:
                    s = 1.0
                elif t < 5.0:
                    s = 0.5 + 0.5 * np.cos(np.pi * (t - 3.0) / 2.0)
                else:
                    s = 0.0
                return home + s * (up - home)
            run(env, 6.0, ramp, 'nudge 2 cm up/down')
            run(env, 2.0, lambda t: None, 'hold 2 s')
        if mode == 'sweep':
            sweep(env, home)
    finally:
        env.stop()
        print('Done; bridge stopped.', flush=True)


if __name__ == '__main__':
    main()

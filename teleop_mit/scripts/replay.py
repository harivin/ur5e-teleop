#!/usr/bin/env python3
import sys
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from matplotlib.widgets import Slider
from mpl_toolkits.mplot3d import Axes3D
from pathlib import Path


def load(path):
    d = np.load(path, allow_pickle=True)
    joints = d['joints'] if 'joints' in d else np.zeros((len(d['t']), 6))
    events = d['events'].tolist() if 'events' in d and len(d['events']) > 0 else []
    return d['t'], d['eef'], d['gripper'], d['phone'], joints, events


def run(path):
    t, eef, gripper, phone, joints, events = load(path)
    n = len(t)

    fig = plt.figure(figsize=(16, 10))
    fig.suptitle(Path(path).stem, fontsize=9)
    plt.subplots_adjust(bottom=0.10, left=0.02, right=0.98, top=0.93)

    gs = gridspec.GridSpec(2, 2, width_ratios=[1, 2], hspace=0.4, wspace=0.1,
                           left=0.02, right=0.98, top=0.93, bottom=0.10)

    # Left panel shows text values
    ax_text = fig.add_subplot(gs[:, 0])
    ax_text.axis('off')
    info = ax_text.text(0.05, 0.97, '', transform=ax_text.transAxes,
                        fontsize=9, family='monospace', va='top',
                        bbox=dict(boxstyle='round', facecolor='#f0f0f0', alpha=0.8))

    ax_eef = fig.add_subplot(gs[0, 1], projection='3d')
    ax_eef.plot(eef[:, 0], eef[:, 1], eef[:, 2], color='steelblue', lw=1, alpha=0.5)
    ax_eef.scatter(*eef[0, :3], c='green', s=40, zorder=5)
    ax_eef.scatter(*eef[-1, :3], c='red', s=40, zorder=5)
    dot_eef = ax_eef.plot([eef[0, 0]], [eef[0, 1]], [eef[0, 2]],
                          'o', color='white', markeredgecolor='black', ms=8, zorder=10)[0]
    for ev_t, ev_type in events:
        if ev_type == 'collision':
            idx = int(np.searchsorted(t, t[0] + float(ev_t)))
            idx = np.clip(idx, 0, n - 1)
            ax_eef.scatter(eef[idx, 0], eef[idx, 1], eef[idx, 2],
                           c='yellow', edgecolors='black', s=60, zorder=11)
    ax_eef.set_title('EEF trajectory (robot frame)', fontsize=9)
    ax_eef.set_xlabel('X', fontsize=7); ax_eef.set_ylabel('Y', fontsize=7); ax_eef.set_zlabel('Z', fontsize=7)
    ax_eef.tick_params(labelsize=6)

    ax_phone = fig.add_subplot(gs[1, 1], projection='3d')
    ax_phone.plot(phone[:, 0], phone[:, 1], phone[:, 2], color='darkorange', lw=1, alpha=0.5)
    ax_phone.scatter(*phone[0], c='green', s=40, zorder=5)
    ax_phone.scatter(*phone[-1], c='red', s=40, zorder=5)
    dot_phone = ax_phone.plot([phone[0, 0]], [phone[0, 1]], [phone[0, 2]],
                              'o', color='white', markeredgecolor='black', ms=8, zorder=10)[0]
    ax_phone.set_title('Phone trajectory (ARKit frame)', fontsize=9)
    ax_phone.set_xlabel('X', fontsize=7); ax_phone.set_ylabel('Y', fontsize=7); ax_phone.set_zlabel('Z', fontsize=7)
    ax_phone.tick_params(labelsize=6)

    # Slider
    ax_slider = plt.axes([0.15, 0.03, 0.7, 0.02])
    slider = Slider(ax_slider, 'Time (s)', t[0], t[-1], valinit=t[0])

    event_colors = {'collision': 'red', 'reconnect': 'green', 'gripper': 'blue'}
    for ev_t, ev_type in events:
        color = event_colors.get(ev_type, 'gray')
        ax_slider.axvline(x=float(ev_t) + t[0], color=color, lw=2, alpha=0.8)

    if events:
        from matplotlib.lines import Line2D
        legend_handles = [Line2D([0], [0], color=c, lw=2, label=k)
                          for k, c in event_colors.items()]
        ax_slider.legend(handles=legend_handles, loc='upper right',
                         fontsize=7, framealpha=0.7, ncol=3)

    # Precompute collision state per timestamp
    in_collision = np.zeros(n, dtype=bool)
    colliding = False
    ev_sorted = sorted(events, key=lambda x: float(x[0]))
    ei = 0
    for i in range(n):
        while ei < len(ev_sorted) and float(ev_sorted[ei][0]) <= t[i] - t[0]:
            if ev_sorted[ei][1] == 'collision':
                colliding = True
            elif ev_sorted[ei][1] == 'reconnect':
                colliding = False
            ei += 1
        in_collision[i] = colliding

    def fmt_text(idx):
        e = eef[idx]
        j = joints[idx]
        g = 'closed' if gripper[idx] < 0.5 else 'open'
        collision_str = '  ⚠ COLLISION' if in_collision[idx] else '  OK'
        return (
            f"t = {t[idx]:.2f} s\n\n"
            f"── EEF position ──\n"
            f"  X : {e[0]:+.4f} m\n"
            f"  Y : {e[1]:+.4f} m\n"
            f"  Z : {e[2]:+.4f} m\n\n"
            f"── EEF quaternion ──\n"
            f"  qx: {e[3]:+.4f}\n"
            f"  qy: {e[4]:+.4f}\n"
            f"  qz: {e[5]:+.4f}\n"
            f"  qw: {e[6]:+.4f}\n\n"
            f"── Joint angles (rad) ──\n"
            f"  J1: {j[0]:+.4f}\n"
            f"  J2: {j[1]:+.4f}\n"
            f"  J3: {j[2]:+.4f}\n"
            f"  J4: {j[3]:+.4f}\n"
            f"  J5: {j[4]:+.4f}\n"
            f"  J6: {j[5]:+.4f}\n\n"
            f"── Gripper ──\n"
            f"  {g}\n\n"
            f"── Collision ──\n"
            f"{collision_str}"
        )

    info.set_text(fmt_text(0))

    def update(val):
        idx = int(np.searchsorted(t, slider.val))
        idx = np.clip(idx, 0, n - 1)
        dot_eef.set_data_3d([eef[idx, 0]], [eef[idx, 1]], [eef[idx, 2]])
        dot_phone.set_data_3d([phone[idx, 0]], [phone[idx, 1]], [phone[idx, 2]])
        info.set_text(fmt_text(idx))
        fig.canvas.draw_idle()

    slider.on_changed(update)
    plt.show()


if __name__ == '__main__':
    if len(sys.argv) < 2:
        logs = sorted((Path(__file__).parents[2] / 'logs' / 'replays').glob('experiment_*.npz'))
        if not logs:
            print('No experiment files found in logs/replays/')
            sys.exit(1)
        path = logs[-1]
        print(f'Loading latest: {path}')
    else:
        path = sys.argv[1]
    run(path)

#!/usr/bin/env python3
import sys
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from matplotlib.widgets import Slider
from mpl_toolkits.mplot3d import Axes3D
from pathlib import Path


UR5E_DH_A = np.array([0.0, -0.425, -0.3922, 0.0, 0.0, 0.0])
UR5E_DH_D = np.array([0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996])
UR5E_DH_ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])
ROBOT_VIEW_ROT = np.array([
    [0.0, 1.0, 0.0],
    [-1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0],
])


def load(path):
    d = np.load(path, allow_pickle=True)
    joints = d['joints'] if 'joints' in d else np.zeros((len(d['t']), 6))
    if 'event_t' in d:
        events = list(zip(d['event_t'].tolist(), d['event_type'].tolist()))
    elif 'events' in d and len(d['events']) > 0:
        events = d['events'].tolist()
    else:
        events = []
    return d['t'], d['eef'], d['gripper'], d['phone'], joints, events


def _dh_transform(a, alpha, d, theta):
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def ur5e_fk(joint_angles):
    tform = np.eye(4)
    points = [tform[:3, 3].copy()]
    frames = [tform.copy()]
    for a, d, alpha, theta in zip(UR5E_DH_A, UR5E_DH_D, UR5E_DH_ALPHA, joint_angles):
        tform = tform @ _dh_transform(a, alpha, d, theta)
        points.append(tform[:3, 3].copy())
        frames.append(tform.copy())

    points = np.array(points) @ ROBOT_VIEW_ROT.T
    rotated_frames = []
    for frame in frames:
        rotated = frame.copy()
        rotated[:3, :3] = ROBOT_VIEW_ROT @ rotated[:3, :3]
        rotated[:3, 3] = ROBOT_VIEW_ROT @ rotated[:3, 3]
        rotated_frames.append(rotated)
    return points, rotated_frames


def set_equal_3d(ax, points, pad=0.15):
    points = np.asarray(points, dtype=float)
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        points = np.zeros((1, 3))
    mins = points.min(axis=0) - pad
    maxs = points.max(axis=0) + pad
    center = (mins + maxs) / 2.0
    radius = max(np.max(maxs - mins) / 2.0, 0.25)
    ax.set_xlim(center[0] - radius, center[0] + radius)
    ax.set_ylim(center[1] - radius, center[1] + radius)
    ax.set_zlim(max(0.0, center[2] - radius), center[2] + radius)


def run(path):
    t, eef, gripper, phone, joints, events = load(path)
    n = len(t)
    robot_points = np.array([ur5e_fk(j)[0] for j in joints])

    fig = plt.figure(figsize=(18, 10))
    fig.suptitle(Path(path).stem, fontsize=9)
    plt.subplots_adjust(bottom=0.10, left=0.02, right=0.98, top=0.93)

    gs = gridspec.GridSpec(2, 3, width_ratios=[1.0, 1.4, 1.6], hspace=0.35, wspace=0.12,
                           left=0.02, right=0.98, top=0.93, bottom=0.10)

    # Left panel shows text values
    ax_text = fig.add_subplot(gs[:, 0])
    ax_text.axis('off')
    info = ax_text.text(0.05, 0.97, '', transform=ax_text.transAxes,
                        fontsize=9, family='monospace', va='top',
                        bbox=dict(boxstyle='round', facecolor='#f0f0f0', alpha=0.8))

    ax_robot = fig.add_subplot(gs[:, 1], projection='3d')
    arm_pts, arm_frames = ur5e_fk(joints[0])
    arm_line = ax_robot.plot(arm_pts[:, 0], arm_pts[:, 1], arm_pts[:, 2],
                             '-o', color='black', lw=3, ms=5)[0]
    claw_lines = [
        ax_robot.plot([], [], [], color='crimson', lw=2)[0],
        ax_robot.plot([], [], [], color='crimson', lw=2)[0],
        ax_robot.plot([], [], [], color='crimson', lw=2)[0],
    ]
    frame_lines = [
        ax_robot.plot([], [], [], color='red', lw=2)[0],
        ax_robot.plot([], [], [], color='green', lw=2)[0],
        ax_robot.plot([], [], [], color='blue', lw=2)[0],
    ]
    ax_robot.set_title('UR5e joint posture', fontsize=9)
    ax_robot.set_xlabel('X', fontsize=7); ax_robot.set_ylabel('Y', fontsize=7); ax_robot.set_zlabel('Z', fontsize=7)
    ax_robot.tick_params(labelsize=6)
    set_equal_3d(ax_robot, robot_points.reshape(-1, 3))
    ax_robot.view_init(elev=24, azim=-55)

    ax_eef = fig.add_subplot(gs[0, 2], projection='3d')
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

    ax_phone = fig.add_subplot(gs[1, 2], projection='3d')
    ax_phone.plot(phone[:, 0], phone[:, 1], phone[:, 2], color='darkorange', lw=1, alpha=0.5)
    ax_phone.scatter(*phone[0, :3], c='green', s=40, zorder=5)
    ax_phone.scatter(*phone[-1, :3], c='red', s=40, zorder=5)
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
        collision_str = '  COLLISION' if in_collision[idx] else '  OK'
        return (
            f"t = {t[idx]:.2f} s\n\n"
            f"-- EEF position --\n"
            f"  X : {e[0]:+.4f} m\n"
            f"  Y : {e[1]:+.4f} m\n"
            f"  Z : {e[2]:+.4f} m\n\n"
            f"-- EEF quaternion --\n"
            f"  qx: {e[3]:+.4f}\n"
            f"  qy: {e[4]:+.4f}\n"
            f"  qz: {e[5]:+.4f}\n"
            f"  qw: {e[6]:+.4f}\n\n"
            f"-- Joint angles (rad) --\n"
            f"  J1: {j[0]:+.4f}\n"
            f"  J2: {j[1]:+.4f}\n"
            f"  J3: {j[2]:+.4f}\n"
            f"  J4: {j[3]:+.4f}\n"
            f"  J5: {j[4]:+.4f}\n"
            f"  J6: {j[5]:+.4f}\n\n"
            f"-- Gripper --\n"
            f"  {g}\n\n"
            f"-- Collision --\n"
            f"{collision_str}"
        )

    info.set_text(fmt_text(0))

    def update_robot(idx):
        pts, frames = ur5e_fk(joints[idx])
        arm_line.set_data_3d(pts[:, 0], pts[:, 1], pts[:, 2])

        tool = frames[-1]
        origin = tool[:3, 3]
        axes = tool[:3, :3]
        for line, axis, scale in zip(frame_lines, axes.T, [0.10, 0.10, 0.10]):
            end = origin + axis * scale
            line.set_data_3d([origin[0], end[0]], [origin[1], end[1]], [origin[2], end[2]])

        jaw_center = origin + axes[:, 2] * 0.06
        jaw_span = axes[:, 1] * 0.035
        jaw_forward = axes[:, 2] * 0.08
        palm_left = jaw_center - jaw_span
        palm_right = jaw_center + jaw_span
        finger_left = palm_left + jaw_forward
        finger_right = palm_right + jaw_forward
        claw_segments = [
            (palm_left, palm_right),
            (palm_left, finger_left),
            (palm_right, finger_right),
        ]
        for line, (start, end) in zip(claw_lines, claw_segments):
            line.set_data_3d([start[0], end[0]], [start[1], end[1]], [start[2], end[2]])

    update_robot(0)

    def update(val):
        idx = int(np.searchsorted(t, slider.val))
        idx = np.clip(idx, 0, n - 1)
        update_robot(idx)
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

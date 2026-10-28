#!/usr/bin/env python3
"""Rebuild .npz episodes from the streamed files a crashed teleop node left behind.

The recorder writes <stem>_robot.bin, <stem>_phone.bin, <stem>_events.jsonl and
<stem>_meta.json as the episode runs, then folds them into <stem>.npz and deletes
them. Leftovers mean the node died mid-episode; this turns them into an .npz.

    python3 recover.py                       # ~/ziling_ws/logs/replays
    python3 recover.py <dir-or-stem> ...
"""
import json
import sys
from pathlib import Path

import numpy as np

from UR.teleop_controller import ROBOT_DTYPE, PACKET_DTYPE, consolidate

DEFAULT_DIR = Path('~/ziling_ws/logs/replays').expanduser()


def _paths(stem_path):
    stem = stem_path.name
    parent = stem_path.parent
    return {
        'robot': parent / f'{stem}_robot.bin',
        'packets': parent / f'{stem}_phone.bin',
        'events': parent / f'{stem}_events.jsonl',
        'meta': parent / f'{stem}_meta.json',
        'npz': parent / f'{stem}.npz',
    }


def find_partials(directory):
    return sorted({p.parent / p.name[: -len('_robot.bin')]
                   for p in Path(directory).glob('*_robot.bin')})


def video_times(paths, meta):
    """Frame timestamps are lost with the process; fall back to nominal rate."""
    out = {}
    for cam in meta.get('cameras', []):
        avi = paths['npz'].parent / cam.get('file', '')
        if not avi.exists():
            continue
        fps = cam.get('nominal_fps') or 30
        try:
            import cv2
            cap = cv2.VideoCapture(str(avi))
            frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
            cap.release()
        except Exception:
            frames = 0
        out[f"{cam['name']}_t"] = np.arange(frames, dtype=float) / float(fps)
    return out


def recover(stem_path):
    paths = _paths(stem_path)
    missing = [k for k in ('robot', 'packets', 'events') if not paths[k].exists()]
    if missing:
        print(f'{stem_path.name}: missing {missing}; skipping')
        return None
    if paths['npz'].exists():
        print(f'{stem_path.name}: {paths["npz"].name} already exists; skipping')
        return None

    meta = json.loads(paths['meta'].read_text()) if paths['meta'].exists() else {}
    meta['complete'] = False
    meta['recovered'] = True

    size = paths['robot'].stat().st_size
    n_robot = size // ROBOT_DTYPE.itemsize
    if size % ROBOT_DTYPE.itemsize:
        print(f'{stem_path.name}: trailing partial row dropped')
    meta['n_samples'] = int(n_robot)

    times = video_times(paths, meta)
    if times:
        meta.setdefault('warnings', []).append(
            'video timestamps reconstructed at nominal fps; real capture rate drifts')

    npz_path = consolidate(paths, meta, times)
    for key in ('robot', 'packets', 'events', 'meta'):
        paths[key].unlink(missing_ok=True)
    print(f'{stem_path.name}: recovered {n_robot} samples -> {npz_path}')
    return npz_path


def main(argv):
    targets = []
    for arg in argv or [str(DEFAULT_DIR)]:
        path = Path(arg).expanduser()
        targets.extend(find_partials(path) if path.is_dir() else [path])

    if not targets:
        print('Nothing to recover.')
        return 0
    for stem_path in targets:
        recover(stem_path)
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv[1:]))

#!/usr/bin/env python3
"""Exercise the recording pipeline without a robot, a phone or ROS."""
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'src' / 'telemoma'))

from UR.teleop_controller import ExperimentLogger, ROBOT_DTYPE, PACKET_DTYPE  # noqa: E402
from UR import teleop_controller  # noqa: E402
from telemoma.human_interface.mobile_phone import iPhoneReader  # noqa: E402

# stop() normally launches the replay viewer; nothing to view in a headless check.
teleop_controller.subprocess.Popen = lambda *a, **k: None


def fake_snapshot(i):
    return {
        'eef': np.arange(7, dtype=float) + i,
        'eef_valid': True,
        'joints': np.full(6, 0.1 * i),
        'joint_vel': np.full(6, 0.01 * i),
        'joint_current': np.full(6, 0.2),
        'tcp_speed': np.full(6, 0.3),
        'tcp_force': np.full(6, 0.4),
        'target_tcp': np.full(6, 0.5),
        'target_q': np.full(6, 0.6),
        'robot_valid': i % 7 != 0,
        'cmd': np.full(6, 0.7) if i % 3 else np.full(6, np.nan),
        'cmd_valid': bool(i % 3),
        'target_pre_limit': np.full(6, 0.8),
        'target_pre_limit_valid': True,
        'limiter_active': i % 5 == 0,
        'jump_rejected': i == 11,
        'stale_hold': i == 12,
        'gripper': float(i % 2),
    }


def test_logger_roundtrip(tmp):
    log = ExperimentLogger(save_dir=tmp, task='unit_test', robot_ip='0.0.0.0',
                           setup={'robot': {'tcp_offset': [0, 0, 0.1, 0, 0, 0]}})
    log.start()
    log.log_event('gripper')
    n = 400
    for i in range(n):
        phone = (np.arange(3, dtype=float), np.array([0., 0., 0., 1.])) if i % 4 else (None, None)
        log.log(fake_snapshot(i), *phone)
    log.log_packets([{
        't': log.start_time + 0.01 * k,
        'phone_t': 1234.5 + 0.01 * k,
        'phone_wall': 1.7e9 + 0.01 * k,
        'seq': k,
        'command': '<Track>' if k % 2 else '\udce2bad\udce2',  # non-ascii from the wire
        'pos': np.arange(3, dtype=float),
        'quat': np.array([0., 0., 0., 1.]),
        'pose_valid': True,
        'tracking': 'normal' if k % 3 else 'limited:excessiveMotion',
        'accepted': k % 3 != 0,
        'reject': '' if k % 3 else 'tracking',
    } for k in range(120)])
    log.log_event('tracking_lost')
    log.stop()

    npz = Path(tmp) / f'{log.stem}.npz'
    assert npz.exists(), 'npz not written'
    d = np.load(npz)  # deliberately without allow_pickle

    for name in ROBOT_DTYPE.names:
        assert name in d, f'missing robot key {name}'
        assert len(d[name]) == n, f'{name} has {len(d[name])} rows, expected {n}'
    for name in PACKET_DTYPE.names:
        assert f'pkt_{name}' in d, f'missing packet key pkt_{name}'
        assert len(d[f'pkt_{name}']) == 120

    assert d['t'][0] >= 0 and np.all(np.diff(d['t']) >= 0), 'time not monotonic'
    assert np.isnan(d['cmd'][0]).all(), 'invalid cmd should be NaN'
    assert not d['cmd_valid'][0] and d['cmd_valid'][1]
    assert np.isnan(d['phone'][0]).all() and not d['phone_valid'][0]
    assert d['phone_valid'][1]
    assert d['jump_rejected'][11] and d['stale_hold'][12]
    assert d['limiter_active'][0] and not d['limiter_active'][1]
    assert list(d['event_type']) == ['gripper', 'tracking_lost']
    assert d['pkt_tracking'][0] == 'limited:excessiveMotion'
    assert d['pkt_reject'][0] == 'tracking' and d['pkt_reject'][1] == ''
    assert d['pkt_seq'][5] == 5
    assert abs(d['pkt_t'][0]) < 1e-9, 'packet time not rebased onto episode clock'

    meta = json.loads(str(d['meta']))
    assert meta['complete'] and meta['n_samples'] == n and meta['n_packets'] == 120
    assert meta['clock']['start_wall_unix'] > 1.6e9
    assert 'eef_quaternion_order' in meta['conventions']
    assert meta['setup']['robot']['tcp_offset'] == [0, 0, 0.1, 0, 0, 0]

    leftovers = sorted(p.name for p in Path(tmp).glob(f'{log.stem}_*'))
    assert not leftovers, f'temp files not cleaned up: {leftovers}'
    print(f'logger roundtrip OK: {len(d.files)} keys, {n} samples, 120 packets')


def test_crash_recovery(tmp):
    log = ExperimentLogger(save_dir=tmp, task='crash', robot_ip='0.0.0.0')
    log.start()
    for i in range(150):
        log.log(fake_snapshot(i), np.zeros(3), np.array([0., 0., 0., 1.]))
    log.log_event('collision')
    # Simulate the node dying: flush the writer threads but never call stop().
    log._robot.close()
    log._packets.close()
    log._events.close()

    stem = Path(tmp) / log.stem
    for suffix in ('_robot.bin', '_phone.bin', '_events.jsonl', '_meta.json'):
        assert Path(str(stem) + suffix).exists(), f'{suffix} missing after crash'
    meta = json.loads(Path(str(stem) + '_meta.json').read_text())
    assert meta['complete'] is False

    sys.path.insert(0, str(ROOT / 'scripts'))
    import recover
    out = recover.recover(stem)
    assert out is not None and out.exists()
    d = np.load(out)
    assert len(d['t']) == 150, f"recovered {len(d['t'])} rows"
    assert list(d['event_type']) == ['collision']
    assert json.loads(str(d['meta']))['recovered'] is True
    print('crash recovery OK: 150 samples rebuilt from the partial files')


def test_packet_parsing():
    reader = iPhoneReader.__new__(iPhoneReader)
    reader.stats = {'right': {'bad': 0}}
    cases = [
        ('<seq:7> [normal] [t:1234.5,1761670000.25] <Track> 1 2 3 0.1 0.2 0.3 0.4', '<Track>'),
        ('<seq:8> [limited:excessiveMotion] [t:1.0,2.0] <Start> 1 2 3 1 0 0 0', '<Start>'),
        ('<seq:9> [normal] <Track> 1 2 3 1 0 0 0', '<Track>'),          # no timestamp
        ('<ExpStart>', '<ExpStart>'),
        ('<AppVersion:1.2+34>', '<AppVersion:1.2+34>'),
    ]
    for text, expected in cases:
        parsed = reader._parse(text, 'right')
        assert parsed is not None and parsed['command'] == expected, (text, parsed)

    from telemoma.human_interface.mobile_phone import _PHONE_TS_RE, _TRACKING_RE
    text = '<seq:7> [limited:relocalizing] [t:1234.5,1761670000.25] <Track> 1 2 3 1 0 0 0'
    assert _TRACKING_RE.search(text).group(1) == 'limited:relocalizing'
    assert _PHONE_TS_RE.search(text).groups() == ('1234.5', '1761670000.25')
    assert _TRACKING_RE.search('<seq:1> [t:1,2] <Idle> 0 0 0 1 0 0 0') is None

    # wxyz on the wire becomes xyzw in memory
    p = reader._parse('<seq:1> [normal] [t:1,2] <Track> 0 0 0 0.5 0.6 0.7 0.8', 'right')
    assert np.allclose(p['quat'], [0.6, 0.7, 0.8, 0.5]), p['quat']
    print('packet parsing OK: timestamp, tracking label and quaternion order')


def test_udp_packet_log():
    """Real socket: every datagram must be recorded, accepted or not."""
    import socket
    import time

    reader = iPhoneReader('127.0.0.1', {'right': 6799, 'left': None})
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sent = [
            '<seq:1> [normal] [t:10.0,1761670000.0] <Start> 0 0 0 1 0 0 0',
            '<seq:2> [normal] [t:10.1,1761670000.1] <Track> 0.1 0 0 1 0 0 0',
            '<seq:3> [limited:excessiveMotion] [t:10.2,1761670000.2] <Track> 9 9 9 1 0 0 0',
            '<seq:4> [notAvailable] [t:10.3,1761670000.3] <Track> 8 8 8 1 0 0 0',
            '<seq:2> [normal] [t:10.4,1761670000.4] <Track> 0.2 0 0 1 0 0 0',   # stale seq
            '<seq:5> [normal] [t:10.5,1761670000.5] <Track> junk here 1 0 0 0',  # unparseable
            '<seq:6> [normal] [t:10.6,1761670000.6] <Track> 0.3 0 0 1 0 0 0',
        ]
        for text in sent:
            sock.sendto(text.encode(), ('127.0.0.1', 6799))
        deadline = time.time() + 3.0
        while time.time() < deadline:
            if reader.stats['right']['total'] >= len(sent):
                break
            time.sleep(0.02)

        packets = reader.drain_packets()['right']
        assert len(packets) == len(sent), f'logged {len(packets)} of {len(sent)} datagrams'

        reject = [p['reject'] for p in packets]
        assert reject == ['', '', 'tracking', 'tracking', 'seq', 'parse', ''], reject
        assert [p['seq'] for p in packets] == [1, 2, 3, 4, 2, 5, 6]
        assert packets[2]['tracking'] == 'limited:excessiveMotion'
        assert packets[3]['tracking'] == 'notAvailable'
        assert packets[2]['pose_valid'] and np.allclose(packets[2]['pos'], [9, 9, 9]), \
            'a tracking-rejected pose must still be recorded'
        assert not packets[5]['pose_valid'] and np.isnan(packets[5]['pos']).all()
        assert abs(packets[0]['phone_t'] - 10.0) < 1e-9
        assert abs(packets[0]['phone_wall'] - 1761670000.0) < 1e-6
        assert reader.stats['right']['untracked'] == 2
        assert reader.stats['right']['bad'] == 2

        # Only the three clean pose packets may reach the control path.
        queued, _ = reader.get_pose()
        assert len(queued['right']) == 3, [p[1]['command'] for p in queued['right']]
        assert not reader.drain_packets()['right'], 'drain must clear the log'
        print('udp packet log OK: 7 datagrams logged, 3 accepted for control')
    finally:
        sock.close()
        reader.stop()


def main():
    with tempfile.TemporaryDirectory() as tmp:
        test_logger_roundtrip(tmp)
    with tempfile.TemporaryDirectory() as tmp:
        test_crash_recovery(tmp)
    test_packet_parsing()
    test_udp_packet_log()
    print('\nall checks passed')


if __name__ == '__main__':
    main()

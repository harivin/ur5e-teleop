#!/usr/bin/env python3
"""
UDP packet diagnostic listener - run this instead of the robot to diagnose
phone-side ARKit drops vs network drops.

Usage:
    python3 scripts/packet_diag.py [port]   # default port 6789

Output:
    Per-packet: timestamp, seq#, gap, tracking state, command
    Every 5s:   summary with gap histogram, drop stats, burst stats
"""

import socket
import time
import re
import sys
from collections import defaultdict
from dataclasses import dataclass, field


PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 6789
STATS_INTERVAL = 5.0

seq_re = re.compile(r'<seq:(\d+)>')
tracking_re = re.compile(r'^\[([^\]]+)\]\s*')


@dataclass
class PacketStats:
    total: int = 0
    parse_errors: int = 0
    seq_jumps: int = 0
    net_gaps: int = 0
    burst_size: int = 1
    burst_count: int = 0
    max_burst: int = 0
    max_gap: float = 0.0
    gap_counts: defaultdict = field(default_factory=lambda: defaultdict(int))
    tracking_counts: defaultdict = field(default_factory=lambda: defaultdict(int))
    command_counts: defaultdict = field(default_factory=lambda: defaultdict(int))


def parse(data: str):
    m = seq_re.match(data)
    seq = int(m.group(1)) if m else None
    rest = data[m.end():].strip() if m else data.strip()
    tracking = None
    tm = tracking_re.match(rest)
    if tm:
        tracking = tm.group(1)
        rest = rest[tm.end():].strip()
    parts = rest.split()
    command = parts[0] if parts else '<unknown>'
    return seq, command, tracking


def gap_bucket(g):
    if g < 0.020:  return '<20ms'
    if g < 0.050:  return '20-50ms'
    if g < 0.100:  return '50-100ms'
    if g < 0.300:  return '100-300ms'
    if g < 1.000:  return '300ms-1s'
    return '>1s'


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.settimeout(1.0)
    sock.bind(('0.0.0.0', PORT))
    print(f'Listening on UDP port {PORT}  (Ctrl-C to stop)\n')

    last_recv = None
    last_seq = None
    stats_t = time.time()

    all_stats = PacketStats()
    idle_stats = PacketStats()
    active_stats = PacketStats()
    control_stats = PacketStats()
    burst_window = 0.010

    while True:
        try:
            data, addr = sock.recvfrom(4096)
        except socket.timeout:
            now = time.time()
            if now - stats_t >= STATS_INTERVAL and all_stats.total > 0:
                _print_stats(all_stats, idle_stats, active_stats, control_stats)
                stats_t = now
            continue
        except KeyboardInterrupt:
            break

        now = time.time()
        text = data.decode('utf-8', errors='replace').strip()

        try:
            seq, command, tracking = parse(text)
        except Exception:
            all_stats.parse_errors += 1
            print(f'  [PARSE ERROR] {text[:80]}')
            continue

        gap = now - last_recv if last_recv is not None else 0.0
        last_recv = now
        category = _category(command)
        stats = _stats_for(category, idle_stats, active_stats, control_stats)

        all_stats.total += 1
        stats.total += 1
        _record_gap(all_stats, gap)
        _record_gap(stats, gap)

        # Sequence number jump analysis
        seq_delta = None
        if seq is not None and last_seq is not None:
            seq_delta = seq - last_seq
            if seq_delta > 1:
                all_stats.seq_jumps += seq_delta - 1
                stats.seq_jumps += seq_delta - 1
                marker = f'  *** SEQ JUMP +{seq_delta} (dropped {seq_delta-1} on phone)'
            elif seq_delta < 0:
                marker = f'  *** SEQ REWIND {seq_delta}'
            elif gap > 0.050 and seq_delta == 1:
                all_stats.net_gaps += 1
                stats.net_gaps += 1
                marker = f'  *** NET GAP {gap*1000:.0f}ms (seq contiguous)'
            else:
                marker = ''
        else:
            marker = ''

        if seq is not None:
            last_seq = seq

        # Burst detection
        _record_burst(all_stats, gap, burst_window)
        _record_burst(stats, gap, burst_window)

        # Tracking state
        if tracking:
            all_stats.tracking_counts[tracking] += 1
            stats.tracking_counts[tracking] += 1
        all_stats.command_counts[command] += 1
        stats.command_counts[command] += 1

        # Per-packet log
        seq_str = f'seq={seq:6d}' if seq is not None else 'seq=?     '
        gap_str = f'{gap*1000:6.1f}ms' if gap > 0 else '   ---   '
        trk_str = f'[{tracking}]' if tracking else ''
        print(f'  {seq_str}  gap={gap_str}  {category:<7} {command:<14} {trk_str}{marker}')

        # Periodic summary
        if now - stats_t >= STATS_INTERVAL:
            _print_stats(all_stats, idle_stats, active_stats, control_stats)
            stats_t = now

    print('\n--- Final summary ---')
    if all_stats.total > 0:
        _print_stats(all_stats, idle_stats, active_stats, control_stats)
    sock.close()


def _category(command):
    if command == '<Idle>':
        return 'idle'
    if command in ['<Start>', '<Track>', '<End>']:
        return 'active'
    return 'control'


def _stats_for(category, idle_stats, active_stats, control_stats):
    if category == 'idle':
        return idle_stats
    if category == 'active':
        return active_stats
    return control_stats


def _record_gap(stats, gap):
    if gap <= 0:
        return
    stats.gap_counts[gap_bucket(gap)] += 1
    if gap > stats.max_gap:
        stats.max_gap = gap


def _record_burst(stats, gap, burst_window):
    if gap <= 0:
        return
    if gap < burst_window:
        stats.burst_size += 1
    else:
        if stats.burst_size > 1:
            stats.burst_count += 1
            if stats.burst_size > stats.max_burst:
                stats.max_burst = stats.burst_size
        stats.burst_size = 1


def _print_stats(all_stats, idle_stats, active_stats, control_stats):
    print('\n' + '='*60)
    _print_one_stats('ALL PACKETS', all_stats)
    _print_one_stats('IDLE ONLY', idle_stats)
    _print_one_stats('ACTIVE TELEOP ONLY', active_stats)
    if control_stats.total:
        _print_one_stats('CONTROL ONLY', control_stats)
    print('='*60 + '\n')


def _print_one_stats(title, stats):
    print(f'  {title}: {stats.total} total | {stats.parse_errors} parse errors')
    print(f'    SEQ JUMPS (phone-side drops): {stats.seq_jumps}')
    print(f'    NET GAPS  (network delay >50ms, seq contiguous): {stats.net_gaps}')
    print(f'    MAX GAP: {stats.max_gap*1000:.1f}ms')
    print(f'    BURSTS: {stats.burst_count} bursts | max burst size: {stats.max_burst}')
    print('    Gap histogram:')
    for bucket in ['<20ms', '20-50ms', '50-100ms', '100-300ms', '300ms-1s', '>1s']:
        n = stats.gap_counts.get(bucket, 0)
        bar = '#' * min(40, n // max(1, stats.total // 40)) if stats.total else ''
        print(f'      {bucket:12s} {n:5d}  {bar}')
    print('    Tracking states:')
    for k, v in sorted(stats.tracking_counts.items(), key=lambda x: -x[1]):
        print(f'      {k:30s} {v}')
    print('    Commands:')
    for k, v in sorted(stats.command_counts.items(), key=lambda x: -x[1]):
        print(f'      {k:15s} {v}')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
UDP packet diagnostic listener — run this instead of the robot to diagnose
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


PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 6789
STATS_INTERVAL = 5.0

seq_re = re.compile(r'<seq:(\d+)>')


def parse(data: str):
    m = seq_re.match(data)
    seq = int(m.group(1)) if m else None
    rest = data[m.end():].strip() if m else data.strip()
    parts = rest.split()
    command = parts[0] if parts else '<unknown>'
    tracking = None
    if '[' in data:
        t0 = data.find('[')
        t1 = data.find(']', t0)
        if t1 > t0:
            tracking = data[t0+1:t1]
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

    total = 0
    parse_errors = 0
    seq_jumps = 0          # packets where seq jumped by >1 (phone dropped before sending)
    net_gaps = 0           # gaps >50ms but seq is contiguous (network delay)
    gaps = []
    gap_counts = defaultdict(int)
    tracking_counts = defaultdict(int)
    command_counts = defaultdict(int)
    burst_window = 0.010
    burst_size = 1
    burst_count = 0
    max_burst = 0
    max_gap = 0.0

    while True:
        try:
            data, addr = sock.recvfrom(4096)
        except socket.timeout:
            now = time.time()
            if now - stats_t >= STATS_INTERVAL and total > 0:
                _print_stats(total, parse_errors, seq_jumps, net_gaps,
                             gap_counts, tracking_counts, command_counts,
                             burst_count, max_burst, max_gap)
                stats_t = now
            continue
        except KeyboardInterrupt:
            break

        now = time.time()
        text = data.decode('utf-8', errors='replace').strip()

        try:
            seq, command, tracking = parse(text)
        except Exception:
            parse_errors += 1
            print(f'  [PARSE ERROR] {text[:80]}')
            continue

        gap = now - last_recv if last_recv is not None else 0.0
        last_recv = now
        total += 1

        # Gap classification
        if gap > 0:
            gaps.append(gap)
            gap_counts[gap_bucket(gap)] += 1
            if gap > max_gap:
                max_gap = gap

        # Sequence number jump analysis
        seq_delta = None
        if seq is not None and last_seq is not None:
            seq_delta = seq - last_seq
            if seq_delta > 1:
                seq_jumps += seq_delta - 1
                marker = f'  *** SEQ JUMP +{seq_delta} (dropped {seq_delta-1} on phone)'
            elif seq_delta < 0:
                marker = f'  *** SEQ REWIND {seq_delta}'
            elif gap > 0.050 and seq_delta == 1:
                net_gaps += 1
                marker = f'  *** NET GAP {gap*1000:.0f}ms (seq contiguous)'
            else:
                marker = ''
        else:
            marker = ''

        if seq is not None:
            last_seq = seq

        # Burst detection
        if gap > 0 and last_recv is not None:
            if gap < burst_window:
                burst_size += 1
            else:
                if burst_size > 1:
                    burst_count += 1
                    if burst_size > max_burst:
                        max_burst = burst_size
                burst_size = 1

        # Tracking state
        if tracking:
            tracking_counts[tracking] += 1
        command_counts[command] += 1

        # Per-packet log
        seq_str = f'seq={seq:6d}' if seq is not None else 'seq=?     '
        gap_str = f'{gap*1000:6.1f}ms' if gap > 0 else '   ---   '
        trk_str = f'[{tracking}]' if tracking else ''
        print(f'  {seq_str}  gap={gap_str}  {command:<12} {trk_str}{marker}')

        # Periodic summary
        if now - stats_t >= STATS_INTERVAL:
            _print_stats(total, parse_errors, seq_jumps, net_gaps,
                         gap_counts, tracking_counts, command_counts,
                         burst_count, max_burst, max_gap)
            stats_t = now

    print('\n--- Final summary ---')
    if total > 0:
        _print_stats(total, parse_errors, seq_jumps, net_gaps,
                     gap_counts, tracking_counts, command_counts,
                     burst_count, max_burst, max_gap)
    sock.close()


def _print_stats(total, parse_errors, seq_jumps, net_gaps,
                 gap_counts, tracking_counts, command_counts,
                 burst_count, max_burst, max_gap):
    print('\n' + '='*60)
    print(f'  PACKETS: {total} total | {parse_errors} parse errors')
    print(f'  SEQ JUMPS (phone-side drops): {seq_jumps}')
    print(f'  NET GAPS  (network delay >50ms, seq contiguous): {net_gaps}')
    print(f'  MAX GAP: {max_gap*1000:.1f}ms')
    print(f'  BURSTS: {burst_count} bursts | max burst size: {max_burst}')
    print('  Gap histogram:')
    for bucket in ['<20ms', '20-50ms', '50-100ms', '100-300ms', '300ms-1s', '>1s']:
        n = gap_counts.get(bucket, 0)
        bar = '#' * min(40, n // max(1, total // 40))
        print(f'    {bucket:12s} {n:5d}  {bar}')
    print('  Tracking states:')
    for k, v in sorted(tracking_counts.items(), key=lambda x: -x[1]):
        print(f'    {k:30s} {v}')
    print('  Commands:')
    for k, v in sorted(command_counts.items(), key=lambda x: -x[1]):
        print(f'    {k:15s} {v}')
    print('='*60 + '\n')


if __name__ == '__main__':
    main()

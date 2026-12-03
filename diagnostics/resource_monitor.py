#!/usr/bin/env python3
"""Low-overhead host resource recorder for diagnosing simulation freezes."""

import argparse
import csv
import glob
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime

FIELDS = [
    'timestamp', 'epoch', 'cpu_util_pct', 'load1', 'load5', 'load15',
    'cpu_temp_c', 'mem_total_mib', 'mem_used_mib', 'mem_available_mib',
    'swap_total_mib', 'swap_used_mib', 'swap_in_kib_s', 'swap_out_kib_s',
    'cpu_psi_some_avg10', 'mem_psi_some_avg10', 'mem_psi_full_avg10',
    'io_psi_some_avg10', 'io_psi_full_avg10', 'root_free_mib',
    'root_used_pct', 'disk_read_mib_s', 'disk_write_mib_s',
    'disk_read_await_ms', 'disk_write_await_ms', 'disk_io_util_pct',
    'disk_io_in_progress', 'gpu_util_pct', 'gpu_mem_used_mib',
    'gpu_mem_total_mib', 'gpu_temp_c', 'gpu_power_w', 'gpu_clock_sm_mhz',
    'gpu_pcie_gen', 'gpu_pcie_width', 'gpu_status', 'gpu_processes',
    'top_memory_processes', 'top_cpu_processes', 'blocked_or_zombie_processes',
]


def read_text(path):
    with open(path, encoding='utf-8') as stream:
        return stream.read()


def read_mapping(path):
    result = {}
    for line in read_text(path).splitlines():
        key, value = line.split(':', 1) if ':' in line else line.split(None, 1)
        result[key] = int(value.strip().split()[0])
    return result


def psi(path, category):
    for line in read_text(path).splitlines():
        if line.startswith(category + ' '):
            return dict(item.split('=', 1) for item in line.split()[1:])
    return {}


def cpu_temperature():
    temperatures = []
    for name_path in glob.glob('/sys/class/hwmon/hwmon*/name'):
        try:
            if read_text(name_path).strip() not in ('coretemp', 'k10temp', 'zenpower'):
                continue
            for input_path in glob.glob(str(Path(name_path).parent / 'temp*_input')):
                temperatures.append(int(read_text(input_path).strip()) / 1000.0)
        except (OSError, ValueError):
            continue
    return max(temperatures) if temperatures else ''


def cpu_counters():
    fields = read_text('/proc/stat').splitlines()[0].split()[1:]
    values = [int(value) for value in fields]
    idle = values[3] + values[4]
    return sum(values), idle


def disk_counters():
    totals = {
        'reads': 0, 'read_sectors': 0, 'read_ms': 0,
        'writes': 0, 'write_sectors': 0, 'write_ms': 0,
        'in_progress': 0, 'io_ms': 0,
    }
    for line in read_text('/proc/diskstats').splitlines():
        fields = line.split()
        name = fields[2]
        if not re.match(r'^(nvme\d+n\d+|sd[a-z]+|vd[a-z]+|xvd[a-z]+|mmcblk\d+)$', name):
            continue
        totals['reads'] += int(fields[3])
        totals['read_sectors'] += int(fields[5])
        totals['read_ms'] += int(fields[6])
        totals['writes'] += int(fields[7])
        totals['write_sectors'] += int(fields[9])
        totals['write_ms'] += int(fields[10])
        totals['in_progress'] += int(fields[11])
        totals['io_ms'] += int(fields[12])
    return totals


def rate(current, previous, key, elapsed, scale=1.0):
    if previous is None or elapsed <= 0:
        return ''
    return round(max(0, current[key] - previous[key]) * scale / elapsed, 3)


def gpu_sample():
    query = (
        'utilization.gpu,memory.used,memory.total,temperature.gpu,power.draw,'
        'clocks.sm,pcie.link.gen.current,pcie.link.width.current'
    )
    result = subprocess.run(
        ['nvidia-smi', f'--query-gpu={query}', '--format=csv,noheader,nounits'],
        capture_output=True, text=True, timeout=1.5, check=False)
    if result.returncode != 0:
        raise RuntimeError(result.stderr.strip() or f'nvidia-smi exit {result.returncode}')
    values = [value.strip() for value in result.stdout.strip().split(',')]
    if len(values) != 8:
        raise RuntimeError('unexpected nvidia-smi response')
    process_result = subprocess.run(
        ['nvidia-smi', '--query-compute-apps=pid,used_memory',
         '--format=csv,noheader,nounits'],
        capture_output=True, text=True, timeout=1.5, check=False)
    processes = ''
    if process_result.returncode == 0 and process_result.stdout.strip():
        processes = '; '.join(
            'pid=' + line.split(',')[0].strip() + ',gpu_mib=' + line.split(',')[1].strip()
            for line in process_result.stdout.strip().splitlines()
            if len(line.split(',')) == 2)
    return values, processes


def process_sample():
    result = subprocess.run(
        ['ps', '-eo', 'pid=,ppid=,stat=,rss=,%cpu=,comm='],
        capture_output=True, text=True, timeout=1.5, check=True)
    processes = []
    for line in result.stdout.splitlines():
        fields = line.split(None, 5)
        if len(fields) != 6:
            continue
        try:
            processes.append({
                'pid': fields[0], 'state': fields[2], 'rss': int(fields[3]),
                'cpu': float(fields[4]), 'comm': fields[5],
            })
        except ValueError:
            continue

    def describe(items):
        return '; '.join(
            f"pid={item['pid']},comm={item['comm']},state={item['state']},"
            f"rss_mib={item['rss'] / 1024:.1f},cpu_pct={item['cpu']:.1f}"
            for item in items)

    by_memory = sorted(processes, key=lambda item: item['rss'], reverse=True)[:5]
    by_cpu = sorted(processes, key=lambda item: item['cpu'], reverse=True)[:5]
    blocked = [item for item in processes if item['state'].startswith(('D', 'Z'))][:8]
    return describe(by_memory), describe(by_cpu), describe(blocked)


class RotatingCsv:
    def __init__(self, path, max_bytes, keep):
        self.path = path
        self.max_bytes = max_bytes
        self.keep = keep
        self.stream = None
        self.writer = None
        self._open()

    def _open(self):
        if self.path.exists() and self.path.stat().st_size >= self.max_bytes:
            self._rotate()
        new_file = not self.path.exists() or self.path.stat().st_size == 0
        self.stream = self.path.open('a', newline='', encoding='utf-8')
        self.writer = csv.DictWriter(self.stream, fieldnames=FIELDS)
        if new_file:
            self.writer.writeheader()
            self.stream.flush()
            os.fsync(self.stream.fileno())

    def _rotate(self):
        for index in range(self.keep - 1, 0, -1):
            source = self.path.with_name(self.path.name + f'.{index}')
            if source.exists():
                os.replace(source, source.with_name(source.name.rsplit('.', 1)[0] + f'.{index + 1}'))
        if self.path.exists():
            os.replace(self.path, self.path.with_name(self.path.name + '.1'))

    def write(self, row):
        if self.stream.tell() >= self.max_bytes:
            self.stream.close()
            self._rotate()
            self._open()
        self.writer.writerow(row)
        self.stream.flush()
        os.fsync(self.stream.fileno())

    def close(self):
        if self.stream is not None:
            self.stream.close()


def collect(previous_cpu, previous_disk, previous_vmstat, previous_time):
    now = time.time()
    elapsed = now - previous_time if previous_time else 0
    mem = read_mapping('/proc/meminfo')
    vmstat = read_mapping('/proc/vmstat')
    disk = disk_counters()
    cpu = cpu_counters()
    cpu_psi = psi('/proc/pressure/cpu', 'some')
    mem_psi = psi('/proc/pressure/memory', 'some')
    mem_full_psi = psi('/proc/pressure/memory', 'full')
    io_psi = psi('/proc/pressure/io', 'some')
    io_full_psi = psi('/proc/pressure/io', 'full')
    load1, load5, load15 = os.getloadavg()
    root = shutil.disk_usage('/')
    row = {field: '' for field in FIELDS}
    row.update({
        'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds'),
        'epoch': f'{now:.3f}',
        'load1': f'{load1:.2f}', 'load5': f'{load5:.2f}', 'load15': f'{load15:.2f}',
        'cpu_temp_c': cpu_temperature(),
        'mem_total_mib': round(mem['MemTotal'] / 1024),
        'mem_used_mib': round((mem['MemTotal'] - mem['MemAvailable']) / 1024),
        'mem_available_mib': round(mem['MemAvailable'] / 1024),
        'swap_total_mib': round(mem['SwapTotal'] / 1024),
        'swap_used_mib': round((mem['SwapTotal'] - mem['SwapFree']) / 1024),
        'swap_in_kib_s': rate(vmstat, previous_vmstat, 'pswpin', elapsed,
                              os.sysconf('SC_PAGE_SIZE') / 1024),
        'swap_out_kib_s': rate(vmstat, previous_vmstat, 'pswpout', elapsed,
                               os.sysconf('SC_PAGE_SIZE') / 1024),
        'cpu_psi_some_avg10': cpu_psi.get('avg10', ''),
        'mem_psi_some_avg10': mem_psi.get('avg10', ''),
        'mem_psi_full_avg10': mem_full_psi.get('avg10', ''),
        'io_psi_some_avg10': io_psi.get('avg10', ''),
        'io_psi_full_avg10': io_full_psi.get('avg10', ''),
        'root_free_mib': round(root.free / 1024 / 1024),
        'root_used_pct': f'{root.used / (root.used + root.free) * 100:.2f}',
        'disk_read_mib_s': rate(disk, previous_disk, 'read_sectors', elapsed, 512 / 1024 / 1024),
        'disk_write_mib_s': rate(disk, previous_disk, 'write_sectors', elapsed, 512 / 1024 / 1024),
        'disk_io_in_progress': disk['in_progress'],
    })
    if previous_cpu is not None:
        total_delta = cpu[0] - previous_cpu[0]
        idle_delta = cpu[1] - previous_cpu[1]
        if total_delta > 0:
            row['cpu_util_pct'] = f'{max(0, total_delta - idle_delta) / total_delta * 100:.2f}'
    if previous_disk is not None and elapsed > 0:
        read_count = disk['reads'] - previous_disk['reads']
        write_count = disk['writes'] - previous_disk['writes']
        if read_count > 0:
            row['disk_read_await_ms'] = f"{(disk['read_ms'] - previous_disk['read_ms']) / read_count:.3f}"
        if write_count > 0:
            row['disk_write_await_ms'] = f"{(disk['write_ms'] - previous_disk['write_ms']) / write_count:.3f}"
        row['disk_io_util_pct'] = f"{max(0, disk['io_ms'] - previous_disk['io_ms']) / elapsed / 10:.2f}"
    try:
        gpu, gpu_processes = gpu_sample()
        for field, value in zip(FIELDS[27:35], gpu):
            row[field] = value
        row['gpu_status'] = 'ok'
        row['gpu_processes'] = gpu_processes
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        row['gpu_status'] = str(error).replace('\n', ' ')[:500]
    try:
        top_memory, top_cpu, blocked = process_sample()
        row['top_memory_processes'] = top_memory
        row['top_cpu_processes'] = top_cpu
        row['blocked_or_zombie_processes'] = blocked
    except (OSError, subprocess.SubprocessError) as error:
        row['blocked_or_zombie_processes'] = f'process sample error: {error}'
    return row, cpu, disk, vmstat, now


def numeric(row, field):
    try:
        return float(row[field])
    except (KeyError, TypeError, ValueError):
        return None


def analyze(path):
    with open(path, newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        print('No samples.')
        return
    print(f'Samples: {len(rows)}')
    print(f"Range: {rows[0]['timestamp']} -> {rows[-1]['timestamp']}")
    for field, mode, label in [
        ('cpu_util_pct', 'max', 'Maximum CPU utilization (%)'),
        ('load1', 'max', 'Maximum 1-minute load'),
        ('cpu_temp_c', 'max', 'Maximum CPU temperature (C)'),
        ('mem_used_mib', 'max', 'Maximum RAM used (MiB)'),
        ('mem_available_mib', 'min', 'Minimum RAM available (MiB)'),
        ('swap_used_mib', 'max', 'Maximum swap used (MiB)'),
        ('mem_psi_some_avg10', 'max', 'Maximum memory pressure (%)'),
        ('io_psi_some_avg10', 'max', 'Maximum I/O pressure (%)'),
        ('root_free_mib', 'min', 'Minimum root filesystem free (MiB)'),
        ('gpu_util_pct', 'max', 'Maximum GPU utilization (%)'),
        ('gpu_mem_used_mib', 'max', 'Maximum GPU memory used (MiB)'),
        ('gpu_temp_c', 'max', 'Maximum GPU temperature (C)'),
        ('gpu_power_w', 'max', 'Maximum GPU power (W)'),
    ]:
        values = [value for row in rows if (value := numeric(row, field)) is not None]
        if values:
            result = max(values) if mode == 'max' else min(values)
            print(f'{label}: {result:.2f}')
    failures = [row for row in rows if row['gpu_status'] not in ('', 'ok')]
    print(f'GPU query failures: {len(failures)}')
    print('\nLast five samples (time, RAM available MiB, swap MiB, CPU C, GPU C, GPU MiB, GPU status):')
    for row in rows[-5:]:
        print(', '.join([
            row['timestamp'], row['mem_available_mib'], row['swap_used_mib'],
            row['cpu_temp_c'], row['gpu_temp_c'], row['gpu_mem_used_mib'], row['gpu_status'],
        ]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interval', type=float, default=2.0, help='sample interval in seconds')
    parser.add_argument('--output-dir', type=Path,
                        default=Path(__file__).resolve().parent / 'logs')
    parser.add_argument('--max-log-mib', type=int, default=32)
    parser.add_argument('--keep', type=int, default=3, help='rotated files to retain')
    parser.add_argument('--once', action='store_true', help='write one sample and exit')
    parser.add_argument('--analyze', type=Path, help='summarize a resource CSV and exit')
    args = parser.parse_args()
    if args.analyze:
        analyze(args.analyze)
        return
    if args.interval < 1.0:
        parser.error('--interval must be at least 1 second')
    if args.max_log_mib < 1 or args.keep < 1:
        parser.error('--max-log-mib and --keep must be positive')

    args.output_dir.mkdir(parents=True, exist_ok=True)
    log = RotatingCsv(args.output_dir / 'resources.csv', args.max_log_mib * 1024 * 1024, args.keep)
    pid_path = args.output_dir / 'resource_monitor.pid'
    pid_path.write_text(str(os.getpid()), encoding='ascii')
    running = True

    def stop(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    previous = (None, None, None, None)
    try:
        while running:
            try:
                row, *previous = collect(*previous)
                log.write(row)
            except Exception as error:
                print(f'{datetime.now().astimezone().isoformat()}: {error}', file=sys.stderr, flush=True)
            if args.once:
                break
            time.sleep(args.interval)
    finally:
        log.close()
        try:
            if pid_path.read_text(encoding='ascii') == str(os.getpid()):
                pid_path.unlink()
        except FileNotFoundError:
            pass


if __name__ == '__main__':
    main()

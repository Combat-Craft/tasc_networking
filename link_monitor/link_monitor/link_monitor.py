#!/usr/bin/env python3
"""
Bad-connection early warning for the base station <-> rover link.

Watches up to three independent signals and reports the worst of them:

  1. Wi-Fi signal strength of a local interface (dBm), plus its trend, so we
     can warn *before* the link drops ("signal falling, CRITICAL in ~8 s").
  2. ICMP ping to the other end (RTT, jitter, packet loss, time since last
     reply). Works even when the radio is an external bridge (no local RSSI).
  3. Optional: age/rate of a ROS 2 topic (e.g. /rover/gui/heartbeat), which is
     what actually matters for teleop. Also publishes the status as JSON on
     /comms/link_status so the GUI can show it later.

Levels: OK < WEAK < CRITICAL < LOST.

Only the Python standard library is needed; rclpy is imported only with --ros.

Examples:
  link_monitor --host 192.168.1.50
  link_monitor --host 192.168.1.50 --iface wlp2s0 --ros --log run1.csv
  python3 link_monitor.py --host 10.0.0.2 --no-wifi
"""

import argparse
import collections
import csv
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time

LEVELS = ['OK', 'WEAK', 'CRITICAL', 'LOST']
OK, WEAK, CRITICAL, LOST = range(4)

COLORS = {
    OK: '\033[32m',        # green
    WEAK: '\033[33m',      # yellow
    CRITICAL: '\033[31m',  # red
    LOST: '\033[41;97m',   # white on red
}
RESET = '\033[0m'


# --------------------------------------------------------------------------- #
# Wi-Fi signal
# --------------------------------------------------------------------------- #
class WifiProbe:
    """Read signal strength of a wireless interface (no root needed)."""

    def __init__(self, iface=None, history_s=10.0):
        self.iface = iface or self.detect_iface()
        self.history = collections.deque()
        self.history_s = history_s
        self.has_iw = shutil.which('iw') is not None
        self.has_nmcli = shutil.which('nmcli') is not None

    @staticmethod
    def detect_iface():
        try:
            for name in sorted(os.listdir('/sys/class/net')):
                if os.path.isdir(f'/sys/class/net/{name}/wireless'):
                    return name
        except OSError:
            pass
        return None

    def _read_proc(self):
        """/proc/net/wireless: 'wlan0: 0000   58.  -52.  -256 ...'."""
        try:
            with open('/proc/net/wireless') as f:
                lines = f.readlines()[2:]
        except OSError:
            return None
        for line in lines:
            name, _, rest = line.partition(':')
            if name.strip() != self.iface:
                continue
            parts = rest.split()
            try:
                level = float(parts[2].rstrip('.'))
            except (IndexError, ValueError):
                return None
            if level > 0:          # some drivers report unsigned 8-bit
                level -= 256
            return level if level < 0 else None
        return None

    def _read_iw(self):
        try:
            txt = subprocess.run(
                ['iw', 'dev', self.iface, 'link'],
                capture_output=True, text=True, timeout=1.0).stdout
        except (OSError, subprocess.TimeoutExpired):
            return {}
        if 'Not connected' in txt:
            return {'connected': False}
        out = {'connected': True}
        m = re.search(r'signal:\s*(-?\d+)', txt)
        if m:
            out['signal_dbm'] = float(m.group(1))
        m = re.search(r'tx bitrate:\s*([\d.]+)', txt)
        if m:
            out['bitrate_mbps'] = float(m.group(1))
        m = re.search(r'SSID:\s*(.+)', txt)
        if m:
            out['ssid'] = m.group(1).strip()
        return out

    def _read_nmcli(self):
        try:
            txt = subprocess.run(
                ['nmcli', '-t', '-f', 'IN-USE,SIGNAL,SSID', 'dev', 'wifi',
                 'list', 'ifname', self.iface, '--rescan', 'no'],
                capture_output=True, text=True, timeout=2.0).stdout
        except (OSError, subprocess.TimeoutExpired):
            return {}
        for line in txt.splitlines():
            if line.startswith('*:'):
                _, pct, ssid = (line.split(':', 2) + ['', ''])[:3]
                try:
                    # rough NetworkManager percent -> dBm mapping
                    return {'connected': True, 'ssid': ssid,
                            'signal_dbm': float(pct) / 2.0 - 100.0}
                except ValueError:
                    return {}
        return {'connected': False}

    def read(self):
        if not self.iface:
            return {'available': False}
        data = {'available': True, 'iface': self.iface}
        if self.has_iw:
            data.update(self._read_iw())
        if 'signal_dbm' not in data:
            level = self._read_proc()
            if level is not None:
                data['signal_dbm'] = level
                data.setdefault('connected', True)
        if 'signal_dbm' not in data and self.has_nmcli:
            data.update(self._read_nmcli())

        now = time.monotonic()
        if 'signal_dbm' in data:
            self.history.append((now, data['signal_dbm']))
        while self.history and now - self.history[0][0] > self.history_s:
            self.history.popleft()
        data['slope_dbm_s'] = self.slope()
        return data

    def slope(self):
        """Least-squares slope of signal over the history window (dB/s)."""
        if len(self.history) < 4:
            return None
        t0 = self.history[0][0]
        xs = [t - t0 for t, _ in self.history]
        ys = [v for _, v in self.history]
        n = len(xs)
        mx, my = sum(xs) / n, sum(ys) / n
        den = sum((x - mx) ** 2 for x in xs)
        if den < 1e-6:
            return None
        return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / den


# --------------------------------------------------------------------------- #
# Ping
# --------------------------------------------------------------------------- #
class PingProbe:
    """Run one long-lived `ping -O` and keep a sliding window of results."""

    REPLY = re.compile(r'icmp_seq=(\d+).*?time=([\d.]+)\s*ms')
    NO_ANSWER = re.compile(r'no answer yet for icmp_seq=(\d+)')
    UNREACH = re.compile(r'icmp_seq=(\d+).*(Unreachable|Exceeded)', re.I)

    def __init__(self, host, interval=0.2, window_s=5.0):
        self.host = host
        self.interval = interval
        self.window_s = window_s
        self.events = collections.deque()      # (t, rtt_ms or None)
        self.last_reply = None
        self.started = time.monotonic()
        self.error = None
        self.lock = threading.Lock()
        self.proc = None
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        cmd = ['ping', '-n', '-O', '-W', '1', '-i', str(self.interval), self.host]
        while self.running:
            try:
                self.proc = subprocess.Popen(
                    cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, bufsize=1, env={**os.environ, 'LC_ALL': 'C'})
            except OSError as exc:
                self.error = str(exc)
                time.sleep(1.0)
                continue
            for line in self.proc.stdout:
                self._parse(line)
                if not self.running:
                    break
            # ping exits on e.g. "Network is unreachable": count it and retry
            if self.running:
                with self.lock:
                    self.events.append((time.monotonic(), None))
                time.sleep(0.5)

    def _parse(self, line):
        now = time.monotonic()
        m = self.REPLY.search(line)
        with self.lock:
            if m:
                self.events.append((now, float(m.group(2))))
                self.last_reply = now
                self.error = None
            elif self.NO_ANSWER.search(line) or self.UNREACH.search(line):
                self.events.append((now, None))
            elif 'unreachable' in line.lower() or 'unknown host' in line.lower() \
                    or 'failure' in line.lower():
                self.error = line.strip()
                self.events.append((now, None))

    def stop(self):
        self.running = False
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()

    def read(self):
        now = time.monotonic()
        with self.lock:
            while self.events and now - self.events[0][0] > self.window_s:
                self.events.popleft()
            samples = list(self.events)
            last = self.last_reply
        rtts = [r for _, r in samples if r is not None]
        sent = len(samples)
        data = {
            'host': self.host,
            'sent': sent,
            'loss_pct': (100.0 * (sent - len(rtts)) / sent) if sent else None,
            'rtt_ms': (sum(rtts) / len(rtts)) if rtts else None,
            'rtt_max_ms': max(rtts) if rtts else None,
            'jitter_ms': None,
            'since_reply_s': (now - last) if last else (now - self.started),
            'ever_replied': last is not None,
            'error': self.error,
        }
        if len(rtts) >= 2:
            diffs = [abs(a - b) for a, b in zip(rtts, rtts[1:])]
            data['jitter_ms'] = sum(diffs) / len(diffs)
        return data


# --------------------------------------------------------------------------- #
# ROS 2 topic heartbeat (optional)
# --------------------------------------------------------------------------- #
class RosProbe:
    """Measure age/rate of a topic and publish our status for the GUI."""

    def __init__(self, topic, type_name, status_topic, window_s=5.0):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from rosidl_runtime_py.utilities import get_message
        from std_msgs.msg import String

        self.rclpy = rclpy
        self.String = String
        # we handle Ctrl-C ourselves so the main loop can clean up
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('link_monitor')
        self.executor = SingleThreadedExecutor()
        self.topic = topic
        self.window_s = window_s
        self.stamps = collections.deque()
        self.lock = threading.Lock()
        self.started = time.monotonic()
        msg_type = get_message(type_name)
        # sensor-data QoS (best effort) matches both reliable and best-effort
        # publishers, and never queues stale samples for us.
        self.node.create_subscription(msg_type, topic, self._cb, qos_profile_sensor_data)
        self.pub = self.node.create_publisher(String, status_topic, 10)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:  # noqa: BLE001 - shutdown races are fine here
            pass

    def _cb(self, _msg):
        with self.lock:
            self.stamps.append(time.monotonic())

    def read(self):
        now = time.monotonic()
        with self.lock:
            while self.stamps and now - self.stamps[0] > self.window_s:
                self.stamps.popleft()
            n = len(self.stamps)
            last = self.stamps[-1] if n else None
        return {
            'topic': self.topic,
            'rate_hz': n / self.window_s,
            'age_s': (now - last) if last else (now - self.started),
            'ever_received': last is not None,
        }

    def publish(self, status):
        msg = self.String()
        msg.data = json.dumps(status)
        self.pub.publish(msg)

    def stop(self):
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.thread.join(timeout=1.0)
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass


# --------------------------------------------------------------------------- #
# Evaluation
# --------------------------------------------------------------------------- #
def grade(value, weak, critical, higher_is_worse=True):
    if value is None:
        return OK
    if not higher_is_worse:
        value, weak, critical = -value, -weak, -critical
    if value >= critical:
        return CRITICAL
    if value >= weak:
        return WEAK
    return OK


def evaluate(args, wifi, ping, ros):
    """Return (level, [reasons])."""
    findings = []

    if wifi and wifi.get('available'):
        if wifi.get('connected') is False:
            findings.append((LOST, f"wifi {wifi['iface']} not associated"))
        elif 'signal_dbm' in wifi:
            sig = wifi['signal_dbm']
            lvl = grade(sig, args.rssi_weak, args.rssi_critical, higher_is_worse=False)
            if lvl > OK:
                findings.append((lvl, f'signal {sig:.0f} dBm'))
            slope = wifi.get('slope_dbm_s')
            if slope is not None and slope < -args.rssi_slope_warn and sig > args.rssi_critical:
                eta = (sig - args.rssi_critical) / -slope
                if eta < args.eta_warn_s:
                    findings.append(
                        (WEAK, f'signal falling {slope:.1f} dB/s, CRITICAL in ~{eta:.0f}s'))

    if ping:
        since = ping['since_reply_s']
        if since >= args.lost_s:
            what = 'no ping reply ever' if not ping['ever_replied'] else 'no ping reply'
            findings.append((LOST, f'{what} for {since:.1f}s'))
        else:
            if since >= args.gap_critical_s:
                findings.append((CRITICAL, f'ping gap {since:.1f}s'))
            lvl = grade(ping['loss_pct'], args.loss_weak, args.loss_critical)
            if lvl > OK and ping['sent'] >= 5:
                findings.append((lvl, f"loss {ping['loss_pct']:.0f}%"))
            lvl = grade(ping['rtt_ms'], args.rtt_weak, args.rtt_critical)
            if lvl > OK:
                findings.append((lvl, f"rtt {ping['rtt_ms']:.0f} ms"))
        if ping.get('error'):
            findings.append((CRITICAL if since < args.lost_s else LOST, ping['error']))

    if ros:
        age = ros['age_s']
        if age >= args.lost_s:
            findings.append((LOST, f"{ros['topic']} silent {age:.1f}s"))
        else:
            lvl = grade(age, args.topic_age_weak, args.topic_age_critical)
            if lvl > OK:
                findings.append((lvl, f"{ros['topic']} age {age:.2f}s"))

    if not findings:
        return OK, []
    level = max(lvl for lvl, _ in findings)
    findings.sort(key=lambda f: -f[0])
    return level, [text for _, text in findings]


def fmt(v, spec, unit='', none='--'):
    return none if v is None else f'{v:{spec}}{unit}'


def status_line(level, reasons, wifi, ping, ros, color):
    parts = []
    if wifi and wifi.get('available'):
        parts.append(f"sig {fmt(wifi.get('signal_dbm'), '.0f', 'dBm')}")
        if wifi.get('slope_dbm_s') is not None:
            parts.append(f"{wifi['slope_dbm_s']:+.1f}dB/s")
        if wifi.get('bitrate_mbps') is not None:
            parts.append(f"{wifi['bitrate_mbps']:.0f}Mb/s")
    if ping:
        parts.append(f"rtt {fmt(ping['rtt_ms'], '.0f', 'ms')}")
        parts.append(f"jit {fmt(ping['jitter_ms'], '.0f', 'ms')}")
        parts.append(f"loss {fmt(ping['loss_pct'], '.0f', '%')}")
    if ros:
        parts.append(f"topic {ros['rate_hz']:.1f}Hz age {ros['age_s']:.2f}s")
    tag = f'{LEVELS[level]:<8}'
    if color:
        tag = f'{COLORS[level]}{tag}{RESET}'
    line = f"{time.strftime('%H:%M:%S')} {tag} " + ' | '.join(parts)
    if reasons:
        line += '  <- ' + '; '.join(reasons)
    return line


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #
def build_parser():
    p = argparse.ArgumentParser(
        description='Bad-connection early warning for the rover link.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument('--host', help='IP/hostname at the OTHER end of the link '
                   '(rover IP when run on the base station, and vice versa)')
    p.add_argument('--iface', help='wireless interface (auto-detected if omitted)')
    p.add_argument('--no-wifi', action='store_true', help='skip local Wi-Fi signal')
    p.add_argument('--ros', action='store_true',
                   help='also watch a ROS 2 topic and publish /comms/link_status')
    p.add_argument('--topic', default='/rover/gui/heartbeat',
                   help='topic to watch with --ros')
    p.add_argument('--topic-type', default='std_msgs/msg/String')
    p.add_argument('--status-topic', default='/comms/link_status')
    p.add_argument('--period', type=float, default=0.5, help='update period (s)')
    p.add_argument('--ping-interval', type=float, default=0.2)
    p.add_argument('--window', type=float, default=5.0,
                   help='sliding window for loss/rtt/rate (s)')
    p.add_argument('--log', help='append every sample to this CSV file')
    p.add_argument('--quiet', action='store_true', help='no terminal bell')
    p.add_argument('--changes-only', action='store_true',
                   help='print only when the level changes')

    t = p.add_argument_group('thresholds')
    t.add_argument('--rssi-weak', type=float, default=-67.0)
    t.add_argument('--rssi-critical', type=float, default=-75.0)
    t.add_argument('--rssi-slope-warn', type=float, default=0.5,
                   help='warn if signal falls faster than this (dB/s) ...')
    t.add_argument('--eta-warn-s', type=float, default=15.0,
                   help='... and would hit rssi-critical within this many seconds')
    t.add_argument('--loss-weak', type=float, default=5.0)
    t.add_argument('--loss-critical', type=float, default=20.0)
    t.add_argument('--rtt-weak', type=float, default=60.0)
    t.add_argument('--rtt-critical', type=float, default=150.0)
    t.add_argument('--gap-critical-s', type=float, default=0.5,
                   help='ping silence that is CRITICAL (diff_drive cmd_vel_timeout is 0.5s)')
    t.add_argument('--topic-age-weak', type=float, default=0.5)
    t.add_argument('--topic-age-critical', type=float, default=1.0)
    t.add_argument('--lost-s', type=float, default=3.0,
                   help='silence after which the link is considered LOST')
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    if not args.host and args.no_wifi and not args.ros:
        print('Nothing to monitor: give --host, a Wi-Fi interface, or --ros.')
        return 2

    wifi_probe = None if args.no_wifi else WifiProbe(args.iface)
    if wifi_probe and not wifi_probe.iface:
        print('note: no wireless interface found, skipping Wi-Fi signal '
              '(use --iface, or --no-wifi to silence)')
        wifi_probe = None
    ping_probe = PingProbe(args.host, args.ping_interval, args.window) if args.host else None
    ros_probe = None
    if args.ros:
        try:
            ros_probe = RosProbe(args.topic, args.topic_type, args.status_topic, args.window)
        except Exception as exc:  # noqa: BLE001
            print(f'ROS unavailable ({exc}); continuing without --ros')

    color = sys.stdout.isatty()
    log_file = writer = None
    if args.log:
        new = not os.path.exists(args.log)
        log_file = open(args.log, 'a', newline='')
        writer = csv.writer(log_file)
        if new:
            writer.writerow(['time', 'level', 'signal_dbm', 'slope_dbm_s', 'bitrate_mbps',
                             'rtt_ms', 'jitter_ms', 'loss_pct', 'since_reply_s',
                             'topic_rate_hz', 'topic_age_s', 'reasons'])

    print(f"link_monitor: wifi={wifi_probe.iface if wifi_probe else 'off'} "
          f"host={args.host or 'off'} ros={'on ' + args.topic if ros_probe else 'off'}  "
          '(Ctrl-C to stop)')
    if ping_probe:
        time.sleep(min(1.0, args.lost_s / 2))   # let the first replies arrive

    prev_level = None
    try:
        while True:
            wifi = wifi_probe.read() if wifi_probe else None
            ping = ping_probe.read() if ping_probe else None
            ros = ros_probe.read() if ros_probe else None
            level, reasons = evaluate(args, wifi, ping, ros)

            if level != prev_level:
                if prev_level is not None:
                    arrow = 'WORSE' if level > prev_level else 'better'
                    banner = f'*** link {LEVELS[prev_level]} -> {LEVELS[level]} ({arrow}) ***'
                    if color:
                        banner = f'{COLORS[level]}{banner}{RESET}'
                    print(banner)
                    if level > prev_level and level >= CRITICAL and not args.quiet:
                        print('\a', end='')
                print(status_line(level, reasons, wifi, ping, ros, color), flush=True)
            elif not args.changes_only:
                print(status_line(level, reasons, wifi, ping, ros, color), flush=True)
            prev_level = level

            status = {
                'stamp': time.time(),
                'level': LEVELS[level],
                'reasons': reasons,
                'wifi': wifi,
                'ping': ping,
                'topic': ros,
            }
            if ros_probe:
                ros_probe.publish(status)
            if writer:
                writer.writerow([
                    time.strftime('%Y-%m-%d %H:%M:%S'), LEVELS[level],
                    (wifi or {}).get('signal_dbm'), (wifi or {}).get('slope_dbm_s'),
                    (wifi or {}).get('bitrate_mbps'),
                    (ping or {}).get('rtt_ms'), (ping or {}).get('jitter_ms'),
                    (ping or {}).get('loss_pct'), (ping or {}).get('since_reply_s'),
                    (ros or {}).get('rate_hz'), (ros or {}).get('age_s'),
                    '; '.join(reasons)])
                log_file.flush()
            time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    finally:
        if ping_probe:
            ping_probe.stop()
        if ros_probe:
            ros_probe.stop()
        if log_file:
            log_file.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Detached two-axis servo demo; runs until stopped. Not calibrated arm tracking."""
import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'thermal_cam'))
import view


def pulse_for(u):
    # Follow horizontal position in the mirrored browser image.
    return 500.0 + 2000.0 * (31.0 - u) / 31.0


def usable(d, age):
    return (d is not None and age < .30 and d.get('source') == 'real'
            and d.get('state') in ('DISARMED', 'BENCH')
            and d.get('bench_joint') in (None, 'both')
            and d.get('stop_input_ok') is True
            and d.get('detection') in ('valid', 'clipped')
            and isinstance(d.get('u'), (int, float))
            and math.isfinite(d['u']) and 0 <= d['u'] <= 31
            and isinstance(d.get('v'), (int, float))
            and math.isfinite(d['v']) and 0 <= d['v'] <= 23)


def main():
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='Board serial port, e.g. COM5 or /dev/cu.usbmodem101')
    parser.add_argument('--board', choices=('s3', 'c6'), default='s3')
    parser.add_argument('--baud', type=int, help='Defaults: S3 UART 921600; C6 115200')
    args = parser.parse_args()
    stop = threading.Event()
    server = view.ThreadingHTTPServer(('127.0.0.1', 8640), view.Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    def keyboard():
        while not stop.is_set():
            try:
                if input().strip().lower() in ('stop', 'quit', 'exit'):
                    stop.set()
            except EOFError:
                return
    threading.Thread(target=keyboard, daemon=True).start()
    s = serial.Serial(None, args.baud or (921600 if args.board == 's3' else 115200), timeout=.02, write_timeout=.5)
    s.dtr = False
    s.rts = False
    s.port = args.port
    active = False
    try:
        s.open()
        s.write(b'stop\nedgefilter off\n')
        print('TIP DEMO: servo 2 horizontal + servo 1 vertical, 500–2500 us. Type stop or press Ctrl+C to end.', flush=True)
        print('EDGE FILTER OFF: edge-touching regions are valid cyan targets. Target loss disables PWM. Runs until stopped.', flush=True)
        started = time.monotonic()
        last_tick = started
        valid_since = None
        pulse = 1500.0
        vertical_pulse = 1500.0
        d = None
        diagnostic_at = 0
        edge_filter_off_confirmed = False
        fragment = bytearray()
        while not stop.is_set():
            raw = s.readline()
            if raw:
                fragment.extend(raw)
                if len(fragment) > 16384:
                    fragment.clear()
                elif raw.endswith(b'\n'):
                    line = fragment.decode('ascii', 'replace').strip()
                    fragment.clear()
                    if line.startswith('# edge filter OFF:'):
                        edge_filter_off_confirmed = True
                        with view.cond:
                            view.state['edge_filter_off_confirmed'] = True
                        print('Board confirmed: EDGE FILTER OFF.', flush=True)
                        if args.board == 's3':
                            s.write(b'pcbpower on\n')
                            print('Close the PCB E-stop and press physical START to latch motor power.', flush=True)
                    view.process_line(line, source_note=('TIP DEMO — EDGE FILTER OFF (confirmed)' if edge_filter_off_confirmed else 'TIP DEMO — waiting for edge-filter confirmation'))
                    if line.startswith('D,'):
                        try:
                            d = json.loads(line[2:])
                            diagnostic_at = time.monotonic()
                        except ValueError:
                            d = None
            now = time.monotonic()
            if now - last_tick < .10:
                continue
            dt = min(now - last_tick, .15)
            last_tick = now
            if edge_filter_off_confirmed and usable(d, now - diagnostic_at):
                if valid_since is None:
                    valid_since = now
                if now - valid_since < .4:
                    continue
                target = pulse_for(d['u'])
                pulse += max(-80 * dt, min(80 * dt, target - pulse))
                vertical_target = 500.0 + 2000.0 * d['v'] / 23.0
                vertical_pulse += max(-80 * dt, min(80 * dt, vertical_target - vertical_pulse))
                s.write(f'demopair {vertical_pulse:.1f} {pulse:.1f}\n'.encode('ascii'))
                if not active:
                    print('Following hot spot; PWM on.', flush=True)
                active = True
            else:
                valid_since = None
                if active:
                    s.write(b'stop\n')
                    print('Target unavailable or interlock open; PWM off.', flush=True)
                    active = False
        print('Demo ended.', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if s.is_open:
            try:
                s.write(b'stop\nedgefilter on\n' + (b'pcbpower off\n' if args.board == 's3' else b''))
                deadline = time.monotonic() + .7
                while time.monotonic() < deadline:
                    line = s.readline().decode('ascii', 'replace').strip()
                    if line:
                        view.process_line(line)
                    if line.startswith('D,'):
                        try:
                            state = json.loads(line[2:])
                            if state.get('motor_outputs') is False:
                                print('Confirmed PWM off.', flush=True)
                                break
                        except ValueError:
                            pass
            finally:
                s.close()
        server.shutdown()
        server.server_close()


if __name__ == '__main__':
    main()

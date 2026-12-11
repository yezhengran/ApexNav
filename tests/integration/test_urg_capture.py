"""Real urg_c driver against a PTY sensor emulator; never opens real hardware.

Set URG_SDK_PREFIX to the extracted package's opt/ros/humble directory.
"""
import errno
import json
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import tempfile
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]


def checked(data):
    return data+bytes([(sum(data)&63)+48])+b'\n'


def field(data):
    return data+b';'+bytes([(sum(data)&63)+48])+b'\n'


def encoded(value, width):
    return bytes(((value >> (6*i)) & 63)+48 for i in reversed(range(width)))


class Emulator:
    def __init__(self, fault=None, ranges_mm=None, interval_s=.005):
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.fault = fault
        self.ranges_mm = [1000]*682 if ranges_mm is None else ranges_mm
        self.interval_s = interval_s
        self.commands = []
        self.error = None
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def write(self, data):
        while data and not self.done.is_set():
            if select.select([], [self.master], [], .1)[1]:
                n = os.write(self.master, data)
                data = data[n:]

    def run(self):
        buffer = b''
        scan = None
        next_scan = 0
        continuous = False
        try:
            while not self.done.is_set():
                if select.select([self.master], [], [], .002)[0]:
                    try:
                        buffer += os.read(self.master, 8192)
                    except OSError as exc:
                        if exc.errno == errno.EIO:
                            continue
                        raise
                    while b'\n' in buffer:
                        command, buffer = buffer.split(b'\n', 1)
                        command = command.rstrip(b'\r')
                        self.commands.append(command)
                        if command == b'QT':
                            scan = None
                            self.write(b'QT\n00P\n\n')
                        elif command == b'PP':
                            last = b'AMAX:724' if self.fault == 'parameters' else b'AMAX:725'
                            values = [b'MODL:URG-04LX-UG01', b'DMIN:20', b'DMAX:5600',
                                      b'ARES:1024', b'AMIN:44', last, b'AFRT:384', b'SCAN:600']
                            self.write(b'PP\n00P\n'+b''.join(map(field, values))+b'\n')
                        elif command == b'VV':
                            values = [b'VEND:Hokuyo Automatic Co.,Ltd.', b'PROD:URG-04LX-UG01',
                                      b'FIRM:3.4.03', b'PROT:SCIP 2.0', b'SERI:emulated']
                            self.write(b'VV\n00P\n'+b''.join(map(field, values))+b'\n')
                        elif command == b'II':
                            values = [b'MODL:URG-04LX-UG01', b'LASR:OFF', b'SCSP:Initial(600[rpm])',
                                      b'MESM:IDLE', b'SBPS:115200[bps]', b'TIME:000100', b'STAT:Sensor works well.']
                            packet = b'II\n00P\n'+b''.join(map(field, values))+b'\n'
                            if self.fault == 'stop_state':
                                packet = packet.replace(b'LASR:OFF;7', b'LASR:OFF;8')
                            self.write(packet)
                        elif command in (b'MD0044072501050', b'MD0044072501000'):
                            continuous = command.endswith(b'000')
                            self.write(command+b'\n00P\n\n')
                            scan = 0
                            next_scan = time.monotonic()+.005
                        else:
                            raise AssertionError('Unexpected command: '+repr(command))
                if scan is not None and time.monotonic() >= next_scan and self.fault != 'timeout':
                    tick = ((1<<24)-1000+scan*100) % (1<<24)
                    if self.fault == 'time' and scan == 1:
                        tick = (1<<24)-1000
                    payload = b''.join(encoded(value, 3) for value in self.ranges_mm)
                    remaining = 0 if continuous else 49-scan
                    packet = (f'MD00440725010{remaining:02d}\n'.encode()+b'99b\n'
                              +checked(encoded(tick, 4)))
                    packet += b''.join(checked(payload[i:i+64]) for i in range(0, len(payload), 64))+b'\n'
                    if self.fault == 'checksum' and scan == 2:
                        packet = packet[:-3]+b'!\n\n'
                    self.write(packet)
                    scan = scan+1 if continuous or scan < 49 else None
                    next_scan = time.monotonic()+self.interval_s
        except BaseException as exc:
            self.error = exc

    def close(self):
        self.done.set()
        self.thread.join(2)
        os.close(self.master)
        os.close(self.slave)


class TestUrgCapture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        prefix = os.environ.get('URG_SDK_PREFIX')
        if not prefix:
            raise unittest.SkipTest('Set URG_SDK_PREFIX; no hardware is required')
        cls.temp = tempfile.TemporaryDirectory(prefix='urg-test-')
        cls.binary = Path(cls.temp.name)/'urg_capture'
        cls.production = Path(cls.temp.name)/'urg_capture_production'
        common = ['gcc', '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                  '-I'+str(Path(prefix)/'include'), str(ROOT/'real_world_test_example/urg_capture.c'),
                  '-L'+str(Path(prefix)/'lib'), '-Wl,-rpath,'+str(Path(prefix)/'lib'), '-lurg_c', '-lm']
        subprocess.run(common+['-DURG_CAPTURE_TEST', '-o', str(cls.binary)], check=True, timeout=30)
        subprocess.run(common+['-o', str(cls.production)], check=True, timeout=30)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def capture(self, fault=None, cancel=False, revolution=False, navigation=False):
        em = Emulator(fault)
        try:
            env = dict(os.environ, URG_TEST_DEVICE=em.path)
            p = subprocess.Popen([str(self.binary), '--capture-navigation' if navigation else '--capture-revolution' if revolution else '--capture'], env=env,
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            prefix = ''
            if cancel:
                prefix = p.stdout.readline()+p.stdout.readline()
                p.send_signal(signal.SIGINT)
            output, stderr = p.communicate(timeout=90 if navigation else 12)
            records = [json.loads(row) for row in (prefix+output).splitlines()]
            self.assertFalse(stderr)
            self.assertIsNone(em.error)
            self.assertEqual(records[-1]['type'], 'summary')
            self.assertFalse(records[-1]['starts_motion'])
            self.assertGreaterEqual(em.commands.count(b'QT'), 2)
            return p.returncode, records, em.commands
        finally:
            if 'p' in locals() and p.poll() is None:
                p.kill()
                p.communicate()
            em.close()

    def test_finite_full_capture_and_device_clock_wrap(self):
        code, records, commands = self.capture()
        self.assertEqual(code, 0)
        self.assertEqual(len(records), 52)
        self.assertTrue(records[-1]['completed'])
        self.assertTrue(records[-1]['sensor_idle'])
        self.assertEqual(records[1]['ranges_mm'], [1000]*682)
        self.assertEqual(commands.count(b'MD0044072501050'), 1)
        self.assertLess(records[0]['angle_min_rad'], 0)
        self.assertGreater(records[0]['angle_increment_rad'], 0)
        self.assertFalse(records[0]['time_is_synchronized'])

    def test_bad_scan_checksum_stops_and_does_not_retry(self):
        code, records, commands = self.capture('checksum')
        self.assertNotEqual(code, 0)
        self.assertEqual(records[-1]['scans'], 2)
        self.assertTrue(records[-1]['sensor_idle'])
        self.assertEqual(commands.count(b'MD0044072501050'), 1)

    def test_revolution_stream_is_bounded_and_closes_laser(self):
        code, records, commands = self.capture(revolution=True)
        self.assertEqual(code, 0)
        self.assertEqual(len(records), 602)
        self.assertEqual(records[-1]['scans'], 600)
        self.assertTrue(records[-1]['completed'])
        self.assertTrue(records[-1]['sensor_idle'])
        self.assertEqual(commands.count(b'MD0044072501000'), 1)

    def test_revolution_cancel_and_checksum_failure_do_not_retry(self):
        for fault, cancel in [(None, True), ('checksum', False)]:
            with self.subTest(fault=fault):
                code, records, commands = self.capture(fault, cancel=cancel, revolution=True)
                self.assertNotEqual(code, 0)
                self.assertTrue(records[-1]['sensor_idle'])
                self.assertEqual(commands.count(b'MD0044072501000'), 1)

    def test_timeout_and_repeated_time_stop(self):
        for fault in ('timeout', 'time'):
            with self.subTest(fault=fault):
                code, records, _ = self.capture(fault)
                self.assertNotEqual(code, 0)
                self.assertFalse(records[-1]['completed'])
                self.assertTrue(records[-1]['stop_acknowledged'])

    def test_stop_verification_failure_is_not_success(self):
        code, records, _ = self.capture('stop_state')
        self.assertNotEqual(code, 0)
        self.assertFalse(records[-1]['sensor_idle'])
        self.assertIn('verification failed', records[-1]['error'])

    def test_wrong_parameters_never_start_scanning(self):
        code, records, commands = self.capture('parameters')
        self.assertNotEqual(code, 0)
        self.assertFalse(any(c.startswith(b'MD') for c in commands))

    def test_cancel_closes_laser(self):
        code, records, _ = self.capture(cancel=True)
        self.assertNotEqual(code, 0)
        self.assertEqual(records[-1]['signal'], signal.SIGINT)
        self.assertTrue(records[-1]['sensor_idle'])

    def test_navigation_count_and_cancel_keep_verified_shutdown(self):
        code, records, commands = self.capture(navigation=True)
        self.assertEqual(code,0)
        self.assertEqual(len(records),9002)
        self.assertEqual(records[-1]['scans'],9000)
        self.assertTrue(records[-1]['sensor_idle'])
        self.assertEqual(commands.count(b'MD0044072501000'),1)
        code, records, commands = self.capture(navigation=True,cancel=True)
        self.assertNotEqual(code,0)
        self.assertLess(records[-1]['scans'],9000)
        self.assertTrue(records[-1]['sensor_idle'])
        self.assertEqual(records[-1]['signal'],signal.SIGINT)
        self.assertEqual(commands.count(b'MD0044072501000'),1)

    def test_default_and_invalid_cli_open_nothing(self):
        out = subprocess.check_output([str(self.production)], text=True, timeout=2)
        self.assertFalse(json.loads(out)['opens_device'])
        result = subprocess.run([str(self.production), '--device', '/dev/ttyACM0'],
                                capture_output=True, timeout=2)
        self.assertEqual(result.returncode, 2)


if __name__ == '__main__':
    unittest.main()

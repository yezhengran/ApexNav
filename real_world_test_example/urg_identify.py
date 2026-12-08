#!/usr/bin/env python3
"""Bounded metadata query for the attached Hokuyo USB device; offline by default.

Stdlib-only so an operator can run python3 -I under sudo without installing or
changing any permissions. No CAN, range acquisition, laser-on or motor command.
Protocol: https://www.hokuyo-aut.jp/dl/URG_SCIP20_1491897295.pdf
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import select
import stat
import termios
import time

DEVICE = Path('/dev/serial/by-id/usb-Hokuyo_Data_Flex_for_USB_URG-Series_USB_Driver-if00')
COMMANDS = (b'SCIP2.0', b'VV', b'PP', b'II')


def checked_line(line, *, metadata=False):
    if len(line) < 2 or any(c < 32 or c > 126 for c in line):
        raise ValueError('Malformed SCIP line')
    data = line[:-1]
    if metadata:
        # VV/PP/II append a separator before the checksum. Unlike status and
        # measurement lines, that semicolon is excluded from the checksum.
        if not data.endswith(b';'):
            raise ValueError('Missing metadata separator')
        data = data[:-1]
    expected = (sum(data) & 0x3f)+0x30
    if line[-1] != expected:
        raise ValueError(f'SCIP checksum mismatch (expected {expected:02x}, received {line[-1]:02x})')
    return line[:-1]


def decode_response(command, payload):
    if command not in COMMANDS or not payload.endswith(b'\n\n') or len(payload) > 8192:
        raise ValueError('Unsupported query or incomplete response')
    lines = payload[:-2].split(b'\n')
    if len(lines) < 2 or lines[0] != command:
        raise ValueError('SCIP response does not match query')
    if command == b'SCIP2.0' and lines == [command, b'0']:
        return {}  # SCIP1 -> SCIP2 transition reply has no checksum.
    try:
        status = checked_line(lines[1])
    except ValueError as exc:
        raise ValueError(command.decode('ascii')+' status: '+str(exc)) from exc
    if command == b'SCIP2.0' and status == b'0E' and len(lines) == 2:
        # A device already using SCIP2 may reject the SCIP1 mode switch.
        # This is not identification success: VV/PP/II must still validate.
        return {'switch_command_status': '0E'}
    if status != b'00':
        raise ValueError('SCIP '+command.decode('ascii')+' status '+status.decode('ascii'))
    result = {}
    for index, line in enumerate(lines[2:], start=1):
        try:
            value = checked_line(line, metadata=True).decode('ascii')
        except ValueError as exc:
            # Identify the failed command/line without disclosing raw data,
            # which can include the device serial number even on failure.
            raise ValueError(f'{command.decode("ascii")} metadata line {index}: {exc}') from exc
        if ':' not in value or not value.endswith(';'):
            raise ValueError('Malformed metadata field')
        key, value = value[:-1].split(':', 1)
        if not key or key in result:
            raise ValueError('Duplicate/empty metadata field')
        if key != 'SERI':  # Device serial number is not needed for this report.
            result[key] = value.strip()
    return result


def query(fd, command, deadline):
    if command not in COMMANDS:
        raise ValueError('Only identification commands are permitted')
    payload = command+b'\n'
    if os.write(fd, payload) != len(payload):
        raise RuntimeError('Incomplete serial query write')
    data = bytearray()
    until = min(deadline, time.monotonic()+1.5)
    while time.monotonic() < until:
        if select.select([fd], [], [], max(0., until-time.monotonic()))[0]:
            part = os.read(fd, 1024)
            if not part:
                raise RuntimeError('USB serial disconnected')
            data.extend(part)
            if len(data) > 8192:
                raise ValueError('Unbounded serial response')
            if b'\n\n' in data:
                return decode_response(command, bytes(data))
    raise TimeoutError('Hokuyo metadata query timed out')


def validate_device(device=DEVICE):
    resolved = device.resolve(strict=True)
    if not resolved.name.startswith('ttyACM') or not stat.S_ISCHR(resolved.stat().st_mode):
        raise ValueError('Expected a USB ACM character device')
    parents = (Path('/sys/class/tty')/resolved.name/'device').resolve().parents
    for parent in parents:
        vendor, product = parent/'idVendor', parent/'idProduct'
        if vendor.exists() and product.exists():
            if (vendor.read_text().strip(), product.read_text().strip()) != ('15d1', '0000'):
                raise ValueError('USB identity is not the detected Hokuyo URG')
            return resolved
    raise ValueError('Cannot verify USB device identity')


def identify():
    device = validate_device()
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    settings = None
    exclusive = False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        settings = termios.tcgetattr(fd)
        raw = termios.tcgetattr(fd)
        raw[0] = raw[1] = raw[3] = 0
        raw[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        raw[4] = raw[5] = termios.B115200
        raw[6][termios.VMIN] = raw[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, raw)
        termios.tcflush(fd, termios.TCIFLUSH)
        deadline = time.monotonic()+6.
        records = {command.decode(): query(fd, command, deadline) for command in COMMANDS}
        pp = records['PP']
        required = ('DMIN', 'DMAX', 'ARES', 'AMIN', 'AMAX', 'AFRT', 'SCAN')
        parameters = {key: int(pp[key]) for key in required}
        if not (0 < parameters['DMIN'] < parameters['DMAX'] <= 100000
                and 0 <= parameters['AMIN'] <= parameters['AFRT'] <= parameters['AMAX'] < parameters['ARES']
                and 0 < parameters['SCAN'] <= 6000):
            raise ValueError('Implausible sensor parameters')
        return dict(device=str(device), model=pp.get('MODL'), version=records['VV'],
                    parameters=parameters, state=records['II'],
                    protocol_switch=records['SCIP2.0'], starts_motion=False,
                    enables_laser=False, changes_permissions=False)
    finally:
        try:
            if settings is not None:
                termios.tcsetattr(fd, termios.TCSANOW, settings)
        finally:
            try:
                if exclusive:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
            finally:
                os.close(fd)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--identify', action='store_true')
    args = parser.parse_args(argv)
    if not args.identify:
        print(json.dumps(dict(mode='offline-plan', device=str(DEVICE), opens_device=False,
                              starts_motion=False, enables_laser=False)))
        return 0
    try:
        result = identify()
    except Exception as exc:
        result = dict(error=type(exc).__name__+': '+str(exc), starts_motion=False, enables_laser=False)
    print(json.dumps(result, indent=2))
    return int('error' in result)


if __name__ == '__main__':
    raise SystemExit(main())

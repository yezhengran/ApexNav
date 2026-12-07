#!/usr/bin/env python3
"""Install a device-specific CAN setup service once; never sends CAN frames.

Default: read-only preview. --install: run locally with sudo once.
The installed root-owned copy runs --setup with a pinned adapter serial.
No sudoers changes, password storage, privileged motion program or ROS startup.
"""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys

IP = '/usr/sbin/ip'
SYSTEMCTL = '/usr/bin/systemctl'
UDEVADM = '/usr/bin/udevadm'
HELPER = Path('/usr/local/libexec/apexnav-can0-setup.py')
UNIT = Path('/etc/systemd/system/apexnav-can0.service')
RULE = Path('/etc/udev/rules.d/80-apexnav-can0.rules')
SAFE_ENV = {'PATH': '/usr/sbin:/usr/bin:/sbin:/bin', 'LANG': 'C'}


def run(args):
    return subprocess.check_output(args, text=True, env=SAFE_ENV, timeout=20)


def device_identity(sys_net=Path('/sys/class/net/can0')):
    device = (sys_net / 'device').resolve(strict=True)
    if (device / 'driver').resolve(strict=True).name != 'gs_usb':
        raise RuntimeError('can0 is not a gs_usb device')
    for parent in device.parents:
        if (parent / 'idVendor').exists():
            vendor = (parent / 'idVendor').read_text().strip()
            product = (parent / 'idProduct').read_text().strip()
            serial = (parent / 'serial').read_text().strip()
            if (vendor, product) != ('1d50', '606f'):
                raise RuntimeError('can0 is not the expected 1d50:606f adapter')
            validate_serial(serial)
            return serial
    raise RuntimeError('No USB identity found for can0')


def validate_serial(serial):
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', serial):
        raise ValueError('Unsupported USB serial; refusing to generate service/rule text')


def assets(serial):
    validate_serial(serial)
    unit = f'''[Unit]
Description=ApexNav fixed 500 kbit/s CAN interface (no motion)
BindsTo=sys-subsystem-net-devices-can0.device
After=sys-subsystem-net-devices-can0.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/bin/python3 -I {HELPER} --setup --serial {serial}
TimeoutStartSec=30
User=root
CapabilityBoundingSet=CAP_NET_ADMIN
NoNewPrivileges=yes
ProtectSystem=strict
ProtectHome=yes
PrivateTmp=yes
RestrictAddressFamilies=AF_NETLINK AF_UNIX
'''
    rule = ('ACTION=="add", SUBSYSTEM=="net", KERNEL=="can0", '
            'ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", '
            f'ATTRS{{serial}}=="{serial}", TAG+="systemd", '
            'ENV{SYSTEMD_WANTS}+="apexnav-can0.service"\n')
    return {HELPER: Path(__file__).read_bytes(), UNIT: unit.encode(), RULE: rule.encode()}


def normal_interface(info):
    data = info.get('linkinfo', {}).get('info_data', {})
    modes = json.dumps(data.get('ctrlmode', [])).upper().replace('_', '-')
    return (info.get('ifname') == 'can0'
            and info.get('linkinfo', {}).get('info_kind') == 'can'
            and 'UP' in info.get('flags', [])
            and data.get('state') == 'ERROR-ACTIVE'
            and data.get('bittiming', {}).get('bitrate') == 500000
            and data.get('restart_ms', 0) == 0
            and 'LISTEN-ONLY' not in modes and 'LOOPBACK' not in modes)


def interface_info():
    return json.loads(run([IP, '-j', '-details', 'link', 'show', 'can0']))[0]


def setup(serial):
    validate_serial(serial)
    if device_identity() != serial:
        raise RuntimeError('Adapter serial mismatch; leaving interface unchanged')
    info = interface_info()
    if normal_interface(info):
        print('can0 is already configured; no reset performed')
        return
    if 'UP' in info.get('flags', []):
        raise RuntimeError('can0 is UP with different settings/fault; refusing a live reset')
    run([IP, 'link', 'set', 'dev', 'can0', 'type', 'can', 'bitrate', '500000',
         'listen-only', 'off', 'loopback', 'off', 'restart-ms', '0'])
    run([IP, 'link', 'set', 'dev', 'can0', 'up'])
    if not normal_interface(interface_info()):
        raise RuntimeError('CAN setup did not produce the expected interface state')
    print('can0 UP at 500000 bit/s, normal mode; no CAN frames sent by this service')


def install(serial):
    files = assets(serial)
    # Refuse to replace any pre-existing differing configuration.
    for path, content in files.items():
        if path.is_symlink() or (path.exists() and path.read_bytes() != content):
            raise RuntimeError(f'Existing file differs; left untouched: {path}')
        if path.exists() and (path.stat().st_uid != 0 or path.stat().st_mode & 0o022):
            raise RuntimeError(f'Existing file is not root-owned/read-only to others: {path}')
    for path, content in files.items():
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True, mode=0o755)
            with path.open('xb') as handle:
                os.fchmod(handle.fileno(), 0o644)
                handle.write(content)
    run([SYSTEMCTL, 'daemon-reload'])
    run([UDEVADM, 'control', '--reload-rules'])
    # Existing device is already active: start explicitly. Future add events
    # (boot/replug) activate it through SYSTEMD_WANTS; no network manager change.
    run([SYSTEMCTL, 'start', UNIT.name])
    print(run([SYSTEMCTL, 'is-active', UNIT.name]).strip())
    if not normal_interface(interface_info()):
        raise RuntimeError('Service is installed but can0 is not ready; inspect journal')
    print('Installed device-specific autoconfiguration; later CAN programs use your normal account.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--install', action='store_true')
    mode.add_argument('--setup', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--serial', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.setup:
        if os.geteuid() != 0 or args.serial is None:
            parser.error('--setup requires root and the pinned serial')
        setup(args.serial)
    else:
        if args.serial is not None:
            parser.error('--serial is only used by the installed service')
        serial = device_identity()
        if args.install:
            if os.geteuid() != 0:
                parser.error('--install requires one local sudo invocation')
            install(serial)
        else:
            print(json.dumps({'mode': 'read-only-preview', 'usb_serial': serial,
                              'interface': interface_info(),
                              'files_to_install': [str(p) for p in assets(serial)],
                              'sudoers_changes': False, 'motion_commands': False}, indent=2))
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError) as exc:
        print(f'CAN setup failed: {exc}', file=sys.stderr)
        raise SystemExit(1)

#!/usr/bin/env python3
"""Install one narrowly matched Hokuyo udev access rule; default is read-only.

User-authorized setup, run once with sudo python3 -I ... --install. Does not
open the serial port, emit device commands, start services or alter sudoers.
The sensor lacks a USB serial number, so access is pinned to its USB ID_PATH.
"""
import argparse
import json
import os
from pathlib import Path
import pwd
import re
import stat
import subprocess
import sys

DEVICE = Path('/dev/serial/by-id/usb-Hokuyo_Data_Flex_for_USB_URG-Series_USB_Driver-if00')
RULE = Path('/etc/udev/rules.d/99-apexnav-urg-access.rules')
UDEVADM = '/usr/bin/udevadm'
SAFE_ENV = {'PATH': '/usr/sbin:/usr/bin:/sbin:/bin', 'LANG': 'C'}
USB = {'idVendor': '15d1', 'idProduct': '0000',
       'manufacturer': 'Hokuyo Data Flex for USB', 'product': 'URG-Series USB Driver'}


def run(args):
    return subprocess.check_output(args, text=True, env=SAFE_ENV, timeout=10)


def target_uid():
    value = os.environ.get('SUDO_UID', '') if os.geteuid() == 0 else str(os.getuid())
    if not re.fullmatch(r'[0-9]{1,10}', value) or not 1000 <= int(value) < 2**32-1:
        raise ValueError('Run sudo from the intended normal user account')
    uid = int(value)
    pwd.getpwuid(uid)  # Require an existing local account, not an arbitrary ID.
    return uid


def rule_text(uid, id_path):
    if type(uid) is not int or not 1000 <= uid < 2**32-1:
        raise ValueError('Expected normal numeric UID')
    if not re.fullmatch(r'pci-[A-Za-z0-9_.:-]+-usb-[A-Za-z0-9_.:-]+', id_path):
        raise ValueError('Unexpected USB path; refusing rule interpolation')
    matches = ', '.join(f'ATTRS{{{key}}}=="{value}"' for key, value in USB.items())
    return ('# ApexNav: user-authorized Hokuyo access, pinned USB port, no device commands.\n'
            f'ACTION=="add|change", SUBSYSTEM=="tty", KERNEL=="ttyACM[0-9]*", {matches}, '
            f'ENV{{ID_PATH}}=="{id_path}", OWNER:="{uid}", MODE:="0600"\n')


def identity(device=DEVICE, sys_tty=Path('/sys/class/tty')):
    resolved = device.resolve(strict=True)
    info = resolved.stat()
    if not re.fullmatch(r'ttyACM[0-9]+', resolved.name) or not stat.S_ISCHR(info.st_mode):
        raise ValueError('Expected Hokuyo ACM character device')
    sys_path = (sys_tty/resolved.name).resolve(strict=True)
    for parent in sys_path.parents:
        if (parent/'idVendor').exists():
            if any(not (parent/key).is_file() or (parent/key).read_text().strip() != value
                   for key, value in USB.items()):
                raise ValueError('USB device identity mismatch')
            break
    else:
        raise ValueError('Missing USB parent identity')
    properties = dict(line.split('=', 1) for line in
                      run([UDEVADM, 'info', '--query=property', '--name='+str(resolved)]).splitlines()
                      if '=' in line)
    id_path = properties.get('ID_PATH', '')
    rule_text(1000, id_path)  # Validate the only string interpolated into rule text.
    return dict(device=str(resolved), sys_path=str(sys_path), id_path=id_path,
                uid=info.st_uid, gid=info.st_gid, mode=stat.S_IMODE(info.st_mode),
                usb_serial_available=(parent/'serial').exists())


def check_existing(path, content):
    if path.is_symlink():
        raise RuntimeError('Refusing symlink at '+str(path))
    if path.exists():
        info = path.stat()
        if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
            raise RuntimeError('Existing rule is not root-owned and protected')
        if path.read_bytes() != content:
            raise RuntimeError('Existing rule differs; leaving it untouched: '+str(path))


def install(uid, before):
    if os.geteuid() != 0:
        raise PermissionError('--install needs one operator sudo invocation')
    if int(run([UDEVADM, '--version']).strip()) < 247:
        raise RuntimeError('udev >=247 required for final permission assignments')
    content = rule_text(uid, before['id_path']).encode()
    check_existing(RULE, content)
    parent = RULE.parent.stat()
    if RULE.parent.is_symlink() or parent.st_uid != 0 or parent.st_mode & 0o022:
        raise RuntimeError('Unexpected udev rules directory permissions')
    if not RULE.exists():
        fd = os.open(RULE, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o644)
        with os.fdopen(fd, 'wb') as out:
            os.fchmod(out.fileno(), 0o644)
            out.write(content)
    run([UDEVADM, 'control', '--reload-rules'])
    # Trigger only this tty, not USB parents, CAN, camera or unrelated devices.
    run([UDEVADM, 'trigger', '--action=change', before['sys_path']])
    run([UDEVADM, 'settle', '--timeout=5'])
    after = identity()
    if any(after[key] != before[key] for key in ('device', 'sys_path', 'id_path')):
        raise RuntimeError('Device changed during setup; rule installed but access unverified')
    if after['uid'] != uid or after['mode'] != 0o600:
        raise RuntimeError('Rule installed but requested owner/mode not applied')
    print(json.dumps(dict(installed=True, normal_user_access=True, owner_uid=uid,
                          usb_port=after['id_path'], mode='0600', opens_device=False,
                          starts_motion=False, enables_laser=False, sudoers_changes=False)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install', action='store_true')
    args = parser.parse_args(argv)
    uid, current = target_uid(), identity()
    if args.install:
        install(uid, current)
    else:
        print(json.dumps(dict(mode='read-only-preview', device=current, target_uid=uid,
                              rule_path=str(RULE), rule_text=rule_text(uid, current['id_path']),
                              opens_device=False, starts_motion=False, enables_laser=False,
                              sudoers_changes=False), indent=2))
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        print('URG access setup failed: '+str(exc), file=sys.stderr)
        raise SystemExit(1)

import contextlib
import io
import json
import stat
import unittest
from unittest import mock

from real_world_test_example import urg_access_setup as setup

PORT = 'pci-0000:05:00.4-usb-0:2.1:1.0'


class AccessSetupTests(unittest.TestCase):
    def test_rule_limits_device_port_user_and_has_no_command(self):
        text = setup.rule_text(1000, PORT)
        for part in ('SUBSYSTEM=="tty"', 'ATTRS{idVendor}=="15d1"',
                     'ATTRS{idProduct}=="0000"', 'ENV{ID_PATH}=="'+PORT+'"',
                     'OWNER:="1000"', 'MODE:="0600"'):
            self.assertIn(part, text)
        self.assertNotIn('RUN', text)
        self.assertNotIn('PROGRAM', text)
        self.assertNotIn('0666', text)
        self.assertEqual(len(text.splitlines()), 2)

    def test_rule_rejects_injected_path_or_privileged_account(self):
        for port in ('*', PORT+'"', PORT+'\nRUN+="evil"', PORT+'\\x22', ''):
            with self.subTest(port=port), self.assertRaises(ValueError):
                setup.rule_text(1000, port)
        for uid in (0, 1, 999, True, '1000', 2**32):
            with self.subTest(uid=uid), self.assertRaises(ValueError):
                setup.rule_text(uid, PORT)

    def test_root_uses_original_sudo_user_and_requires_account(self):
        with (mock.patch.object(setup.os, 'geteuid', return_value=0),
              mock.patch.dict(setup.os.environ, {'SUDO_UID': '1000'}),
              mock.patch.object(setup.pwd, 'getpwuid') as lookup):
            self.assertEqual(setup.target_uid(), 1000)
            lookup.assert_called_once_with(1000)
        with (mock.patch.object(setup.os, 'geteuid', return_value=0),
              mock.patch.dict(setup.os.environ, {}, clear=True), self.assertRaises(ValueError)):
            setup.target_uid()

    def test_existing_configuration_and_symlinks_are_preserved(self):
        path = mock.Mock()
        path.is_symlink.return_value = False
        path.exists.return_value = True
        path.stat.return_value = mock.Mock(st_uid=0, st_mode=stat.S_IFREG | 0o644)
        path.read_bytes.return_value = b'other config'
        with self.assertRaises(RuntimeError):
            setup.check_existing(path, b'new config')
        path.read_bytes.return_value = b'new config'
        setup.check_existing(path, b'new config')
        path.is_symlink.return_value = True
        with self.assertRaises(RuntimeError):
            setup.check_existing(path, b'new config')
        path.is_symlink.return_value = False
        path.stat.return_value.st_mode = stat.S_IFREG | 0o666
        with self.assertRaises(RuntimeError):
            setup.check_existing(path, b'new config')
        path.stat.return_value = mock.Mock(st_uid=1000, st_mode=stat.S_IFREG | 0o644)
        with self.assertRaises(RuntimeError):
            setup.check_existing(path, b'new config')

    def simulate_install(self, *, after_mode=0o600, after_port=PORT, version='249'):
        before = dict(device='/dev/ttyACM0', sys_path='/sys/devices/fake/tty/ttyACM0',
                      id_path=PORT, uid=0, mode=0o660)
        after = dict(before, uid=1000, mode=after_mode, id_path=after_port)
        rule = mock.Mock()
        rule.exists.return_value = True
        rule.parent.is_symlink.return_value = False
        rule.parent.stat.return_value = mock.Mock(st_uid=0, st_mode=stat.S_IFDIR | 0o755)
        with (mock.patch.object(setup.os, 'geteuid', return_value=0),
              mock.patch.object(setup, 'RULE', rule),
              mock.patch.object(setup, 'check_existing'),
              mock.patch.object(setup, 'identity', return_value=after),
              mock.patch.object(setup, 'run', side_effect=lambda args: version if args[-1] == '--version' else '') as run,
              contextlib.redirect_stdout(io.StringIO()) as output):
            setup.install(1000, before)
            return run.call_args_list, json.loads(output.getvalue())

    def test_install_only_triggers_matched_tty_and_checks_result(self):
        calls, report = self.simulate_install()
        self.assertEqual([c.args[0] for c in calls], [
            [setup.UDEVADM, '--version'], [setup.UDEVADM, 'control', '--reload-rules'],
            [setup.UDEVADM, 'trigger', '--action=change', '/sys/devices/fake/tty/ttyACM0'],
            [setup.UDEVADM, 'settle', '--timeout=5']])
        self.assertTrue(report['normal_user_access'])
        self.assertFalse(report['opens_device'])
        self.assertFalse(report['sudoers_changes'])

    def test_verification_or_unsupported_udev_fails(self):
        for params in (dict(after_mode=0o660), dict(after_port=PORT+'2'), dict(version='245')):
            with self.subTest(params=params), self.assertRaises(RuntimeError):
                self.simulate_install(**params)

    def test_default_only_previews_and_normal_install_refused(self):
        with (mock.patch.object(setup, 'target_uid', return_value=1000),
              mock.patch.object(setup, 'identity', return_value=dict(id_path=PORT)),
              mock.patch.object(setup, 'install') as install,
              contextlib.redirect_stdout(io.StringIO()) as output):
            self.assertEqual(setup.main([]), 0)
            install.assert_not_called()
            self.assertFalse(json.loads(output.getvalue())['opens_device'])
        with mock.patch.object(setup.os, 'geteuid', return_value=1000), self.assertRaises(PermissionError):
            setup.install(1000, {})


if __name__ == '__main__':
    unittest.main()

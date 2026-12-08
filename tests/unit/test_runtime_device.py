"""Explicit model compute-device selection, without models, CUDA or processes."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

SPEC = importlib.util.spec_from_file_location('apexnav_runtime', Path(__file__).parents[2]/'docker/runtime.py')
runtime = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runtime)


class RuntimeDeviceTests(unittest.TestCase):
    def test_new_cpu_service_records_and_passes_device(self):
        with tempfile.TemporaryDirectory() as directory:
            process = Mock(pid=1234); process.poll.return_value = None
            sock = Mock(); sock.connect_ex.return_value = 1
            with (patch.object(runtime, 'STATE', Path(directory)),
                  patch.object(runtime, 'ready', side_effect=[False, True]),
                  patch.object(runtime, 'owned_pid', return_value=None),
                  patch.object(runtime, 'identity', return_value='start-1234'),
                  patch.object(runtime.socket, 'socket') as socket,
                  patch.object(runtime.subprocess, 'Popen', return_value=process) as launch):
                socket.return_value.__enter__.return_value = sock
                runtime.start('dino', 5, 'cpu')
                self.assertEqual(launch.call_args.args[0][-2:], ['--device', 'cpu'])
                state = json.loads((Path(directory)/'dino.json').read_text())
                self.assertEqual(state['device'], 'cpu')
                self.assertEqual(state['start_time'], 'start-1234')

    def test_ready_service_is_not_replaced_or_assumed_to_match(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'dino.json'
            with (patch.object(runtime, 'STATE', Path(directory)),
                  patch.object(runtime, 'ready', return_value=True),
                  patch.object(runtime, 'owned_pid', return_value=1234),
                  patch.object(runtime.subprocess, 'Popen') as launch):
                for state in ({}, {'device': 'cuda'}):
                    path.write_text(json.dumps(state))
                    with self.assertRaisesRegex(RuntimeError, 'stop it explicitly'):
                        runtime.start('dino', 5, 'cpu')
                path.write_text(json.dumps({'device': 'cpu'}))
                runtime.start('dino', 5, 'cpu')
                launch.assert_not_called()

    def test_legacy_ready_check_does_not_change_implicit_device(self):
        with (patch.object(runtime, 'ready', return_value=True),
              patch.object(runtime.subprocess, 'Popen') as launch):
            runtime.start('sam', 5)
        launch.assert_not_called()

    def test_unsupported_service_or_device_fails_before_network_or_launch(self):
        with patch.object(runtime, 'ready') as ready:
            for name, device in [('blip2', 'cpu'), ('yolo', 'cpu'), ('sam', 'invalid')]:
                with self.assertRaises(RuntimeError): runtime.start(name, 5, device)
        ready.assert_not_called()


if __name__ == '__main__': unittest.main()

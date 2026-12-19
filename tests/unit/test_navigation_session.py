"""Whole-task budgets and ownership: offline, no devices or external models."""
import io
from contextlib import redirect_stdout, redirect_stderr
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from real_world_test_example import navigation_session as session
from real_world_test_example.action_executor_node import arguments
from real_world_test_example.probe_sensors import ProbeSensors


class NavigationSessionTests(unittest.TestCase):
    def test_ground_and_measured_approach_are_opt_in_and_keep_limits(self):
        flags=['--ground-free','--measured-approach']
        with patch.object(session.subprocess,'Popen') as launch, redirect_stdout(io.StringIO()) as out:
            session.main(flags)
        launch.assert_not_called()
        preview=json.loads(out.getvalue())
        self.assertEqual(preview['limits'],session.LIMITS)
        self.assertIsNone(preview['limits']['max_turn_deg'])
        for flag in flags:
            key=flag[2:].replace('-','_')
            self.assertFalse(getattr(session.arguments(['--no-rgbd-only']),key))
            self.assertTrue(preview[key])
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                session.arguments([flag,'--localization-source','lidar'])

    def test_smoothing_only_defaults_to_continuous_navigation(self):
        self.assertEqual(session.arguments([]).navigation_style,'smooth')
        self.assertEqual(session.arguments(['--navigation-style','classic']).navigation_style,'classic')
        for flags in (['--control-mode','discrete'], ['--tolerance-profile','strict']):
            self.assertEqual(session.arguments(flags).navigation_style,'classic')
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                session.arguments(flags+['--navigation-style','smooth'])
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            arguments(['--smooth-tracking'])
        self.assertTrue(arguments(['--continuous','--navigation-session','--motion-profile','navigation',
                                   '--smooth-tracking']).smooth_tracking)

    def test_preview_never_starts_children(self):
        with patch.object(session.subprocess,'Popen') as launch, redirect_stdout(io.StringIO()) as out:
            self.assertEqual(session.main([]),0)
        launch.assert_not_called()
        self.assertFalse(json.loads(out.getvalue())['starts_motion'])
        self.assertEqual(json.loads(out.getvalue())['control_mode'],'continuous')
        self.assertEqual(session.arguments(['--control-mode','discrete']).control_mode,'discrete')
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit): arguments(['--continuous'])
        self.assertTrue(arguments(['--continuous','--navigation-session']).continuous)
        self.assertEqual(json.loads(out.getvalue())['motion_profile'],'navigation')
        self.assertIsNone(json.loads(out.getvalue())['registration_profile'])
        self.assertEqual(json.loads(out.getvalue())['collision_source'],'rgbd-grid')

    def test_precision_profiles_are_explicit_and_do_not_expand_session_budgets(self):
        self.assertEqual(session.arguments([]).tolerance_profile,'navigation')
        self.assertEqual(arguments([]).motion_profile,'strict')
        with patch.object(session.subprocess,'Popen') as launch, redirect_stdout(io.StringIO()) as out:
            session.main(['--tolerance-profile','strict'])
        launch.assert_not_called()
        report=json.loads(out.getvalue())
        self.assertEqual(report['registration_profile'],'front150_relaxed')
        self.assertEqual(report['motion_profile'],'strict')
        self.assertEqual(report['limits'],dict(session.LIMITS,max_turn_deg=720.,max_forward_m=6.))
        self.assertEqual(arguments(['--motion-profile','navigation']).motion_profile,'navigation')
        with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            arguments(['--motion-profile','navigation','--collision-source','rgbd-lidar'])

    def test_smaller_clearance_only_for_explicit_continuous_navigation(self):
        self.assertEqual(arguments([]).continuous_padding,.04)
        self.assertEqual(arguments(['--motion-profile','navigation']).continuous_padding,.04)
        flags=['--continuous','--navigation-session']
        self.assertEqual(arguments(flags).continuous_padding,.04)
        self.assertEqual(arguments([*flags,'--motion-profile','navigation']).continuous_padding,.02)

    def test_expanded_budget_requires_explicit_profile_and_remains_finite(self):
        flags=['--max-actions','64','--max-forward-m','6','--max-turn-deg','720','--seconds','840']
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit): arguments(flags)
        self.assertEqual(arguments(['--navigation-session',*flags]).max_actions,64)
        for key,value in [('--max-actions','65'),('--max-forward-m','6.01'),
                          ('--max-turn-deg','721'),('--seconds','841'),('--padding','0')]:
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                arguments(['--navigation-session',key,value])
        self.assertEqual(arguments([]).max_actions,1)

    def test_turn_budget_matches_actual_executor_command_and_ros_record(self):
        for options,limit,distance in (([],None,None),(['--legacy-turn-limit'],720.,None),
                                       (['--legacy-distance-limit'],None,6.)):
            with self.subTest(options=options),tempfile.TemporaryDirectory() as tmp:
                root=Path(tmp)
                frames=root/'sensors/frames'
                frames.mkdir(parents=True)
                np.savez(frames/'0000.npz',intrinsic=np.eye(3))
                profile=session.arguments(['--output',tmp,'--rgbd-only','--task-token','42',*options])
                with (patch.object(session.Children,'launch') as launch,
                      patch.object(session,'wait_file',side_effect=RuntimeError('offline stop')),
                      redirect_stdout(io.StringIO())):
                    self.assertEqual(session.ros_run(profile),1)
                cmd=next(c.args[1] for c in launch.call_args_list if c.args[0]=='executor')
                executor=arguments(cmd[3:])
                self.assertEqual(executor.max_turn_deg,limit)
                self.assertEqual((executor.seconds,executor.max_forward_m),(840.,distance))
                report=json.loads((root/'ros/summary.json').read_text())
                self.assertEqual(report['limits']['max_forward_m'],distance)
                self.assertEqual(report['limits']['max_turn_deg'],limit)
        self.assertIsNone(session.arguments(['--rgbd-only']).limits['max_turn_deg'])
        for flags in (['--control-mode','discrete'],['--no-rgbd-only']):
            self.assertEqual(session.arguments(flags).limits['max_turn_deg'],720.)
            self.assertEqual(session.arguments(flags).limits['max_forward_m'],6.)
        for flags in ([],['--navigation-session'],['--navigation-session','--continuous']):
            with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                arguments(flags+['--no-turn-limit'])
            with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                arguments(flags+['--no-distance-limit'])
        self.assertEqual(arguments([]).max_forward_m,.25)
        self.assertEqual(arguments([]).max_turn_deg,18.)

    def test_no_implicit_capture_or_motion_consent(self):
        for args in [['--execute'],['--ros-child']]:
            with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):session.arguments(args)
        with tempfile.TemporaryDirectory() as tmp,patch.object(session.subprocess,'Popen') as launch:
            probe=ProbeSensors(Path(tmp),navigation=True,close_revolution=False,scan_profile='front150')
            self.assertEqual(probe.scan_count,9000)
            self.assertFalse(probe.close_revolution)
            self.assertTrue(probe.revolution)  # Persistent keyframes, no pose reset per minute.
        launch.assert_not_called()

    def test_cannot_mismatch_host_container_files(self):
        self.assertEqual(str(session.container_path(session.ROOT/'outputs/example')),
                         '/workspace/ApexNav/outputs/example')
        with self.assertRaises(ValueError):session.container_path(Path('/tmp/unmounted'))

    def test_failed_owned_process_prevents_dependent_start(self):
        with tempfile.TemporaryDirectory() as tmp:
            children=session.Children(Path(tmp))
            child=children.launch('synthetic',[session.sys.executable,'-c','raise SystemExit(2)'])
            child.wait(timeout=2)
            with self.assertRaises(RuntimeError):children.alive(['synthetic'])
            children.stop('synthetic')
            self.assertEqual(children.exits['synthetic']['exit_code'],2)
            self.assertFalse(children.exits['synthetic']['forced'])

    def test_duplicate_stop_during_cleanup_does_not_skip_map_export(self):
        sig=session.signal.SIGINT
        previous=session.signal.getsignal(sig)
        for via_signal in (True,False):
            with self.subTest(via_signal=via_signal),tempfile.TemporaryDirectory() as tmp:
                root=Path(tmp)
                frames=root/'sensors/frames'
                frames.mkdir(parents=True)
                np.savez(frames/'0000.npz',intrinsic=np.eye(3))
                args=session.arguments(['--rgbd-only','--output',tmp])
                stopped=[]
                def fail(*args,**kwargs):
                    if via_signal:session.signal.getsignal(sig)(sig,None)
                    raise RuntimeError('sensor stopped')
                def stop(name):
                    if name=='executor':session.signal.getsignal(sig)(sig,None)
                    stopped.append(name)
                with (patch.object(session.Children,'launch',side_effect=fail),
                      patch.object(session.Children,'stop',side_effect=stop),
                      redirect_stdout(io.StringIO())):
                    self.assertEqual(session.ros_run(args),1)
                self.assertLess(stopped.index('executor'),stopped.index('planner'))
                self.assertEqual(stopped[-1],'archive')
                self.assertIs(session.signal.getsignal(sig),previous)
                report=json.loads((root/'ros/summary.json').read_text())
                self.assertIn('KeyboardInterrupt' if via_signal else 'sensor stopped',report['error'])

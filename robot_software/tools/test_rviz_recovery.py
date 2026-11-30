#!/usr/bin/python3
"""Graphics process recovery only; no ROS graph or motor access."""
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('planning_stack', ROOT/'src/pinchy_moveit_config/scripts/planning_stack.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class RvizRecoveryTests(unittest.TestCase):
    def test_graphics_crash_retries_once_with_mesa_and_closes(self):
        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, {'ROS_LOG_DIR': folder}), patch.object(module.subprocess, 'Popen') as launch:
            native = Mock(); native.poll.return_value = -6
            software = Mock(); software.poll.return_value = None
            launch.side_effect = [native, software]
            window = module.RvizProcess(['rviz2'], Mock())
            window.output.write("Ogre::InternalErrorException: Index Buffer: Out of memory\n")
            window.output.flush()
            window.check()
            self.assertEqual(launch.call_count, 2)
            env = launch.call_args.kwargs['env']
            self.assertEqual(env['__GLX_VENDOR_LIBRARY_NAME'], 'mesa')
            self.assertEqual(env['LIBGL_ALWAYS_SOFTWARE'], '1')
            self.assertEqual(env['GALLIUM_DRIVER'], 'llvmpipe')
            software.poll.return_value = -6
            window.check(); window.check()
            self.assertEqual(launch.call_count, 2)
            software.poll.return_value = None
            window.close()
            software.send_signal.assert_called_once()
            self.assertTrue(window.output.closed)

    def test_closed_window_and_unrelated_failure_do_not_restart(self):
        for code in [0, 1, -11]:
            with self.subTest(code=code), tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, {'ROS_LOG_DIR': folder}), patch.object(module.subprocess, 'Popen') as launch:
                process = launch.return_value
                process.poll.return_value = code
                window = module.RvizProcess(['rviz2'], Mock())
                window.check(); window.check()
                self.assertEqual(launch.call_count, 1)
                window.close()
                process.send_signal.assert_not_called()


if __name__ == '__main__':
    unittest.main()

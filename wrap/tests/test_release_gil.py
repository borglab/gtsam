"""
GTSAM Copyright 2010-2027, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Tests for the annotation `@release_gil`.
"""

# pylint: disable=import-error, wrong-import-position

import os.path as osp
import re
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.append(osp.dirname(osp.dirname(osp.abspath(__file__))))

from compile_module import TEMPLATE, compile_module
from gtwrap.interface_parser import InterfaceParseError, Module
from gtwrap.matlab_wrapper import MatlabWrapper
from gtwrap.pybind_wrapper import PybindWrapper

INTERFACE = Path(__file__).parent / 'fixtures' / 'release_gil.i'


class TestReleaseGil(unittest.TestCase):
    """Calls the annotated functions while another Python thread runs."""

    @classmethod
    def setUpClass(cls):
        # pylint: disable=consider-using-with
        folder = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        cls.addClassCleanup(folder.cleanup)
        cls.module = compile_module(INTERFACE.name, folder.name).threads

    def opened_during(self, call):
        """Returns `call(gate)`. Another thread opens the gate if it can run."""
        gate = self.module.Gate()
        finished = threading.Event()

        def open_gate():
            while not finished.is_set():
                if gate.isWaiting():
                    gate.open()
                time.sleep(1e-3)

        thread = threading.Thread(target=open_gate)
        thread.start()
        try:
            return call(gate)
        finally:
            finished.set()
            thread.join()

    def test_other_threads_run(self):
        """Another thread can run during each annotated call."""
        module = self.module
        for name, call in {
                'method': lambda gate: gate.wait(60),
                'adapter': lambda gate: gate.waitForName(60, 'open') == 'open',
                'template': lambda gate: gate.waitForValueInt(60, 1) == 1,
                'static method': lambda gate: module.Gate.Wait(gate, 60),
                'constructor': lambda gate: module.VisitorInt(gate, 60).passed(),
                'global function': lambda gate: module.waitFor(gate, 60),
        }.items():
            with self.subTest(name):
                self.assertTrue(self.opened_during(call))

    def test_other_threads_wait(self):
        """Other threads still have to wait for a call without annotation."""
        self.assertFalse(
            self.opened_during(lambda gate: gate.waitWithLock(0.1)))

    def test_callback(self):
        """C++ can still call Python functions, and gets their exceptions."""
        self.assertEqual(self.module.callTwice(lambda x: 2 * x, 3), 12)
        with self.assertRaises(ZeroDivisionError):
            self.module.callTwice(lambda x: x // 0, 3)

    def test_print(self):
        """print() needs Python's lock, because it writes to sys.stdout."""
        wrapper = PybindWrapper('print_py', [''], module_template=TEMPLATE)
        content = wrapper.wrap_file(
            'class Foo { @release_gil void print() const; };', 'print_py')
        self.assertIn('.def("print"', content)
        self.assertNotIn('gil_scoped_release', content)

    def test_matlab(self):
        """The MATLAB wrapper ignores the annotation."""
        files = []
        for content in (INTERFACE.read_text(),
                        re.sub('@release_gil', '', INTERFACE.read_text())):
            with tempfile.TemporaryDirectory() as folder:
                source = Path(folder) / 'threads.i'
                source.write_text(content)
                output = Path(folder) / 'output'
                output.mkdir()
                MatlabWrapper(module_name='threads',
                              top_module_namespace=['threads'],
                              ignore_classes=['']).wrap([str(source)],
                                                        path=str(output))
                files.append({
                    path.relative_to(output): path.read_text()
                    for path in output.rglob('*') if path.is_file()
                })
        self.assertTrue(files[0])
        self.assertEqual(*files)

    def test_misplaced(self):
        """It's an error in front of anything that can't be called."""
        for content in ('@release_gil class Foo {};',
                        'class Foo { @release_gil int value; };',
                        'class Foo { @release_gil enum Kind { A }; };'):
            with self.subTest(content):
                with self.assertRaisesRegex(
                        InterfaceParseError,
                        "'@release_gil' can only be applied to a constructor"):
                    Module.parse_string(content)


if __name__ == '__main__':
    unittest.main()

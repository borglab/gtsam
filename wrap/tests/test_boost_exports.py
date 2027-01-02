"""Private, per-extension Boost registrations from a single interface."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from gtwrap.pybind_wrapper import PybindWrapper

# Only generates the code, so this needs neither pybind11 nor Boost.
CMAKE_LISTS = """
cmake_minimum_required(VERSION 3.22)
project(example CXX)
set(CMAKE_MODULE_PATH ${WRAP}/cmake)
set(PYBIND_WRAP_SCRIPT ${WRAP}/scripts/pybind_wrap.py)
include(PybindWrap)
set(PYTHON_EXECUTABLE ${PYTHON})
function(pybind11_add_module target sources)
  add_library(${target} OBJECT ${sources})
endfunction()
foreach(interface main model)
  file(WRITE ${CMAKE_BINARY_DIR}/example/preamble/${interface}.h "")
  file(WRITE ${CMAKE_BINARY_DIR}/example/specializations/${interface}.h "")
endforeach()
set(main ${CMAKE_SOURCE_DIR}/main.i)
set(model ${CMAKE_SOURCE_DIR}/model.i)
pybind_wrap(example_py "${main};${model}" main.cpp example "" ""
            ${WRAP}/tests/pybind_wrapper.tpl "" "" ON
            BOOST_EXPORTS_FROM ${model} BOOST_EXPORT_NAMESPACE example::model)
"""


class TestBoostExports(unittest.TestCase):
    template = Path(__file__).with_name('pybind_wrapper.tpl').read_text()
    interface = """
namespace example {
namespace model {
class A { void serialize() const; };
class B { void serializable() const; };
class Ignored { void serializable() const; };
class Plain {};
namespace nested {
template<T, U> class Pair {};
@serializable typedef example::model::nested::Pair<int, double> IntDouble;
}
}
namespace models {
class Other { void serializable() const; };
}
}
"""

    def generate(self, namespace):
        wrapper = PybindWrapper('example', [''], use_boost_serialization=True,
                                ignore_classes=['example::model::Ignored'],
                                module_template=self.template,
                                boost_export_namespace=namespace)
        code = wrapper.wrap_file(self.interface, 'model', source_name='model.i')
        return code, wrapper.boost_headers

    def test_split(self):
        code, headers = self.generate('example::model')
        keys = headers['model_boost_keys.h']
        impl = headers['model_boost_implement.h']
        self.assertIn('#include "model_boost_implement.h"', code)
        self.assertIn('#include "model_boost_keys.h"', impl)
        self.assertIn('BOOST_CLASS_EXPORT(example::models::Other)', code)
        self.assertNotIn('BOOST_CLASS_EXPORT(example::model::', code)
        self.assertEqual(keys.count('BOOST_CLASS_EXPORT_KEY('), 3)
        self.assertEqual(impl.count('BOOST_CLASS_EXPORT_IMPLEMENT('), 3)
        legacy, no_headers = self.generate(None)
        self.assertFalse(no_headers)
        for name in ('example::model::A', 'example::model::B',
                     'examplemodelnestedPairintdouble'):
            self.assertIn(f'BOOST_CLASS_EXPORT({name})', legacy)
            self.assertIn(f'BOOST_CLASS_EXPORT_KEY({name})', keys)
            self.assertIn(f'BOOST_CLASS_EXPORT_IMPLEMENT({name})', impl)
        alias = next(line for line in legacy.splitlines()
                     if line.startswith('typedef ') and 'Pairintdouble' in line)
        self.assertIn(alias, keys)

    def test_selection_errors(self):
        with self.assertRaisesRegex(ValueError, 'No serializable classes'):
            self.generate('example::missing')
        with self.assertRaisesRegex(ValueError, 'namespace'):
            self.generate('example::')
        with self.assertRaisesRegex(ValueError, 'serialization enabled'):
            PybindWrapper('example', boost_export_namespace='example')

    @unittest.skipUnless(shutil.which('cmake') and shutil.which('make'),
                         'needs CMake and make')
    def test_make_keeps_unchanged_headers(self):
        """With a new time, every file that includes them would recompile."""
        with tempfile.TemporaryDirectory() as folder:
            source, build = Path(folder), Path(folder) / 'build'
            (source / 'CMakeLists.txt').write_text(CMAKE_LISTS)
            (source / 'main.i').write_text('class Main {};')
            (source / 'model.i').write_text(self.interface)

            def cmake(*args):
                subprocess.run(['cmake', *map(str, args)], check=True,
                               stdout=subprocess.DEVNULL)

            cmake('-G', 'Unix Makefiles', '-S', source, '-B', build,
                  f'-DWRAP={Path(__file__).resolve().parents[1]}',
                  f'-DPYTHON={sys.executable}')
            cmake('--build', build, '--target', 'pybind_wrap_example')

            # Let the outputs look older than model.i and generate them again.
            outputs = [build / name for name in (
                'model.cpp', 'model_boost_keys.h', 'model_boost_implement.h')]
            old = 1_000_000_000
            for output in outputs:
                os.utime(output, (old, old))
            cmake('--build', build, '--target', 'pybind_wrap_example')
            times = [output.stat().st_mtime for output in outputs]
            self.assertGreater(times[0], old)
            self.assertEqual(times[1:], [old, old])

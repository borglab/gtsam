"""Compiles the code of the Python wrapper, for tests that have to call it."""

import importlib.util
import os
import os.path as osp
import shlex
import subprocess
import sys
import sysconfig

from gtwrap.pybind_wrapper import PybindWrapper

TEST_DIR = osp.dirname(osp.realpath(__file__))
TEMPLATE = """#include <pybind11/pybind11.h>

{includes}

using namespace std;
namespace py = pybind11;

{submodules}

{declaration_module_def} {{
{wrapped_declarations}
}}

{binding_module_def} {{
{wrapped_bindings}
}}

{module_def} {{
{module_init}
}}
"""


def compile_module(interface_file, folder, **options):
    """
    Wraps an interface file from `tests/fixtures`, compiles it in `folder` and
    returns the Python module.
    """
    name = osp.splitext(interface_file)[0] + '_py'
    fixtures = osp.join(TEST_DIR, 'fixtures')
    source = osp.join(folder, name + '.cpp')
    PybindWrapper(name, [''], module_template=TEMPLATE,
                  **options).wrap([osp.join(fixtures, interface_file)], source)

    output = osp.join(folder, name + sysconfig.get_config_var('EXT_SUFFIX'))
    link = (['-bundle', '-undefined', 'dynamic_lookup']
            if sys.platform == 'darwin' else ['-shared', '-fPIC', '-pthread'])
    command = [
        *shlex.split(os.environ.get('CXX', 'c++')), '-std=c++14', '-O0',
        '-fvisibility=hidden', *link,
        '-I', osp.join(TEST_DIR, '..', 'pybind11', 'include'),
        '-I', sysconfig.get_paths()['include'],
        '-I', fixtures, source, '-o', output,
    ]  # yapf: disable
    result = subprocess.run(command,
                            capture_output=True,
                            text=True,
                            check=False)
    if result.returncode != 0:
        raise AssertionError(result.stderr)

    spec = importlib.util.spec_from_file_location(name, output)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # For pickle
    spec.loader.exec_module(module)
    return module

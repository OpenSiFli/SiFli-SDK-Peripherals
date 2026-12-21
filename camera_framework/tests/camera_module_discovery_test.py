#!/usr/bin/env python3
"""Exercise choice discovery and real SCons variant paths without a target board."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import kconfiglib

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = Path('sf-pkgs/full_deploy/host/camera_framework/0.0.1')

# Only the SDK group/environment API is stubbed. SCons evaluates all package
# scripts, including Return(), Glob(), and the nested variant directories.
BUILDING = '''
import json
from pathlib import Path
from SCons.Script import File, Environment

enabled = set(json.loads(Path('enabled.json').read_text()))
env = Environment(tools=[])

def GetDepend(key):
    return key in enabled

def GetCurrentDir():
    return str(Path(File('SConscript').rfile().abspath).parent)

def GetCurrentEnv():
    return env

def DefineGroup(name, src, depend, **params):
    if not all(map(GetDepend, depend)):
        return []
    env.AppendUnique(CPPDEFINES=params.get('LOCAL_CPPDEFINES', []))
    return src
'''
SCONSTRUCT = '''
from pathlib import Path
import json
import building
root = Path('sf-pkgs/full_deploy/host/camera_framework/0.0.1').resolve()
nodes = SConscript(str(root / 'SConscript'), variant_dir='build/sf-pkgs/camera_framework', duplicate=0)
paths = [Path(n.rfile().abspath).relative_to(root).as_posix() for n in nodes]
Path('result.json').write_text(json.dumps([paths, list(building.env.get('CPPDEFINES', []))]))
Default(Alias('check', []))
'''


def build(work, enabled, error=None):
    (work / 'enabled.json').write_text(json.dumps(sorted(enabled)))
    result = subprocess.run([sys.executable, '-m', 'SCons', '-Q', '-n'], cwd=work,
                            env=dict(os.environ, SIFLI_SDK=str(work)),
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if error:
        assert result.returncode and error in result.stdout, result.stdout
        return
    assert result.returncode == 0, result.stdout
    return json.loads((work / 'result.json').read_text())


def select(work, module):
    config = kconfiglib.Kconfig(str(work / 'Kconfig'), warn=False)
    config.syms['PKG_USING_CAMERA_FRAMEWORK'].set_value(2)
    choice = config.named_choices['CAMERA_MODULE']
    assert choice.selection.name == 'CAMERA_MODULE_OV2640_DVP'
    config.syms['CAMERA_MODULE_' + module].set_value(2)
    assert choice.selection.name == 'CAMERA_MODULE_' + module
    return {s.name for s in config.unique_defined_syms if s.str_value == 'y'}


def main(work):
    package = work / PACKAGE
    shutil.copytree(ROOT / 'core', package / 'core')
    for name in ('SConscript', 'Kconfig'):
        shutil.copyfile(ROOT / name, package / name)
    # Only the camera modules are under test, not the independent codec builds.
    (package / 'software').mkdir()
    (package / 'software/Kconfig').touch()
    (package / 'software/SConscript').write_text("group = []\nReturn('group')\n")
    (work / 'building.py').write_text(BUILDING)
    (work / 'SConstruct').write_text(SCONSTRUCT)
    (work / 'Kconfig').write_text('config SOC_SF32LB57X\n    def_bool y\n'
                                 'config BSP_USING_BT656\n    bool\n'
                                 'config BSP_USING_ARK7128\n    def_bool BSP_USING_BT656\n'
                                 f'source "{package.as_posix()}/Kconfig"\n')
    sdk = work / 'customer/peripherals/camera/bt656'
    sdk.mkdir(parents=True)
    (sdk / 'bt656.h').touch()
    assert build(work, set()) == [[], []]

    # Add both a sensor and a bus without touching either root entry point.
    sensor = package / 'core/driver/dummy'
    bus = package / 'core/bus/data/dummy'
    control = package / 'core/bus/control/dummy'
    for folder in (sensor, bus, control):
        folder.mkdir()
        (folder / 'dummy.c').touch()
    (sensor / 'Kconfig.module').write_text('''config CAMERA_MODULE_DUMMY_DVP
    bool "Dummy DVP"
    select SENSOR_USING_DUMMY
    select CAMERA_USING_DVP
''')
    (sensor / 'Kconfig').write_text('config SENSOR_USING_DUMMY\n    bool\n    select CAMERA_USING_DUMMY_CONTROL\n')
    (control / 'Kconfig').write_text('config CAMERA_USING_DUMMY_CONTROL\n    bool\n')
    (control / 'SConscript').write_text('''from building import *
group = DefineGroup('DummyControl', Glob('*.c'), depend=['CAMERA_USING_DUMMY_CONTROL'])
Return('group')
''')
    (sensor / 'SConscript').write_text('''from building import *
group = DefineGroup('Dummy', Glob('*.c'), depend=['SENSOR_USING_DUMMY'])
Return('group')
''')
    (bus / 'Kconfig.module').write_text('''config CAMERA_MODULE_DUMMY_NEW
    bool "Dummy with new transport"
    select SENSOR_USING_DUMMY
    select CAMERA_USING_DUMMY
''')
    (bus / 'Kconfig').write_text('config CAMERA_USING_DUMMY\n    bool\n    select CAMERA_CONFIG_VALID\n')
    (bus / 'SConscript').write_text('''from building import *
bus_type = 'BUS_TYPE_GENERIC'
group = DefineGroup('DummyBus', Glob('*.c'), depend=['CAMERA_USING_DUMMY'])
Return('group', 'bus_type')
''')
    for module, driver, backend, kind in (
        ('DUMMY_NEW', 'dummy', 'dummy', 'GENERIC'),
        ('DUMMY_DVP', 'dummy', 'dcmi', 'DVP'),
        ('OV2640_DVP', 'ov2640', 'dcmi', 'DVP'),
        ('OV2640_ARDUCAM_FIFO', 'ov2640', 'arducam_fifo', 'ARDUCAM_FIFO'),
        ('GC032A_DVP', 'gc032a', 'dcmi', 'DVP'),
        ('GC032A_SERIAL2BIT', 'gc032a', 'dcmi', 'SERIAL_2BIT'),
        ('BF30A2_SPI_STREAM', 'bf30a2', 'spi_stream', 'SPI_STREAM'),
        ('ARK7128_BT656', 'ark7128', 'bt656', 'BT656'),
    ):
        paths, defines = build(work, select(work, module))
        assert defines == ['CAMERA_BUS_TYPE=BUS_TYPE_' + kind], (module, defines)
        dirs = {Path(p).parent.as_posix() for p in paths}
        expected = {'core/driver/' + driver, 'core/bus/data/' + backend}
        if driver == 'dummy':
            expected.add('core/bus/control/dummy')
        elif driver != 'ark7128':
            expected.add('core/bus/control/sccb')
        assert dirs - {'core/handle', 'core/driver', 'core/bus/data', 'core/bus/control', 'core'} == expected, (module, paths)
        assert len(paths) == len(set(paths))

    for folder in (sensor, bus, control):
        assert folder.resolve().is_relative_to(package.resolve())
        shutil.rmtree(folder)
    dvp = select(work, 'OV2640_DVP')
    build(work, dvp)
    build(work, dvp - {'SENSOR_USING_OV2640'}, 'exactly one camera sensor')
    build(work, dvp | {'SENSOR_USING_GC032A'}, 'exactly one camera sensor')
    build(work, dvp | {'CAMERA_USING_SERIAL'}, 'only one DCMI interface')
    build(work, dvp | {'CAMERA_USING_SPI_STREAM'}, 'exactly one camera data interface')
    build(work, dvp - {'CAMERA_USING_DVP'}, 'exactly one camera data interface')
    build(work, dvp - {'CAMERA_CONFIG_VALID'}, 'Unsupported camera configuration')
    bt656 = select(work, 'ARK7128_BT656')
    build(work, bt656 - {'BSP_USING_ARK7128'}, 'BSP_USING_ARK7128')
    build(work, bt656 | {'BSP_USING_DCMI'}, 'DCMI interrupt')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        main(Path(directory))
    print('camera_module_discovery_test: PASS')

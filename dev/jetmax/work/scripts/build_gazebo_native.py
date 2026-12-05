"""Build the synchronous Gazebo readback module in an explicit private output directory."""
import argparse
from pathlib import Path
import os
import subprocess
import sysconfig


def compile_native(out):
    root = Path(os.environ.get('JETMAX_GZ_PREFIX', '/'))
    ros = root / 'opt/ros/jazzy'
    vendors = sorted(set(Path('/opt/ros/jazzy/opt').glob('*_vendor'))
                     | set((ros / 'opt').glob('*_vendor')))
    includes = [p for v in vendors for p in (v / 'include/gz').glob('*') if p.is_dir()]
    includes += [root / 'usr/include', Path('/usr/include/eigen3'),
                 Path(sysconfig.get_paths()['include'])]
    libs = [v / 'lib' for v in vendors] + [root / 'usr/lib/x86_64-linux-gnu']
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).with_name('gazebo_native.cpp')
    module = out / ('_gazebo_native' + sysconfig.get_config_var('EXT_SUFFIX'))
    command = ['c++', '-std=c++17', '-O2', '-fPIC', '-shared', '-fvisibility=hidden', *[f'-I{p}' for p in includes], str(
        source), *[f'-L{p}' for p in libs], '-lgz-sim8', '-lgz-msgs10', '-l:libprotobuf.so.32', '-o', str(module)]
    subprocess.run(command, check=True)
    return module


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('output', type=Path)
    print(compile_native(p.parse_args().output))

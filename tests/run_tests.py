"""Build/run the real C++ tracking tests and Python viewer/calibration tests.

python tests/run_tests.py [--simulate]
Uses MSVC on Windows, or CXX/c++ elsewhere. No camera or board required.
"""
import argparse
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / '.build'


def compiler_environment():
    env = os.environ.copy()
    if os.name != 'nt':
        compiler = shlex.split(env.get('CXX', 'c++'))
        return compiler, env, False
    if shutil.which('cl'):
        return ['cl'], env, True
    installer = Path(env.get('ProgramFiles(x86)', r'C:\Program Files (x86)')) / 'Microsoft Visual Studio/Installer/vswhere.exe'
    installation = None
    if installer.exists():
        found = subprocess.run([str(installer), '-latest', '-products', '*', '-requires',
                                'Microsoft.VisualStudio.Component.VC.Tools.x86.x64', '-property', 'installationPath'],
                               check=True, capture_output=True, text=True).stdout.strip()
        if found:
            installation = Path(found)
    if installation is None:
        candidate = Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community')
        if candidate.exists():
            installation = candidate
    if installation is None:
        raise RuntimeError('Install Visual Studio C++ Build Tools, or run from a Developer Command Prompt.')
    vcvars = installation / 'VC/Auxiliary/Build/vcvars64.bat'
    # Only a verified, local Visual Studio script is passed to cmd; compiler
    # invocations below use argument arrays, never interpolated shell commands.
    environment_script = BUILD / 'msvc_env.cmd'
    environment_script.write_text(f'@echo off\ncall "{vcvars}" >nul\nif errorlevel 1 exit /b 1\nset\n', encoding='utf-8')
    result = subprocess.run(['cmd', '/d', '/c', environment_script.name], cwd=BUILD,
                            check=True, capture_output=True, text=True, errors='replace')
    for line in result.stdout.splitlines():
        if '=' in line and not line.startswith('='):
            key, value = line.split('=', 1)
            for previous_key in list(env):
                if previous_key.lower() == key.lower():
                    del env[previous_key]
            env[key] = value
    search_path = next(value for key, value in env.items() if key.lower() == 'path')
    compiler_path = shutil.which('cl', path=search_path)
    if compiler_path is None:
        raise RuntimeError('Visual Studio environment did not expose cl.exe.')
    return [compiler_path], env, True


def build_cpp(source, name, compiler, env, msvc):
    target = BUILD / (name + ('.exe' if os.name == 'nt' else ''))
    if msvc:
        command = compiler + ['/nologo', '/EHsc', '/std:c++14', '/W4', '/WX', '/permissive-',
                              '/I' + str(ROOT / 'tests/stubs'),
                              str(source), '/Fe:' + str(target), '/Fo:' + str(BUILD / (name + '.obj'))]
    else:
        command = compiler + ['-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-I', str(ROOT / 'tests/stubs'), str(source), '-o', str(target)]
    subprocess.run(command, cwd=BUILD, env=env, check=True)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulate', action='store_true', help='also generate actual C++ controller replay data')
    args = parser.parse_args()
    BUILD.mkdir(exist_ok=True)
    compiler, env, msvc = compiler_environment()
    for source in ('test_tracking_core', 'test_tracking_motion', 'test_joint_feedback', 'test_tracking_firmware',
                   'test_tracking_s3', 'test_board_test_control', 'test_servo_tracker',
                   'test_servo_tracker_quickstart', 'test_servo_tracker_direct', 'test_arm_tracker',
                   'test_arm_tracker_pretuned'):
        target = build_cpp(ROOT / 'tests' / (source + '.cpp'), source, compiler, env, msvc)
        subprocess.run([str(target)], cwd=ROOT, check=True)
    subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-p', 'test_*.py'], cwd=ROOT, check=True)
    if args.simulate:
        target = build_cpp(ROOT / 'tools/tracking_simulator.cpp', 'tracking_simulator', compiler, env, msvc)
        replay = BUILD / 'simulation.txt'
        with replay.open('w', encoding='ascii') as output:
            subprocess.run([str(target)], stdout=output, check=True)
        print(f'Replay generated: {replay}')
    print('All software checks passed. Hardware validation remains separate.')


if __name__ == '__main__':
    main()

"""Verify SELENE from a checkout or source ZIP. No network, DDS or MATLAB required."""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
ARCHIVE = ROOT/'documentation/evidence/v5'


def run(*args, cwd=ROOT):
    print(' +', ' '.join(str(a) for a in args), flush=True)
    subprocess.run(args, cwd=cwd, check=True)


def verify(full=False):
    for exe in ('c++','cmake','ctest','node','git'):
        if not shutil.which(exe):
            raise SystemExit(f'Missing prerequisite on PATH: {exe}')
    py = sys.executable
    with tempfile.TemporaryDirectory(prefix='selene-verification-') as tmp:
        scratch = Path(tmp)
        build = scratch/'build'
        run(py,'-m','unittest','discover','-s','tests','-p','test*.py','-v')
        run(py,'tools/test_audit.py')
        run(py,'tools/audit_v4.py')
        run(py,'tools/physics5_validate.py')
        run(py,'ros2_ws/tests/offline.py','--out',scratch/'ros-offline.csv')
        for name in ('ros-offline.csv','ros-route.csv','ros-drive.csv'):
            if (scratch/name).read_bytes() != (ARCHIVE/name).read_bytes():
                raise SystemExit(f'ROS offline replay changed {name}. Inspect floating point or platform differences.')
        run('cmake','-S','portable','-B',build)
        run('cmake','--build',build)
        run('ctest','--output-on-failure',cwd=build)
        for file in ('viewer.js','viewer.check.js','telemetry.js'):
            run('node','--check',ROOT/'docs'/file)
        run('node','tools/replay5_check.js')
        if full:
            run(py,'tools/spin5.py','--full')
            run(py,'tools/factorial5.py','--out',scratch/'navigation')
            # Raw decimal strings can differ across hosts. Compare the rounded analysis.
            import json
            if json.loads((scratch/'navigation/factorial.json').read_text()) != json.loads(
                    (ARCHIVE/'factorial.json').read_text()):
                raise SystemExit('Factorial analysis changed after regeneration')
    print('Portable verification passed.')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--full',action='store_true',help='also regenerate all primary spin and factorial drives')
    verify(p.parse_args().full)

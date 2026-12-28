"""Build an isolated Python 3.11 application directory from a trusted mounted 10.1 root.
Run on 20.8 as the app user. Never replace host libraries or modify the source.
"""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]
# Prebuilt Cython extensions use CPython 3.11. Keep runtime packages and their
# metadata together, excluding build tools and offline training packages.
EXCLUDE = """__pycache__ *.pyc *.a torch torch.libs functorch torchgen sympy onnx casadi
SCons Cython mypy sphinx jedi pip poetry babel PyQt5 IPython pytest* _pytest
hypothesis virtualenv networkx pylint astroid docutils""".split()


def build(root, dest):
  if (root/'VERSION').read_text().strip() != '10.1' or Path('/VERSION').read_text().strip() != '20.8':
    raise RuntimeError('Expected a 10.1 source and a 20.8 host')
  dest.mkdir(mode=0o700)
  src = root/'usr/local/pyenv/versions/3.11.4'
  libs = dest/'lib'
  libs.mkdir()
  (dest/'bin').mkdir()
  shutil.copy2(src/'bin/python3.11', dest/'bin/python3.11')
  for name in ('python', 'python3'):
    (dest/'bin'/name).symlink_to('python3.11')
  shutil.copy2(src/'lib/libpython3.11.so.1.0', libs)
  subprocess.run(['rsync', '-a', '--safe-links', *['--exclude='+s for s in EXCLUDE],
                  src/'lib/python3.11', libs], check=True)
  # The MPC imports the CasADi core, without the optional solver plugins.
  casadi = Path('python3.11/site-packages/casadi')
  (libs/casadi).mkdir()
  for name in ('__init__.py', 'casadi.py', '_casadi.so', 'libcasadi.so.3.7'):
    shutil.copy2(src/'lib'/casadi/name, libs/casadi)
  for path in (libs/'python3.11').rglob('*.so'):
    if not path.is_symlink():
      subprocess.run(['strip', '--strip-debug', path], check=True)
  subprocess.run(['strip', '--strip-debug', libs/'libpython3.11.so.1.0'], check=True)
  # Resolve only absent SONAMEs. In particular keep the host loader and libc.
  sources = [root/'usr/lib/aarch64-linux-gnu', root/'usr/local/lib', root/'usr/lib']
  def add(name):
    if not re.fullmatch(r'lib[\w.+-]+', name) or (libs/name).exists():
      raise RuntimeError('Cannot resolve '+name)
    for source in sources:
      if (source/name).is_file():
        shutil.copy2(source/name, libs/name)
        return
    raise FileNotFoundError(name)

  for name in ['libOmxVenc.so', 'libOpenCL.so.1', 'libCB.so']:
    add(name)
  targets = [REPO/f for f in ('system/camerad/camerad','system/loggerd/encoderd','selfdrive/ui/ui-abrasax',
             'selfdrive/pandad/pandad','selfdrive/locationd/locationd','system/sensord/sensord',
             'selfdrive/navd/mapsd','system/ubloxd/ubloxd','msgq/ipc_pyx.so')]
  targets += list((libs/'python3.11/lib-dynload').glob('*.so'))
  env = dict(os.environ, LD_LIBRARY_PATH=str(libs))
  while True:
    out = subprocess.run(['ldd', *targets, *libs.glob('*.so*')], env=env, text=True, capture_output=True)
    missing = set(re.findall(r'^\s*(\S+) => not found', out.stdout, re.M))
    if not missing:
      out.check_returncode()
      break
    for name in sorted(missing):
      add(name)
  print('Built', dest)


if __name__ == '__main__':
  build(Path(sys.argv[1]), Path(sys.argv[2]).absolute())

"""Compare this development checkout with RagePilot and optional installed comma files."""
import argparse
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BRANCH = 'RagePilot'
ACCESSORY = 'tools/orange_pi'
COCKPIT = ('system/manager/screenless_controls.py',
           'selfdrive/frogpilot/fleetmanager/static/settings.js',
           'selfdrive/frogpilot/fleetmanager/static/cockpit.js',
           'selfdrive/frogpilot/fleetmanager/templates/index.html')


def git(*args):
  return subprocess.check_output(['git', '-C', ROOT, *args], text=True, timeout=30,
                                 env={**os.environ, 'GIT_TERMINAL_PROMPT': '0'}).strip()


def installed_files(destination):
  files = git('ls-tree', '-r', '--name-only', 'HEAD', '--', ACCESSORY, *COCKPIT).splitlines()
  if not set(COCKPIT).issubset(files) or not files:
    raise SystemExit('Cockpit sources missing from Git')
  for name in files:
    src, dest = ROOT / name, destination / name
    if not src.is_file() or not dest.is_file() or dest.is_symlink() or src.read_bytes() != dest.read_bytes():
      raise SystemExit('Missing or different installed file: ' + name)
    if os.access(src, os.X_OK) != os.access(dest, os.X_OK):
      raise SystemExit('Executable flag differs: ' + name)
  if (destination / ACCESSORY / 'apex').exists():
    raise SystemExit('Obsolete second copy of the protocol in the comma install')
  return len(files)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--offline', action='store_true', help='Use the last fetched origin revision')
  parser.add_argument('--installed', type=Path, help='Also check the installed accessory and cockpit files on the comma')
  args = parser.parse_args()
  if git('remote', 'get-url', 'origin').removesuffix('.git') not in (
      'https://github.com/magus-warrior/RagePilot', 'git@github.com:magus-warrior/RagePilot'):
    raise SystemExit('Unexpected repository. Check origin.')
  ref = 'refs/heads/' + BRANCH
  if git('symbolic-ref', 'HEAD') != ref:
    raise SystemExit('Expected the RagePilot branch')
  head = git('rev-parse', 'HEAD')
  expected = git('rev-parse', 'origin/' + BRANCH) if args.offline else git('ls-remote', '--exit-code', 'origin', ref).split()[0]
  if head != expected:
    raise SystemExit('Revision differs from origin/RagePilot. Review outstanding commits before syncing.')
  if git('status', '--porcelain', '--', ACCESSORY, *COCKPIT):
    raise SystemExit('Local Apex Vision or cockpit changes are present. Review git status.')
  print('RagePilot', head, 'matches', 'last fetch' if args.offline else 'GitHub')
  if args.installed:
    count = installed_files(args.installed)
    print(count, 'installed files match the source tree on disk. Running processes are checked separately.')


if __name__ == '__main__':
  main()

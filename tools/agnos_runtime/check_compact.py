"""Verify application-local dependencies and synthetic dashcam writes offline."""
import ctypes
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from cereal import log, messaging
from openpilot.system.loggerd.dashcam import Recorder, segments


def main():
  if Path(sys.prefix) != Path('/data/ragepilot-port/native') or Path('/VERSION').read_text().strip() != '20.8':
    raise RuntimeError('Unexpected runtime')
  for name in ('libOpenCL.so', 'libCB.so', 'libOmxVenc.so'):
    ctypes.CDLL(name)
  with TemporaryDirectory(dir='/data/ragepilot-port') as temp:
    root = Path(temp)
    recorder = Recorder(root)
    for i in range(40):
      event = messaging.new_message('roadEncodeData')
      packet = event.roadEncodeData
      packet.idx.encodeId = i
      if i == 0:
        packet.idx.flags = 8
        packet.header = b'header'
      packet.data = bytes([i])
      with log.Event.from_bytes(event.to_bytes()) as decoded:
        recorder.push(decoded.roadEncodeData)
    recorder.close()
    info, = segments(root)
    data = (root / (info['id'] + '.hevc')).read_bytes()
    if not info['closed'] or info['frames'] != 40 or data != b'header' + bytes(range(40)):
      raise RuntimeError('Synthetic segment mismatch')
  print('Compact runtime and 40 synthetic dashcam packets OK')


if __name__ == '__main__':
  main()

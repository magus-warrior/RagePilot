"""Private Pi replay. Reuse the installed sandbox and pinned detector on one or three cores."""
import argparse
import json
import os
import resource
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, closing
from pathlib import Path

SIZE = (1928, 1208)
# Overlap across the optical axis. Keep cropped objects away from tile boundaries.
WINDOWS = ((0, 0, *SIZE), (0, 324, 1064, 1064), (864, 324, 1928, 1064))


# Zoomed crops keep full-frame measurements identical. Only the two secondary
# views change. Never treat a crop border as a measured edge of a vehicle.
def windows(width):
  if not width:
    return WINDOWS
  if not 512 <= width <= SIZE[0] or width % 2:
    raise ValueError('Expected an even crop width in 512..1928')
  height = min(740, width * 3 // 4)
  y = (SIZE[1] - height) // 2 + 70
  return (WINDOWS[0], (0, y, width, y+height), (SIZE[0]-width, y, SIZE[0], y+height))


class ParallelInput:
  """Start side views at RGB availability while the primary view resizes.

  inputs() prefetches exactly one frame, so the futures below stay bounded.
  Each detector runs in its own thread and processes pictures in order.
  """
  def __init__(self, detector, extra, resize):
    self.detector = detector
    self.color = detector.color
    self.resize = resize
    self.extra = extra
    self.next_index = 0

  def prepare(self, rgb):
    i = self.next_index
    self.next_index += 1
    if rgb.shape[:2] != SIZE[::-1]:
      raise ValueError('Expected full-resolution road camera')
    tensor = self.resize.submit(self.detector.prepare, rgb)
    tiles = []
    for pool, task in self.extra:
      crop = self.resize.submit(task.crop, rgb)
      tiles.append(pool.submit(task.run, i, crop))
    return i, tensor, tiles


class Pass:
  def __init__(self, make, slot, width=0):
    from vision.rockchip import call
    from vision.tracking import Tracker
    self.detector = make()
    self.window = windows(width)[slot]
    self.slot = slot
    self.vehicles = bool(width and slot)
    self.tracker = Tracker()
    rt = self.detector.runtime
    try:
      if slot:
        # RKNN_NPU_CORE_1 and RKNN_NPU_CORE_2. Each context has one owner.
        call(rt.lib.rknn_set_core_mask, rt.ctx, 1 << slot)
    except BaseException:
      self.detector.close()
      raise

  def crop(self, rgb):
    x, y, r, b = self.window
    return self.detector.prepare(rgb[y:b, x:r].copy())

  def run(self, index, tensor):
    x, y, r, b = self.window
    boxes = self.detector.infer(tensor.result(), r-x, b-y)
    self.tracker.update((index+1)*50_000_000, boxes)
    out = []
    for t in self.tracker.active.values():
      classes = (2, 5, 7) if self.vehicles else (0, 1) if self.slot else (0, 1, 2, 3, 5, 7, 9, 11)
      if t.cls not in classes or t.score < .25:
        continue
      l, top, u, d = t.box
      if self.slot and (top < 3 or d > b-y-3 or
                        (l < 3 and (not self.vehicles or x > 0)) or
                        (u > r-x-3 and (not self.vehicles or r < SIZE[0]))):
        continue
      coords = [round(float(v)/size, 6) for v, size in zip((l+x, top+y, u+x, d+y), SIZE*2, strict=True)]
      if coords[0] < coords[2] and coords[1] < coords[3]:
        out.append([t.ident, t.cls, round(t.score, 4), *coords])
    return out, int(self.detector.device_us)


def worker(passes, count, width):
  from vision.child import isolate
  from vision.replay_worker import inputs, samples
  from vision.thermal import peak_temp
  big = {4, 5, 6, 7} & os.sched_getaffinity(0)
  if len(big) == 4:
    os.sched_setaffinity(0, big)
  wire, factory = isolate('int8')
  with ExitStack() as stack:
    primary = Pass(factory, 0)
    stack.callback(primary.detector.close)
    extra = []
    for slot in range(1, passes):
      pool = stack.enter_context(ThreadPoolExecutor(1, thread_name_prefix=f'tile-{slot}'))
      task = pool.submit(Pass, factory, slot, width).result()
      stack.callback(lambda pool=pool, task=task: pool.submit(task.detector.close).result())
      extra.append((pool, task))
    stream = stack.enter_context(closing(samples('h265', 0, count)))
    resize = stack.enter_context(ThreadPoolExecutor(passes, thread_name_prefix='resize'))
    prepared = stack.enter_context(closing(inputs(ParallelInput(primary.detector, extra, resize), stream, True)))
    start_cpu, begin = time.process_time(), time.monotonic()
    peak = 0
    frames = []
    for index, _, (i, tensor, tiles) in prepared:
      if i != index:
        raise ValueError('Mismatched replay index')
      results = [primary.run(index, tensor)] + [f.result() for f in tiles]
      peak = max(peak, peak_temp())
      frames.append(dict(frame=index, views=[o for o, _ in results], us=[t for _, t in results]))
    dt = time.monotonic()-begin
    if len(frames) != count:
      raise ValueError('Short recording')
    stats = dict(fps=round(count/dt, 2), peak_c=peak, cpu_cores=round((time.process_time()-start_cpu)/dt, 2),
                 max_rss_mib=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024, 2),
                 mean_npu_ms=[round(sum(f['us'][i] for f in frames)/count/1000, 2) for i in range(passes)])
    wire.write(json.dumps(dict(frames=frames, stats=stats), allow_nan=False, separators=(',', ':')).encode())
    wire.flush()


def launch():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('folder', type=Path)
  parser.add_argument('--passes', type=int, choices=[1, 3], default=3)
  parser.add_argument('--count', type=int)
  parser.add_argument('--vehicle-width', default=0, type=int,
                      help='Include vehicles in side views. Width of each crop in pixels.')
  args = parser.parse_args()
  if args.vehicle_width and args.passes != 3:
    parser.error('Vehicle detail needs all three passes')
  views = windows(args.vehicle_width)
  sys.path.insert(0, str(Path.cwd()))
  from partner.clip import protect, source
  from tests.stream_lab import npu_irqs
  from vision.ipc import ROOT, worker_command
  protect()
  expected = json.loads((args.folder/'objects.json').read_bytes())
  count = args.count if args.count is not None else len(expected)
  if not 0 < count <= len(expected) <= 1200:
    raise ValueError('Clip bounds')
  cmd = worker_command(ROOT, 'int8', playback=True)
  if cmd[-5:] != ['/usr/bin/python3', '-EsB', '-m', 'vision.replay_worker', 'int8']:
    raise RuntimeError('Unexpected replay release')
  cmd[-5:] = ['--ro-bind', str(Path(__file__).resolve()), '/app/zoom.py', '/usr/bin/python3', '-EsB', '-m',
              'zoom', 'worker', str(args.passes), str(count), str(args.vehicle_width)]
  before = npu_irqs()
  with source(args.folder/'approach.hevc') as media:
    doc = json.loads(subprocess.check_output(cmd, stdin=media, timeout=60+count*.35))
  doc['stats']['irq_delta'] = [y-x for x, y in zip(before, npu_irqs(), strict=True)]
  if len(doc['frames']) != count:
    raise ValueError('Frame count changed')
  for j, row in enumerate(doc['frames']):
    base = expected[j]
    if (row['frame'] != j or base['frame'] != j or base['size'] != list(SIZE)
        or row['views'][0] != base['objects'] or len(row['views']) != args.passes):
      raise ValueError(f'Full frame disagrees with the original at {j}')
  if args.vehicle_width:
    doc['windows'] = views
  print(json.dumps(doc, allow_nan=False, separators=(',', ':')))


if __name__ == '__main__':
  if sys.argv[1:2] == ['worker']:
    worker(*map(int, sys.argv[2:]))
  else:
    launch()

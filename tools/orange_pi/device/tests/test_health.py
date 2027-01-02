import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

from soak import check
from tools.stability import counters, record


class Health(unittest.TestCase):
    def test_disconnected_wait(self):
        boot = dict(
            headless=True,
            carrier=True,
            ethernet=True,
            ssh=True,
            management=True,
            pid=0,
            waiting_pid=32,
            restarts=0,
            connected=False,
            suspended=0,
            rx=0,
        )
        self.assertEqual(check(boot, None, boot, False), [])
        self.assertIn('receiver unavailable', check(boot, None, boot, True))
        self.assertIn('receiver unavailable', check(boot, None, dict(boot, waiting_pid=0), False))
        self.assertIn('restart', check(boot, None, dict(boot, waiting_pid=33), False))
        self.assertIn('suspend', check(boot, None, dict(boot, suspended=0.8), False))
        current = dict(boot, waiting_pid=0, pid=101, connected=True, rx=500)
        self.assertIn('stalled or reconnected TCP', check(current, current, current, True))
        self.assertEqual(check(current, current, dict(current, rx=509), True), [])

    def test_counters(self):
        self.assertEqual(
            counters("""         CPU0 CPU1
 122:     0   0   2  0   1   0    GICv3 790 Level     rockchip_thermal
 124:     0   1   1   0 rk806 7 Level rk806_vb_low
 125:     0   1   2   0 unrelated
"""),
            {'rockchip_thermal': 3, 'rk806_vb_low': 2},
        )
        self.assertEqual(counters(''), {})

    def test_private_record(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            row = {'max_c': 34, 'events': {}, 'sleep_s': 0}
            with patch('tools.stability.status', return_value=row), redirect_stdout(io.StringIO()):
                record(0, 1, root)
                (path,) = root.iterdir()
                self.assertTrue(json.loads(path.read_bytes())['completed'])
                self.assertEqual(path.stat().st_mode & 0o777, 0o600)
                root.chmod(0o755)
                with self.assertRaises(ValueError):
                    record(0, 1, root)

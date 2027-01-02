import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np

from vision.tracking import Tracker


class Tests(unittest.TestCase):
    def test_tracks(self):
        tracker = Tracker()
        box = np.array([10, 10, 60, 60], float)
        strong = (5, 0.8, box)
        weak = (5, 0.15, box + 3)
        self.assertEqual(tracker.update(0, [weak]), {})
        self.assertEqual(tracker.update(50000000, [strong]), {1: 5})
        self.assertEqual(tracker.update(100000000, [weak]), {1: 5})
        self.assertEqual(tracker.update(150000000, []), {})
        self.assertEqual(tracker.update(200000000, [strong]), {2: 5})
        self.assertEqual(tracker.update(500000000, [strong]), {3: 5})
        self.assertEqual(tracker.update(500000000, [weak]), {})

    def test_local_page(self):
        url = 'http://127.0.0.1:8443/'
        with urlopen(url, timeout=4) as response:
            self.assertIn(b'Comma USB', response.read())
        for req, code in [
            (Request(url, headers={'Host': 'other.local'}), 404),
            (Request(url, method='POST'), 501),
            (Request(url + 'keys'), 404),
        ]:
            with self.assertRaises(HTTPError) as error:
                urlopen(req, timeout=4)
            self.assertEqual(error.exception.code, code)

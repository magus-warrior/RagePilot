import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from cryptography.exceptions import InvalidSignature

from installer import main
from installer.assets import CACHE, specifications
from installer.layout import installed, read_signed, release


class Installer(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name)
        self.prefix = self.base / 'prefix'
        main.safe_dir(self.prefix)
        main.safe_dir(self.prefix / 'versions')

    def build(self, backend):
        for pin in specifications():
            if pin['group'] in (backend, 'web', 'common') and not (CACHE / pin['name']).exists():
                self.skipTest('Private offline kit required for release assembly')
        _, doc, sig = release(backend)
        return main.stage(self.prefix, CACHE, backend, True, doc, sig)

    def test_signed_checkout(self):
        for backend in ('web', 'cpu', 'int8'):
            data, doc, sig = release(backend)
            self.assertEqual(data['backend'], backend)
            with self.assertRaises(InvalidSignature):
                read_signed(doc + b' ', sig)

    def test_invalid_targets(self):
        (self.prefix / 'current').symlink_to('/tmp')
        with self.assertRaises(ValueError):
            main.read_link(self.prefix, 'current')
        (self.prefix / 'previous').touch()
        with self.assertRaises(ValueError):
            main.read_link(self.prefix, 'previous')

    def test_missing_offline_kit(self):
        cache = self.base / 'missing'
        _, doc, sig = release('web')
        with self.assertRaises(FileNotFoundError):
            main.stage(self.prefix, cache, 'web', True, doc, sig)
        self.assertEqual(list((self.prefix / 'versions').iterdir()), [])
        self.assertIsNone(main.read_link(self.prefix, 'current'))

    def test_mode_bytes_and_symlinks(self):
        target = self.prefix / self.build('web')
        asset = target / 'static/app.js'
        original = asset.read_bytes()
        asset.chmod(0o600)
        with self.assertRaises(ValueError):
            installed(target)
        asset.write_bytes(original + b' ')
        asset.chmod(0o400)
        with self.assertRaises(ValueError):
            installed(target)
        asset.chmod(0o600)
        asset.write_bytes(original)
        asset.chmod(0o400)
        extra = target / 'static/extra'
        extra.symlink_to(asset)
        with self.assertRaises(ValueError):
            installed(target)
        extra.unlink()
        (target / 'extra').write_bytes(b'')
        (target / 'extra').chmod(0o400)
        with self.assertRaises(ValueError):
            installed(target)

    def test_restores_selectors_and_recovers_corruption(self):
        before = self.build('web')
        after = self.build('int8')
        prefix = self.prefix

        def selectors():
            return tuple(main.read_link(prefix, key) for key in ('current', 'previous'))

        def fail():
            raise OSError('Simulated failed activation')

        with patch.object(main, 'probe') as check:
            main.select(prefix, before, lambda: None)
            self.assertEqual(selectors(), (before, None))
            check.side_effect = ValueError('Unhealthy detector')
            with self.assertRaises(ValueError):
                main.select(prefix, after, lambda: None)
            self.assertEqual(selectors(), (before, None))
            check.side_effect = None
            with self.assertRaises(OSError):
                main.select(prefix, after, fail)
            self.assertEqual(selectors(), (before, None))
            main.select(prefix, after, lambda: None)
            self.assertEqual(selectors(), (after, before))
            (prefix / after / 'rk/graph.rknn').unlink()
            with self.assertRaises(ValueError):
                main.verify_selected(prefix, after)
            main.select(prefix, before, lambda: None, recover=True)
            self.assertEqual(selectors(), (before, None))
            main.verify_selected(prefix, before)

    def test_skip_unrelated_units(self):
        units = self.base / 'user'
        units.mkdir()
        protected = units / 'ragepilot-setup.service'
        protected.symlink_to('/unrelated/service')
        old = units / 'ragepilot-status.service'
        old.symlink_to(self.base / 'vision-pi' / old.name)
        with patch.object(main, 'HOME', self.base), patch.object(main, 'UNITS', units):
            self.assertEqual(main.manage_web(self.prefix, False), [])
            plan = main.manage_web(self.prefix, True)
            self.assertEqual([r[0] for r in plan], [old])
            self.assertEqual(os.readlink(protected), '/unrelated/service')
            with patch.object(main, 'services', side_effect=[OSError('activation failure'), None]):
                with self.assertRaises(OSError):
                    main.set_units(plan)
            self.assertEqual(os.readlink(old), str(self.base / 'vision-pi' / old.name))
            self.assertFalse(os.path.lexists(units / 'default.target.wants' / old.name))

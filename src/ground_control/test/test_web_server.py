"""Unit tests for ground_control.web_server bundle freshness & auto-build."""

import os
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

_GC_ROOT = str(Path(__file__).resolve().parents[1])
if _GC_ROOT not in sys.path:
    sys.path.insert(0, _GC_ROOT)

from ground_control import web_server  # noqa: E402


class TestWebServerBundleSync(unittest.TestCase):
    def test_dist_needs_build_detects_missing_and_stale_sources(self) -> None:
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            portal = Path(tmp) / 'web_portal'
            (portal / 'src').mkdir(parents=True)
            (portal / 'package.json').write_text('{}', encoding='utf-8')
            src_file = portal / 'src' / 'App.tsx'
            src_file.write_text('v1', encoding='utf-8')

            # Missing dist/index.html -> needs build
            self.assertTrue(web_server._dist_needs_build(portal))

            # Fresh dist/index.html newer than src -> up to date
            (portal / 'dist').mkdir()
            dist_idx = portal / 'dist' / 'index.html'
            dist_idx.write_text('<html></html>', encoding='utf-8')
            now = time.time()
            os.utime(src_file, (now - 10, now - 10))
            os.utime(dist_idx, (now, now))
            self.assertFalse(web_server._dist_needs_build(portal))

            # Newer source file (e.g., git pull) -> stale, needs rebuild
            os.utime(src_file, (now + 5, now + 5))
            self.assertTrue(web_server._dist_needs_build(portal))

    def test_ensure_dist_built_runs_npm_ci_and_build_on_fresh_clone(self) -> None:
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            portal = Path(tmp) / 'web_portal'
            (portal / 'src').mkdir(parents=True)
            (portal / 'package.json').write_text('{}', encoding='utf-8')
            (portal / 'package-lock.json').write_text('{}', encoding='utf-8')
            (portal / 'src' / 'App.tsx').write_text('v1', encoding='utf-8')

            calls = []

            def fake_run(cmd, cwd=None, check=True, timeout=None):
                calls.append((cmd, cwd))
                if cmd[-1] == 'build':
                    (portal / 'dist').mkdir(exist_ok=True)
                    (portal / 'dist' / 'index.html').write_text('<html></html>', encoding='utf-8')

            with patch('ground_control.web_server.shutil.which', return_value='/usr/bin/npm'), \
                 patch('ground_control.web_server.subprocess.run', side_effect=fake_run):
                ok = web_server._ensure_dist_built(portal)

            self.assertTrue(ok)
            self.assertEqual([c[0][1:] for c in calls], [['ci'], ['run', 'build']])


if __name__ == '__main__':
    unittest.main()

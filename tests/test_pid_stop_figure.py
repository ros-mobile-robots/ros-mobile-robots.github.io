"""Tests for scripts/figures/pid_stop_figure.py, which draws the measured stop on pid.md.

Run from the repository root: python -m unittest discover -s tests
"""

import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))

import pid_stop_figure  # noqa: E402

SCRIPT = ROOT / 'scripts' / 'figures' / 'pid_stop_figure.py'
INCLUDE = ROOT / 'includes' / 'pid-stop.html'
PAGE = ROOT / 'docs' / 'packages' / 'diffbot_base' / 'pid.md'


class TestInclude(unittest.TestCase):
    """The committed include is what the script writes."""

    def test_script_writes_the_repository_include_from_any_folder(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder) / 'includes').mkdir()
            subprocess.run([sys.executable, str(SCRIPT)], cwd=folder, check=True,
                           env={**os.environ, 'LC_ALL': 'C', 'PYTHONUTF8': '0',
                                'PYTHONCOERCECLOCALE': '0'})
            written = (Path(folder) / 'includes' / INCLUDE.name).read_bytes()
        self.assertEqual(written, INCLUDE.read_bytes())


class TestStop(unittest.TestCase):
    """The times in the caption and in the page's table are those of the measurements."""

    def setUp(self) -> None:
        self.measurements = pid_stop_figure.read_measurements()

    def test_caption_names_the_time_of_rest_of_each_wheel(self) -> None:
        left = pid_stop_figure.rest_time(self.measurements, lambda m: m.left)
        right = pid_stop_figure.rest_time(self.measurements, lambda m: m.right)
        self.assertIn(f'The left wheel stands from {left:.2f}&nbsp;s on, and the right wheel from '
                      f'{right:.2f}&nbsp;s on.', pid_stop_figure.CAPTION)

    def test_table_on_the_page_has_the_same_times_for_run_2(self) -> None:
        left = pid_stop_figure.rest_time(self.measurements, lambda m: m.left)
        right = pid_stop_figure.rest_time(self.measurements, lambda m: m.right)
        section = PAGE.read_text(encoding='utf-8').split('### Stopping times on Remo')[1]
        row = re.search(r'^\| 2 \|.*$', section, re.MULTILINE)
        assert row is not None
        self.assertTrue(row.group().endswith(f'| {left:.2f} s | {right:.2f} s |'), row.group())

    def test_every_measurement_lies_within_the_chart(self) -> None:
        for measurement in self.measurements:
            self.assertTrue(pid_stop_figure.FIRST_TIME < measurement.time
                            < pid_stop_figure.LAST_TIME)
            for speed in (measurement.left, measurement.right):
                self.assertTrue(pid_stop_figure.LOWEST_SPEED < speed
                                < pid_stop_figure.HIGHEST_SPEED)


if __name__ == '__main__':
    unittest.main()

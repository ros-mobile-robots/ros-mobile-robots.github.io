"""Tests for scripts/figures/pid_stop_figure.py, which draws the measured stop on pid.md.

Run from the repository root: python -m unittest discover -s tests
"""

from pathlib import Path
import re
import sys
from typing import List
from typing import NamedTuple
import unittest

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / 'scripts' / 'figures'), str(ROOT / 'tests')]

from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
from pid_stop_figure import (  # noqa: E402
    BOTTOM_Y,
    FIRST_TIME,
    HIGHEST_SPEED,
    LAST_TIME,
    LEFT_X,
    LOWEST_SPEED,
    Measurement,
    read_measurements,
    rest_time,
    RIGHT_X,
    stop_caption,
    stop_figure,
    TOP_Y,
    Wheel,
)

INCLUDE = ROOT / 'includes' / 'pid-stop.html'
PAGE = ROOT / 'docs' / 'packages' / 'diffbot_base' / 'pid.md'

# Read from the recording of run 2 by hand, not calculated by the script
TARGET_BEFORE_THE_STOP = 6.0  # rad/s
LEFT_REST_TIME, RIGHT_REST_TIME = '0.18', '0.23'  # s
MEASUREMENTS_IN_THE_CLIP = 13
STILL_TURNING = Measurement(time=0.030, left=5.39, right=5.63)
ONLY_LEFT_STANDS = Measurement(time=0.183, left=0.0, right=-0.23)
MINUS_SIGN = '\N{MINUS SIGN}'  # as in the figure's labels
# The marks' coordinates keep one decimal place. The largest rounding error is half of that place
COORDINATE_ERROR = 0.0501  # px, with room for the binary representation
TIME_TOLERANCE = COORDINATE_ERROR * (LAST_TIME - FIRST_TIME) / (RIGHT_X - LEFT_X)         # s
SPEED_TOLERANCE = COORDINATE_ERROR * (HIGHEST_SPEED - LOWEST_SPEED) / (BOTTOM_Y - TOP_Y)  # rad/s


class ReadMark(NamedTuple):
    """A mark of the figure as a reader reads it off the two axes."""

    time: float   # s
    speed: float  # rad/s


class Axis(NamedTuple):
    """The scale of one axis: two labeled ticks and where they are drawn."""

    first_value: float
    first_position: float
    last_value: float
    last_position: float

    def value_at(self, position: float) -> float:
        """Return the value that the axis shows at a position."""
        share = (position - self.first_position) / (self.last_position - self.first_position)
        return self.first_value + share * (self.last_value - self.first_value)


def label_values(figure: str, anchor: str) -> List[float]:
    """Return the numbers at the ticks of the axis whose labels have this anchor."""
    labels = re.findall(rf'text-anchor="{anchor}">([{MINUS_SIGN}\d.]+)</text>', figure)
    return [float(label.replace(MINUS_SIGN, '-')) for label in labels]


def read_axis(figure: str, tick_pattern: str, label_anchor: str) -> Axis:
    """Return the scale that an axis's ticks and labels show."""
    positions = [float(position) for position in re.findall(tick_pattern, figure)]
    values = label_values(figure, label_anchor)
    if len(positions) != len(values):
        raise ValueError(f'{len(positions)} ticks have {len(values)} labels')
    return Axis(values[0], positions[0], values[-1], positions[-1])


def time_axis(figure: str) -> Axis:
    """Return the scale of the time axis."""
    return read_axis(figure, r'd="M([\d.]+),[\d.]+ v4"', 'middle')


def speed_axis(figure: str) -> Axis:
    """Return the scale of the speed axis."""
    return read_axis(figure, r'd="M[\d.]+,([\d.]+) h4"', 'end')


def read_marks(figure: str, wheel_name: str) -> List[ReadMark]:
    """Return the marks of a wheel in the chart, without the one in the legend."""
    circles = re.findall(rf'<circle class="{wheel_name}-mark" cx="([\d.]+)" cy="([\d.]+)"', figure)
    times, speeds = time_axis(figure), speed_axis(figure)
    return [ReadMark(times.value_at(float(center_x)), speeds.value_at(float(center_y)))
            for center_x, center_y in circles[1:]]


class TestInclude(unittest.TestCase):
    """The committed include is what the script writes."""

    def test_script_writes_the_repository_include_from_any_folder(self) -> None:
        """Compare the bytes that the script writes with the repository's include."""
        written = run_with_an_ascii_locale('pid_stop_figure.py')
        self.assertEqual(written, {INCLUDE.name: INCLUDE.read_bytes()})


class TestChart(unittest.TestCase):
    """The chart shows the recording when it is read off its own axes."""

    def setUp(self) -> None:
        """Draw the figure from the recording."""
        self.figure = stop_figure(read_measurements())

    def assert_marks_show(self, measurement: Measurement) -> None:
        """Check that each wheel has a mark at the measurement's time and at its own speed."""
        for wheel_name, speed in (('left', measurement.left), ('right', measurement.right)):
            mark = min(read_marks(self.figure, wheel_name),
                       key=lambda mark: abs(mark.time - measurement.time))
            self.assertAlmostEqual(mark.time, measurement.time, delta=TIME_TOLERANCE)
            self.assertAlmostEqual(mark.speed, speed, delta=SPEED_TOLERANCE)

    def test_target_drops_from_its_speed_to_zero_at_the_stop_request(self) -> None:
        """Read the height and the time of the target's step."""
        steps = re.findall(r'class="target" d="M[\d.]+,([\d.]+) H([\d.]+) V([\d.]+) H',
                           self.figure)
        self.assertEqual(len(steps), 1)
        speed_before, step_time, speed_after = (float(position) for position in steps[0])
        speeds = speed_axis(self.figure)
        self.assertAlmostEqual(speeds.value_at(speed_before), TARGET_BEFORE_THE_STOP,
                               delta=SPEED_TOLERANCE)
        self.assertAlmostEqual(time_axis(self.figure).value_at(step_time), 0, delta=TIME_TOLERANCE)
        self.assertAlmostEqual(speeds.value_at(speed_after), 0, delta=SPEED_TOLERANCE)

    def test_marks_show_each_wheel_at_its_own_speed(self) -> None:
        """Read marks at which the two wheels have different speeds."""
        self.assert_marks_show(STILL_TURNING)
        self.assert_marks_show(ONLY_LEFT_STANDS)

    def test_every_measurement_has_its_mark_within_the_axes(self) -> None:
        """Count the marks of each wheel and compare them with the times and speeds of the ends."""
        for wheel_name in ('left', 'right'):
            marks = read_marks(self.figure, wheel_name)
            self.assertEqual(len(marks), MEASUREMENTS_IN_THE_CLIP)
            for mark in marks:
                self.assertTrue(FIRST_TIME <= mark.time <= LAST_TIME, mark)
                self.assertTrue(LOWEST_SPEED <= mark.speed <= HIGHEST_SPEED, mark)


class TestTimesOfRest(unittest.TestCase):
    """The times of rest in the caption and in the page's table are those of the recording."""

    def test_wheel_rests_only_after_its_last_motion(self) -> None:
        """Give the left wheel a zero speed before its last motion."""
        turning = Measurement(time=0.0, left=1.0, right=0.0)
        zero_before_the_last_motion = Measurement(time=0.1, left=0.0, right=0.0)
        last_motion = Measurement(time=0.2, left=-0.1, right=0.0)
        first_at_rest = Measurement(time=0.3, left=0.0, right=0.0)
        still_at_rest = Measurement(time=0.4, left=0.0, right=0.0)
        measurements = [turning, zero_before_the_last_motion, last_motion, first_at_rest,
                        still_at_rest]
        self.assertEqual(rest_time(measurements, Wheel.LEFT), first_at_rest.time)
        self.assertEqual(rest_time(measurements, Wheel.RIGHT), turning.time)

    def test_caption_names_the_target_and_the_times_of_rest(self) -> None:
        """Compare the caption with the values read from the recording by hand."""
        caption = stop_caption(read_measurements())
        self.assertIn(f'drops from {TARGET_BEFORE_THE_STOP:g}&nbsp;rad/s to zero', caption)
        self.assertIn(f'The left wheel stands from {LEFT_REST_TIME}&nbsp;s on, and the right '
                      f'wheel from {RIGHT_REST_TIME}&nbsp;s on.', caption)

    def test_table_on_the_page_has_the_same_times_for_run_2(self) -> None:
        """Compare row 2 of the section's table with the values read by hand."""
        section = PAGE.read_text(encoding='utf-8').split('### Stopping times on Remo')[1]
        section = re.split(r'^#+ ', section, maxsplit=1, flags=re.MULTILINE)[0]
        rows = re.findall(r'^\| 2 \|.*$', section, re.MULTILINE)
        self.assertEqual(len(rows), 1)
        self.assertTrue(rows[0].endswith(f'| {LEFT_REST_TIME} s | {RIGHT_REST_TIME} s |'), rows[0])


if __name__ == '__main__':
    unittest.main()

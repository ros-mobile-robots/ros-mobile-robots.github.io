"""Tests for scripts/figures/imu_noise_figures.py.

The script writes the figures about the IMU's bias and noise as includes of four pages.

Run from the repository root: python -m unittest discover -s tests
"""

from collections import defaultdict
from fractions import Fraction
import importlib.util
import math
from pathlib import Path
import re
import statistics
import sys
from types import ModuleType
from typing import Any
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Protocol
from typing import Sequence
from typing import Set
from typing import Tuple
from typing import TYPE_CHECKING
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
FIGURES = ROOT / 'scripts' / 'figures'
SCRIPT = FIGURES / 'imu_noise_figures.py'
sys.path.insert(0, str(ROOT / 'tests'))

import figure_script_runs  # noqa: E402
from figure_styles import css_rules_in  # noqa: E402
from figure_styles import dash_pattern  # noqa: E402
from figure_styles import drawn_styles  # noqa: E402
from figure_styles import Element  # noqa: E402
from figure_styles import elements_in  # noqa: E402
from figure_styles import elements_with_class  # noqa: E402
from figure_styles import EnclosingTag  # noqa: E402
from figure_styles import key_of  # noqa: E402
from figure_styles import length as css_length  # noqa: E402
from figure_styles import Look  # noqa: E402
from figure_styles import LOOKS  # noqa: E402
from figure_styles import PAGE_BACKGROUND  # noqa: E402
from figure_styles import rules_for  # noqa: E402
from figure_styles import stroke_shows  # noqa: E402
from figure_styles import winning_declarations  # noqa: E402

if TYPE_CHECKING:
    from board_drawings import Box

TESTS_PAGE = ROOT / 'docs' / 'packages' / 'imu' / 'noise-at-rest-tests.md'
NOISE_PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'noise-and-covariance.md'
TOOL_PAGE = ROOT / 'docs' / 'packages' / 'imu' / 'noise-at-rest.md'
DRIVER_PAGE = ROOT / 'docs' / 'packages' / 'imu' / 'driver-bno055.md'
# An entry of the page's list "The test classes": the names of its classes, in a link or as
# inline code, then their numbers of tests, such as "2 + 2 tests:"
CLASS_LIST_ENTRY = re.compile(
    r'- \*\*(?:\[(?P<names>[^\]]+)\]\([^)]*\)|(?P<plain>`Test[^*]*?)), '
    r'(?P<counts>[\d +]+) tests:\*\*')
# The includes whose figure has a narrow and a wide layout
BANDWIDTH_INCLUDE = 'imu-noise-bandwidth.html'
EKF_WEIGHT_INCLUDE = 'imu-noise-ekf-weight.html'
MAGNITUDES_INCLUDE = 'imu-noise-magnitudes.html'
NEXT_READING_INCLUDE = 'imu-noise-next-reading.html'
REPORT_TO_EKF_INCLUDE = 'imu-noise-report-to-ekf.html'
TWO_LAYOUT_INCLUDES = [BANDWIDTH_INCLUDE, 'imu-noise-ekf-correction.html',
                       EKF_WEIGHT_INCLUDE, 'imu-noise-histogram.html',
                       MAGNITUDES_INCLUDE, NEXT_READING_INCLUDE, REPORT_TO_EKF_INCLUDE,
                       'imu-noise-squares.html', 'imu-noise-stamps.html',
                       'imu-noise-test-flow.html', 'imu-noise-test-intervals.html',
                       'imu-noise-test-stamps-back.html', 'imu-noise-three-readings.html',
                       'imu-noise-tilt.html', 'imu-noise-trace.html', 'imu-noise-turn.html']
INCLUDE_NAMES = [BANDWIDTH_INCLUDE, 'imu-noise-bells.html', 'imu-noise-ekf-correction.html',
                 EKF_WEIGHT_INCLUDE, 'imu-noise-histogram.html', MAGNITUDES_INCLUDE,
                 NEXT_READING_INCLUDE, REPORT_TO_EKF_INCLUDE, 'imu-noise-squares.html',
                 'imu-noise-stamps.html', 'imu-noise-test-flow.html',
                 'imu-noise-test-gravity.html',
                 'imu-noise-test-intervals.html', 'imu-noise-test-measured.html',
                 'imu-noise-test-stamps-back.html', 'imu-noise-test-variance.html',
                 'imu-noise-three-readings.html', 'imu-noise-tilt.html', 'imu-noise-trace.html',
                 'imu-noise-turn.html']
# The folders whose Markdown tabs and whose includes' tabs the theme links by their labels
DOCS = ROOT / 'docs'
INCLUDES = ROOT / 'includes'
# The drawings write their coordinates with one decimal
SVG_COORDINATE_TOLERANCE = 0.1
# The text that a label with the mean's symbol starts with: the ω and its index z. The bar
# over the ω is a path of its own
MEAN_SYMBOL_TEXT = 'ωz'
# The text that a label with a reading's symbol starts with: the ω and the first of its two
# indices. The tilde over the ω is a path of its own
READING_SYMBOL_TEXT = 'ωz,'
# The figure of the three readings as a reader sees it: the label of the mean's line, the
# readings' labels from the lowest one, their deviations' labels, and what only the wide layout
# has: the readings in rad/s and the legend
EXPECTED_MEAN_SYMBOL_LABEL = 'ωz = Δ'
EXPECTED_READING_LABELS = ['ωz,1 = 0', 'ωz,2 = Δ', 'ωz,3 = 2Δ']
EXPECTED_DEVIATION_LABELS = ['deviation −Δ', 'deviation 0', 'deviation +Δ']
EXPECTED_READINGS_IN_RAD_PER_S = ['0 rad/s', '≈ 0.00111 rad/s', '≈ 0.00222 rad/s']
EXPECTED_READINGS_LEGEND = ['reading', 'sample mean', 'deviation from the sample mean']
# The figure of the squares as a reader sees it: the sums of the squared deviations from the
# sample mean and from the example of an expected reading, in squared output steps, and how
# often each layout shows each of its texts
EXPECTED_SQUARE_SUMS = [2, 2.75]
EXPECTED_SQUARES_TEXTS = {
    'from the sample mean Δ': 1, 'from an expected reading of Δ/2': 1,
    '−Δ': 1, '+Δ': 1, '−Δ/2': 1, '+Δ/2': 1, '+3Δ/2': 1,
    'Δ²': 2, '0.25 Δ²': 2, '2.25 Δ²': 1, '+': 4,
    'sum = 2 Δ²': 1, 'sum = 2.75 Δ²': 1,
}
# The bar must lie over the ω: within this distance right of the text's start and this height
# range above its baseline
MEAN_BAR_REACH = 12
MEAN_BAR_HEIGHTS = (10, 14)
MEAN_BAR_SHORTEST = 5  # a bar shorter than this doesn't span the ω visibly
ROOM_UNDER_A_LINE = 5  # px, below a line's baseline, for its descenders and some air
# The bar's path: a move and a horizontal line, nothing else
MEAN_BAR_PATH = re.compile(r'M(-?[\d.]+),(-?[\d.]+) H(-?[\d.]+)')
# A tilde's path: its start, the first half wave's control point and end, and the second half
# wave's end. SVG mirrors the control point for the second one
TILDE_PATH = re.compile(r'M(-?[\d.]+),(-?[\d.]+) q(-?[\d.]+),(-?[\d.]+) (-?[\d.]+),0 '
                        r't(-?[\d.]+),0')
TILDE_HEIGHTS = (6, 10)  # px, how far above its symbol's baseline a tilde starts
VISIBLE_WAVE = 0.7  # px, how far a tilde rises and falls at least
VISIBLE_TILDE_WIDTH = 4  # px
# The three-readings label stands over the mean's line: the line runs through the symbol
MEAN_SYMBOL_REACH = 16
# The trace's legend as a reader sees it, one entry for each kind of mark
EXPECTED_LEGEND = ['reading, one every 20 ms', 'ωz estimates the bias b',
                   'ωz ± s: one sample standard deviation', 'output steps, 1/900 rad/s apart']
# The turn figure's legend as a reader sees it, and the labels of its two arrows in the plot
EXPECTED_TURN_LEGEND = ['ωz(t): the true yaw rate', 'μ(t): the expected reading',
                        'ωz,i: a reading']
TURN_ARROW_LABELS = ['b', 'ni']
# The enlarged box of the marked reading as a reader sees it: its two heading lines, the values
# on its scale from the top, the names of its two lines, the labels of its two arrows and the
# relation beside its dot
EXPECTED_BOX_HEADING = ['enlarged: the marked reading', '0.90 s, values in rad/s']
EXPECTED_BOX_SCALE = ['0.60', '0.54', '0.50']
EXPECTED_BOX_LINE_NAMES = ['μ(ti)', 'ωz(ti)']
EXPECTED_BOX_ARROW_LABELS = ['b = +0.10', 'ni = −0.06']
EXPECTED_BOX_RELATION = 'ωz,i = μ(ti) + ni'
# The bells figure as a reader sees it: the legend of both drawings, the bells' names from the
# earliest one, and the label of the hatched part of the steady turn's bell
EXPECTED_BELLS_LEGEND = EXPECTED_TURN_LEGEND + ['the marked reading, 2σ below μ(t)',
                                                'within ± σ of μ(t)']
EXPECTED_FLAT_BELL_NAMES = ['at rest', 'steady turn', 'at rest']
EXPECTED_SOLID_BELL_NAMES = ['at rest', 'speeding up', 'steady turn']
EXPECTED_HATCHED_INTERVAL = '± σ: 0.57–0.63 rad/s'
EXPECTED_BELL_REACH = 2.5  # standard deviations to each side at which a drawn bell ends
EXPECTED_MARKED_DEVIATIONS = -2  # standard deviations from the expected reading
LIKELY_KEY = 'more likely'
# A line of the drawings' text: how far its letters reach above and below its baseline, in px
TEXT_ASCENT = 10
TEXT_DESCENT = 3
# The figure of one correction as a reader sees it: the gain, the corrected yaw rate in rad/s
# and its variance in (rad/s)², the lines of the legend, and the texts of the inset: the IMU's
# value, the corrected estimate, the gap between them and its share of the way
EXPECTED_GAIN = Fraction(75, 76)
EXPECTED_CORRECTED_RATE = Fraction(35, 76)
EXPECTED_CORRECTED_VARIANCE = Fraction(3, 7600)
EXAMPLE_READING_RAD_PER_S = 0.49
EXPECTED_CORRECTION_LEGEND = [
    'prediction: 0.50 rad/s,', 'variance 0.03 (rad/s)²',
    'IMU: 0.46 rad/s,', 'variance 4 · 10−4 (rad/s)²',
    'corrected estimate: 0.4605 rad/s,', 'variance 3.95 · 10−4 (rad/s)²']
EXPECTED_INSET_TEXTS = ['0.4600', '0.4605', '0.0005 rad/s', '1/76 of the way']
SMALLEST_EXPONENT_SIZE = 9  # px in a drawing of 300 units: about 11 px on a phone
# The label of the frame around the marked reading in the plot
EXPECTED_SELECTION_LABEL = '0.90 s'
# The page's sentence with the number of readings within one standard deviation of the expected
# reading, such as "here $\sigma$ = 0.03 rad/s, and 63 of the 91 dots lie at most 0.03 rad/s
# from the dashed line"
READINGS_WITHIN_SENTENCE = re.compile(
    r'here \$\\sigma\$ = ([\d.]+) rad/s, and (\d+) of the (\d+) dots lie at most ([\d.]+) rad/s '
    r'from the dashed line')
# The noise's arrow in the enlarged box ends this close above the middle of the reading's dot
BOX_ARROW_REACH = 8  # px
# The relation beside the box's dot starts this close to the right of the dot's middle
BOX_RELATION_REACH = 14  # px
# The turn's true yaw rate may change by at most this much between two points 10 ms apart: a
# smooth start and end, not a jump
TURN_LARGEST_STEP = 0.03  # rad/s
# A horizontal line: its start and the x of its end
LEVEL_LINE = re.compile(r'M(-?[\d.]+),(-?[\d.]+) H(-?[\d.]+)')
# A vertical line with an arrowhead: the line's start and end, and the head's tip
VERTICAL_LINE = re.compile(r'M(-?[\d.]+),(-?[\d.]+) V(-?[\d.]+)')
HEAD_TIP = re.compile(r'M(-?[\d.]+),(-?[\d.]+) L')
# An arrowhead: its tip, then the two corners of its base
HEAD = re.compile(r'M(-?[\d.]+),(-?[\d.]+) L(-?[\d.]+),(-?[\d.]+) L(-?[\d.]+),(-?[\d.]+) z')
# The example's three yaw rates at the marked reading, in rad/s: the true yaw rate, the true yaw
# rate plus the bias, and the reading
EXPECTED_MARKED_RATES = (0.50, 0.60, 0.54)
EXPECTED_MARKED_SECONDS = 0.90
# On the ramp up at 0.40 s: the true yaw rate and the true yaw rate plus the bias, in rad/s
EXPECTED_RAMP_SECONDS = 0.40
EXPECTED_RAMP_RATES = (0.125, 0.225)
# A reading on the ramp up, which lies on neither curve
RAMP_READING_INDEX = 20
# A point of a curve's path or a dot
PATH_POINT = re.compile(r'(-?[\d.]+),(-?[\d.]+)')
# The synthetic recording that the trace figure's caption describes
EXPECTED_DURATION_SECONDS = 180
EXPECTED_SAMPLE_RATE_HZ = 50
# The measured data that the script reads, as a path from the repository's root
MEASURED_DATA = 'scripts/figures/data'
# The page's section about the figure, and the equation in it that squares the setting
REPORT_TO_EKF_SECTION = 'From the report to the EKF'
MAGNITUDES_SECTION = 'Why the configured variance is larger'
BANDWIDTH_SECTION = 'How bandwidth affects gyroscope noise'
# BNO055 datasheet, tables 0-2 and 3-7
DENSITY_DEG_PER_S_PER_SQRT_HZ = 0.014
IMU_BANDWIDTH_HZ = 32
REFERENCE_BANDWIDTH_HZ = 47
NEXT_READING_SECTION = 'The next IMU reading'
PAGE_SETTING_EQUATION = re.compile(
    r'\((?P<standard_deviation>[\d.]+) rad/s\)² = (?P<decimal_variance>[\d.]+) \(rad/s\)² = '
    r'(?P<variance>\d+ · 10\S+) \(rad/s\)²')
# The page's table with the measured values, and the column of the board that the figure shows
RESULTS_SECTION = 'Results on Remo'
RESULTS_BOARD = 'Teensy 4.0'
# How far, relatively, the record's variance may lie from the table's: far below the table's last
# digit, about 2 · 10⁻⁴ of the value 5.317 · 10⁻⁷, and far above the rounding of a float
TABLE_VARIANCE_RELATIVE_TOLERANCE = 1e-6
# The starts of the rows of the table "Results on Remo" whose z values the figure shows
BIAS_ROW = "Gyroscope's estimated bias"
STD_DEV_ROW = "Gyroscope's sample std dev"
VARIANCE_ROW = "Gyroscope's sample variance"
VARIANCE_UNIT = '(rad/s)²'
SUPERSCRIPT_TO_DIGITS = str.maketrans('⁻⁰¹²³⁴⁵⁶⁷⁸⁹', '-0123456789')
# The figure from the report to the EKF: its layouts' classes with their widths in SVG units
LAYOUT_WIDTHS = {'lv-layout-narrow': 300, 'lv-layout-wide': 540}
# Whether each layout shows in a wide block of the page (Look.wide), in both color schemes
LAYOUT_IN_A_WIDE_BLOCK = {'lv-layout-narrow': False, 'lv-layout-wide': True}
LONGEST_NAME_WORDS = 12  # of a drawing's accessible name
# A position or a length as the drawings write it
SVG_NUMBER = r'-?\d+(?:\.\d+)?'
REPORT_CARD_TITLE = "The report's row z"
SETTING_CARD_TITLE = "The firmware's setting"
COMPARISON_NOTE_START = 'drawn to scale'
MEASURED_INTERVAL_CLASS = 'measured-interval'
SETTING_INTERVAL_CLASS = 'setting-interval'
COMPARED_LINE_CLASS = 'compared-line'
# Three of the figure's own classes, each with the element that draws it: the two intervals and
# the comparison's line. No other include of this script gives them a stroke
RESERVED_PARTS = (('rect', MEASURED_INTERVAL_CLASS), ('rect', SETTING_INTERVAL_CLASS),
                  ('path', COMPARED_LINE_CLASS))
ZERO_GUIDE_CLASS = 'zero-guide'
SCALE_NAME = 'deviation in yaw rate (rad/s)'
AXIS_TICK_COUNT = 3
# How far above an interval the baseline of its label may stand, in SVG units
INTERVAL_LABEL_REACH = 8
# The message's covariance: three rows of three elements, stored row by row
COVARIANCE_FIELD = 'angular_velocity_covariance'
COVARIANCE_SIZE = 3
COVARIANCE_DIAGONAL_INDICES = (0, 4, 8)
YAW_RATE_VARIANCE_INDEX = 8
MARKED_CELL_CLASS = 'cell-fused'
# The covariance as the end of an arrow, and how far above the baseline of its field's name
# the arrow may end, in SVG units
COVARIANCE_PART = 'covariance'
FIELD_NAME_REACH = 14
# How far from an arrow's line the anchor of its label may lie, in SVG units
ARROW_LABEL_REACH = 8
# What the tests of connection() expect for the example boxes of connection_boxes(). The upper
# and the lower box share the x positions from 50 to 110. The left and the right box share the
# y positions from 30 to 70
UPPER_BOX_BOTTOM = 20
LOWER_BOX_TOP = 60
SHARED_X_MIDDLE = 80
LEFT_BOX_RIGHT = 40
RIGHT_BOX_LEFT = 100
SHARED_Y_MIDDLE = 50
# The two variances of the figure, and the decimals with which the report prints one
SETTING_VARIANCE = 4.0e-4
REPORT_VARIANCE = 5.317e-7
REPORT_DECIMALS = 3
# The histogram of that recording as a reader sees it: the number of readings on each output
# step, the steps' labels, the sum of all readings in output steps, and the labels of the mean's
# line and of the two rulers
EXPECTED_STEP_COUNTS = {-1: 21, 0: 846, 1: 4574, 2: 3277, 3: 278, 4: 4}
EXPECTED_STEP_LABELS = ['−Δ', '0', 'Δ', '2Δ', '3Δ', '4Δ']
EXPECTED_TOTAL_STEPS = 11957
EXPECTED_MEAN_LABEL = 'sample mean 1.33 Δ'
EXPECTED_RULER_LABELS = ['s = 0.70 Δ', 'one step Δ']
# The stamps figure of the tool's page as a reader sees it: the intervals between the stamps
# from the first, the read that starts late (due, started) and the message that arrives late
EXPECTED_INTERVAL_LABELS = ['20 ms', '20 ms', '35 ms', '20 ms']
EXPECTED_LATE_READ = (60, 75)
EXPECTED_LATE_MESSAGE_STAMP = 20
EXPECTED_STAMPS_HEADER = 'Example times in ms relative to the first read, assuming steady ROS time'
EXPECTED_ROW_NAMES = ['Intervals between the header stamps',
                      'Microcontroller: reads due every 20 ms by its own clock',
                      "Robot's computer: stores each message in the bag"]
EXPECTED_STAMPS_NOTE = 'its stamp stays 20: the header-stamp intervals stay the same'
EXPECTED_STAMPS_LEGEND = ['stamp: ROS time when the read starts', 'read of the sensor',
                          'message', 'stored in the bag']
# The tool page's row of the header intervals: the limit of a long interval and the firmware's
# period, such as "how many are longer than 30 ms, one and a half of the firmware's 20 ms"
# The tilt figure as a reader sees it: each view's title, its means of x, y and z, and their
# length, and the labels of the parts of the force
EXPECTED_TILT_TITLES = ['Level', 'Tilted by 5° about the x axis']
EXPECTED_TILT_MEANS = ['means x, y, z: 0, 0 and 9.81 m/s²',
                       'means x, y, z: 0, 0.855 and 9.773 m/s²']
EXPECTED_TILT_LENGTH = 'their length: 9.810 m/s²'
EXPECTED_LEVEL_PARTS = ['along z:', 'all of it']
EXPECTED_TILTED_PARTS = ['along z:', '9.773 m/s²', 'then along y:', '0.855 m/s²']
EXPECTED_TILT_HEADER = ('Example values: a sensor without bias, seen along its x axis, which '
                        'points at the viewer')
# The tool page's paragraph on the tilt: the sentences with its numbers
TILT_SENTENCES = re.compile(
    r'A level sensor without bias reads ([\d.]+) m/s² along z\. Tilt it ([\d.]+)° about x .*'
    r'\$([\d.]+) \\cos ([\d.]+)\^\\circ\$ ≈ ([\d.]+) m/s²\. .*'
    r'\$([\d.]+) \\sin ([\d.]+)\^\\circ\$ ≈ ([\d.]+) m/s²\. '
    r'Together the parts still give a length of ([\d.]+) m/s²\.')
# The tool page's sentences on the second Remo recording's mean of x: the mean, the tilt that
# alone would explain it, and the bias that alone would
REMO_X_SENTENCES = re.compile(
    r'x averaged (−[\d.]+) m/s²\. Tilt alone would put positive x about ([\d.]+)° below '
    r'horizontal\. With x level, a bias of (−[\d.]+) m/s² would give the same mean\.')
# The BNO055 page's row of the acceleration's means: x, y and z of the first and of the second
# recording on Remo
MEASURED_MEANS_ROW = re.compile(r"\| Acceleration's mean [^|]*\| ([^|]+) \| ([^|]+) \|")
LONG_INTERVAL_SENTENCE = re.compile(
    r"how many are longer than (\d+) ms, one and a half of the firmware's (\d+) ms")


def load_script() -> ModuleType:
    """Return the script as a module, without running its main part.

    The script imports localization_figures.py from its own folder, which Python finds for a
    script that it runs, and which this function adds for the import.
    """
    sys.path.insert(0, str(FIGURES))
    try:
        specification = importlib.util.spec_from_file_location(SCRIPT.stem, SCRIPT)
        assert specification is not None and specification.loader is not None
        module = importlib.util.module_from_spec(specification)
        specification.loader.exec_module(module)
    finally:
        sys.path.remove(str(FIGURES))
    return module


def two_steps(figures: ModuleType) -> Sequence[Any]:
    """Return a read step with nine tests in three classes and a print step with five in one."""
    return (figures.ToolStep('Read', 'read()', (figures.ClassOfTests('TestOpen', 2),
                                                figures.ClassOfTests('TestParse', 3),
                                                figures.ClassOfTests('TestCheck', 4))),
            figures.ToolStep('Print', 'show()', (figures.ClassOfTests('TestShow', 5),)))


class ConnectionBoxes(NamedTuple):
    """The example boxes of the tests of connection(): two above each other, two side by side."""

    upper: 'Box'
    lower: 'Box'
    left: 'Box'
    right: 'Box'


def connection_boxes(figures: ModuleType) -> ConnectionBoxes:
    """Return the example boxes: the lower one starts right of the upper, the right one lower."""
    return ConnectionBoxes(upper=figures.Box(x=10, y=0, width=100, height=20),
                           lower=figures.Box(x=50, y=60, width=100, height=20),
                           left=figures.Box(x=0, y=10, width=40, height=60),
                           right=figures.Box(x=100, y=30, width=40, height=100))


def page_test_counts() -> List[Tuple[str, int]]:
    """Return each test class and its number of tests, in the order of the tests page's list."""
    counts: List[Tuple[str, int]] = []
    for line in TESTS_PAGE.read_text(encoding='utf-8').splitlines():
        entry = CLASS_LIST_ENTRY.match(line)
        if entry:
            names = re.findall(r'`(Test\w+)`', entry['names'] or entry['plain'])
            test_counts = (int(count) for count in entry['counts'].split('+'))
            counts.extend(zip(names, test_counts, strict=True))
    return counts


class ReadError(ValueError):
    """The page, the include or a drawing lacks something that a test reads from it."""


class SvgPoint(NamedTuple):
    """A point of a drawing, in SVG units."""

    x: float
    y: float


class DrawnBox(NamedTuple):
    """A rectangle that a drawing wrote, with its CSS class."""

    css_class: str
    x: float
    y: float
    width: float
    height: float

    @property
    def right(self) -> float:
        """Return the x coordinate of the box's right edge."""
        return self.x + self.width

    @property
    def bottom(self) -> float:
        """Return the y coordinate of the box's lower edge."""
        return self.y + self.height

    @property
    def middle_x(self) -> float:
        """Return the x coordinate of the box's middle."""
        return self.x + self.width / 2

    def holds(self, point: SvgPoint) -> bool:
        """Return whether the point lies in the box or on its edge."""
        return (self.x - SVG_COORDINATE_TOLERANCE <= point.x
                <= self.right + SVG_COORDINATE_TOLERANCE
                and self.y - SVG_COORDINATE_TOLERANCE <= point.y
                <= self.bottom + SVG_COORDINATE_TOLERANCE)

    def has_on_its_edge(self, point: SvgPoint) -> bool:
        """Return whether the point lies on one of the box's four edges."""
        on_a_vertical_edge = any(abs(point.x - edge) <= SVG_COORDINATE_TOLERANCE
                                 for edge in (self.x, self.right))
        on_a_horizontal_edge = any(abs(point.y - edge) <= SVG_COORDINATE_TOLERANCE
                                   for edge in (self.y, self.bottom))
        return self.holds(point) and (on_a_vertical_edge or on_a_horizontal_edge)

    def grown(self, margin: float) -> 'DrawnBox':
        """Return the box with the margin added on each of its four sides."""
        return DrawnBox(self.css_class, self.x - margin, self.y - margin,
                        self.width + 2 * margin, self.height + 2 * margin)


class DrawnText(NamedTuple):
    """A line of text that a drawing wrote: its anchor point and side, its class, its words."""

    position: SvgPoint
    css_class: str
    anchor: str  # start, middle or end: the side of the text at which its position lies
    content: str


class DrawnArrow(NamedTuple):
    """An arrow that a drawing wrote: its line's and its head's CSS classes, its start, its tip."""

    line_class: str
    head_class: str
    start: SvgPoint
    tip: SvgPoint


class DrawnCell(NamedTuple):
    """An element of the drawn covariance: its box, the index in its corner and its value."""

    box: DrawnBox
    index_text: str
    value_text: str


class DrawnConnection(NamedTuple):
    """An arrow as a reader sees it: from which part to which part, dashed or solid, its label."""

    start: str
    end: str
    is_dashed: bool
    label: Tuple[str, ...]


# The figure's four arrows. A comparison by hand is dashed, a value in the message is solid
EXPECTED_CONNECTIONS = (
    DrawnConnection('report', 'comparison', is_dashed=True, label=('std dev',)),
    DrawnConnection('setting', 'comparison', is_dashed=True, label=('std dev',)),
    DrawnConnection('setting', COVARIANCE_PART, is_dashed=False,
                    label=('into every message,', 'at indices 0, 4 and 8')),
    DrawnConnection('yaw-rate cell', 'EKF', is_dashed=False, label=('yaw-rate variance',)),
)


def figure_include(include_name: str) -> ElementTree.Element:
    """Return a generated include under one root element."""
    text = (INCLUDES / include_name).read_text(encoding='utf-8')
    return ElementTree.fromstring(f'<root>{text}</root>')


def layout_drawings(include_name: str) -> Dict[str, ElementTree.Element]:
    """Return the drawings of an include by their layout's class."""
    drawings = {}
    for drawing in figure_include(include_name).findall('./div/figure/svg'):
        classes = (drawing.get('class') or '').split()
        layouts = [layout for layout in LAYOUT_WIDTHS if layout in classes]
        if len(layouts) != 1:
            raise ReadError(f'a drawing with the classes {classes} has no single layout')
        drawings[layouts[0]] = drawing
    return drawings


def report_to_ekf_drawings() -> Dict[str, ElementTree.Element]:
    """Return both layouts of the figure from the report to the EKF."""
    return layout_drawings(REPORT_TO_EKF_INCLUDE)


def report_to_ekf_caption() -> str:
    """Return the caption of the include from the report to the EKF."""
    caption = figure_include(REPORT_TO_EKF_INCLUDE).find('./div/figure/figcaption')
    if caption is None:
        raise ReadError('the include has no caption')
    return ''.join(caption.itertext())


def report_to_ekf_text() -> str:
    """Return the text of the repository's include from the report to the EKF."""
    return (ROOT / 'includes' / REPORT_TO_EKF_INCLUDE).read_text(encoding='utf-8')


def opacity(value: str) -> float:
    """Return an opacity written such as 0.5 or 50%, as a number from 0 to 1."""
    return float(value[:-1]) / 100 if value.endswith('%') else float(value)


def element_is_hidden(style: Dict[str, str]) -> bool:
    """Return whether a style hides its own element: an opacity of 0, or visibility hidden.

    The style holds these two properties only where a rule sets them on the element itself.
    """
    return (opacity(style.get('opacity', '1')) == 0
            or style.get('visibility', 'visible') in ('hidden', 'collapse'))


def layout_styles(include_text: str, css_class: str,
                  layout: str) -> Dict[Look, List[Dict[str, str]]]:
    """Return the drawn styles of a layout's elements of a class, by look.

    layout is the class of the layout's drawing, a key of LAYOUT_WIDTHS. The styles come from
    the include's cascade (drawn_styles()). Each element has to show in both color schemes of
    the block in which its layout shows, and in no other look, and none may hide itself by its
    opacity or its visibility. A ReadError says that the layout has no element of the class,
    or that one of them shows in other looks or hides itself.
    """
    expected = [look for look in LOOKS if look.wide == LAYOUT_IN_A_WIDE_BLOCK[layout]]
    elements = [element for element in elements_in(include_text)
                if css_class in element.attributes.get('class', '').split()
                and any(layout in tag.classes.split() for tag in element.enclosing)]
    if not elements:
        raise ReadError(f'the layout {layout} has no element of the class {css_class}')
    styles: Dict[Look, List[Dict[str, str]]] = {look: [] for look in expected}
    for element in elements:
        by_look = drawn_styles(include_text, element)
        if sorted(by_look) != sorted(expected):
            raise ReadError(f'a .{css_class} of the layout {layout} shows in {sorted(by_look)}')
        for look, style in by_look.items():
            if element_is_hidden(style):
                raise ReadError(f'a .{css_class} of the layout {layout} is hidden in {look}')
            styles[look].append(style)
    return styles


def stroke_is_dashed(style: Dict[str, str]) -> bool:
    """Return whether a style dashes its stroke with a dash and a gap, both longer than 0.

    A stroke without a pattern is solid. A ReadError says that the pattern is of another form,
    such as a dash and a gap of 0, which draws a solid line.
    """
    pattern = dash_pattern(style)
    if not pattern:
        return False
    if len(pattern) == 2 and all(part > 0 for part in pattern):
        return True
    raise ReadError(f'the dash pattern {pattern} is neither solid nor a dash and a gap')


def line_is_dashed(include_text: str, css_class: str, layout: str) -> bool:
    """Return whether a layout draws the lines of a class dashed.

    Every line of the class has to show its stroke in both color schemes, and all of them
    dashed with a dash and a gap, or all of them solid. A ReadError says that one doesn't.
    """
    styles = [style for of_the_look in layout_styles(include_text, css_class, layout).values()
              for style in of_the_look]
    if not all(stroke_shows(style) for style in styles):
        raise ReadError(f'a .{css_class} of the layout {layout} shows no stroke')
    dashed = {stroke_is_dashed(style) for style in styles}
    if len(dashed) != 1:
        raise ReadError(f'the lines .{css_class} of the layout {layout} are dashed in some looks')
    return dashed.pop()


def fill_shows(style: Dict[str, str]) -> bool:
    """Return whether a style paints its area: neither none nor transparent nor the page's color.

    Its opacity is above 0 as well.
    """
    return (style['fill'] not in ('none', 'transparent', PAGE_BACKGROUND)
            and float(style.get('fill-opacity', '1')) > 0)


def heads_are_painted(include_text: str, head_class: str, layout: str) -> bool:
    """Return whether every arrowhead of a class in a layout paints its area in both schemes.

    A ReadError says that the layout has no such head, or that one doesn't show in both
    schemes of the layout's block (layout_styles()).
    """
    styles = layout_styles(include_text, head_class, layout)
    return all(fill_shows(style) for of_the_look in styles.values() for style in of_the_look)


def subject_names_class(selector: str, css_class: str) -> bool:
    """Return whether the last compound of a selector, its subject, names a class."""
    return re.search(rf'\.{re.escape(css_class)}(?![\w-])', selector.split()[-1]) is not None


def probe_strokes(include_text: str, part_name: str, css_class: str) -> List[str]:
    """Return where a rule of an include for a class gives a probe a stroke.

    The probe is an element with only the class, such as a rect of the class measured-interval,
    placed in each drawing of the include. The rules whose subject names the class count, in
    the include's cascade. Each entry names the drawing's classes and the look.
    """
    rules = css_rules_in(include_text)
    found = []
    for drawing in (element for element in elements_in(include_text) if element.name == 'svg'):
        drawing_classes = drawing.attributes.get('class', '')
        enclosing = drawing.enclosing + (EnclosingTag('svg', drawing_classes),)
        probe = key_of(Element(part_name, {'class': css_class}, enclosing))
        for look in LOOKS:
            of_the_class = [rule for rule in rules_for(rules, look)
                            if subject_names_class(rule.selector, css_class)]
            if 'stroke' in winning_declarations(of_the_class, probe, look.dark):
                found.append(f'{drawing_classes} in {look}')
    return found


def drawn_boxes(drawing: ElementTree.Element, css_class: str) -> List[DrawnBox]:
    """Return a drawing's rectangles that have the CSS class, in the order they are drawn."""
    return [DrawnBox(css_class, *(float(rectangle.get(name) or 'nan')
                                  for name in ('x', 'y', 'width', 'height')))
            for rectangle in drawing.iter('rect')
            if css_class in (rectangle.get('class') or '').split()]


def drawn_box(drawing: ElementTree.Element, css_class: str) -> DrawnBox:
    """Return the one rectangle of a drawing that has the CSS class."""
    boxes = drawn_boxes(drawing, css_class)
    if len(boxes) != 1:
        raise ReadError(f'the drawing has {len(boxes)} rectangles of the class {css_class}')
    return boxes[0]


def drawn_texts(drawing: ElementTree.Element) -> List[DrawnText]:
    """Return a drawing's lines of text, each with the words of all its spans."""
    return [DrawnText(SvgPoint(float(text.get('x') or 'nan'), float(text.get('y') or 'nan')),
                      text.get('class') or '', text.get('text-anchor') or 'start',
                      ''.join(text.itertext()))
            for text in drawing.iter('text')]


def texts_in(drawing: ElementTree.Element, box: DrawnBox) -> List[DrawnText]:
    """Return the lines of text of a drawing whose anchor point lies in the box.

    The anchor is the start, the middle or the end of a line's baseline. Whether the whole
    line fits in the box is a check in the browser.
    """
    return [text for text in drawn_texts(drawing) if box.holds(text.position)]


def box_with_text(drawing: ElementTree.Element, text_start: str) -> DrawnBox:
    """Return the framed box of a drawing that holds a line of text with this start."""
    for box in drawn_boxes(drawing, 'item'):
        if any(text.content.startswith(text_start) for text in texts_in(drawing, box)):
            return box
    raise ReadError(f'no framed box holds a text that starts with {text_start!r}')


def path_start(path: ElementTree.Element) -> SvgPoint:
    """Return the point at which a path of a drawing starts."""
    start = re.match(rf'M({SVG_NUMBER}),({SVG_NUMBER})', path.get('d') or '')
    if start is None:
        raise ReadError(f"the path {path.get('d')!r} doesn't start with a point")
    return SvgPoint(float(start[1]), float(start[2]))


def drawn_line_arrows(drawing: ElementTree.Element) -> List[DrawnArrow]:
    """Return a drawing's arrows: each head with the line before it, which has to match it."""
    paths = list(drawing.iter('path'))
    arrows = []
    for index, head in enumerate(paths):
        head_class = head.get('class') or ''
        if head_class.endswith('-head'):
            line_class = head_class[:-len('-head')] + '-line'
            if index == 0 or paths[index - 1].get('class') != line_class:
                raise ReadError(f'the arrowhead {head_class} has no {line_class} before it')
            arrows.append(DrawnArrow(line_class, head_class, path_start(paths[index - 1]),
                                     path_start(head)))
    return arrows


def covariance_cells(drawing: ElementTree.Element) -> List[DrawnCell]:
    """Return the cells of a drawn covariance from left to right, row after row.

    The order comes from the cells' positions, not from the order in which they are drawn.
    """
    boxes = drawn_boxes(drawing, 'cell') + drawn_boxes(drawing, MARKED_CELL_CLASS)
    cells = []
    for box in sorted(boxes, key=lambda box: (box.y, box.x)):
        index_texts = [text.content for text in texts_in(drawing, box)
                       if 'cell-index' in text.css_class.split()]
        value_texts = [text.content for text in texts_in(drawing, box)
                       if 'cell-index' not in text.css_class.split()]
        if len(index_texts) != 1 or len(value_texts) != 1:
            raise ReadError(f'a cell has the indices {index_texts} and the values {value_texts}')
        cells.append(DrawnCell(box, index_texts[0], value_texts[0]))
    return cells


def tick_positions(drawing: ElementTree.Element) -> List[float]:
    """Return the x positions of the ticks of a drawing's axis, from left to right."""
    return sorted(path_start(path).x for path in drawing.iter('path')
                  if path.get('class') == 'tick')


def zero_tick(drawing: ElementTree.Element) -> float:
    """Return the x position of the middle one of the three ticks of a drawing's axis."""
    ticks = tick_positions(drawing)
    if len(ticks) != AXIS_TICK_COUNT:
        raise ReadError(f'the axis has {len(ticks)} ticks')
    return ticks[1]


def above_interval(interval: DrawnBox) -> DrawnBox:
    """Return the line right above an interval's middle, where its label is anchored."""
    return DrawnBox('', interval.middle_x, interval.y - INTERVAL_LABEL_REACH, 0,
                    INTERVAL_LABEL_REACH)


def interval_label(drawing: ElementTree.Element, interval: DrawnBox) -> str:
    """Return the text of the one line that stands right above an interval, at its middle."""
    labels = [text.content for text in texts_in(drawing, above_interval(interval))]
    if len(labels) != 1:
        raise ReadError(f'the lines {labels} stand right above the {interval.css_class}')
    return labels[0]


def variable_words(drawing: ElementTree.Element, box: DrawnBox) -> List[str]:
    """Return the words that the lines anchored in the box mark with the class variable."""
    return [span.text or '' for text in drawing.iter('text')
            if box.holds(SvgPoint(float(text.get('x') or 'nan'), float(text.get('y') or 'nan')))
            for span in text.iter('tspan') if span.get('class') == 'variable']


def card_rows(drawing: ElementTree.Element, card: DrawnBox) -> Dict[str, str]:
    """Return the rows of a card of values: each row's label with the value on its baseline.

    A label starts at its anchor and a value ends at its anchor. A row without a label has
    the key '', and a row without a value has the value ''.
    """
    rows: Dict[str, str] = {}
    texts = texts_in(drawing, card)
    for baseline in sorted({text.position.y for text in texts}):
        row = {text.anchor: text.content for text in texts if text.position.y == baseline}
        rows[row.get('start', '')] = row.get('end', '')
    return rows


def connection_parts(drawing: ElementTree.Element) -> Dict[str, DrawnBox]:
    """Return the parts of a drawing that an arrow can start or end at, by their names.

    An arrow touches a framed box or a cell at its edge. The covariance has no frame: an arrow
    to it ends right above the name of its field, within the width of its cells.
    """
    cells = covariance_cells(drawing)
    field_names = [text for text in drawn_texts(drawing) if text.content == COVARIANCE_FIELD]
    if len(field_names) != 1:
        raise ReadError(f'the drawing names {COVARIANCE_FIELD} {len(field_names)} times')
    above_the_field_name = DrawnBox(
        '', cells[0].box.x, field_names[0].position.y - FIELD_NAME_REACH,
        cells[-1].box.right - cells[0].box.x, FIELD_NAME_REACH)
    return {'report': box_with_text(drawing, REPORT_CARD_TITLE),
            'setting': box_with_text(drawing, SETTING_CARD_TITLE),
            'comparison': box_with_text(drawing, COMPARISON_NOTE_START),
            'yaw-rate cell': cells[YAW_RATE_VARIANCE_INDEX].box,
            'EKF': box_with_text(drawing, 'EKF'),
            COVARIANCE_PART: above_the_field_name}


def part_at(parts: Dict[str, DrawnBox], point: SvgPoint) -> str:
    """Return the name of the part that an arrow's end at the point touches, or "nothing"."""
    for name, box in parts.items():
        touches = box.holds(point) if name == COVARIANCE_PART else box.has_on_its_edge(point)
        if touches:
            return name
    return 'nothing'


def arrow_label(drawing: ElementTree.Element, arrow: DrawnArrow) -> Tuple[str, ...]:
    """Return the lines of the small text beside an arrow, from top to bottom."""
    shaft = DrawnBox('', min(arrow.start.x, arrow.tip.x), min(arrow.start.y, arrow.tip.y),
                     abs(arrow.tip.x - arrow.start.x), abs(arrow.tip.y - arrow.start.y))
    lines = [text for text in texts_in(drawing, shaft.grown(ARROW_LABEL_REACH))
             if text.css_class == 'note']
    return tuple(text.content for text in sorted(lines, key=lambda text: text.position.y))


def drawn_connections(drawing: ElementTree.Element, layout: str) -> List[DrawnConnection]:
    """Return every arrow of a layout's drawing as a connection, sorted by its two parts.

    Whether an arrow is dashed comes from the style rules that apply in this layout.
    """
    parts = connection_parts(drawing)
    return sorted(DrawnConnection(part_at(parts, arrow.start), part_at(parts, arrow.tip),
                                  line_is_dashed(report_to_ekf_text(), arrow.line_class, layout),
                                  arrow_label(drawing, arrow))
                  for arrow in drawn_line_arrows(drawing))


def page_section(heading: str, page_path: Path = DRIVER_PAGE) -> str:
    """Return the heading and its whole section, including subordinate headings."""
    page = page_path.read_text(encoding='utf-8')
    start = re.search(rf'^(#+) {re.escape(heading)}$', page, re.MULTILINE)
    if start is None:
        raise ReadError(f'{page_path} has no section {heading!r}')
    rank = len(start[1])
    end = re.compile(rf'^#{{1,{rank}}} ', re.MULTILINE).search(page, start.end())
    return page[start.start():end.start() if end else len(page)]


def rendered_markdown(page_path: Path, text: str) -> ElementTree.Element:
    """Render part of a page with MkDocs' Python-Markdown extensions and local includes."""
    from mkdocs.config import load_config
    from mkdocs.structure.files import get_files
    from mkdocs.structure.pages import Page

    config = load_config(str(ROOT / 'mkdocs.yml'), plugins=[], hooks=[])
    config.mdx_configs['pymdownx.snippets'].update(base_path=[str(ROOT)], url_download=False)
    files = get_files(config)
    page = Page(None, files.src_uris[page_path.relative_to(DOCS).as_posix()], config)
    # Resolve the firmware links without running the site's macros plugin.
    page.markdown = text.replace('{{ imu_noise_src_url }}', config.extra['imu_noise_src_url'])
    page.render(config, files)
    return ElementTree.fromstring(f'<section>{page.content}</section>')


def rendered_section(page_path: Path, heading: str) -> ElementTree.Element:
    """Render the named section with its subordinate headings."""
    return rendered_markdown(page_path, page_section(heading, page_path))


def block_text(blocks: Sequence[ElementTree.Element]) -> str:
    """Read the text with a plain space wherever the page keeps a value with its unit."""
    text = '\n'.join(''.join(block.itertext()) for block in blocks)
    return text.replace('\N{NO-BREAK SPACE}', ' ')


def noise_page_overview() -> ElementTree.Element:
    """Return the first item of the theory page's introductory list."""
    introduction = NOISE_PAGE.read_text(encoding='utf-8').partition('\n## ')[0]
    item = rendered_markdown(NOISE_PAGE, introduction).find('ol/li')
    if item is None:
        raise ReadError('The noise page has no numbered section list')
    return item


def power_of_ten_value(text: str) -> float:
    """Return the value of a number times a power of ten, such as "4 · 10⁻⁴"."""
    number = re.fullmatch(r'(?P<mantissa>[\d.]+) · 10(?P<exponent>[⁻⁰¹²³⁴⁵⁶⁷⁸⁹]+)', text)
    if number is None:
        raise ReadError(f'{text!r} is no number times a power of ten')
    return float(number['mantissa']) * 10 ** int(
        number['exponent'].translate(SUPERSCRIPT_TO_DIGITS))


def remo_z_value(row_start: str) -> str:
    """Return the z value of a row of the page's table "Results on Remo", for the Teensy 4.0.

    The column is the one whose header names the board. The z value is the last of the three
    values of an axis row.
    """
    rows = [[cell.strip() for cell in line.strip().strip('|').split('|')]
            for line in page_section(RESULTS_SECTION).splitlines() if line.startswith('|')]
    if not rows or RESULTS_BOARD not in rows[0]:
        raise ReadError(f'the table of {RESULTS_SECTION!r} has no column {RESULTS_BOARD!r}')
    column = rows[0].index(RESULTS_BOARD)
    for row in rows:
        if row[0].startswith(row_start):
            return row[column].split(',')[-1].strip()
    raise ReadError(f'the table of {RESULTS_SECTION!r} has no row {row_start!r}')


def remo_z_variance_text() -> str:
    """Return the variance of Remo's row z as the page's table gives it, without its unit.

    The table's row gives the power of ten in its first cell and the number before it in the
    column of the Teensy 4.0, which together are "5.317 · 10⁻⁷".
    """
    power_of_ten = re.search(
        r"\| Gyroscope's sample variance \$s\^2\$, x, y, z \((10\S+) \(rad/s\)²\)",
        page_section(RESULTS_SECTION))
    if power_of_ten is None:
        raise ReadError("the table's variance row doesn't give its power of ten")
    return f'{remo_z_value(VARIANCE_ROW)} · {power_of_ten[1]}'


class PageSetting(NamedTuple):
    """The three quantities of the equation with which the page's section squares the setting."""

    standard_deviation: str  # such as "0.02", in rad/s
    decimal_variance: str  # such as "0.0004", in (rad/s)²
    variance: str  # such as "4 · 10⁻⁴", in (rad/s)²


def report_opening() -> List[ElementTree.Element]:
    """Return the rendered blocks before the report section's first subheading."""
    section = rendered_section(DRIVER_PAGE, REPORT_TO_EKF_SECTION)
    first_heading = next(index for index, block in enumerate(section) if block.tag == 'h4')
    return section[:first_heading]


def page_setting() -> PageSetting:
    """Read the three quantities from the equation in the report's opening paragraphs."""
    paragraphs = [''.join(block.itertext()) for block in report_opening() if block.tag == 'p']
    equation = PAGE_SETTING_EQUATION.search('\n'.join(paragraphs))
    if equation is None:
        raise ReadError('the setting equation is missing before the first report subheading')
    return PageSetting(equation['standard_deviation'], equation['decimal_variance'],
                       equation['variance'])


class TestIncludes(unittest.TestCase):
    """The script writes the repository's includes, whatever the locale's encoding is.

    The includes have characters outside ASCII, such as the minus sign and the Greek delta.
    """

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        """Compare the generated includes with the checked-in UTF-8 bytes under an ASCII locale."""
        written = figure_script_runs.run_with_an_ascii_locale(SCRIPT.name, [MEASURED_DATA])
        self.assertEqual(sorted(written), INCLUDE_NAMES)
        for include_name in INCLUDE_NAMES:
            committed = (ROOT / 'includes' / include_name).read_bytes()
            self.assertEqual(written[include_name], committed,
                             f'{include_name} is not what {SCRIPT.name} writes')


class TestSyntheticTrace(unittest.TestCase):
    """The trace figure's readings are a synthetic recording: 180 s at 50 Hz on output steps.

    The page's caption gives the recording's mean and standard deviation, so the recording has
    to be the same in every run.
    """

    def test_synthetic_trace_has_180_s_of_readings_at_50_hz(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        self.assertEqual(len(trace.readings), EXPECTED_DURATION_SECONDS * EXPECTED_SAMPLE_RATE_HZ)

    def test_synthetic_trace_readings_are_whole_gyroscope_output_steps(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        for reading in trace.readings:
            steps = reading / figures.GYROSCOPE_STEP
            self.assertAlmostEqual(steps, round(steps))

    def test_synthetic_trace_is_the_same_in_every_run(self) -> None:
        figures = load_script()
        self.assertEqual(figures.synthetic_trace(), figures.synthetic_trace())


class TestIncludeComment(unittest.TestCase):
    """Each include starts with the comment that names the script."""

    def test_each_include_starts_with_the_comment_that_names_the_script(self) -> None:
        for include_name in INCLUDE_NAMES:
            text = (ROOT / 'includes' / include_name).read_text(encoding='utf-8')
            self.assertTrue(text.startswith(
                '<!-- Written by scripts/figures/imu_noise_figures.py -->\n'), include_name)


class TestTexts(unittest.TestCase):
    """The figures' texts are built from the script's values."""

    def test_listed_joins_the_last_value_with_and(self) -> None:
        self.assertEqual(load_script().listed(['1', '2', '3', '4']), '1, 2, 3 and 4')

    def test_listed_gives_a_single_value_alone(self) -> None:
        self.assertEqual(load_script().listed(['1']), '1')

    def test_steps_in_words_names_zero_one_step_and_more_steps(self) -> None:
        figures = load_script()
        self.assertEqual([figures.steps_in_words(steps) for steps in (0, 1, 2)],
                         ['zero', 'one output step', 'two output steps'])

    def test_signed_value_with_decimals_gives_the_sign_a_minus_sign_and_the_decimals(
            self) -> None:
        figures = load_script()
        self.assertEqual(figures.signed_value_with_decimals(0.0014, 5), '+0.00140')
        self.assertEqual(figures.signed_value_with_decimals(-0.00148, 4), '−0.0015')

    def test_stamps_back_title_describes_the_repeat_the_step_back_and_the_last_stamp(
            self) -> None:
        figures = load_script()
        self.assertEqual(
            figures.stamps_back_title(figures.STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK),
            'Five messages in the order of the recording, each at its header stamp. The third '
            'message repeats the stamp of the second, 20 ms. The fourth is stamped 10 ms, '
            'earlier than the third. The fifth is stamped 80 ms')


class TestTraceLayouts(unittest.TestCase):
    """The trace figure has a narrow and a wide layout, each with the readings and a legend."""

    def test_trace_legend_pairs_the_mean_label_with_the_solid_mean_line(self) -> None:
        """Check the mark a reader sees beside the mean in each layout."""
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            elements = list(ElementTree.fromstring(figures.trace_figure(trace, layout).svg()))
            mean_label_index = next(
                index for index, element in enumerate(elements)
                if element.tag == 'text'
                and ''.join(element.itertext()).startswith(f'{MEAN_SYMBOL_TEXT} estimates'))
            self.assertEqual(elements[mean_label_index - 1].get('class'), 'mean-line',
                             layout.name)

    def test_each_trace_layout_draws_the_solid_mean_line_between_the_dashed_spread_lines(
            self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            # The plot's lines start at its left edge. The legend's marks start elsewhere
            lines = list(re.finditer(
                r'<path class="(?P<kind>mean-line|spread-line)" '
                rf'd="M{figures.TRACE_PLOT_LEFT},(?P<y>[\d.]+) ',
                figures.trace_figure(trace, layout).svg()))
            self.assertEqual([line['kind'] for line in lines],
                             ['spread-line', 'mean-line', 'spread-line'], layout.name)
            upper_y, mean_y, lower_y = (float(line['y']) for line in lines)
            self.assertLess(upper_y, mean_y, layout.name)
            self.assertAlmostEqual(mean_y, figures.trace_y(trace.mean),
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
            self.assertLess(mean_y, lower_y, layout.name)

    def test_each_trace_layout_draws_the_first_seconds_readings_and_the_legends_dot(
            self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        shown = figures.TRACE_SHOWN_DURATION * figures.SAMPLE_RATE
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            self.assertEqual(svg.count('class="reading"'), shown + 1, layout.name)

    def test_each_trace_layout_uses_its_configured_viewbox_width(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            self.assertIn(f'viewBox="0 0 {layout.width} ', svg)

    def test_trace_x_spans_the_plot_of_each_layout(self) -> None:
        figures = load_script()
        for layout in figures.TRACE_LAYOUTS:
            self.assertEqual(figures.trace_x(0, layout), figures.TRACE_PLOT_LEFT, layout.name)
            self.assertEqual(figures.trace_x(figures.TRACE_SHOWN_DURATION, layout),
                             layout.plot_right, layout.name)

    def test_each_trace_layout_has_its_expected_time_tick_count(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        # A tick every 0.5 s in the narrow layout and every 0.2 s in the wide one, over 1 s
        tick_counts = {'imu-noise-trace': 3, 'imu-noise-trace-wide': 6}
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            self.assertEqual(svg.count('class="tick"'), tick_counts[layout.name], layout.name)

    def test_each_trace_layout_shows_the_four_legend_entries_once(self) -> None:
        """Check the legend's texts: the reading, the mean, the band and the output steps."""
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            texts = [''.join(element.itertext())
                     for element in ElementTree.fromstring(svg).iter('text')]
            for label in EXPECTED_LEGEND:
                self.assertEqual(texts.count(label), 1, f'{label} in {layout.name}')

    def test_trace_lines_are_labeled_with_the_mean_and_s_from_top_to_bottom(self) -> None:
        """Check the labels beside the three lines and zero, from the top of the plot down."""
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            svg = ElementTree.fromstring(figures.trace_figure(trace, layout).svg())
            beside = sorted((float(element.attrib['y']), ''.join(element.itertext()))
                            for element in svg.iter('text')
                            if float(element.attrib['x']) == layout.plot_right + 5)
            self.assertEqual([label for _, label in beside],
                             ['ωz + s', 'ωz', 'ωz − s', 'zero'], layout.name)

    def test_trace_legend_has_two_rows_fewer_in_two_columns_than_in_one(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow, wide = (figures.trace_figure(trace, layout) for layout in figures.TRACE_LAYOUTS)
        self.assertEqual(narrow.height - wide.height, 2 * figures.TRACE_LEGEND_ROW_HEIGHT)

    def test_each_two_layout_include_holds_both_in_the_block_that_chooses_one(self) -> None:
        for include_name in TWO_LAYOUT_INCLUDES:
            text = (ROOT / 'includes' / include_name).read_text(encoding='utf-8')
            root = ElementTree.fromstring(f'<root>{text}</root>')
            wrapped_figures = root.findall("./div[@class='lv-space']/figure")
            self.assertEqual(len(wrapped_figures), 1, include_name)
            drawings = wrapped_figures[0].findall('svg')
            self.assertEqual([drawing.get('class') for drawing in drawings],
                             ['lv-fig lv-layout-narrow', 'lv-fig lv-layout-wide'], include_name)


class Tilde(NamedTuple):
    """A drawn tilde: where it starts, how wide it is, and how far it rises and falls, in px."""

    x: float
    y: float
    width: float
    rise: float
    fall: float


def drawn_tildes(svg: ElementTree.Element) -> List[Tilde]:
    """Return the drawn tildes, and fail when an accent isn't one."""
    tildes = []
    for element in svg.iter('path'):
        if element.get('class') != 'accent':
            continue
        path = TILDE_PATH.fullmatch(element.attrib['d'])
        if path is None:
            raise AssertionError(f'{element.attrib["d"]} is no tilde')
        # A quadratic curve reaches half of its control point's height
        x, y, _, control_height, first_width, second_width = (float(value)
                                                              for value in path.groups())
        tildes.append(Tilde(x, y, first_width + second_width, -control_height / 2,
                            -control_height / 2))
    return tildes


def is_over(tilde: Tilde, x: float, y: float) -> bool:
    """Return whether a tilde lies over the ω whose text starts at x, y."""
    return (x < tilde.x < x + MEAN_BAR_SHORTEST
            and TILDE_HEIGHTS[0] < y - tilde.y < TILDE_HEIGHTS[1])


def mean_label_starts(svg: ElementTree.Element) -> List[Tuple[float, float]]:
    """Return where each label with the mean's symbol starts: an ω with the one index z."""
    return [(float(element.attrib['x']), float(element.attrib['y']))
            for element in svg.iter('text')
            if ''.join(element.itertext()).startswith(MEAN_SYMBOL_TEXT)
            and not ''.join(element.itertext()).startswith(READING_SYMBOL_TEXT)]


def reading_label_starts(svg: ElementTree.Element) -> List[Tuple[float, float]]:
    """Return where each label with a reading's symbol starts: an ω with two indices."""
    return [(float(element.attrib['x']), float(element.attrib['y']))
            for element in svg.iter('text')
            if ''.join(element.itertext()).startswith(READING_SYMBOL_TEXT)]


def drawings_with_the_mean_symbol(figures: ModuleType) -> List[Any]:
    """Return the drawings that label the mean with its symbol, in all their layouts."""
    trace = figures.synthetic_trace()
    drawings = [figures.trace_figure(trace, layout) for layout in figures.TRACE_LAYOUTS]
    return drawings + [figures.three_readings_figure(layout)
                       for layout in figures.READINGS_LAYOUTS]


class TestMeanSymbol(unittest.TestCase):
    """Each label with the mean's symbol has the bar over its ω, in the trace and the readings."""

    def test_every_mean_symbol_has_one_bar_over_its_omega(self) -> None:
        """Check that each symbol has one horizontal bar, wide enough, just above its ω."""
        for drawing in drawings_with_the_mean_symbol(load_script()):
            svg = ElementTree.fromstring(drawing.svg())
            starts = mean_label_starts(svg)
            paths = [MEAN_BAR_PATH.fullmatch(element.attrib['d'])
                     for element in svg.iter('path') if element.get('class') == 'mean-bar']
            bars = [tuple(float(value) for value in path.groups()) for path in paths if path]
            self.assertEqual(len(bars), len(paths), f"{drawing.name}: a bar that isn't horizontal")
            self.assertTrue(starts, drawing.name)
            self.assertEqual(len(bars), len(starts), drawing.name)
            for x, y in starts:
                over = [(start, bar_y, end) for start, bar_y, end in bars
                        if x < start and start + MEAN_BAR_SHORTEST <= end < x + MEAN_BAR_REACH
                        and MEAN_BAR_HEIGHTS[0] < y - bar_y < MEAN_BAR_HEIGHTS[1]]
                self.assertEqual(len(over), 1, f'{drawing.name} at {x}, {y}')

    def test_every_mean_and_reading_symbol_has_one_tilde_over_its_omega(self) -> None:
        """Check the tildes' number and places in the trace's layouts and the three readings."""
        for drawing in drawings_with_the_mean_symbol(load_script()):
            svg = ElementTree.fromstring(drawing.svg())
            mean_starts = mean_label_starts(svg)
            self.assertTrue(mean_starts, drawing.name)
            starts = mean_starts + reading_label_starts(svg)
            tildes = drawn_tildes(svg)
            self.assertEqual(len(tildes), len(starts), drawing.name)
            for x, y in starts:
                over = [tilde for tilde in tildes if is_over(tilde, x, y)]
                self.assertEqual(len(over), 1, f'{drawing.name} at {x}, {y}')

    def test_every_drawn_tilde_visibly_rises_and_falls_across_its_width(self) -> None:
        """Check each tilde's wave, which tells it from a bar or a stroke, in every layout."""
        figures = load_script()
        drawings = drawings_with_the_mean_symbol(figures)
        drawings += [figures.turn_figure(layout) for layout in figures.TURN_LAYOUTS]
        for drawing in drawings:
            tildes = drawn_tildes(ElementTree.fromstring(drawing.svg()))
            self.assertTrue(tildes, drawing.name)
            for tilde in tildes:
                self.assertGreater(tilde.width, VISIBLE_TILDE_WIDTH, drawing.name)
                self.assertGreater(tilde.rise, VISIBLE_WAVE, drawing.name)
                self.assertGreater(tilde.fall, VISIBLE_WAVE, drawing.name)

    def test_three_readings_figure_leaves_room_between_the_means_name_and_its_bar(self) -> None:
        """Check the distance from the baseline of "sample mean" to the bar below it."""
        figures = load_script()
        for layout in figures.READINGS_LAYOUTS:
            svg = ElementTree.fromstring(figures.three_readings_figure(layout).svg())
            # The name above the line. The wide layout's legend has the words a second time
            _, name_y = min(text_positions(svg, 'sample mean'), key=lambda position: position.y)
            bars = [MEAN_BAR_PATH.fullmatch(element.attrib['d'])
                    for element in svg.iter('path') if element.get('class') == 'mean-bar']
            self.assertEqual(len(bars), 1, layout.name)
            bar = bars[0]
            assert bar is not None
            self.assertGreater(float(bar.group(2)) - name_y, ROOM_UNDER_A_LINE, layout.name)

    def test_three_readings_figure_labels_the_mean_line_with_the_symbol_above_it(self) -> None:
        """Check that the symbol stands above the mean's line, with the line through it."""
        figures = load_script()
        for layout in figures.READINGS_LAYOUTS:
            svg = ElementTree.fromstring(figures.three_readings_figure(layout).svg())
            label_x, label_y = one_text_position(svg, EXPECTED_MEAN_SYMBOL_LABEL)
            lines = [VERTICAL_LINE.fullmatch(element.attrib['d'])
                     for element in svg.iter('path') if element.get('class') == 'mean-line'
                     and VERTICAL_LINE.fullmatch(element.attrib['d'])]
            self.assertEqual(len(lines), 1, layout.name)
            line = lines[0]
            assert line is not None
            line_x, line_top = float(line.group(1)), float(line.group(2))
            self.assertLess(label_x, line_x, layout.name)
            self.assertLess(line_x, label_x + MEAN_SYMBOL_REACH, layout.name)
            self.assertLess(label_y, line_top, layout.name)


class TestThreeReadings(unittest.TestCase):
    """The figure of the worked example: three readings, their sample mean, their deviations."""

    def test_each_layout_draws_the_three_readings_one_step_apart_around_the_mean_line(
            self) -> None:
        """Check the dots on the axis, the equal distances and the line at the middle dot."""
        figures = load_script()
        for layout in figures.READINGS_LAYOUTS:
            svg = ElementTree.fromstring(figures.three_readings_figure(layout).svg())
            dots = [(float(element.attrib['cx']), float(element.attrib['cy']))
                    for element in svg.iter('circle') if element.get('class') == 'reading-dot'
                    and float(element.attrib['cy']) == figures.READINGS_AXIS_Y]
            self.assertEqual(len(dots), len(figures.YAW_RATES_ONE_STEP_APART), layout.name)
            first, middle, last = (x for x, _ in dots)
            self.assertAlmostEqual(middle - first, layout.pixels_per_step)
            self.assertAlmostEqual(last - middle, layout.pixels_per_step)
            lines = [VERTICAL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                     if element.get('class') == 'mean-line'
                     and VERTICAL_LINE.fullmatch(element.attrib['d'])]
            line = lines[0]
            assert line is not None
            self.assertAlmostEqual(float(line.group(1)), middle, delta=SVG_COORDINATE_TOLERANCE)
            self.assertGreater(float(line.group(3)), figures.READINGS_AXIS_Y)

    def test_each_layout_names_the_readings_by_their_symbol_number_and_value(self) -> None:
        """Check each label's place: a fixed reach left of its dot's middle, under the axis."""
        figures = load_script()
        for layout in figures.READINGS_LAYOUTS:
            svg = ElementTree.fromstring(figures.three_readings_figure(layout).svg())
            dots = sorted(float(element.attrib['cx']) for element in svg.iter('circle')
                          if element.get('class') == 'reading-dot'
                          and float(element.attrib['cy']) == figures.READINGS_AXIS_Y)
            for label, dot_x in zip(EXPECTED_READING_LABELS, dots):
                x, y = one_text_position(svg, label)
                self.assertLess(abs(x + figures.READING_LABEL_REACH - dot_x),
                                SVG_COORDINATE_TOLERANCE, f'{label} {layout.name}')
                self.assertGreater(y, figures.READINGS_AXIS_Y, f'{label} {layout.name}')

    def test_each_layout_leads_a_dashed_arrow_from_beside_the_mean_line_to_each_outer_reading(
            self) -> None:
        """Check each arrow's start dot, its gap from the line and its tip at the reading."""
        figures = load_script()
        for layout in figures.READINGS_LAYOUTS:
            svg = ElementTree.fromstring(figures.three_readings_figure(layout).svg())
            mean_x = layout.width / 2
            # The arrows of the drawing. The wide layout's legend has a third one, lower down
            lines = [LEVEL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                     if element.get('class') == 'deviation-line']
            arrows = [tuple(float(value) for value in line.groups()) for line in lines
                      if line is not None and float(line.group(2)) == figures.READINGS_ARROW_Y]
            self.assertEqual(len(arrows), 2, layout.name)
            starts = [(float(element.attrib['cx']), float(element.attrib['cy']))
                      for element in svg.iter('circle')
                      if element.get('class') == 'deviation-head']
            self.assertEqual(len(starts), 2, layout.name)
            tips = [curve[0] for curve in drawn_curves(svg, 'deviation-head')
                    if curve[0].y == figures.READINGS_ARROW_Y]
            for (start_x, _, end_x), start, tip, side in zip(arrows, starts, tips, (-1, 1)):
                self.assertAlmostEqual(start_x, mean_x + side * figures.DEVIATION_GAP)
                self.assertEqual(start, (start_x, figures.READINGS_ARROW_Y))
                reading_x = mean_x + side * layout.pixels_per_step
                self.assertEqual(side * (end_x - start_x) > 0, True, layout.name)
                self.assertLess(abs(tip.x - reading_x), 2, layout.name)

    def test_each_layout_labels_the_three_deviations(self) -> None:
        """Check the labels over the two arrows and the 0 beside the middle reading."""
        figures = load_script()
        for layout in figures.READINGS_LAYOUTS:
            svg = ElementTree.fromstring(figures.three_readings_figure(layout).svg())
            mean_x = layout.width / 2
            below, zero, above = (one_text_position(svg, label)
                                  for label in EXPECTED_DEVIATION_LABELS)
            self.assertAlmostEqual(below.x, mean_x - layout.pixels_per_step / 2)
            self.assertAlmostEqual(above.x, mean_x + layout.pixels_per_step / 2)
            for label_position in (below, above):
                self.assertLess(label_position.y, figures.READINGS_ARROW_Y, layout.name)
            self.assertGreater(zero.x, mean_x, layout.name)
            self.assertTrue(figures.READINGS_ARROW_Y < zero.y < figures.READINGS_AXIS_Y,
                            layout.name)

    def test_only_the_wide_layout_has_the_readings_in_rad_per_s_and_a_legend(self) -> None:
        """Count the texts in rad/s and the legend entries in the narrow and the wide drawing."""
        figures = load_script()
        narrow, wide = figures.READINGS_LAYOUTS
        self.assertEqual((narrow.css_class, wide.css_class),
                         (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT))
        narrow_svg = ElementTree.fromstring(figures.three_readings_figure(narrow).svg())
        wide_svg = ElementTree.fromstring(figures.three_readings_figure(wide).svg())
        for label in EXPECTED_READINGS_IN_RAD_PER_S + EXPECTED_READINGS_LEGEND[2:]:
            self.assertEqual(len(text_positions(narrow_svg, label)), 0, label)
            self.assertEqual(len(text_positions(wide_svg, label)), 1, label)
        # "sample mean" also stands above the line in both layouts
        self.assertEqual(len(text_positions(narrow_svg, 'sample mean')), 1)
        self.assertEqual(len(text_positions(wide_svg, 'sample mean')), 2)
        self.assertEqual(len(text_positions(wide_svg, 'reading')), 1)

    def test_rate_text_gives_zero_exactly_and_the_other_readings_rounded(self) -> None:
        """Compare the rate texts of zero, one and two steps with the expected ones."""
        figures = load_script()
        self.assertEqual([figures.rate_text(steps) for steps in (0, 1, 2)],
                         EXPECTED_READINGS_IN_RAD_PER_S)

    def test_signed_steps_label_gives_a_sign_to_every_step_but_zero(self) -> None:
        """Read the labels of minus one, zero, one and two steps."""
        figures = load_script()
        self.assertEqual([figures.signed_steps_label(steps) for steps in (-1, 0, 1, 2)],
                         ['−Δ', '0', '+Δ', '+2Δ'])

    def test_readings_are_dark_dots_the_mean_a_solid_line_and_a_deviation_a_dashed_arrow(
            self) -> None:
        """Check the three marks' rules: each differs from the others by more than its color."""
        rules = dict(load_script().NOISE_RULES)
        dot = rules['.lv-noise .lv-fig .reading-dot']
        mean = rules['.lv-noise .lv-fig .mean-line']
        deviation = rules['.lv-noise .lv-fig .deviation-line']
        self.assertIn('fill:var(--md-default-fg-color)', dot)
        self.assertNotIn('stroke-dasharray', mean)
        self.assertIn('stroke-dasharray', deviation)
        self.assertIn('stroke:var(--lv-imu)', mean)
        self.assertNotIn('--lv-imu', deviation)

    def test_three_readings_caption_names_each_deviation_from_the_sample_mean(self) -> None:
        """Read the include's caption: the step, the dots, the mean's line and the deviations."""
        text = (INCLUDES / 'imu-noise-three-readings.html').read_text(encoding='utf-8')
        self.assertIn('<figcaption>Three readings, one output step Δ = 1/900 rad/s apart. Dots '
                      'are readings and the solid line is their sample mean. Each dashed arrow '
                      "is a reading's deviation from the sample mean: −Δ, 0 and +Δ.</figcaption>",
                      text)

    def test_three_readings_title_names_the_mean_and_the_three_deviations(self) -> None:
        """Read the start and the end of the drawing's accessible name."""
        title = load_script().three_readings_title()
        self.assertTrue(title.startswith('Three yaw-rate readings as dots on an axis: zero, one '
                                         'output step and two output steps. A solid line marks '
                                         'their sample mean, one step.'))
        self.assertTrue(title.endswith('The middle reading lies on the line, with the deviation '
                                       '0'))


class Frame(NamedTuple):
    """A drawn rectangle by its four edges, in px."""

    left: float
    top: float
    right: float
    bottom: float

    def holds(self, x: float, y: float) -> bool:
        """Return whether a point lies inside the rectangle."""
        return self.left < x < self.right and self.top < y < self.bottom


class Arrow(NamedTuple):
    """A drawn vertical arrow: its x, where its line starts, its head's tip and its head's base."""

    x: float
    start_y: float
    tip_x: float
    tip_y: float
    base_ys: Tuple[float, float]


def drawn_frame(svg: ElementTree.Element, css_class: str) -> Frame:
    """Return the one rectangle of a class in a drawing."""
    rectangles = [element for element in svg.iter('rect') if element.get('class') == css_class]
    if len(rectangles) != 1:
        raise AssertionError(f'{len(rectangles)} rectangles of the class {css_class}')
    x, y, width, height = (float(rectangles[0].attrib[name])
                           for name in ('x', 'y', 'width', 'height'))
    return Frame(x, y, x + width, y + height)


def drawn_arrows(svg: ElementTree.Element, kind: str) -> List[Arrow]:
    """Return the vertical arrows of a kind, bias or noise, in the order they are drawn."""
    lines = [VERTICAL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
             if element.get('class') == f'{kind}-line']
    heads = [HEAD.fullmatch(element.attrib['d']) for element in svg.iter('path')
             if element.get('class') == f'{kind}-head']
    if len(lines) != len(heads):
        raise AssertionError(f'{len(lines)} {kind} lines and {len(heads)} heads')
    arrows = []
    for line, head in zip(lines, heads):
        if line is None or head is None:
            raise AssertionError(f'a {kind} arrow that is no vertical line with a head')
        arrows.append(Arrow(float(line.group(1)), float(line.group(2)), float(head.group(1)),
                            float(head.group(2)), (float(head.group(4)), float(head.group(6)))))
    return arrows


def level_line_heights(svg: ElementTree.Element, css_class: str, frame: Frame) -> List[float]:
    """Return the y of each horizontal line of a class that runs inside a rectangle."""
    heights = []
    for element in svg.iter('path'):
        line = LEVEL_LINE.fullmatch(element.attrib['d'])
        if element.get('class') == css_class and line is not None:
            start_x, y, end_x = (float(value) for value in line.groups())
            if frame.holds((start_x + end_x) / 2, y):
                heights.append(y)
    return heights


def text_positions(svg: ElementTree.Element, label: str) -> List[SvgPoint]:
    """Return where each text with a label starts or is anchored in a drawing."""
    return [SvgPoint(float(element.attrib['x']), float(element.attrib['y']))
            for element in svg.iter('text') if ''.join(element.itertext()) == label]


def one_text_position(svg: ElementTree.Element, label: str) -> SvgPoint:
    """Return where the one text with a label stands, and fail when there isn't exactly one."""
    positions = text_positions(svg, label)
    if len(positions) != 1:
        raise AssertionError(f'{len(positions)} texts "{label}"')
    return positions[0]


def marked_dots(svg: ElementTree.Element) -> List[SvgPoint]:
    """Return the middles of the marked reading's dots, the plot's first and then the box's."""
    return [SvgPoint(float(element.attrib['cx']), float(element.attrib['cy']))
            for element in svg.iter('circle') if element.get('class') == 'marked-reading']


class TestTurnFigure(unittest.TestCase):
    """The turn figure shows the model: the true yaw rate, plus the bias, plus the noise."""

    def test_turn_rests_then_turns_then_rests_with_a_smooth_start_and_end(self) -> None:
        """Check the true yaw rate: 0 at both ends, the peak in the middle, no jump."""
        figures = load_script()
        duration = sum(figures.TURN_PHASES)
        self.assertEqual(figures.turn_true_rate(0), 0)
        self.assertEqual(figures.turn_true_rate(duration), 0)
        self.assertAlmostEqual(figures.turn_true_rate(duration / 2), figures.TURN_PEAK)
        rates = [figures.turn_true_rate(step / 100) for step in range(round(duration * 100) + 1)]
        self.assertLessEqual(max(abs(after - before) for before, after in zip(rates, rates[1:])),
                             TURN_LARGEST_STEP)

    def test_turn_readings_are_20_ms_apart_and_add_up_the_model(self) -> None:
        """Check each reading against the true yaw rate plus the bias plus its noise."""
        figures = load_script()
        samples = figures.turn_samples()
        self.assertEqual(samples[0].seconds, 0)
        self.assertAlmostEqual(samples[-1].seconds, sum(figures.TURN_PHASES))
        for before, after in zip(samples, samples[1:]):
            self.assertAlmostEqual(after.seconds - before.seconds, 1 / EXPECTED_SAMPLE_RATE_HZ)
        for sample in samples:
            self.assertAlmostEqual(sample.true_rate, figures.turn_true_rate(sample.seconds))
            self.assertAlmostEqual(sample.reading,
                                   sample.true_rate + figures.TURN_BIAS + sample.noise)

    def test_marked_reading_lies_between_the_true_and_the_shifted_curve(self) -> None:
        """Check that the marked noise is negative and smaller than the bias, so arrows part."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        self.assertLess(marked.noise, 0)
        self.assertLess(marked.true_rate, marked.reading)
        self.assertLess(marked.reading, marked.true_rate + figures.TURN_BIAS)

    def test_readings_within_counts_the_readings_at_most_a_distance_from_the_expected_one(
            self) -> None:
        """Check that three of five readings lie within 0.03 rad/s, the boundary included."""
        figures = load_script()
        noises = (0.0, 0.02, -0.03, 0.031, -0.2)
        samples = [figures.TurnSample(0.0, 0.5, noise, 0.5 + figures.TURN_BIAS + noise)
                   for noise in noises]
        self.assertEqual(figures.readings_within(samples, 0.03), 3)

    def test_page_counts_the_turns_readings_within_one_standard_deviation_as_the_script_does(
            self) -> None:
        """Compare the page's standard deviation, count and number of dots with the readings."""
        figures = load_script()
        samples = figures.turn_samples()
        sentence = READINGS_WITHIN_SENTENCE.search(NOISE_PAGE.read_text(encoding='utf-8'))
        assert sentence is not None
        sigma, within, count, distance = sentence.groups()
        self.assertEqual(float(sigma), figures.TURN_NOISE)
        self.assertEqual(float(distance), figures.TURN_NOISE)
        self.assertEqual(int(count), len(samples))
        self.assertEqual(int(within), figures.readings_within(samples, figures.TURN_NOISE))

    def test_each_turn_layout_draws_the_bias_up_and_the_noise_down_at_the_marked_reading(
            self) -> None:
        """Check where each arrow of the plot starts and where its head's tip ends."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        shifted = marked.true_rate + figures.TURN_BIAS
        expected = {'bias': (figures.turn_y(marked.true_rate), figures.turn_y(shifted)),
                    'noise': (figures.turn_y(shifted), figures.turn_y(marked.reading))}
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            in_plot = {}
            for kind, (start_y, tip_y) in expected.items():
                # The plot's arrow is drawn before the enlarged box's
                arrow = drawn_arrows(svg, kind)[0]
                in_plot[kind] = arrow
                self.assertAlmostEqual(arrow.start_y, start_y, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{kind} {layout.name}')
                self.assertAlmostEqual(arrow.tip_y, tip_y, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{kind} {layout.name}')
                self.assertAlmostEqual(arrow.tip_x, arrow.x, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{kind} {layout.name}')
                # The base lies behind the tip: below it for an arrow up, above it for one down
                pointing_up = tip_y < start_y
                for base_y in arrow.base_ys:
                    self.assertEqual(base_y > arrow.tip_y, pointing_up, f'{kind} {layout.name}')
            marked_x = figures.turn_x(marked.seconds, layout)
            self.assertLess(in_plot['bias'].x, marked_x, layout.name)
            self.assertLess(marked_x, in_plot['noise'].x, layout.name)

    def test_each_turn_layout_plots_the_curves_and_the_readings_at_their_values(self) -> None:
        """Check the curves at the marked time, the marked dot and every reading's dot."""
        figures = load_script()
        true_rate, shifted, reading = EXPECTED_MARKED_RATES
        samples = figures.turn_samples()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            marked_x = figures.turn_x(EXPECTED_MARKED_SECONDS, layout)
            curves = {element.get('class'): element.attrib['d'] for element in svg.iter('path')
                      if element.get('class') in ('true-line', 'shifted-line')
                      and len(element.attrib['d']) > 100}
            ramp_x = figures.turn_x(EXPECTED_RAMP_SECONDS, layout)
            ramp_true, ramp_shifted = EXPECTED_RAMP_RATES
            expected_points = (('true-line', marked_x, true_rate),
                               ('shifted-line', marked_x, shifted),
                               ('true-line', ramp_x, ramp_true),
                               ('shifted-line', ramp_x, ramp_shifted))
            for kind, x, rate in expected_points:
                points = [SvgPoint(float(point_x), float(point_y))
                          for point_x, point_y in PATH_POINT.findall(curves[kind])]
                point = min(points, key=lambda candidate: abs(candidate.x - x))
                self.assertLess(math.dist(point, (x, figures.turn_y(rate))),
                                SVG_COORDINATE_TOLERANCE, f'{kind} at {x} in {layout.name}')
            dots = [(float(element.attrib['cx']), float(element.attrib['cy']))
                    for element in svg.iter('circle') if element.get('class') == 'reading']
            for sample in samples:
                expected = (figures.turn_x(sample.seconds, layout), figures.turn_y(sample.reading))
                self.assertTrue(any(math.dist(dot, expected) < SVG_COORDINATE_TOLERANCE
                                    for dot in dots), f'{sample.seconds} s in {layout.name}')
            ramp = samples[RAMP_READING_INDEX]
            for rate in (ramp.true_rate, ramp.true_rate + figures.TURN_BIAS):
                self.assertGreater(abs(figures.turn_y(ramp.reading) - figures.turn_y(rate)),
                                   SVG_COORDINATE_TOLERANCE)
            # The plot's marked dot is drawn before the enlarged box's
            in_plot = marked_dots(svg)[0]
            self.assertAlmostEqual(in_plot.x, marked_x, delta=SVG_COORDINATE_TOLERANCE)
            self.assertAlmostEqual(in_plot.y, figures.turn_y(reading),
                                   delta=SVG_COORDINATE_TOLERANCE)

    def test_each_turn_layout_draws_every_reading_and_the_legends_dot(self) -> None:
        """Count the readings' dots: one per sample and one in the legend."""
        figures = load_script()
        count = len(figures.turn_samples())
        for layout in figures.TURN_LAYOUTS:
            svg = figures.turn_figure(layout).svg()
            self.assertEqual(svg.count('class="reading"'), count + 1, layout.name)

    def test_each_turn_layout_shows_its_legend_and_arrow_labels_once(self) -> None:
        """Check the three legend entries and the plot's labels b and n_i by their text."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            texts = [''.join(element.itertext()) for element in svg.iter('text')]
            for label in EXPECTED_TURN_LEGEND + TURN_ARROW_LABELS:
                self.assertEqual(texts.count(label), 1, f'{label} in {layout.name}')

    def test_turn_figure_marks_only_a_reading_with_a_tilde(self) -> None:
        """Check each layout's two tildes: over the legend's reading and the box's reading."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            tildes = drawn_tildes(svg)
            self.assertEqual(len(tildes), 2, layout.name)
            for label in (EXPECTED_TURN_LEGEND[-1], EXPECTED_BOX_RELATION):
                x, y = one_text_position(svg, label)
                self.assertEqual(sum(1 for tilde in tildes if is_over(tilde, x, y)), 1,
                                 f'{label} in {layout.name}')

    def test_each_turn_layout_frames_the_marked_reading_and_its_arrows_in_the_plot(self) -> None:
        """Check that the frame holds the dot, both arrows and their labels, inside the plot."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            frame = drawn_frame(svg, 'selection')
            self.assertTrue(frame.holds(*marked_dots(svg)[0]), layout.name)
            for kind in ('bias', 'noise'):
                arrow = drawn_arrows(svg, kind)[0]
                self.assertTrue(frame.holds(arrow.x, arrow.start_y - 1)
                                or frame.holds(arrow.x, arrow.start_y + 1),
                                f'{kind} {layout.name}')
                self.assertTrue(frame.holds(arrow.tip_x, arrow.tip_y), f'{kind} {layout.name}')
            for label in TURN_ARROW_LABELS:
                self.assertTrue(frame.holds(*one_text_position(svg, label)),
                                f'{label} {layout.name}')
            self.assertGreater(frame.left, figures.TURN_PLOT_LEFT, layout.name)
            self.assertLess(frame.right, layout.plot_right, layout.name)
            self.assertGreater(frame.top, figures.TURN_PLOT_TOP, layout.name)

    def test_each_turn_layout_labels_the_frame_and_the_box_with_the_marked_time(self) -> None:
        """Check the time under the frame's middle and in the enlarged box's heading."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            frame = drawn_frame(svg, 'selection')
            x, y = one_text_position(svg, EXPECTED_SELECTION_LABEL)
            self.assertAlmostEqual(x, (frame.left + frame.right) / 2,
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
            self.assertGreater(y, frame.bottom, layout.name)
            box = drawn_frame(svg, 'detail-box')
            for line in EXPECTED_BOX_HEADING:
                self.assertTrue(box.holds(*one_text_position(svg, line)),
                                f'{line} {layout.name}')
            self.assertTrue(EXPECTED_BOX_HEADING[1].startswith(EXPECTED_SELECTION_LABEL))

    def test_wide_turn_layout_has_the_box_beside_the_plot_and_the_narrow_one_below_the_legend(
            self) -> None:
        """Compare the box's edges with the legend's lowest line and with the plot's edges."""
        figures = load_script()
        narrow, wide = figures.TURN_LAYOUTS
        self.assertEqual((narrow.css_class, wide.css_class),
                         (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT))
        narrow_svg = ElementTree.fromstring(figures.turn_figure(narrow).svg())
        legend_y = max(one_text_position(narrow_svg, label).y for label in EXPECTED_TURN_LEGEND)
        self.assertGreater(drawn_frame(narrow_svg, 'detail-box').top,
                           legend_y + ROOM_UNDER_A_LINE)
        wide_svg = ElementTree.fromstring(figures.turn_figure(wide).svg())
        wide_box = drawn_frame(wide_svg, 'detail-box')
        self.assertGreater(wide_box.left, wide.plot_right)
        self.assertGreaterEqual(wide_box.top, figures.TURN_PLOT_TOP)
        self.assertLessEqual(wide_box.bottom, figures.turn_y(figures.TURN_RATE_RANGE[0]))

    def test_each_turn_layout_holds_the_enlarged_box_inside_the_drawing(self) -> None:
        """Compare the box's edges with the drawing's width and height."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            figure = figures.turn_figure(layout)
            box = drawn_frame(ElementTree.fromstring(figure.svg()), 'detail-box')
            self.assertGreaterEqual(box.left, 0, layout.name)
            self.assertLessEqual(box.right, layout.width, layout.name)
            self.assertLessEqual(box.bottom, figure.height, layout.name)

    def test_enlarged_box_puts_the_three_yaw_rates_on_one_scale(self) -> None:
        """Check that the scale's values stand at heights in proportion to the values."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        true_rate, shifted, reading = EXPECTED_MARKED_RATES
        true_y, shifted_y, reading_y = (figures.turn_detail_y(rate, marked)
                                        for rate in EXPECTED_MARKED_RATES)
        self.assertLess(shifted_y, reading_y)
        self.assertLess(reading_y, true_y)
        self.assertAlmostEqual((true_y - reading_y) / (true_y - shifted_y),
                               (reading - true_rate) / (shifted - true_rate))
        self.assertLess(true_y, figures.TURN_DETAIL_HEIGHT)

    def test_enlarged_box_writes_each_value_of_its_scale_at_the_height_of_its_mark(self) -> None:
        """Check the three values against the two lines and the dot of the enlarged box."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            box = drawn_frame(svg, 'detail-box')
            heights = [box.top + figures.turn_detail_y(rate, marked)
                       for rate in sorted(EXPECTED_MARKED_RATES, reverse=True)]
            for label, height in zip(EXPECTED_BOX_SCALE, heights):
                x, y = one_text_position(svg, label)
                self.assertTrue(box.holds(x, y), f'{label} {layout.name}')
                # A label's baseline lies 4 px below the middle of its letters
                self.assertAlmostEqual(y - 4, height, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{label} {layout.name}')
            highest, _, lowest = heights
            for css_class, height in (('true-line', lowest), ('shifted-line', highest)):
                levels = level_line_heights(svg, css_class, box)
                self.assertEqual(len(levels), 1, f'{css_class} {layout.name}')
                self.assertAlmostEqual(levels[0], height, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{css_class} {layout.name}')
            box_dot = marked_dots(svg)[1]
            self.assertAlmostEqual(box_dot.y, heights[1], delta=SVG_COORDINATE_TOLERANCE,
                                   msg=layout.name)

    def test_enlarged_box_draws_the_bias_up_to_the_expected_reading_and_the_noise_down_to_the_dot(
            self) -> None:
        """Compare the two arrows' ends in the box with the heights of the marked rates."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            box = drawn_frame(svg, 'detail-box')
            true_y, shifted_y, reading_y = (box.top + figures.turn_detail_y(rate, marked)
                                            for rate in EXPECTED_MARKED_RATES)
            bias, noise = (drawn_arrows(svg, kind)[1] for kind in ('bias', 'noise'))
            self.assertAlmostEqual(bias.start_y, true_y, delta=SVG_COORDINATE_TOLERANCE,
                                   msg=layout.name)
            self.assertAlmostEqual(bias.tip_y, shifted_y, delta=SVG_COORDINATE_TOLERANCE,
                                   msg=layout.name)
            self.assertAlmostEqual(noise.start_y, shifted_y, delta=SVG_COORDINATE_TOLERANCE,
                                   msg=layout.name)
            box_dot = marked_dots(svg)[1]
            self.assertAlmostEqual(noise.tip_x, box_dot.x, delta=SVG_COORDINATE_TOLERANCE,
                                   msg=layout.name)
            self.assertLess(noise.tip_y, reading_y, layout.name)
            self.assertLess(reading_y - noise.tip_y, BOX_ARROW_REACH, layout.name)

    def test_enlarged_box_labels_its_arrows_with_signed_values_that_add_up_to_the_reading(
            self) -> None:
        """Check the arrows' labels, and that the scale's values and the labels' are a sum."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            box = drawn_frame(svg, 'detail-box')
            for label in EXPECTED_BOX_ARROW_LABELS + EXPECTED_BOX_LINE_NAMES:
                self.assertTrue(box.holds(*one_text_position(svg, label)),
                                f'{label} {layout.name}')
        expected_reading, reading, true_rate = (float(value) for value in EXPECTED_BOX_SCALE)
        bias, noise = (float(label.split(' = ')[1].replace('−', '-'))
                       for label in EXPECTED_BOX_ARROW_LABELS)
        self.assertAlmostEqual(true_rate + bias, expected_reading)
        self.assertAlmostEqual(expected_reading + noise, reading)

    def test_enlarged_box_writes_the_reading_as_the_expected_reading_plus_the_noise_at_its_dot(
            self) -> None:
        """Check that the relation's text starts right of the box's dot, near its height."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            dot_x, dot_y = marked_dots(svg)[1]
            x, y = one_text_position(svg, EXPECTED_BOX_RELATION)
            self.assertGreater(x, dot_x, layout.name)
            self.assertLess(x - dot_x, BOX_RELATION_REACH, layout.name)
            self.assertLess(abs(y - dot_y), BOX_ARROW_REACH, layout.name)

    def test_marked_reading_has_an_outline_in_the_plot_and_in_the_enlarged_box(self) -> None:
        """Read the two dots' rules, and find one marked dot outside the box and one in it."""
        figures = load_script()
        rules = dict(figures.NOISE_RULES)
        self.assertRegex(rules['.lv-noise .lv-fig .marked-reading'], r'stroke:var\(')
        self.assertNotIn('stroke', rules['.lv-noise .lv-fig .reading'].replace('stroke:none', ''))
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            dots = marked_dots(svg)
            self.assertEqual(len(dots), 2, layout.name)
            self.assertFalse(drawn_frame(svg, 'detail-box').holds(*dots[0]), layout.name)
            self.assertTrue(drawn_frame(svg, 'detail-box').holds(*dots[1]), layout.name)

    def test_turn_title_reads_the_marked_readings_values_as_the_caption_does(self) -> None:
        """Read the title's sentences on the marked reading, and compare both layouts' titles."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        title = figures.turn_title(marked)
        self.assertIn('At the reading at 0.90 s, an arrow up marks the bias and an arrow down '
                      'the noise.', title)
        self.assertTrue(title.endswith('the bias leads from 0.50 up to 0.60 rad/s, and the noise '
                                       'from there down to the reading at 0.54 rad/s'))
        for layout in figures.TURN_LAYOUTS:
            self.assertEqual(figures.turn_figure(layout).title, title, layout.name)


def drawn_curves(svg: ElementTree.Element, css_class: str) -> List[List[SvgPoint]]:
    """Return the points of each path of a class with straight lines, in drawing order."""
    return [[SvgPoint(float(x), float(y))
             for x, y in PATH_POINT.findall(element.attrib['d'])]
            for element in svg.iter('path') if element.get('class') == css_class]


def hatched_shapes(svg: ElementTree.Element, pattern_id: str) -> List[ElementTree.Element]:
    """Return the elements that a hatch pattern fills, in drawing order."""
    return [element for element in svg.iter() if element.get('fill') == f'url(#{pattern_id})']


def tab_labels(include_text: str) -> List[str]:
    """Return the labels of the tab sets in an include's HTML."""
    return re.findall(r'<label for="__tabbed_[^"]+">([^<]*)</label>', include_text)


class TestBellsFigure(unittest.TestCase):
    """The bells figure draws a reading's normal distribution at three times of the turn."""

    def test_expected_reading_is_the_true_yaw_rate_plus_the_bias(self) -> None:
        """Evaluate both functions at the marked time, and the expected reading at the start."""
        figures = load_script()
        true_rate, expected, _ = EXPECTED_MARKED_RATES
        self.assertEqual(figures.turn_true_rate(EXPECTED_MARKED_SECONDS), true_rate)
        self.assertAlmostEqual(figures.expected_reading(EXPECTED_MARKED_SECONDS), expected)
        self.assertAlmostEqual(figures.expected_reading(0), figures.TURN_BIAS)

    def test_bell_density_is_1_at_the_middle_and_falls_equally_to_both_sides(self) -> None:
        """Evaluate the density at 0, at one and at two standard deviations on both sides."""
        figures = load_script()
        self.assertEqual(figures.bell_density(0), 1)
        self.assertAlmostEqual(figures.bell_density(1), math.exp(-0.5))
        self.assertEqual(figures.bell_density(-2), figures.bell_density(2))
        self.assertLess(figures.bell_density(2), figures.bell_density(1))

    def test_bell_deviations_run_from_minus_reach_to_reach_through_the_middle(self) -> None:
        """Check the list's two ends, its zero and its rising order."""
        figures = load_script()
        deviations = figures.bell_deviations(EXPECTED_BELL_REACH)
        self.assertEqual((deviations[0], deviations[-1]),
                         (-EXPECTED_BELL_REACH, EXPECTED_BELL_REACH))
        self.assertIn(0, deviations)
        self.assertEqual(deviations, sorted(deviations))

    def test_drawn_bells_end_two_and_a_half_standard_deviations_from_their_middle(self) -> None:
        """Compare the script's reach of a bell with the expected one."""
        self.assertEqual(load_script().BELL_REACH, EXPECTED_BELL_REACH)

    def test_flat_drawing_has_a_bell_at_rest_before_and_after_the_steady_turns_bell(self) -> None:
        """Check the three bells' names, their true yaw rates and the order of their times."""
        figures = load_script()
        self.assertEqual([bell.name for bell in figures.FLAT_BELLS], EXPECTED_FLAT_BELL_NAMES)
        before, steady, after = figures.FLAT_BELLS
        self.assertEqual(figures.turn_true_rate(before.seconds), 0)
        self.assertEqual(figures.turn_true_rate(steady.seconds), figures.TURN_PEAK)
        self.assertEqual(figures.turn_true_rate(after.seconds), 0)
        self.assertLess(before.seconds, steady.seconds)
        self.assertLess(steady.seconds, after.seconds)

    def test_drawing_in_space_has_a_bell_at_rest_one_speeding_up_and_the_steady_turns(
            self) -> None:
        """Check the three bells' names and their true yaw rates: zero, between and the peak."""
        figures = load_script()
        self.assertEqual([bell.name for bell in figures.SOLID_BELLS], EXPECTED_SOLID_BELL_NAMES)
        at_rest, speeding_up, steady = figures.SOLID_BELLS
        self.assertEqual(figures.turn_true_rate(at_rest.seconds), 0)
        self.assertGreater(figures.turn_true_rate(speeding_up.seconds), 0)
        self.assertLess(figures.turn_true_rate(speeding_up.seconds), figures.TURN_PEAK)
        self.assertEqual(figures.turn_true_rate(steady.seconds), figures.TURN_PEAK)

    def test_steady_turns_bell_stands_at_the_time_of_the_marked_reading(self) -> None:
        """Compare the bell's time with the marked reading's, and find the bell in both lists."""
        figures = load_script()
        self.assertEqual(figures.STEADY_TURN_BELL.seconds, EXPECTED_MARKED_SECONDS)
        self.assertIn(figures.STEADY_TURN_BELL, figures.FLAT_BELLS)
        self.assertIn(figures.STEADY_TURN_BELL, figures.SOLID_BELLS)

    def test_each_flat_bell_reaches_farthest_right_at_the_expected_reading(self) -> None:
        """Check each drawn curve's peak against the dashed line's height at the bell's time."""
        figures = load_script()
        for layout in figures.FLAT_BELLS_LAYOUTS:
            plot = layout.plot()
            svg = ElementTree.fromstring(figures.flat_bells_figure(layout).svg())
            curves = drawn_curves(svg, 'bell-curve')
            self.assertEqual(len(curves), len(figures.FLAT_BELLS), layout.name)
            for bell, curve in zip(figures.FLAT_BELLS, curves):
                peak = max(curve)
                expected = figures.turn_true_rate(bell.seconds) + figures.TURN_BIAS
                self.assertAlmostEqual(peak.y, plot.y(expected), delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{bell} {layout.name}')
                self.assertAlmostEqual(peak.x, plot.x(bell.seconds) + figures.FLAT_BELL_WIDTH,
                                       delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{bell} {layout.name}')

    def test_each_upright_bell_is_highest_over_the_expected_reading(self) -> None:
        """Check each drawn curve's top against the point above the dashed line at its time."""
        figures = load_script()
        for layout in figures.SOLID_BELLS_LAYOUTS:
            plot = layout.plot
            svg = ElementTree.fromstring(figures.solid_bells_figure(layout).svg())
            curves = drawn_curves(svg, 'bell-curve')
            self.assertEqual(len(curves), len(figures.SOLID_BELLS), layout.name)
            # The drawing adds its bells from the back to the front
            for bell, curve in zip(reversed(figures.SOLID_BELLS), curves):
                top = min(curve, key=lambda point: point.y)
                expected = figures.turn_true_rate(bell.seconds) + figures.TURN_BIAS
                on_ground = plot.at(expected, bell.seconds)
                self.assertAlmostEqual(top.x, on_ground.x, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{bell} {layout.name}')
                self.assertAlmostEqual(top.y, on_ground.y - plot.bell_height,
                                       delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{bell} {layout.name}')

    def test_flat_bells_are_equally_wide_and_span_five_standard_deviations(self) -> None:
        """Check each bell's straight edge: 2.5 σ below the expected reading to 2.5 σ above."""
        figures = load_script()
        reach = EXPECTED_BELL_REACH * figures.TURN_NOISE
        for layout in figures.FLAT_BELLS_LAYOUTS:
            plot = layout.plot()
            svg = ElementTree.fromstring(figures.flat_bells_figure(layout).svg())
            edges = [VERTICAL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                     if element.get('class') == 'bell-edge']
            self.assertEqual(len(edges), len(figures.FLAT_BELLS), layout.name)
            lengths = []
            for bell, edge in zip(figures.FLAT_BELLS, edges):
                assert edge is not None
                x, low_y, high_y = (float(value) for value in edge.groups())
                expected = figures.turn_true_rate(bell.seconds) + figures.TURN_BIAS
                self.assertAlmostEqual(x, plot.x(bell.seconds), delta=SVG_COORDINATE_TOLERANCE)
                self.assertAlmostEqual(low_y, plot.y(expected - reach),
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{bell} {layout.name}')
                self.assertAlmostEqual(high_y, plot.y(expected + reach),
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{bell} {layout.name}')
                lengths.append(low_y - high_y)
            for length in lengths:
                self.assertAlmostEqual(length, lengths[0], delta=2 * SVG_COORDINATE_TOLERANCE,
                                       msg=layout.name)

    def test_upright_bells_are_equally_wide_and_span_five_standard_deviations(self) -> None:
        """Check each bell's foot line on the ground against the yaw rates at its two ends."""
        figures = load_script()
        reach = EXPECTED_BELL_REACH * figures.TURN_NOISE
        for layout in figures.SOLID_BELLS_LAYOUTS:
            plot = layout.plot
            svg = ElementTree.fromstring(figures.solid_bells_figure(layout).svg())
            feet = drawn_curves(svg, 'bell-edge')
            self.assertEqual(len(feet), len(figures.SOLID_BELLS), layout.name)
            lengths = []
            for bell, (low, high) in zip(reversed(figures.SOLID_BELLS), feet):
                expected = figures.turn_true_rate(bell.seconds) + figures.TURN_BIAS
                for end, rate in ((low, expected - reach), (high, expected + reach)):
                    on_ground = plot.at(rate, bell.seconds)
                    self.assertLess(math.dist(end, on_ground), 2 * SVG_COORDINATE_TOLERANCE,
                                    f'{bell} {layout.name}')
                lengths.append(math.dist(low, high))
            for length in lengths:
                self.assertAlmostEqual(length, lengths[0], delta=2 * SVG_COORDINATE_TOLERANCE,
                                       msg=layout.name)

    def test_each_bells_drawing_hatches_one_standard_deviation_to_each_side_with_its_pattern(
            self) -> None:
        """Check the hatched shapes: one per bell and the legend's, over ±σ around the middle."""
        figures = load_script()
        drawings = [(figures.flat_bells_figure(layout), figures.FLAT_BELLS)
                    for layout in figures.FLAT_BELLS_LAYOUTS]
        drawings += [(figures.solid_bells_figure(layout), figures.SOLID_BELLS)
                     for layout in figures.SOLID_BELLS_LAYOUTS]
        for drawing, bells in drawings:
            svg = ElementTree.fromstring(drawing.svg())
            patterns = [pattern.attrib['id'] for pattern in svg.iter('pattern')]
            self.assertEqual(patterns, [f'{drawing.name}-hatch'])
            shapes = hatched_shapes(svg, patterns[0])
            self.assertEqual([shape.tag for shape in shapes], ['path'] * len(bells) + ['rect'],
                             drawing.name)
        for layout in figures.FLAT_BELLS_LAYOUTS:
            plot = layout.plot()
            svg = ElementTree.fromstring(figures.flat_bells_figure(layout).svg())
            shapes = hatched_shapes(svg, f'{layout.name}-hatch')
            for bell, shape in zip(figures.FLAT_BELLS, shapes):
                heights = [float(y) for _, y in PATH_POINT.findall(shape.attrib['d'])]
                expected = figures.turn_true_rate(bell.seconds) + figures.TURN_BIAS
                self.assertAlmostEqual(min(heights), plot.y(expected + figures.TURN_NOISE),
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{bell} {layout.name}')
                self.assertAlmostEqual(max(heights), plot.y(expected - figures.TURN_NOISE),
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{bell} {layout.name}')

    def test_marked_reading_lies_two_standard_deviations_below_the_middle_of_its_bell(
            self) -> None:
        """Check the marked dot in both drawings against the expected reading minus 2 σ."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        self.assertAlmostEqual(figures.marked_deviations(marked), EXPECTED_MARKED_DEVIATIONS)
        _, expected, _ = EXPECTED_MARKED_RATES
        two_below = expected + EXPECTED_MARKED_DEVIATIONS * figures.TURN_NOISE
        for layout in figures.FLAT_BELLS_LAYOUTS:
            plot = layout.plot()
            svg = ElementTree.fromstring(figures.flat_bells_figure(layout).svg())
            # The plot's dot is drawn before the legend's
            x, y = marked_dots(svg)[0]
            self.assertAlmostEqual(x, plot.x(EXPECTED_MARKED_SECONDS),
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
            self.assertAlmostEqual(y, plot.y(two_below), delta=SVG_COORDINATE_TOLERANCE,
                                   msg=layout.name)
            # On the bell's straight edge, between the hatched part and the bell's lower end
            self.assertGreater(y, plot.y(expected - figures.TURN_NOISE), layout.name)
            self.assertLess(y, plot.y(expected - EXPECTED_BELL_REACH * figures.TURN_NOISE),
                            layout.name)
        for solid_layout in figures.SOLID_BELLS_LAYOUTS:
            svg = ElementTree.fromstring(figures.solid_bells_figure(solid_layout).svg())
            on_ground = solid_layout.plot.at(two_below, EXPECTED_MARKED_SECONDS)
            self.assertLess(math.dist(marked_dots(svg)[0], on_ground),
                            2 * SVG_COORDINATE_TOLERANCE, solid_layout.name)

    def test_each_bells_drawing_names_its_bells_above_them(self) -> None:
        """Check the names' texts, and that each stands above the top of a drawn bell."""
        figures = load_script()
        for layout in figures.FLAT_BELLS_LAYOUTS:
            svg = ElementTree.fromstring(figures.flat_bells_figure(layout).svg())
            tops = [min(y for _, y in curve) for curve in drawn_curves(svg, 'bell-curve')]
            for name in set(EXPECTED_FLAT_BELL_NAMES):
                positions = text_positions(svg, name)
                self.assertEqual(len(positions), EXPECTED_FLAT_BELL_NAMES.count(name),
                                 f'{name} {layout.name}')
                for _, y in positions:
                    self.assertTrue(any(0 < top - y < 3 * TEXT_ASCENT for top in tops),
                                    f'{name} {layout.name}')
        for solid_layout in figures.SOLID_BELLS_LAYOUTS:
            svg = ElementTree.fromstring(figures.solid_bells_figure(solid_layout).svg())
            highest_points = [min(curve, key=lambda point: point.y)
                              for curve in drawn_curves(svg, 'bell-curve')]
            # The drawing adds its bells from the back to the front
            for name, (top_x, top_y) in zip(reversed(EXPECTED_SOLID_BELL_NAMES), highest_points):
                x, y = one_text_position(svg, name)
                self.assertAlmostEqual(x, top_x, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{name} {solid_layout.name}')
                self.assertTrue(0 < top_y - y < 3 * TEXT_ASCENT, f'{name} {solid_layout.name}')

    def test_each_bells_drawing_labels_the_hatched_interval_of_the_steady_turn(self) -> None:
        """Build the interval's label from the constants, and find it below the bell's name."""
        figures = load_script()
        _, expected, _ = EXPECTED_MARKED_RATES
        self.assertEqual(
            ''.join(span.content for span in figures.spread_interval_spans(
                EXPECTED_MARKED_SECONDS)), EXPECTED_HATCHED_INTERVAL)
        self.assertEqual(EXPECTED_HATCHED_INTERVAL,
                         f'± σ: {expected - figures.TURN_NOISE:.2f}–'
                         f'{expected + figures.TURN_NOISE:.2f} rad/s')
        drawings = [figures.flat_bells_figure(layout) for layout in figures.FLAT_BELLS_LAYOUTS]
        drawings += [figures.solid_bells_figure(layout) for layout in figures.SOLID_BELLS_LAYOUTS]
        for drawing in drawings:
            svg = ElementTree.fromstring(drawing.svg())
            _, name_y = one_text_position(svg, 'steady turn')
            _, interval_y = one_text_position(svg, EXPECTED_HATCHED_INTERVAL)
            self.assertGreater(interval_y - name_y, TEXT_ASCENT + TEXT_DESCENT, drawing.name)

    def test_flat_drawing_brackets_one_standard_deviation_right_of_the_steady_turns_bell(
            self) -> None:
        """Check the bracket's ends, its side of the bell, and the label right of it."""
        figures = load_script()
        _, expected, _ = EXPECTED_MARKED_RATES
        bracket_path = re.compile(r'M(-?[\d.]+),(-?[\d.]+) H(-?[\d.]+) V(-?[\d.]+) H(-?[\d.]+)')
        for layout in figures.FLAT_BELLS_LAYOUTS:
            plot = layout.plot()
            svg = ElementTree.fromstring(figures.flat_bells_figure(layout).svg())
            brackets = [bracket_path.fullmatch(element.attrib['d']) for element in svg.iter('path')
                        if element.get('class') == 'spread-bracket']
            self.assertEqual(len(brackets), 1, layout.name)
            bracket = brackets[0]
            assert bracket is not None
            _, top, x, bottom, _ = (float(value) for value in bracket.groups())
            self.assertGreater(x, plot.x(EXPECTED_MARKED_SECONDS) + figures.FLAT_BELL_WIDTH,
                               layout.name)
            self.assertAlmostEqual(top, plot.y(expected + figures.TURN_NOISE),
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
            self.assertAlmostEqual(bottom, plot.y(expected - figures.TURN_NOISE),
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
            label_x, label_y = one_text_position(svg, '± σ')
            self.assertGreater(label_x, x, layout.name)
            self.assertTrue(top < label_y - 4 < bottom, layout.name)

    def test_flat_drawing_has_the_key_of_more_likely_above_the_plot_under_an_arrow_to_the_right(
            self) -> None:
        """Find the key's arrow, whose head points right, and the key's text below it."""
        figures = load_script()
        for layout in figures.FLAT_BELLS_LAYOUTS:
            plot = layout.plot()
            svg = ElementTree.fromstring(figures.flat_bells_figure(layout).svg())
            lines = [LEVEL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                     if element.get('class') == 'likely-line']
            heads = drawn_curves(svg, 'likely-head')
            self.assertEqual((len(lines), len(heads)), (1, 1), layout.name)
            line = lines[0]
            assert line is not None
            start_x, arrow_y, _ = (float(value) for value in line.groups())
            tip, first_corner, second_corner = heads[0]
            # The head's tip lies right of its base and of the line's start: an arrow to the right
            self.assertGreater(tip.x, max(first_corner.x, second_corner.x), layout.name)
            self.assertGreater(tip.x, start_x, layout.name)
            self.assertAlmostEqual(tip.y, arrow_y, delta=SVG_COORDINATE_TOLERANCE)
            text_x, text_y = one_text_position(svg, LIKELY_KEY)
            self.assertGreater(text_y - TEXT_ASCENT, arrow_y, layout.name)
            self.assertLess(text_y + TEXT_DESCENT, plot.top, layout.name)
            self.assertLessEqual(text_x, layout.width, layout.name)

    def test_drawing_in_space_has_the_key_of_more_likely_beside_the_ground_under_an_arrow_up(
            self) -> None:
        """Find the key's upward arrow right of the ground's edge and the key's text below it."""
        figures = load_script()
        for layout in figures.SOLID_BELLS_LAYOUTS:
            plot = layout.plot
            svg = ElementTree.fromstring(figures.solid_bells_figure(layout).svg())
            lines = [VERTICAL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                     if element.get('class') == 'likely-line']
            heads = drawn_curves(svg, 'likely-head')
            self.assertEqual((len(lines), len(heads)), (1, 1), layout.name)
            line = lines[0]
            assert line is not None
            x, start_y, _ = (float(value) for value in line.groups())
            tip, first_corner, second_corner = heads[0]
            # The head's tip lies above its base and above the line's start: an arrow up
            self.assertLess(tip.y, min(first_corner.y, second_corner.y), layout.name)
            self.assertLess(tip.y, start_y, layout.name)
            # Right of the ground's right edge, at the heights of the arrow's two ends
            duration = sum(figures.TURN_PHASES)
            for height in (start_y, tip.y):
                seconds = (height - plot.origin.y) / plot.time_offset.y * duration
                self.assertGreater(x, plot.at(plot.highest_rate, seconds).x, layout.name)
            text_x, text_y = one_text_position(svg, LIKELY_KEY)
            self.assertGreater(text_y - TEXT_ASCENT, start_y, layout.name)
            self.assertLessEqual(text_x, layout.width, layout.name)

    def test_each_bells_drawing_shows_its_five_legend_entries_once(self) -> None:
        """Count each of the legend's five texts in all four drawings."""
        figures = load_script()
        drawings = [figures.flat_bells_figure(layout) for layout in figures.FLAT_BELLS_LAYOUTS]
        drawings += [figures.solid_bells_figure(layout) for layout in figures.SOLID_BELLS_LAYOUTS]
        for drawing in drawings:
            svg = ElementTree.fromstring(drawing.svg())
            for label in EXPECTED_BELLS_LEGEND:
                self.assertEqual(len(text_positions(svg, label)), 1, f'{label} {drawing.name}')

    def test_bells_legend_gives_the_marked_readings_side_and_distance_from_the_script(
            self) -> None:
        """Build the legend for a reading 1.5 standard deviations above its expected reading."""
        figures = load_script()
        above = figures.TurnSample(0.9, 0.5, 0.045, 0.645)
        labels = [''.join(span.content for span in entry.label)
                  for entry in figures.bells_legend(above)]
        self.assertIn('the marked reading, 1.5σ above μ(t)', labels)

    def test_no_time_line_of_the_ground_runs_through_a_bells_name(self) -> None:
        """Check each name's line of text against the heights of the ground's time lines."""
        figures = load_script()
        for layout in figures.SOLID_BELLS_LAYOUTS:
            svg = ElementTree.fromstring(figures.solid_bells_figure(layout).svg())
            time_lines = [curve[0].y for curve in drawn_curves(svg, 'ground-line')]
            self.assertGreater(len(time_lines), 2, layout.name)
            for label in EXPECTED_SOLID_BELL_NAMES + [EXPECTED_HATCHED_INTERVAL]:
                _, baseline = one_text_position(svg, label)
                for line_y in time_lines:
                    self.assertFalse(baseline - TEXT_ASCENT < line_y < baseline + TEXT_DESCENT,
                                     f'{label} {layout.name}: a line at {line_y}')

    def test_oblique_plot_puts_a_later_time_farther_back_and_a_bell_upright(self) -> None:
        """Project the ground's corners and a raised point with a plot of known offsets."""
        figures = load_script()
        plot = figures.ObliquePlot(figures.DrawingPoint(10, 100), 200,
                                   figures.DrawingPoint(40, -60), 30, 0.0, 1.0)
        duration = sum(figures.TURN_PHASES)
        self.assertEqual(plot.at(0, 0), (10, 100))
        self.assertEqual(plot.at(1, 0), (210, 100))
        self.assertEqual(plot.at(0, duration), (50, 40))
        on_ground, raised = plot.at(0.5, duration / 2), plot.at(0.5, duration / 2, 1)
        self.assertEqual(raised.x, on_ground.x)
        self.assertEqual(on_ground.y - raised.y, plot.bell_height)

    def test_bells_captions_give_the_examples_values(self) -> None:
        """Read the captions' sentences with the spread, the interval and the marked reading."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        flat = figures.flat_bells_caption(marked)
        self.assertIn('= 0.03 rad/s at every moment, so all bells are equally wide.', flat)
        self.assertIn('in the steady turn from 0.57 to 0.63 rad/s.', flat)
        self.assertIn('The marked reading of 0.54 rad/s lies 2 standard deviations below the '
                      'middle.', flat)
        self.assertIn('= 0.03 rad/s.', figures.solid_bells_caption())

    def test_bells_titles_name_each_bell_with_its_time(self) -> None:
        """Read the title's list of the three bells and its sentence on the marked reading."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        title = figures.bells_title('against time', figures.FLAT_BELLS, marked)
        self.assertIn('at three times: at rest at 0.1 s, steady turn at 0.9 s and at rest at '
                      '1.6 s.', title)
        self.assertTrue(title.endswith('The marked reading at 0.90 s lies 2 standard deviations '
                                       'from the middle of its bell'))


class TestBellsTabs(unittest.TestCase):
    """The bells figure's include is a set of two tabs, each with a drawing in two layouts."""

    def test_bells_include_has_the_flat_drawing_in_its_first_tab_and_then_the_one_in_space(
            self) -> None:
        """Read the include's tab labels, its radio inputs and the drawings in each block."""
        figures = load_script()
        text = (INCLUDES / 'imu-noise-bells.html').read_text(encoding='utf-8')
        self.assertEqual(tab_labels(text), [figures.FLAT_BELLS_TAB_LABEL,
                                            figures.SOLID_BELLS_TAB_LABEL])
        inputs = re.findall(r'<input( checked)? id="(__tabbed_bells_\d)" name="__tabbed_bells" '
                            r'type="radio">', text)
        self.assertEqual(inputs, [(' checked', '__tabbed_bells_1'), ('', '__tabbed_bells_2')])
        blocks = text.split('<div class="tabbed-block">')[1:]
        self.assertEqual(len(blocks), 2)
        for block, layouts in zip(blocks, (figures.FLAT_BELLS_LAYOUTS,
                                           figures.SOLID_BELLS_LAYOUTS)):
            self.assertEqual(re.findall(r'aria-labelledby="([^"]+)"', block),
                             [f'{layout.name}-title' for layout in layouts])

    def test_each_bells_tab_holds_both_layouts_in_the_block_that_chooses_one(self) -> None:
        """Count the layout block, the two drawings and the caption in each tab's block."""
        text = (INCLUDES / 'imu-noise-bells.html').read_text(encoding='utf-8')
        for block in text.split('<div class="tabbed-block">')[1:]:
            self.assertEqual(block.count('<div class="lv-space">'), 1)
            self.assertEqual(re.findall(r'<svg class="([^"]+)"', block),
                             ['lv-fig lv-layout-narrow', 'lv-fig lv-layout-wide'])
            self.assertEqual(block.count('<figcaption>'), 1)

    def test_no_other_tab_of_the_site_has_a_label_of_the_bells_tabs(self) -> None:
        """Check the Markdown tabs of all pages and the tabs of all other includes."""
        figures = load_script()
        labels = []
        for page in DOCS.rglob('*.md'):
            labels += re.findall(r'^\s*=== "([^"]*)"$', page.read_text(encoding='utf-8'),
                                 re.MULTILINE)
        for include in INCLUDES.glob('*.html'):
            if include.name != 'imu-noise-bells.html':
                labels += tab_labels(include.read_text(encoding='utf-8'))
        self.assertGreater(len(labels), 0)
        for label in (figures.FLAT_BELLS_TAB_LABEL, figures.SOLID_BELLS_TAB_LABEL):
            self.assertNotIn(label, labels)
        self.assertNotEqual(figures.FLAT_BELLS_TAB_LABEL, figures.SOLID_BELLS_TAB_LABEL)

    def test_bells_drawings_have_no_id_in_common(self) -> None:
        """Compare the number of the include's ids with the number of different ones."""
        text = (INCLUDES / 'imu-noise-bells.html').read_text(encoding='utf-8')
        ids = re.findall(r' id="([^"]+)"', text)
        self.assertEqual(len(ids), len(set(ids)))


class TestHistogram(unittest.TestCase):
    """The histogram counts the synthetic recording's readings on each output step."""

    def test_step_counts_give_the_number_of_readings_on_each_step_from_the_lowest_up(
            self) -> None:
        """Compare the synthetic recording's counts, their order and their total."""
        figures = load_script()
        counts = figures.step_counts(figures.synthetic_trace())
        self.assertEqual(counts, EXPECTED_STEP_COUNTS)
        self.assertEqual(list(counts), sorted(counts))
        self.assertEqual(sum(counts.values()),
                         EXPECTED_DURATION_SECONDS * EXPECTED_SAMPLE_RATE_HZ)

    def test_step_counts_give_the_recordings_sample_mean_and_standard_deviation(self) -> None:
        """Calculate both from the counts alone and compare them with the recording's."""
        figures = load_script()
        trace = figures.synthetic_trace()
        counts = figures.step_counts(trace)
        count = sum(counts.values())
        total_steps = sum(steps * number for steps, number in counts.items())
        self.assertEqual(total_steps, EXPECTED_TOTAL_STEPS)
        mean = total_steps / count
        variance = sum(number * (steps - mean) ** 2
                       for steps, number in counts.items()) / (count - 1)
        self.assertAlmostEqual(trace.mean / figures.GYROSCOPE_STEP, mean)
        self.assertAlmostEqual(trace.standard_deviation / figures.GYROSCOPE_STEP,
                               math.sqrt(variance))
        self.assertEqual(f'{math.sqrt(variance):.3f}', '0.698')

    def test_page_gives_the_histograms_numbers_as_the_recording_has_them(self) -> None:
        """Compare the page's readings, spread, distances and share with the recording."""
        figures = load_script()
        trace = figures.synthetic_trace()
        counts = figures.step_counts(trace)
        mean = trace.mean / figures.GYROSCOPE_STEP
        deviation = trace.standard_deviation / figures.GYROSCOPE_STEP
        below, above = math.floor(mean), math.ceil(mean)
        near_the_mean = counts[below] + counts[above]
        page = NOISE_PAGE.read_text(encoding='utf-8')
        self.assertIn(f'It counts the {len(trace.readings)} readings of the synthetic recording '
                      'at rest', page)
        self.assertIn(f'The sample standard deviation $s$ = {deviation:.2f} Δ is smaller than '
                      'one step.', page)
        self.assertIn(f'a reading of $\\Delta$ is {mean - below:.2f} Δ away from it, and a '
                      f'reading of $2\\Delta$ is {above - mean:.2f} Δ away.', page)
        self.assertEqual((below, above), (1, 2))
        self.assertIn(f'These two values hold {near_the_mean} of the {len(trace.readings)} '
                      f'readings, {100 * near_the_mean / len(trace.readings):.0f} %.', page)

    def test_steps_label_writes_a_number_of_steps_as_a_multiple_of_delta(self) -> None:
        """Read the labels of minus two to two steps."""
        figures = load_script()
        self.assertEqual([figures.steps_label(steps) for steps in (-2, -1, 0, 1, 2)],
                         ['−2Δ', '−Δ', '0', 'Δ', '2Δ'])

    def test_normal_model_is_highest_at_the_sample_mean_and_holds_all_readings(self) -> None:
        """Check the curve's peak, its symmetry, and the area under it by a sum of thin strips."""
        figures = load_script()
        trace = figures.synthetic_trace()
        mean = trace.mean / figures.GYROSCOPE_STEP
        deviation = trace.standard_deviation / figures.GYROSCOPE_STEP
        peak = figures.normal_readings_per_step(trace, mean)
        self.assertAlmostEqual(peak, len(trace.readings) / (deviation * math.sqrt(2 * math.pi)))
        self.assertAlmostEqual(figures.normal_readings_per_step(trace, mean - 1),
                               figures.normal_readings_per_step(trace, mean + 1))
        self.assertAlmostEqual(figures.normal_readings_per_step(trace, mean + deviation),
                               peak * math.exp(-0.5))
        strip = 0.01
        area = sum(figures.normal_readings_per_step(trace, mean + index * strip) * strip
                   for index in range(-1000, 1001))
        self.assertAlmostEqual(area, len(trace.readings), delta=1)

    def test_histogram_draws_a_bar_of_its_number_of_readings_on_each_step(self) -> None:
        """Check each bar's middle, its foot on the axis and its height against its count."""
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow = figures.PLOT_LAYOUTS[0]
        plot = figures.HistogramPlot(min(EXPECTED_STEP_COUNTS), max(EXPECTED_STEP_COUNTS))
        svg = ElementTree.fromstring(figures.histogram_figure(trace, narrow).svg())
        bars = [element for element in svg.iter('rect') if element.get('class') == 'bar']
        self.assertEqual(len(bars), len(EXPECTED_STEP_COUNTS))
        for (steps, count), bar in zip(EXPECTED_STEP_COUNTS.items(), bars):
            x, y, width, height = (float(bar.attrib[name])
                                   for name in ('x', 'y', 'width', 'height'))
            self.assertAlmostEqual(x + width / 2, plot.x(steps), delta=SVG_COORDINATE_TOLERANCE)
            self.assertAlmostEqual(y + height, plot.y(0), delta=2 * SVG_COORDINATE_TOLERANCE)
            self.assertAlmostEqual(height, count / figures.HISTOGRAM_TOP_COUNT
                                   * figures.HISTOGRAM_PLOT_HEIGHT,
                                   delta=SVG_COORDINATE_TOLERANCE, msg=str(steps))
        self.assertLess(max(EXPECTED_STEP_COUNTS.values()), figures.HISTOGRAM_TOP_COUNT)

    def test_histogram_writes_each_step_under_its_bar_and_each_count_over_it(self) -> None:
        """Compare each step label's and each count's place with the bar of its step."""
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow = figures.PLOT_LAYOUTS[0]
        plot = figures.HistogramPlot(min(EXPECTED_STEP_COUNTS), max(EXPECTED_STEP_COUNTS))
        svg = ElementTree.fromstring(figures.histogram_figure(trace, narrow).svg())
        for (steps, count), label in zip(EXPECTED_STEP_COUNTS.items(), EXPECTED_STEP_LABELS):
            # Under the axis. The level of no readings has a 0 too, left of the plot
            under_the_axis = [x for x, y in text_positions(svg, label)
                              if y > plot.y(0) + TEXT_ASCENT]
            self.assertEqual(len(under_the_axis), 1, label)
            self.assertAlmostEqual(under_the_axis[0], plot.x(steps),
                                   delta=SVG_COORDINATE_TOLERANCE)
            count_x, count_y = one_text_position(svg, str(count))
            self.assertLess(abs(count_x - plot.x(steps)), figures.HISTOGRAM_BAR_WIDTH)
            self.assertLess(count_y, plot.y(count))
            self.assertLess(plot.y(count) - count_y, TEXT_ASCENT)

    def test_histogram_draws_the_normal_curve_through_the_models_height_at_each_step(
            self) -> None:
        """Check the curve at each step and that its highest point lies at the sample mean."""
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow = figures.PLOT_LAYOUTS[0]
        plot = figures.HistogramPlot(min(EXPECTED_STEP_COUNTS), max(EXPECTED_STEP_COUNTS))
        svg = ElementTree.fromstring(figures.histogram_figure(trace, narrow).svg())
        curves = drawn_curves(svg, 'bell-curve')
        self.assertEqual(len(curves), 1)
        curve = curves[0]
        for steps in EXPECTED_STEP_COUNTS:
            point = min(curve, key=lambda candidate: abs(candidate.x - plot.x(steps)))
            self.assertAlmostEqual(point.x, plot.x(steps), delta=SVG_COORDINATE_TOLERANCE)
            self.assertAlmostEqual(point.y,
                                   plot.y(figures.normal_readings_per_step(trace, steps)),
                                   delta=SVG_COORDINATE_TOLERANCE, msg=str(steps))
        highest = min(curve, key=lambda point: point.y)
        mean_x = plot.x(trace.mean / figures.GYROSCOPE_STEP)
        # The curve has a point every twentieth of a step
        self.assertLess(abs(highest.x - mean_x), figures.HISTOGRAM_PIXELS_PER_STEP / 20)
        self.assertTrue(plot.x(1) < highest.x < plot.x(2))
        self.assertGreater(highest.y, figures.HISTOGRAM_PLOT_TOP)

    def test_histogram_marks_the_sample_mean_with_a_solid_line_and_its_value(self) -> None:
        """Compare the solid line's place with the counts' mean, and find its label beside it."""
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow = figures.PLOT_LAYOUTS[0]
        plot = figures.HistogramPlot(min(EXPECTED_STEP_COUNTS), max(EXPECTED_STEP_COUNTS))
        svg = ElementTree.fromstring(figures.histogram_figure(trace, narrow).svg())
        lines = [VERTICAL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                 if element.get('class') == 'mean-line']
        self.assertEqual(len(lines), 1)
        line = lines[0]
        assert line is not None
        x, top, bottom = (float(value) for value in line.groups())
        mean = EXPECTED_TOTAL_STEPS / sum(EXPECTED_STEP_COUNTS.values())
        self.assertAlmostEqual(x, plot.x(mean), delta=SVG_COORDINATE_TOLERANCE)
        self.assertAlmostEqual(bottom, plot.y(0), delta=SVG_COORDINATE_TOLERANCE)
        self.assertLess(top, figures.HISTOGRAM_PLOT_TOP)
        label_x, label_y = one_text_position(svg, EXPECTED_MEAN_LABEL)
        self.assertGreater(label_x, x)
        self.assertLess(label_y, figures.HISTOGRAM_PLOT_TOP)
        self.assertNotIn('stroke-dasharray', dict(figures.NOISE_RULES)[
            '.lv-noise .lv-fig .mean-line'])

    def test_histogram_keeps_each_bars_number_clear_of_the_mean_line_in_both_layouts(
            self) -> None:
        """Check the numbers of the two bars next to the mean, whose line they would cross."""
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.PLOT_LAYOUTS:
            svg = ElementTree.fromstring(figures.histogram_figure(trace, layout).svg())
            lines = [VERTICAL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                     if element.get('class') == 'mean-line']
            line = lines[0]
            assert line is not None
            mean_x = float(line.group(1))
            for count in EXPECTED_STEP_COUNTS.values():
                label = str(count)
                x, _ = one_text_position(svg, label)
                half_width = len(label) * figures.DIGIT_WIDTH / 2
                self.assertGreater(abs(x - mean_x), half_width, f'{label} {layout.css_class}')

    def test_count_label_x_moves_a_number_only_as_far_as_the_mean_line_asks(self) -> None:
        """Place a count beside a line on its right, on its left and far away."""
        figures = load_script()
        figure = figures.Figure('test', 'Test', 100)
        bar_x, mean_x, label = 100.0, 110.0, '4574'
        clearance = len(label) * figures.DIGIT_WIDTH / 2 + figures.HISTOGRAM_LABEL_GAP
        self.assertEqual(figures.count_label_x(figure, bar_x, label, mean_x), mean_x - clearance)
        self.assertEqual(figures.count_label_x(figure, bar_x, label, bar_x - 10),
                         bar_x - 10 + clearance)
        self.assertEqual(figures.count_label_x(figure, bar_x, label, mean_x + 100), bar_x)

    def test_histogram_compares_a_ruler_of_s_from_the_mean_with_a_ruler_of_one_step(
            self) -> None:
        """Check both rulers' ends and labels, and that the first one is 0.70 of the second."""
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow = figures.PLOT_LAYOUTS[0]
        plot = figures.HistogramPlot(min(EXPECTED_STEP_COUNTS), max(EXPECTED_STEP_COUNTS))
        svg = ElementTree.fromstring(figures.histogram_figure(trace, narrow).svg())
        ruler_path = re.compile(r'M(-?[\d.]+),\S+ V\S+ M\S+ H(-?[\d.]+) M\S+ V\S+')
        rulers = [ruler_path.fullmatch(element.attrib['d']) for element in svg.iter('path')
                  if element.get('class') == 'ruler']
        self.assertEqual(len(rulers), 2)
        (spread_start, spread_end), (step_start, step_end) = (
            (float(ruler.group(1)), float(ruler.group(2))) for ruler in rulers if ruler)
        mean = trace.mean / figures.GYROSCOPE_STEP
        deviation = trace.standard_deviation / figures.GYROSCOPE_STEP
        self.assertAlmostEqual(spread_start, plot.x(mean), delta=SVG_COORDINATE_TOLERANCE)
        self.assertAlmostEqual(spread_end, plot.x(mean + deviation),
                               delta=SVG_COORDINATE_TOLERANCE)
        self.assertAlmostEqual(step_start, plot.x(1), delta=SVG_COORDINATE_TOLERANCE)
        self.assertAlmostEqual(step_end, plot.x(2), delta=SVG_COORDINATE_TOLERANCE)
        self.assertAlmostEqual((spread_end - spread_start) / (step_end - step_start), deviation,
                               delta=0.01)
        for label, end in zip(EXPECTED_RULER_LABELS, (spread_end, step_end)):
            x, _ = one_text_position(svg, label)
            self.assertGreater(x, end)
        self.assertEqual(EXPECTED_RULER_LABELS[0], f's = {deviation:.2f} Δ')

    def test_wide_histogram_puts_each_bar_stretch_times_as_far_right(self) -> None:
        """Compare the bars' middles and the drawing's width in the narrow and the wide layout."""
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow, wide = figures.PLOT_LAYOUTS
        middles = []
        for layout in (narrow, wide):
            svg = ElementTree.fromstring(figures.histogram_figure(trace, layout).svg())
            middles.append([float(bar.attrib['x']) + float(bar.attrib['width']) / 2
                            for bar in svg.iter('rect') if bar.get('class') == 'bar'])
            self.assertEqual(figures.histogram_figure(trace, layout).width,
                             round(figures.DRAWING_WIDTH * layout.stretch))
        for narrow_x, wide_x in zip(*middles):
            self.assertAlmostEqual(wide_x, narrow_x * wide.stretch,
                                   delta=2 * SVG_COORDINATE_TOLERANCE)

    def test_histogram_title_lists_the_bars_and_the_two_rulers(self) -> None:
        """Read the title's sentences with the counts, the mean and the two rulers."""
        figures = load_script()
        title = figures.histogram_title(figures.synthetic_trace())
        self.assertIn('by their value in output steps Δ: 21 at −Δ, 846 at 0, 4574 at Δ, 3277 at '
                      '2Δ, 278 at 3Δ and 4 at 4Δ.', title)
        self.assertIn('sample mean, 1.33 Δ, and the same sample standard deviation is highest '
                      'between Δ and 2Δ.', title)
        self.assertTrue(title.endswith('A ruler of the sample standard deviation, 0.70 Δ, is '
                                       'shorter than a ruler of one step'))

    def test_histogram_caption_names_the_counts_per_step_the_curve_and_the_rulers(self) -> None:
        """Read the include's caption: the bars' counts, the scaled curve and the two rulers."""
        text = (INCLUDES / 'imu-noise-histogram.html').read_text(encoding='utf-8')
        self.assertIn("<figcaption>Bars count the synthetic recording's readings at each step. "
                      'The smooth curve shows a normal distribution with the same sample mean '
                      'and spread, scaled to counts per step. The two rulers compare '
                      '<span class="arithmatex">\\(s\\)</span> with one step.</figcaption>', text)


def drawn_squares(svg: ElementTree.Element) -> List[Frame]:
    """Return the squares of the figure of the squares, in drawing order."""
    squares = []
    for element in svg.iter('rect'):
        if element.get('class') == 'squared':
            x, y, width, height = (float(element.attrib[name])
                                   for name in ('x', 'y', 'width', 'height'))
            squares.append(Frame(x, y, x + width, y + height))
    return squares


class TestSquares(unittest.TestCase):
    """The figure of the squares: the readings' squared deviations from two centers."""

    def test_squared_deviations_add_up_to_2_from_the_sample_mean_and_2_75_from_half_a_step(
            self) -> None:
        """Compute the squares from both centers, and compare their sums with the expected."""
        figures = load_script()
        self.assertEqual(figures.SAMPLE_MEAN_STEPS, 1)
        self.assertEqual(figures.squared_deviations(figures.SAMPLE_MEAN_STEPS), [1, 0, 1])
        self.assertEqual(figures.squared_deviations(figures.EXPECTED_READING_EXAMPLE),
                         [0.25, 0.25, 2.25])
        self.assertEqual([sum(figures.squared_deviations(panel.center))
                          for panel in figures.SQUARES_PANELS], EXPECTED_SQUARE_SUMS)

    def test_sample_mean_gives_a_smaller_sum_of_squares_than_any_other_center(self) -> None:
        """Compare the sum from the sample mean with the sums from 40 other centers."""
        figures = load_script()
        smallest = sum(figures.squared_deviations(figures.SAMPLE_MEAN_STEPS))
        for tenths in range(-10, 31):
            center = tenths / 10
            if center != figures.SAMPLE_MEAN_STEPS:
                self.assertGreater(sum(figures.squared_deviations(center)), smallest, str(center))

    def test_page_gives_the_two_sums_of_the_figure_of_the_squares(self) -> None:
        """Look for the page's two sentences with the sums and with their difference."""
        figures = load_script()
        from_mean, from_example = (sum(figures.squared_deviations(panel.center))
                                   for panel in figures.SQUARES_PANELS)
        page = NOISE_PAGE.read_text(encoding='utf-8')
        self.assertIn(f'From their sample mean $\\Delta$, the squares add up to '
                      f'${from_mean:g}\\Delta^2$. From an expected reading of $\\Delta/2$, they '
                      f'would add up to ${from_example:g}\\Delta^2$.', page)
        count = len(figures.YAW_RATES_ONE_STEP_APART)
        distance = figures.SAMPLE_MEAN_STEPS - figures.EXPECTED_READING_EXAMPLE
        self.assertAlmostEqual(from_example, from_mean + count * distance ** 2)
        self.assertIn(f'this is ${from_example:g}\\Delta^2 = {from_mean:g}\\Delta^2 + {count} '
                      f'\\cdot {distance ** 2:g}\\Delta^2$', page)

    def test_half_steps_label_writes_whole_and_half_steps_with_or_without_a_sign(self) -> None:
        """Read the labels of whole and half steps, unsigned and signed."""
        figures = load_script()
        self.assertEqual([figures.half_steps_label(steps) for steps in (0.5, 1, -0.5, 1.5)],
                         ['Δ/2', 'Δ', '−Δ/2', '3Δ/2'])
        self.assertEqual([figures.half_steps_label(steps, signed=True)
                          for steps in (0.5, 1, -0.5, 1.5, -1, 0)],
                         ['+Δ/2', '+Δ', '−Δ/2', '+3Δ/2', '−Δ', '0'])

    def test_area_label_writes_a_squared_deviation_in_squared_steps(self) -> None:
        """Read the labels of five areas, with zero and one among them."""
        figures = load_script()
        self.assertEqual([figures.area_label(area) for area in (0, 1, 0.25, 2.25, 2)],
                         ['0', 'Δ²', '0.25 Δ²', '2.25 Δ²', '2 Δ²'])

    def test_each_square_is_as_wide_and_as_high_as_its_readings_arrow_is_long(self) -> None:
        """Compare every square's two sides with the distance from the center's line."""
        figures = load_script()
        for layout in figures.SQUARES_LAYOUTS:
            svg = ElementTree.fromstring(figures.squares_figure(layout).svg())
            squares = drawn_squares(svg)
            distances = []
            for panel, origin in zip(figures.SQUARES_PANELS, layout.panel_origins()):
                center_x = figures.squares_reading_x(origin, panel.center)
                distances += [abs(figures.squares_reading_x(origin, steps) - center_x)
                              for steps in figures.YAW_RATES_ONE_STEP_APART
                              if steps != panel.center]
            self.assertEqual(len(squares), len(distances), layout.name)
            for square, distance in zip(squares, distances):
                self.assertAlmostEqual(square.right - square.left, distance,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
                self.assertAlmostEqual(square.bottom - square.top, distance,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)

    def test_each_panel_draws_its_centers_line_and_an_arrow_to_every_other_reading(self) -> None:
        """Check the solid line at the sample mean and the dashed line half a step below it."""
        figures = load_script()
        for layout in figures.SQUARES_LAYOUTS:
            svg = ElementTree.fromstring(figures.squares_figure(layout).svg())
            arrows = [LEVEL_LINE.fullmatch(element.attrib['d']) for element in svg.iter('path')
                      if element.get('class') == 'deviation-line']
            self.assertEqual(len(arrows), sum(1 for panel in figures.SQUARES_PANELS
                                              for steps in figures.YAW_RATES_ONE_STEP_APART
                                              if steps != panel.center), layout.name)
            for panel, origin in zip(figures.SQUARES_PANELS, layout.panel_origins()):
                lines = [VERTICAL_LINE.fullmatch(element.attrib['d'])
                         for element in svg.iter('path')
                         if element.get('class') == panel.line_class]
                self.assertEqual(len(lines), 1, f'{panel.line_class} {layout.name}')
                line = lines[0]
                assert line is not None
                self.assertAlmostEqual(float(line.group(1)),
                                       figures.squares_reading_x(origin, panel.center),
                                       delta=SVG_COORDINATE_TOLERANCE)
        mean_panel, example_panel = figures.SQUARES_PANELS
        self.assertEqual((mean_panel.line_class, example_panel.line_class),
                         ('mean-line', 'expected-line'))
        self.assertIn('stroke-dasharray',
                      dict(figures.SQUARES_RULES)['.lv-noise .lv-fig .expected-line'])
        self.assertNotIn('stroke-dasharray',
                         dict(figures.NOISE_RULES)['.lv-noise .lv-fig .mean-line'])

    def test_only_an_arrow_that_passes_another_reading_stands_above_the_others(self) -> None:
        """Check the arrows' heights: +3Δ/2 passes the reading at Δ, the others pass none."""
        figures = load_script()
        self.assertTrue(figures.passes_another_reading(1.5, [-0.5, 0.5, 1.5]))
        self.assertFalse(figures.passes_another_reading(0.5, [-0.5, 0.5, 1.5]))
        self.assertFalse(figures.passes_another_reading(-0.5, [-0.5, 0.5, 1.5]))
        self.assertFalse(figures.passes_another_reading(-1, [-1, 0, 1]))
        narrow = figures.SQUARES_LAYOUTS[0]
        svg = ElementTree.fromstring(figures.squares_figure(narrow).svg())
        heights = {label: one_text_position(svg, label).y
                   for label in ('−Δ/2', '+Δ/2', '+3Δ/2')}
        self.assertEqual(heights['−Δ/2'], heights['+Δ/2'])
        self.assertLess(heights['+3Δ/2'], heights['+Δ/2'] - TEXT_ASCENT)

    def test_each_layout_labels_the_deviations_the_areas_and_both_sums(self) -> None:
        """Count how often each expected text stands in the drawing."""
        figures = load_script()
        for layout in figures.SQUARES_LAYOUTS:
            svg = ElementTree.fromstring(figures.squares_figure(layout).svg())
            texts = [''.join(element.itertext()) for element in svg.iter('text')]
            for label, count in EXPECTED_SQUARES_TEXTS.items():
                self.assertEqual(texts.count(label), count, f'{label} {layout.name}')

    def test_each_area_stands_in_or_right_above_its_square(self) -> None:
        """Compare each area label's place with the middle and the edges of its square."""
        figures = load_script()
        for layout in figures.SQUARES_LAYOUTS:
            svg = ElementTree.fromstring(figures.squares_figure(layout).svg())
            squares = drawn_squares(svg)
            labels = [(float(element.attrib['x']), float(element.attrib['y']))
                      for element in svg.iter('text')
                      if ''.join(element.itertext()).endswith('Δ²')
                      and not ''.join(element.itertext()).startswith('sum')]
            self.assertEqual(len(labels), len(squares), layout.name)
            for (x, y), square in zip(labels, squares):
                self.assertAlmostEqual(x, (square.left + square.right) / 2,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
                self.assertTrue(square.top - TEXT_ASCENT < y < square.bottom, layout.name)

    def test_narrow_layout_stacks_the_panels_and_the_wide_one_puts_them_side_by_side(
            self) -> None:
        """Compare the two panels' origins and the drawing's size in each layout."""
        figures = load_script()
        narrow, wide = figures.SQUARES_LAYOUTS
        self.assertEqual((narrow.css_class, wide.css_class),
                         (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT))
        first, second = narrow.panel_origins()
        self.assertEqual(first.x, second.x)
        self.assertEqual(second.y - first.y, figures.SQUARES_PANELS[0].height())
        self.assertEqual(narrow.height(), round(sum(panel.height()
                                                    for panel in figures.SQUARES_PANELS)))
        first, second = wide.panel_origins()
        self.assertEqual(first.y, second.y)
        self.assertGreaterEqual(second.x - first.x, figures.SQUARES_PANEL_WIDTH)
        self.assertLessEqual(second.x + figures.SQUARES_PANEL_WIDTH, wide.width)
        for layout in (narrow, wide):
            svg = ElementTree.fromstring(figures.squares_figure(layout).svg())
            for square in drawn_squares(svg):
                self.assertGreaterEqual(square.left, 0, layout.name)
                self.assertLessEqual(square.right, layout.width, layout.name)
                self.assertLess(square.bottom, layout.height(), layout.name)

    def test_wide_layout_stands_both_rows_of_squares_on_one_line(self) -> None:
        """Compare the squares' lower edges and the heights of the two sums."""
        figures = load_script()
        wide = figures.SQUARES_LAYOUTS[1]
        svg = ElementTree.fromstring(figures.squares_figure(wide).svg())
        bottoms = {square.bottom for square in drawn_squares(svg)}
        self.assertEqual(len(bottoms), 1)
        sums = [one_text_position(svg, f'sum = {label}').y for label in ('2 Δ²', '2.75 Δ²')]
        self.assertEqual(sums[0], sums[1])

    def test_squares_are_hatched_with_the_drawings_own_pattern(self) -> None:
        """Read the pattern's id and classes, and count the shapes that it fills."""
        figures = load_script()
        for layout in figures.SQUARES_LAYOUTS:
            svg = ElementTree.fromstring(figures.squares_figure(layout).svg())
            self.assertEqual([pattern.attrib['id'] for pattern in svg.iter('pattern')],
                             [f'{layout.name}-hatch'])
            self.assertEqual(len(hatched_shapes(svg, f'{layout.name}-hatch')),
                             len(drawn_squares(svg)), layout.name)
            classes = [element.get('class') for pattern in svg.iter('pattern')
                       for element in pattern]
            self.assertEqual(classes, ['square-hatch-ground', 'square-hatch-stroke'])

    def test_squares_include_has_a_caption_that_holds_for_both_layouts(self) -> None:
        """Read the include's caption, which names the panels by their order."""
        text = (INCLUDES / 'imu-noise-squares.html').read_text(encoding='utf-8')
        self.assertIn("<figcaption>Each square's side is a reading's distance to the marked "
                      'center, its area the squared deviation. First from the sample mean, then '
                      'from an expected reading of Δ/2.</figcaption>', text)

    def test_squares_title_gives_each_panels_squares_and_their_sum(self) -> None:
        """Read the title's sentence for each of the two centers."""
        title = load_script().squares_title()
        self.assertIn("From the sample mean Δ, the squares of the three readings' deviations are "
                      'Δ², 0 and Δ², with the sum 2 Δ².', title)
        self.assertTrue(title.endswith('From an expected reading of Δ/2, the squares of the '
                                       "three readings' deviations are 0.25 Δ², 0.25 Δ² and "
                                       '2.25 Δ², with the sum 2.75 Δ²'))


class TestEkfCorrection(unittest.TestCase):
    """The figure of one correction draws the example's values, which fractions give exactly."""

    def test_example_has_the_two_yaw_rates_and_the_two_variances_of_the_page(self) -> None:
        """Compare the script's two estimates with the values in the page's sentence."""
        figures = load_script()
        prediction, measurement = figures.CORRECTION_PREDICTION, figures.CORRECTION_MEASUREMENT
        self.assertEqual((prediction.value, prediction.variance),
                         (Fraction(1, 2), Fraction(3, 100)))
        self.assertEqual((measurement.value, measurement.variance),
                         (Fraction(46, 100), Fraction(4, 10000)))
        self.assertIn('the wheel odometry reports a yaw rate of 0.50 rad/s with the variance '
                      '0.03 (rad/s)², and the IMU reports 0.46 rad/s with the variance '
                      '4 · 10⁻⁴ (rad/s)².', NOISE_PAGE.read_text(encoding='utf-8'))

    def test_gain_is_75_over_76_and_the_corrected_estimate_35_over_76_with_3_over_7600(
            self) -> None:
        """Check the three formulas' results against the page's rounded numbers."""
        figures = load_script()
        prediction, measurement = figures.CORRECTION_PREDICTION, figures.CORRECTION_MEASUREMENT
        gain = figures.kalman_gain(prediction, measurement)
        corrected = figures.corrected_estimate(prediction, measurement)
        self.assertEqual(gain, EXPECTED_GAIN)
        self.assertEqual(corrected.value, EXPECTED_CORRECTED_RATE)
        self.assertEqual(corrected.variance, EXPECTED_CORRECTED_VARIANCE)
        page = NOISE_PAGE.read_text(encoding='utf-8')
        self.assertIn(f'= \\frac{{75}}{{76}} \\approx {float(gain):.3f} \\\\', page)
        self.assertIn(f'&\\approx {float(corrected.value):.4f}\\ \\text{{rad/s}} \\\\', page)
        self.assertIn(f'&\\approx {float(corrected.variance) * 1e4:.2f} \\cdot 10^{{-4}}\\ '
                      '(\\text{rad/s})^2', page)
        self.assertIn(f'The corrected estimate is {float(corrected.value):.4f} rad/s', page)
        ratio = prediction.variance / measurement.variance
        self.assertIn(f"because the IMU's variance is {ratio} times smaller than the "
                      "prediction's", page)

    def test_corrected_variance_is_the_product_of_the_two_variances_over_their_sum(self) -> None:
        """Compute the corrected variance, and compare it with both variances that go in."""
        figures = load_script()
        prediction, measurement = figures.CORRECTION_PREDICTION, figures.CORRECTION_MEASUREMENT
        corrected = figures.corrected_estimate(prediction, measurement)
        self.assertEqual(corrected.variance, prediction.variance * measurement.variance
                         / (prediction.variance + measurement.variance))
        self.assertLess(corrected.variance, measurement.variance)
        self.assertLess(corrected.variance, prediction.variance)

    def test_correction_with_the_roles_swapped_gives_the_same_estimate(self) -> None:
        """Check the page's sentence on the other order: gain 1/76 and the same result."""
        figures = load_script()
        prediction, measurement = figures.CORRECTION_PREDICTION, figures.CORRECTION_MEASUREMENT
        swapped_gain = figures.kalman_gain(measurement, prediction)
        self.assertEqual(swapped_gain, 1 - EXPECTED_GAIN)
        self.assertEqual(figures.corrected_estimate(measurement, prediction),
                         figures.corrected_estimate(prediction, measurement))
        self.assertIn(f'$K_{{k-1}}$ is 1/76 ≈ {float(swapped_gain):.3f}',
                      NOISE_PAGE.read_text(encoding='utf-8'))

    def test_estimates_density_is_a_normal_bell_with_its_peak_at_its_value(self) -> None:
        """Evaluate the density at the value and one standard deviation to each side."""
        figures = load_script()
        estimate = figures.Estimate(Fraction(1, 2), Fraction(1, 100))
        peak = estimate.density(0.5)
        self.assertAlmostEqual(peak, 1 / math.sqrt(2 * math.pi * 0.01))
        self.assertAlmostEqual(estimate.density(0.6), peak * math.exp(-0.5))
        self.assertAlmostEqual(estimate.density(0.4), estimate.density(0.6))

    def test_each_layout_draws_each_bell_with_its_peak_over_its_value(self) -> None:
        """Check the three curves' highest points, and that the IMU's bell is the narrow one."""
        figures = load_script()
        prediction, measurement = figures.CORRECTION_PREDICTION, figures.CORRECTION_MEASUREMENT
        corrected = figures.corrected_estimate(prediction, measurement)
        for layout in figures.CORRECTION_LAYOUTS:
            svg = ElementTree.fromstring(figures.ekf_correction_figure(layout).svg())
            heights = {}
            for css_class, estimate in (('prediction-bell', prediction),
                                        ('measurement-bell', measurement),
                                        ('corrected-bell', corrected)):
                # The bell's curve is drawn before the legend's line of the same class
                curve = drawn_curves(svg, css_class)[0]
                top_y = min(y for _, y in curve)
                # A wide bell is flat at its top: several points have the top's height
                top_xs = [x for x, y in curve if y == top_y]
                self.assertAlmostEqual(statistics.fmean(top_xs), layout.x(float(estimate.value)),
                                       delta=1, msg=f'{css_class} {layout.name}')
                heights[css_class] = figures.CORRECTION_PLOT_BASE - top_y
            # A bell's height is in proportion to 1 over its standard deviation
            self.assertAlmostEqual(
                heights['measurement-bell'] / heights['prediction-bell'],
                math.sqrt(prediction.variance / measurement.variance), delta=0.1,
                msg=layout.name)
            self.assertGreater(heights['corrected-bell'], heights['measurement-bell'],
                               layout.name)

    def test_each_layout_leads_the_arrow_from_the_predictions_middle_to_the_dashed_line(
            self) -> None:
        """Check the start dot, the arrow's tip on the corrected estimate's line and its way."""
        figures = load_script()
        prediction, measurement = figures.CORRECTION_PREDICTION, figures.CORRECTION_MEASUREMENT
        for layout in figures.CORRECTION_LAYOUTS:
            svg = ElementTree.fromstring(figures.ekf_correction_figure(layout).svg())
            starts = circles_of(svg, 'move-start')
            self.assertEqual(len(starts), 1, layout.name)
            start = starts[0]
            prediction_x = layout.x(float(prediction.value))
            self.assertAlmostEqual(start.x, prediction_x, delta=SVG_COORDINATE_TOLERANCE)
            # The arrow's head is drawn before the two heads of the inset's double arrow
            tip = drawn_curves(svg, 'move-head')[0][0]
            self.assertEqual(tip.y, start.y, layout.name)
            self.assertLess(tip.x, start.x, layout.name)
            center_lines = [VERTICAL_LINE.fullmatch(element.attrib['d'])
                            for element in svg.iter('path')
                            if element.get('class') == 'corrected-center']
            line = center_lines[0]
            assert line is not None
            self.assertAlmostEqual(float(line.group(1)), tip.x, delta=SVG_COORDINATE_TOLERANCE,
                                   msg=layout.name)
            self.assertAlmostEqual(tip.x, layout.x(float(EXPECTED_CORRECTED_RATE)),
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
            # The line stands from the axis to above the highest bell
            self.assertEqual(float(line.group(2)), figures.CORRECTION_PLOT_BASE)
            self.assertLess(float(line.group(3)), figures.CORRECTION_PLOT_TOP)
            measurement_x = layout.x(float(measurement.value))
            self.assertAlmostEqual((prediction_x - tip.x) / (prediction_x - measurement_x),
                                   float(EXPECTED_GAIN), delta=0.01, msg=layout.name)

    def test_each_layout_names_the_bells_and_the_arrows_share_of_the_way(self) -> None:
        """Count the three names, the share of the way and the axis name in the drawing."""
        figures = load_script()
        for layout in figures.CORRECTION_LAYOUTS:
            svg = ElementTree.fromstring(figures.ekf_correction_figure(layout).svg())
            for label in ('prediction', 'IMU', 'corrected estimate', '75/76 of the way',
                          'yaw rate in rad/s'):
                self.assertEqual(len(text_positions(svg, label)), 1, f'{label} {layout.name}')

    def test_each_layouts_legend_gives_each_bells_value_and_variance(self) -> None:
        """Count each expected line of the legend in the drawing."""
        figures = load_script()
        for layout in figures.CORRECTION_LAYOUTS:
            svg = ElementTree.fromstring(figures.ekf_correction_figure(layout).svg())
            for line in EXPECTED_CORRECTION_LEGEND:
                self.assertEqual(len(text_positions(svg, line)), 1, f'{line} {layout.name}')

    def test_variance_markup_raises_the_exponent_with_a_minus_sign_at_a_readable_size(
            self) -> None:
        """Check the power of ten: its exponent's class, its sign and its font size."""
        figures = load_script()
        markup = figures.variance_markup(Fraction(4, 10000))
        self.assertEqual(markup, '4 · 10<tspan class="exponent" dy="-4.5">−4</tspan>'
                                 '<tspan dy="4.5"> (rad/s)²</tspan>')
        self.assertNotIn('-4<', markup)
        self.assertEqual(figures.variance_markup(Fraction(3, 100)), '0.03 (rad/s)²')
        self.assertIn('3.95 · 10', figures.variance_markup(EXPECTED_CORRECTED_VARIANCE))
        rules = dict(figures.CORRECTION_RULES)
        self.assertEqual(rules['.lv-noise .lv-fig .exponent'],
                         f'font-size:{figures.EXPONENT_FONT_SIZE}px')
        self.assertGreaterEqual(figures.EXPONENT_FONT_SIZE, SMALLEST_EXPONENT_SIZE)

    def test_only_the_corrected_estimates_bell_and_line_are_dashed(self) -> None:
        """Read the rules of the three bells and the two centerlines for a dash pattern."""
        rules = dict(load_script().CORRECTION_RULES)
        for css_class in ('corrected-bell', 'corrected-center'):
            self.assertIn('stroke-dasharray', rules[f'.lv-noise .lv-fig .{css_class}'])
        for css_class in ('prediction-bell', 'measurement-bell', 'imu-center'):
            self.assertNotIn('stroke-dasharray', rules[f'.lv-noise .lv-fig .{css_class}'])

    def test_each_layouts_inset_shows_the_gap_between_the_imus_value_and_the_estimate(
            self) -> None:
        """Check the inset's two lines, their values, the gap and its share of the way."""
        figures = load_script()
        for layout in figures.CORRECTION_LAYOUTS:
            svg = ElementTree.fromstring(figures.ekf_correction_figure(layout).svg())
            box = drawn_frame(svg, 'inset-box')
            self.assertLessEqual(box.right, layout.width, layout.name)
            imu_lines = [VERTICAL_LINE.fullmatch(element.attrib['d'])
                         for element in svg.iter('path') if element.get('class') == 'imu-center']
            corrected_lines = [VERTICAL_LINE.fullmatch(element.attrib['d'])
                               for element in svg.iter('path')
                               if element.get('class') == 'corrected-center']
            self.assertEqual((len(imu_lines), len(corrected_lines)), (1, 2), layout.name)
            imu_line, corrected_line = imu_lines[0], corrected_lines[1]
            assert imu_line is not None and corrected_line is not None
            imu_x, corrected_x = float(imu_line.group(1)), float(corrected_line.group(1))
            self.assertLess(imu_x, corrected_x, layout.name)
            for x in (imu_x, corrected_x):
                self.assertTrue(box.left < x < box.right, layout.name)
            for label in EXPECTED_INSET_TEXTS:
                self.assertTrue(box.holds(*one_text_position(svg, label)),
                                f'{label} {layout.name}')
        gap = EXPECTED_CORRECTED_RATE - figures.CORRECTION_MEASUREMENT.value
        self.assertEqual(f'{float(gap):.4f} rad/s', EXPECTED_INSET_TEXTS[2])
        self.assertEqual(gap, (1 - EXPECTED_GAIN) * (
            figures.CORRECTION_PREDICTION.value - figures.CORRECTION_MEASUREMENT.value))

    def test_inset_stands_clear_of_the_narrow_bells(self) -> None:
        """Compare the inset's left edge with the right end of the IMU's drawn bell."""
        figures = load_script()
        measurement = figures.CORRECTION_MEASUREMENT
        reach = figures.BELL_REACH_IN_SIGMAS * math.sqrt(measurement.variance)
        for layout in figures.CORRECTION_LAYOUTS:
            self.assertGreater(layout.inset.x, layout.x(float(measurement.value) + reach),
                               layout.name)

    def test_narrow_layout_shows_a_shorter_part_of_the_axis_than_the_wide_one(self) -> None:
        """Compare both layouts' first and last yaw rate, and count the axis's numbers."""
        figures = load_script()
        narrow, wide = figures.CORRECTION_LAYOUTS
        self.assertEqual((narrow.css_class, wide.css_class),
                         (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT))
        self.assertEqual((narrow.first_rate, narrow.last_rate), (0.2, 0.8))
        self.assertEqual((wide.first_rate, wide.last_rate), (0.1, 0.9))
        for layout in (narrow, wide):
            svg = ElementTree.fromstring(figures.ekf_correction_figure(layout).svg())
            tenths = range(round(layout.first_rate * 10), round(layout.last_rate * 10) + 1)
            for tenth in tenths:
                self.assertEqual(len(text_positions(svg, f'{tenth / 10:.1f}')), 1, layout.name)

    def test_correction_caption_gives_the_share_of_the_way_and_the_gap(self) -> None:
        """Read the caption's sentence on the corrected estimate and its last two sentences."""
        caption = load_script().ekf_correction_caption()
        self.assertIn('The corrected estimate moves 75/76 of the way from the prediction to the '
                      "IMU's value, to the dashed centerline, and stops 0.0005 rad/s before the "
                      "IMU's value, as the inset shows.", caption)
        self.assertTrue(caption.endswith('The two yaw rates are example values. The two '
                                         "variances are the drive controller's and the "
                                         "firmware's settings."))

    def test_correction_title_gives_the_three_values(self) -> None:
        """Read the title's values of the three bells and the share of the way."""
        figures = load_script()
        title = figures.correction_title(figures.CORRECTION_PREDICTION,
                                         figures.CORRECTION_MEASUREMENT)
        self.assertIn('the prediction around 0.50, the narrow, high bell of the IMU around 0.46, '
                      'and the dashed bell of the corrected estimate around 0.4605', title)
        self.assertIn("75/76 of the way to the IMU's value", title)


class TestPlotLayouts(unittest.TestCase):
    """A stamp figure's wide layout is its narrow one with a longer time axis."""

    def test_wide_stamp_figures_put_each_mark_stretch_times_as_far_right(self) -> None:
        figures = load_script()
        narrow, wide = figures.PLOT_LAYOUTS
        for drawing, stamps in (
                (figures.intervals_figure, figures.STAMPS_WITH_ONE_LONG_INTERVAL),
                (figures.stamps_back_figure, figures.STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK)):
            narrow_x = [float(x) for x in re.findall(r'<circle[^>]* cx="([\d.]+)"',
                                                     drawing(narrow).svg())]
            wide_x = [float(x) for x in re.findall(r'<circle[^>]* cx="([\d.]+)"',
                                                   drawing(wide).svg())]
            self.assertEqual(len(narrow_x), len(stamps))
            self.assertEqual(len(wide_x), len(stamps))
            for narrow_value, wide_value in zip(narrow_x, wide_x):
                self.assertAlmostEqual(wide_value, narrow_value * wide.stretch,
                                       delta=SVG_COORDINATE_TOLERANCE)

    def test_wide_stamp_figures_are_as_wide_as_the_wide_layout(self) -> None:
        figures = load_script()
        wide = figures.PLOT_LAYOUTS[1]
        for drawing in (figures.intervals_figure, figures.stamps_back_figure):
            self.assertEqual(drawing(wide).width, figures.WIDE_WIDTH, drawing.__name__)

    def test_stamp_figures_number_their_marks_from_one_in_both_layouts(self) -> None:
        figures = load_script()
        for drawing, stamps in (
                (figures.intervals_figure, figures.STAMPS_WITH_ONE_LONG_INTERVAL),
                (figures.stamps_back_figure, figures.STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK)):
            for layout in figures.PLOT_LAYOUTS:
                numbers = re.findall(
                    r'<circle class="pass-mark"[^>]*/>\n<text class="letter"[^>]*>(\d+)</text>',
                    drawing(layout).svg())
                self.assertEqual(numbers,
                                 [str(number) for number in range(1, len(stamps) + 1)],
                                 f'{drawing.__name__} {layout.css_class}')

    def test_repeated_stamp_label_keeps_its_horizontal_offset_in_both_layouts(self) -> None:
        figures = load_script()
        distances = []
        for layout in figures.PLOT_LAYOUTS:
            svg = figures.stamps_back_figure(layout).svg()
            second_stamp_x = float(re.findall(r'<circle[^>]* cx="([\d.]+)"', svg)[1])
            label_x = float(re.findall(r'<text[^>]* x="([\d.]+)"[^>]*>repeated</text>', svg)[0])
            distances.append(label_x - second_stamp_x)
        self.assertGreater(distances[0], 0)
        self.assertAlmostEqual(distances[0], distances[1], delta=SVG_COORDINATE_TOLERANCE)


class TestFlowFigure(unittest.TestCase):
    """The flow figure's texts and columns are built from the steps and their test classes."""

    def test_wide_cards_fit_the_width_with_equal_gaps(self) -> None:
        figures = load_script()
        cards = figures.wide_cards(figures.TOOL_STEPS)
        gaps = [following.left - card.left - card.width
                for card, following in zip(cards, cards[1:])]
        self.assertAlmostEqual(gaps[0], gaps[1])
        self.assertGreaterEqual(gaps[0], figures.WIDE_FLOW_MIN_GAP)
        self.assertAlmostEqual(cards[-1].left + cards[-1].width,
                               figures.WIDE_WIDTH - figures.WIDE_FLOW_MARGIN)

    def test_both_flow_layouts_show_the_same_words(self) -> None:
        figures = load_script()
        narrow, wide = (re.sub(r'<title.*?</title>|<[^>]+>', ' ', drawing.svg()).split()
                        for drawing in (figures.flow_figure(), figures.wide_flow_figure()))
        self.assertEqual(sorted(narrow), sorted(wide))

    def test_middle_inside_margins_moves_a_card_that_would_leave_the_wide_drawing(self) -> None:
        figures = load_script()
        left, right = figures.WIDE_FLOW_MARGIN, figures.WIDE_WIDTH - figures.WIDE_FLOW_MARGIN
        left_card_width, right_card_width = 150, 170
        self.assertEqual(figures.middle_inside_margins(left, left_card_width),
                         left + left_card_width / 2)
        self.assertEqual(figures.middle_inside_margins(right, right_card_width),
                         right - right_card_width / 2)

    def test_middle_inside_margins_keeps_the_middle_of_a_card_inside_the_margins(self) -> None:
        figures = load_script()
        inside_center, inside_card_width = 270, 100
        self.assertEqual(figures.middle_inside_margins(inside_center, inside_card_width),
                         inside_center)

    def test_wide_flow_layout_keeps_every_card_inside_its_margins(self) -> None:
        figures = load_script()
        left, right = figures.WIDE_FLOW_MARGIN, figures.WIDE_WIDTH - figures.WIDE_FLOW_MARGIN
        cards = re.findall(r'<rect [^>]*x="(-?[\d.]+)"[^>]* width="([\d.]+)"',
                           figures.wide_flow_figure().svg())
        self.assertEqual(len(cards), len(figures.TOOL_STEPS) + 3)
        for x, width in cards:
            self.assertGreaterEqual(float(x), left)
            self.assertLessEqual(float(x) + float(width), right + SVG_COORDINATE_TOLERANCE)

    def test_wide_cards_fail_when_the_names_leave_no_room_for_the_arrows(self) -> None:
        figures = load_script()
        long_name = figures.ClassOfTests('Test' + 'LongName' * 4, 1)
        steps = [figures.ToolStep('Read', 'read()', (long_name,))] * 3
        with self.assertRaises(ValueError):
            figures.wide_cards(steps)

    def test_flow_caption_adds_up_the_tests_of_each_step(self) -> None:
        figures = load_script()
        self.assertTrue(figures.flow_caption(two_steps(figures)).startswith(
            "The test classes in a step's card call that step's functions: 9 tests at Read and "
            '5 tests at Print. '))

    def test_flow_title_names_each_step_with_its_function(self) -> None:
        figures = load_script()
        self.assertEqual(
            figures.flow_title(two_steps(figures)),
            "The tool's two steps from a bag file to the report, each with its test classes: "
            'Read with read() and Print with show(). A failed check leaves the first step to '
            'one line on stderr and status 1. TestToolOnBags runs the tool as a command')

    def test_class_columns_puts_the_second_column_right_of_the_first_columns_longest_name(
            self) -> None:
        figures = load_script()
        first, second = figures.class_columns(two_steps(figures))
        self.assertGreater(second, first + len('TestCheck') * figures.CLASS_NAME_WIDTH)

    def test_class_columns_fails_for_a_name_that_leaves_its_card(self) -> None:
        figures = load_script()
        too_long = figures.ClassOfTests('Test' + 'LongName' * 6, 1)
        steps = (figures.ToolStep('Read', 'read()', (figures.ClassOfTests('TestOpen', 2),
                                                     too_long)),)
        with self.assertRaises(ValueError):
            figures.class_columns(steps)

    def test_tool_steps_have_the_test_classes_and_counts_of_the_tests_page(self) -> None:
        figures = load_script()
        script_counts = [(test_class.name, test_class.test_count)
                         for step in figures.TOOL_STEPS for test_class in step.test_classes]
        script_counts.append((figures.COMMAND_TEST_CLASS, figures.COMMAND_TESTS_WITH_A_REPORT
                              + figures.COMMAND_TESTS_WITH_ONE_LINE))
        self.assertEqual(script_counts, page_test_counts())

    def test_tool_steps_have_the_labels_of_the_tests_pages_list_of_steps(self) -> None:
        page = TESTS_PAGE.read_text(encoding='utf-8')
        for number, step in enumerate(load_script().TOOL_STEPS, start=1):
            self.assertIn(f'\n{number}. **{step.label}:** ', page)


class TestReportToEkfFigure(unittest.TestCase):
    """The figure from the report to the EKF shows the page's values, to scale, in two layouts.

    The tests read the drawings, the caption and the style rules of the repository's include.
    Their expected values come from the page: the table "Results on Remo" and the equation
    that squares the firmware's setting.
    """

    def test_each_layout_draws_the_measured_interval_to_the_scale_of_the_settings(self) -> None:
        """Compare the two intervals' widths with the ratio of the page's values."""
        measured = float(remo_z_value(STD_DEV_ROW))
        setting = float(page_setting().standard_deviation)
        for layout, drawing in report_to_ekf_drawings().items():
            measured_interval = drawn_box(drawing, MEASURED_INTERVAL_CLASS)
            setting_interval = drawn_box(drawing, SETTING_INTERVAL_CLASS)
            self.assertAlmostEqual(measured_interval.width,
                                   setting_interval.width * measured / setting,
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout)

    def test_each_layout_centres_both_intervals_on_the_zero_tick(self) -> None:
        """Compare each interval's middle with the middle tick of the axis."""
        for layout, drawing in report_to_ekf_drawings().items():
            for interval_class in (MEASURED_INTERVAL_CLASS, SETTING_INTERVAL_CLASS):
                self.assertAlmostEqual(drawn_box(drawing, interval_class).middle_x,
                                       zero_tick(drawing), delta=SVG_COORDINATE_TOLERANCE,
                                       msg=f'{interval_class} in {layout}')

    def test_each_layout_draws_both_intervals_equally_thick_in_rows_of_their_own(self) -> None:
        """Check the intervals' one height, which is less than the width of the measured one."""
        for layout, drawing in report_to_ekf_drawings().items():
            measured_interval = drawn_box(drawing, MEASURED_INTERVAL_CLASS)
            setting_interval = drawn_box(drawing, SETTING_INTERVAL_CLASS)
            self.assertEqual(measured_interval.height, setting_interval.height, layout)
            self.assertGreater(measured_interval.height, 0, layout)
            self.assertLess(measured_interval.height, measured_interval.width, layout)
            self.assertLess(measured_interval.bottom, setting_interval.y, layout)

    def test_each_layout_labels_each_interval_with_its_name_and_its_own_reach(self) -> None:
        """Read the line above each interval and compare it with the page's value for it."""
        measured = remo_z_value(STD_DEV_ROW)
        setting = page_setting().standard_deviation
        expected_labels = {MEASURED_INTERVAL_CLASS: f'Measured at rest (s) ±{measured} rad/s',
                           SETTING_INTERVAL_CLASS: f'Firmware setting (σ) ±{setting} rad/s'}
        for layout, drawing in report_to_ekf_drawings().items():
            labels = {interval_class: interval_label(drawing, drawn_box(drawing, interval_class))
                      for interval_class in expected_labels}
            self.assertEqual(labels, expected_labels, layout)

    def test_each_layout_has_one_tick_at_each_end_of_the_settings_interval_and_at_zero(
            self) -> None:
        """Compare the three ticks and their signed labels with the setting's interval."""
        setting = page_setting().standard_deviation
        expected_labels = (f'−{setting}', '0', f'+{setting}')
        for layout, drawing in report_to_ekf_drawings().items():
            interval = drawn_box(drawing, SETTING_INTERVAL_CLASS)
            panel = box_with_text(drawing, COMPARISON_NOTE_START)
            label_positions = {text.content: text.position.x
                               for text in texts_in(drawing, panel)}
            for tick, interval_x, label in zip(
                    tick_positions(drawing), (interval.x, interval.middle_x, interval.right),
                    expected_labels, strict=True):
                self.assertAlmostEqual(tick, interval_x, delta=SVG_COORDINATE_TOLERANCE,
                                       msg=layout)
                self.assertAlmostEqual(label_positions[label], tick,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{label} in {layout}')

    def test_each_layout_names_its_scale_a_deviation_in_yaw_rate_below_the_ticks(self) -> None:
        """Find the scale's name in the comparison, below the labels of the ticks."""
        for layout, drawing in report_to_ekf_drawings().items():
            panel = box_with_text(drawing, COMPARISON_NOTE_START)
            texts = {text.content: text.position.y for text in texts_in(drawing, panel)}
            self.assertIn(SCALE_NAME, texts, layout)
            self.assertGreater(texts[SCALE_NAME], texts['0'], layout)

    def test_each_layout_draws_the_zero_guide_through_both_intervals_down_to_the_ticks(
            self) -> None:
        """Check that the guide's strokes stand at zero, cover each interval, and reach a tick."""
        for layout, drawing in report_to_ekf_drawings().items():
            strokes = [re.fullmatch(rf'M({SVG_NUMBER}),({SVG_NUMBER}) V({SVG_NUMBER})',
                                    path.get('d') or '')
                       for path in drawing.iter('path') if path.get('class') == ZERO_GUIDE_CLASS]
            self.assertTrue(strokes and all(strokes), layout)
            spans = [(float(stroke[2]), float(stroke[3])) for stroke in strokes if stroke]
            for stroke in strokes:
                self.assertAlmostEqual(float(stroke[1] if stroke else 'nan'), zero_tick(drawing),
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout)
            for interval_class in (MEASURED_INTERVAL_CLASS, SETTING_INTERVAL_CLASS):
                interval = drawn_box(drawing, interval_class)
                self.assertTrue(any(top <= interval.y and interval.bottom <= bottom
                                    for top, bottom in spans), f'{interval_class} in {layout}')
            setting_interval = drawn_box(drawing, SETTING_INTERVAL_CLASS)
            ticks_top = min(path_start(path).y for path in drawing.iter('path')
                            if path.get('class') == 'tick')
            self.assertTrue(any(top <= setting_interval.y and ticks_top <= bottom
                                for top, bottom in spans), layout)

    def test_each_layouts_comparison_says_how_many_times_as_wide_the_setting_is(self) -> None:
        """Find the rounded ratio of the page's two standard deviations in the comparison."""
        ratio = (float(page_setting().standard_deviation)
                 / float(remo_z_value(STD_DEV_ROW)))
        for layout, drawing in report_to_ekf_drawings().items():
            panel = box_with_text(drawing, COMPARISON_NOTE_START)
            notes = [text.content for text in texts_in(drawing, panel)]
            self.assertEqual(
                [note for note in notes if 'times as wide' in note],
                [f'{COMPARISON_NOTE_START}: about {ratio:.0f} times as wide'], layout)

    def test_each_layouts_report_card_pairs_each_statistic_with_the_pages_value(self) -> None:
        """Compare each row's label and value with the page's table, whatever their order."""
        expected_rows = {
            "The report's row z, Remo at rest": '',
            'mean': f'{remo_z_value(BIAS_ROW)} rad/s',
            'std dev': f'{remo_z_value(STD_DEV_ROW)} rad/s',
            'variance': f'{remo_z_variance_text()} {VARIANCE_UNIT}',
        }
        for layout, drawing in report_to_ekf_drawings().items():
            card = box_with_text(drawing, REPORT_CARD_TITLE)
            self.assertEqual(card_rows(drawing, card), expected_rows, layout)

    def test_each_layout_sets_the_symbols_of_the_intervals_and_the_setting_in_italics(
            self) -> None:
        """Read the variables above each interval and on the setting's card, and their style.

        The class variable sets its words in italics in both color schemes of each layout.
        """
        expected = {MEASURED_INTERVAL_CLASS: ['s'], SETTING_INTERVAL_CLASS: ['σ']}
        for layout, drawing in report_to_ekf_drawings().items():
            symbols = {interval_class: variable_words(
                drawing, above_interval(drawn_box(drawing, interval_class)))
                for interval_class in expected}
            self.assertEqual(symbols, expected, layout)
            card = box_with_text(drawing, SETTING_CARD_TITLE)
            self.assertEqual(variable_words(drawing, card), ['σ'], layout)
            styles = layout_styles(report_to_ekf_text(), 'variable', layout)
            self.assertEqual({style['font-style'] for of_the_look in styles.values()
                              for style in of_the_look}, {'italic'}, layout)

    def test_each_layouts_setting_card_shows_the_variance_as_the_square_of_the_setting(
            self) -> None:
        """Compare the card's rows with the two sides of the page's equation."""
        expected_rows = {
            SETTING_CARD_TITLE: '',
            'angular_velocity_variance': '',
            'variance σ²': f'{page_setting().variance} {VARIANCE_UNIT}',
            '': f'= ({page_setting().standard_deviation} rad/s)²',
        }
        for layout, drawing in report_to_ekf_drawings().items():
            card = box_with_text(drawing, SETTING_CARD_TITLE)
            self.assertEqual(card_rows(drawing, card), expected_rows, layout)

    def test_pages_equation_squares_the_standard_deviation_to_the_firmwares_variance(
            self) -> None:
        """Compare the decimal variance with the square, the power of ten and the setting."""
        decimal_variance = float(page_setting().decimal_variance)
        self.assertAlmostEqual(decimal_variance, float(page_setting().standard_deviation) ** 2)
        self.assertAlmostEqual(decimal_variance, power_of_ten_value(page_setting().variance))
        self.assertAlmostEqual(decimal_variance,
                               load_script().FIRMWARE_ANGULAR_VELOCITY_VARIANCE)

    def test_each_layout_numbers_the_nine_elements_row_by_row_from_zero(self) -> None:
        """Read the indices of the cells in the order of their positions."""
        for layout, drawing in report_to_ekf_drawings().items():
            indices = [cell.index_text.lstrip('✓') for cell in covariance_cells(drawing)]
            self.assertEqual(indices, [str(index) for index in range(COVARIANCE_SIZE ** 2)],
                             layout)

    def test_each_layout_has_three_rows_with_cells_in_the_same_three_columns(self) -> None:
        """Check that each row of cells has one y and the three x positions of the first row."""
        for layout, drawing in report_to_ekf_drawings().items():
            cells = [cell.box for cell in covariance_cells(drawing)]
            rows = [cells[start:start + COVARIANCE_SIZE]
                    for start in range(0, len(cells), COVARIANCE_SIZE)]
            columns = [cell.x for cell in rows[0]]
            self.assertEqual(len(rows), COVARIANCE_SIZE, layout)
            self.assertEqual(len(set(columns)), COVARIANCE_SIZE, layout)
            self.assertEqual(len({row[0].y for row in rows}), COVARIANCE_SIZE, layout)
            for row in rows:
                self.assertEqual([cell.x for cell in row], columns, layout)
                self.assertEqual(len({cell.y for cell in row}), 1, layout)

    def test_each_layout_has_the_setting_on_the_diagonal_and_zero_elsewhere(self) -> None:
        """Compare the nine values with the page's variance at 0, 4 and 8."""
        setting = page_setting().variance
        expected_values = [setting if index in COVARIANCE_DIAGONAL_INDICES else '0'
                           for index in range(COVARIANCE_SIZE ** 2)]
        for layout, drawing in report_to_ekf_drawings().items():
            self.assertEqual([cell.value_text for cell in covariance_cells(drawing)],
                             expected_values, layout)

    def test_each_layout_marks_only_the_yaw_rates_element_with_its_class_and_a_check_mark(
            self) -> None:
        """List the cells with the marked class and those with a check mark."""
        for layout, drawing in report_to_ekf_drawings().items():
            cells = covariance_cells(drawing)
            self.assertEqual([index for index, cell in enumerate(cells)
                              if cell.box.css_class == MARKED_CELL_CLASS],
                             [YAW_RATE_VARIANCE_INDEX], layout)
            self.assertEqual([index for index, cell in enumerate(cells)
                              if cell.index_text.startswith('✓')],
                             [YAW_RATE_VARIANCE_INDEX], layout)

    def test_each_layouts_marked_cell_has_a_thicker_edge_than_the_other_cells(self) -> None:
        """Compare the stroke widths that the rules give the two classes of cells in a layout."""
        for layout in LAYOUT_WIDTHS:
            marked, plain = (layout_styles(report_to_ekf_text(), css_class, layout)
                             for css_class in (MARKED_CELL_CLASS, 'cell'))
            for look, marked_styles in marked.items():
                self.assertTrue(all(stroke_shows(style) for style in marked_styles), look)
                marked_widths, plain_widths = (
                    [css_length(style['stroke-width']) for style in styles]
                    for styles in (marked_styles, plain[look]))
                self.assertGreater(min(marked_widths), max(plain_widths), look)

    def test_each_layout_has_exactly_the_four_connections_with_their_lines_and_labels(
            self) -> None:
        """Compare every arrow's two parts, its dashed or solid line and its label.

        In each layout, both comparison paths have a visible dashed stroke. The check fails
        if the stroke's rule applies only to the narrow layout or only to rectangles. Every
        arrowhead paints its area in both color schemes.
        """
        for layout, drawing in report_to_ekf_drawings().items():
            self.assertEqual(drawn_connections(drawing, layout), sorted(EXPECTED_CONNECTIONS),
                             layout)
            for head_class in {arrow.head_class for arrow in drawn_line_arrows(drawing)}:
                self.assertTrue(heads_are_painted(report_to_ekf_text(), head_class, layout),
                                f'{head_class} {layout}')

    def test_caption_gives_each_line_style_the_meaning_that_its_connections_have(self) -> None:
        """Find one sentence for the dashed and one for the solid arrow in the caption."""
        caption = report_to_ekf_caption()
        meanings = dict(re.findall(r'A (dashed|solid) arrow is a (comparison by hand|value in '
                                   r'the message)', caption))
        self.assertEqual(meanings, {'dashed': 'comparison by hand',
                                    'solid': 'value in the message'})

    def test_each_layout_draws_the_settings_interval_with_a_dashed_edge_and_the_other_solid(
            self) -> None:
        """Check the dash of the two interval classes in the rules of each layout."""
        for layout in LAYOUT_WIDTHS:
            self.assertTrue(line_is_dashed(report_to_ekf_text(), SETTING_INTERVAL_CLASS, layout),
                            layout)
            self.assertFalse(line_is_dashed(report_to_ekf_text(), MEASURED_INTERVAL_CLASS, layout),
                             layout)

    def test_no_other_include_of_the_script_strokes_the_intervals_or_the_comparison_line(
            self) -> None:
        """Probe each drawing of the script's includes with the intervals and the comparison line.

        The probes are a rect of each interval's class and a path of the comparison line's class.
        Any declaration of a stroke counts, also stroke:none.
        """
        for include_name in INCLUDE_NAMES:
            text = (ROOT / 'includes' / include_name).read_text(encoding='utf-8')
            for part_name, css_class in RESERVED_PARTS:
                found = probe_strokes(text, part_name, css_class)
                if include_name == REPORT_TO_EKF_INCLUDE:
                    self.assertTrue(found, css_class)
                else:
                    self.assertEqual(found, [], f'{css_class} in {include_name}')

    def test_a_stroke_rule_that_applies_only_in_a_later_tab_counts(self) -> None:
        """Probe a made-up include whose rule reaches only the drawing of its second tab."""
        include = ('<style>\n.later .lv-fig rect.measured-interval{stroke:red}\n</style>\n'
                   '<div class="tabbed-set"><input checked id="a" name="t" type="radio">'
                   '<input id="b" name="t" type="radio"><div class="tabbed-content">'
                   '<div class="tabbed-block first"><svg class="lv-fig one"></svg></div>'
                   '<div class="tabbed-block later"><svg class="lv-fig two"></svg></div>'
                   '</div></div>')
        found = probe_strokes(include, 'rect', MEASURED_INTERVAL_CLASS)
        self.assertEqual({entry.split(' in ')[0] for entry in found}, {'lv-fig two'})

    def test_comparison_lines_hidden_in_the_dark_scheme_only_are_found(self) -> None:
        """Hide the lines in the dark scheme with display:none, and expect no dash to be read."""
        rule = (f'[data-md-color-scheme=slate] .lv-noise .lv-fig '
                f'path.{COMPARED_LINE_CLASS}{{display:none}}')
        hidden = report_to_ekf_text().replace('</style>', f'{rule}\n</style>', 1)
        for layout in LAYOUT_WIDTHS:
            with self.assertRaises(ReadError, msg=layout):
                line_is_dashed(hidden, COMPARED_LINE_CLASS, layout)

    def test_a_dash_pattern_without_a_gap_is_found(self) -> None:
        """Give the comparison lines a dash of 4 and a gap of 0, which draw a solid line."""
        rule = f'.lv-noise .lv-fig path.{COMPARED_LINE_CLASS}{{stroke-dasharray:4 0}}'
        solid = report_to_ekf_text().replace('</style>', f'{rule}\n</style>', 1)
        for layout in LAYOUT_WIDTHS:
            with self.assertRaises(ReadError, msg=layout):
                line_is_dashed(solid, COMPARED_LINE_CLASS, layout)

    def test_an_arrowhead_without_paint_is_found(self) -> None:
        """Remove the comparison arrowheads' fill and check that the helper rejects them."""
        rule = '.lv-noise .lv-fig path.compared-head{fill:none}'
        unpainted = report_to_ekf_text().replace('</style>', f'{rule}\n</style>', 1)
        for layout in LAYOUT_WIDTHS:
            self.assertFalse(heads_are_painted(unpainted, 'compared-head', layout), layout)

    def test_an_arrowhead_hidden_by_its_opacity_in_the_dark_scheme_only_is_found(self) -> None:
        """Give the comparison arrowheads opacity 0 in the dark scheme, and expect a ReadError."""
        rule = '[data-md-color-scheme=slate] .lv-noise .lv-fig path.compared-head{opacity:0}'
        hidden = report_to_ekf_text().replace('</style>', f'{rule}\n</style>', 1)
        for layout in LAYOUT_WIDTHS:
            with self.assertRaises(ReadError, msg=layout):
                heads_are_painted(hidden, 'compared-head', layout)

    def test_a_comparison_line_hidden_by_its_visibility_is_found(self) -> None:
        """Give the comparison lines visibility hidden, and expect no dash to be read."""
        rule = f'.lv-noise .lv-fig path.{COMPARED_LINE_CLASS}{{visibility:hidden}}'
        hidden = report_to_ekf_text().replace('</style>', f'{rule}\n</style>', 1)
        for layout in LAYOUT_WIDTHS:
            with self.assertRaises(ReadError, msg=layout):
                line_is_dashed(hidden, COMPARED_LINE_CLASS, layout)

    def test_an_arrowhead_with_full_opacity_counts_as_painted(self) -> None:
        """Give the comparison arrowheads opacity 1, the control of the hidden cases."""
        rule = '.lv-noise .lv-fig path.compared-head{opacity:1;visibility:visible}'
        visible = report_to_ekf_text().replace('</style>', f'{rule}\n</style>', 1)
        for layout in LAYOUT_WIDTHS:
            self.assertTrue(heads_are_painted(visible, 'compared-head', layout), layout)

    def test_a_rule_that_hides_the_comparison_lines_of_their_element_is_found(self) -> None:
        """Hide the lines with a rule for path.compared-line, and expect no dash to be read."""
        rule = f'.lv-noise .lv-fig path.{COMPARED_LINE_CLASS}{{stroke:none}}'
        hidden = report_to_ekf_text().replace('</style>', f'{rule}\n</style>', 1)
        for layout in LAYOUT_WIDTHS:
            with self.assertRaises(ReadError, msg=layout):
                line_is_dashed(hidden, COMPARED_LINE_CLASS, layout)

    def test_both_layouts_show_the_same_texts(self) -> None:
        """Compare the sorted lines of text of the two drawings."""
        narrow, wide = (sorted(text.content for text in drawn_texts(drawing))
                        for drawing in report_to_ekf_drawings().values())
        self.assertEqual(narrow, wide)

    def test_each_layout_keeps_its_boxes_inside_the_drawing(self) -> None:
        """Check both corners of every rectangle against the drawing's viewBox."""
        for layout, drawing in report_to_ekf_drawings().items():
            _, _, width, height = (float(number) for number in
                                   (drawing.get('viewBox') or '').split())
            whole_drawing = DrawnBox('', 0, 0, width, height)
            for css_class in ('item', 'cell', MARKED_CELL_CLASS, MEASURED_INTERVAL_CLASS,
                              SETTING_INTERVAL_CLASS):
                for box in drawn_boxes(drawing, css_class):
                    self.assertTrue(whole_drawing.holds(SvgPoint(box.x, box.y))
                                    and whole_drawing.holds(SvgPoint(box.right, box.bottom)),
                                    f'{box} in {layout}')

    def assert_figure_in_blocks(self, blocks: Sequence[ElementTree.Element],
                                include_name: str) -> None:
        """Identify a rendered figure by the SVG title IDs of its two layouts."""
        name = Path(include_name).stem
        title_ids = [{title.get('id') for title in figure.findall('svg/title')}
                     for block in blocks for figure in block.findall('figure')]
        self.assertIn({f'{name}-title', f'{name}-wide-title'}, title_ids)

    def test_the_report_figure_precedes_the_first_subheading(self) -> None:
        """Find the report figure in the opening of the rendered section."""
        self.assert_figure_in_blocks(report_opening(), REPORT_TO_EKF_INCLUDE)

    def test_the_report_section_renders_five_subheadings_in_figure_order(self) -> None:
        """Check the parent anchor and all five headings in the rendered section."""
        section = rendered_section(DRIVER_PAGE, REPORT_TO_EKF_SECTION)
        self.assertIsNotNone(section.find("h3[@id='from-the-report-to-the-ekf']"))
        self.assertEqual([heading.text for heading in section.findall('h4')], [
            'What the report shows', 'Why the configured variance is larger',
            'What the IMU message carries', 'How the EKF weighs a reading',
            'Before changing the setting'])
        self.assertIsNone(section.find('ol'))

    def test_the_first_paragraph_compares_the_reported_and_configured_spreads(self) -> None:
        """Check the values in plain text before the diagram against the table and setting."""
        opening = report_opening()
        self.assertEqual(opening[1].tag, 'p')
        paragraph = ''.join(opening[1].itertext())
        self.assertIn(rf'\(s\) of {remo_z_value(STD_DEV_ROW)} rad/s', paragraph)
        self.assertIn(rf'\(\sigma\) of {page_setting().standard_deviation} rad/s', paragraph)
        self.assertFalse(any('abstract' in block.get('class', '') for block in opening))

    def test_the_overview_links_to_every_subheading_in_order_after_the_figure(self) -> None:
        """Match link text and targets between the diagram and first H4 to the rendered H4s."""
        section = rendered_section(DRIVER_PAGE, REPORT_TO_EKF_SECTION)
        opening = report_opening()
        self.assert_figure_in_blocks(opening[:-1], REPORT_TO_EKF_INCLUDE)
        overview = opening[-1]
        self.assertEqual(overview.tag, 'ul')
        items = overview.findall('li')
        self.assertEqual([len(item.findall('a')) for item in items], [2, 2, 1])
        self.assertIn('dashed arrows', ''.join(items[0].itertext()))
        self.assertIn('solid arrows', ''.join(items[1].itertext()))
        self.assertEqual([(link.text, link.get('href')) for link in overview.iter('a')],
                         [(heading.text, '#' + heading.attrib['id'])
                          for heading in section.findall('h4')])

    def test_the_worked_example_links_to_the_next_reading_on_the_theory_page(self) -> None:
        """Check the destination of the rendered link and the matching heading on the page."""
        driver = rendered_section(DRIVER_PAGE, REPORT_TO_EKF_SECTION)
        theory = rendered_section(NOISE_PAGE, NEXT_READING_SECTION)
        link = next(link for link in driver.iter('a') if link.text == 'worked example')
        theory_url = '../../../theory/preliminaries/noise-and-covariance/'
        self.assertEqual(link.get('href'), theory_url + '#the-next-imu-reading')
        self.assertIsNotNone(theory.find("h3[@id='the-next-imu-reading']"))

    def test_the_weight_figure_follows_the_example_and_precedes_the_bias_warning(self) -> None:
        """Find the two layouts between the example reading and the effect of bias."""
        section = rendered_section(DRIVER_PAGE, 'How the EKF weighs a reading')
        plots = section.findall("div[@class='lv-space']")
        self.assertEqual(len(plots), 1)
        self.assert_figure_in_blocks(plots, EKF_WEIGHT_INCLUDE)
        position = list(section).index(plots[0])
        before = block_text(section[:position])
        self.assertIn(f'{float(EXPECTED_CORRECTED_RATE):.4f} rad/s', before)
        self.assertIn(f'{EXAMPLE_READING_RAD_PER_S} rad/s', before)
        self.assertIn('steady bias', block_text(section[position + 1:]))

    def test_the_weight_caption_identifies_the_endpoint_of_each_arrow(self) -> None:
        """Check the explanation at the figure itself."""
        captions = figure_include(EKF_WEIGHT_INCLUDE).findall('./div/figure/figcaption')
        self.assertEqual(len(captions), 1)
        self.assertIn('Each arrow ends at the corrected estimate.', block_text(captions))

    def assert_noise_estimate(self, equation: ElementTree.Element, bandwidth_hz: int,
                              degree_decimals: int, variance_steps: Sequence[str] = ()) -> None:
        """Compare every aligned row through the conversion to radians per second."""
        density = DENSITY_DEG_PER_S_PER_SQRT_HZ
        degrees = density * math.sqrt(bandwidth_hz)
        degree_rate = f'{degrees:.{degree_decimals}f}' + r'\ \text{°/s}'
        density_term = r'\frac{' + str(density) + r'\ \text{°/s}}{\sqrt{\text{Hz}}}'
        bandwidth_term = r'\sqrt{' + str(bandwidth_hz) + r'\ \text{Hz}}'
        steps = ''.join(equation.itertext()).strip().splitlines()
        self.assertEqual(steps[:2], [r'\[', r'\begin{aligned}'])
        self.assertEqual(steps[-2:], [r'\end{aligned}', r'\]'])
        self.assertEqual(steps[2:-2], [
            *variance_steps,
            r'D\sqrt{B} &= ' + density_term + r' \cdot ' + bandwidth_term + r' \\',
            rf'&\approx {degree_rate} \\',
            r'&\approx ' + degree_rate + r' \cdot \frac{\pi\ \text{rad}}{180°} \\',
            rf'&\approx {math.radians(degrees):.5f}\ \text{{rad/s}}'])

    def test_the_driver_names_the_inputs_and_assumptions_before_the_estimate(self) -> None:
        """Look for the density, bandwidth and filter assumptions in this subsection."""
        section = rendered_section(DRIVER_PAGE, MAGNITUDES_SECTION)
        equation, = section.findall("div[@class='arithmatex']")
        before = block_text(section[:list(section).index(equation)])
        self.assertIn(rf'\(D\) = {DENSITY_DEG_PER_S_PER_SQRT_HZ} °/s per √Hz', before)
        self.assertIn(rf'\(B\) = {IMU_BANDWIDTH_HZ} Hz', before)
        self.assertIn('constant density', before)
        self.assertIn('ideal filter', before)

    def test_the_driver_estimates_the_imu_noise_at_32_hz(self) -> None:
        """Check the displayed substitution and both units of the resulting spread."""
        section = rendered_section(DRIVER_PAGE, MAGNITUDES_SECTION)
        equations = section.findall("div[@class='arithmatex']")
        self.assertEqual(len(equations), 1)
        self.assert_noise_estimate(equations[0], IMU_BANDWIDTH_HZ, degree_decimals=4)

    def test_the_magnitudes_follow_the_specs_and_visible_noise_calculation(self) -> None:
        """Require the displayed estimate before the comparison with Remo and the plot."""
        report = rendered_section(DRIVER_PAGE, REPORT_TO_EKF_SECTION)
        headings = [index for index, block in enumerate(report) if block.tag == 'h4']
        section = report[headings[1] + 1:headings[2]]
        specs, = [block for block in section if block.tag == 'ul']
        self.assertEqual([label.text for label in specs.findall('li/strong')],
                         ['The zero-rate offset:', 'The output noise:'])
        equations = [block for block in section if block.tag == 'div'
                     and block.get('class') == 'arithmatex']
        self.assertEqual(len(equations), 1)
        position = section.index(equations[0])
        self.assertLess(section.index(specs), position)
        estimate = math.radians(DENSITY_DEG_PER_S_PER_SQRT_HZ * math.sqrt(IMU_BANDWIDTH_HZ))
        first = list(report).index(equations[0])
        self.assertNotIn(f'{estimate:.5f}', block_text(report[:first]))
        measured = remo_z_value(STD_DEV_ROW)
        comparison = block_text([section[position + 1]])
        self.assertIn(f'{estimate / float(measured):.1f} times', comparison)
        self.assertIn(rf'\(s\) = {measured} rad/s', comparison)
        self.assert_figure_in_blocks(section[position + 2:], MAGNITUDES_INCLUDE)

    def test_the_noise_density_link_leads_to_the_bandwidth_figure(self) -> None:
        """Resolve the driver link to the theory section that shows both layouts."""
        driver = rendered_section(DRIVER_PAGE, REPORT_TO_EKF_SECTION)
        theory = rendered_section(NOISE_PAGE, BANDWIDTH_SECTION)
        link, = [link for link in driver.iter('a') if link.text == 'noise density']
        self.assertEqual(theory[0].tag, 'h3')
        theory_url = '../../../theory/preliminaries/noise-and-covariance/'
        self.assertEqual(link.get('href'), theory_url + '#' + theory[0].attrib['id'])
        self.assert_figure_in_blocks(theory[1:], BANDWIDTH_INCLUDE)

    def test_the_report_and_bandwidth_prose_contains_no_question_marks(self) -> None:
        """Check reader-facing prose without counting Markdown syntax or unrelated sections."""
        for section in (rendered_section(DRIVER_PAGE, REPORT_TO_EKF_SECTION),
                        rendered_section(NOISE_PAGE, BANDWIDTH_SECTION), noise_page_overview()):
            for block in section.iter():
                if block.tag in ('p', 'li', 'figcaption'):
                    self.assertNotIn('?', ''.join(block.itertext()))

    def test_the_first_section_list_item_links_to_the_bandwidth_subsection(self) -> None:
        """Match the list entry to the rendered subsection's name and anchor."""
        item = noise_page_overview()
        heading = rendered_section(NOISE_PAGE, BANDWIDTH_SECTION)[0]
        links = [(''.join(link.itertext()).lower(), link.get('href')) for link in item.iter('a')]
        self.assertIn((BANDWIDTH_SECTION.lower(), '#' + heading.attrib['id']), links)

    def test_the_theory_page_applies_the_variance_and_spread_formulas_at_32_hz(self) -> None:
        """Check the variance of 32 strips and the spread after the general formulas."""
        section = rendered_section(NOISE_PAGE, BANDWIDTH_SECTION)
        equations = section.findall("div[@class='arithmatex']")
        self.assertEqual(len(equations), 2)
        position = list(section).index(equations[0])
        before = block_text(section[:position])
        self.assertIn(r'\(D^2 B\)', before)
        self.assertIn(r'\(D\sqrt{B}\)', before)
        strip = DENSITY_DEG_PER_S_PER_SQRT_HZ ** 2
        variance = strip * IMU_BANDWIDTH_HZ
        variance_steps = [
            rf'D^2 B &= {IMU_BANDWIDTH_HZ} \cdot {strip:.6f}\ (\text{{°/s}})^2 \\',
            rf'&= {variance:.6f}\ (\text{{°/s}})^2 \\']
        self.assert_noise_estimate(equations[0], IMU_BANDWIDTH_HZ, degree_decimals=4,
                                   variance_steps=variance_steps)

    def test_the_theory_page_checks_the_estimate_against_the_47_hz_specification(self) -> None:
        """Check that the estimate rounds to the typical RMS at the stated precision."""
        section = rendered_section(NOISE_PAGE, BANDWIDTH_SECTION)
        equations = section.findall("div[@class='arithmatex']")
        self.assertEqual(len(equations), 2)
        self.assert_noise_estimate(equations[1], REFERENCE_BANDWIDTH_HZ, degree_decimals=3)
        estimate = DENSITY_DEG_PER_S_PER_SQRT_HZ * math.sqrt(REFERENCE_BANDWIDTH_HZ)
        typical_rms_deg_per_s = 0.1
        self.assertEqual(round(estimate, 1), typical_rms_deg_per_s)
        comparison = section[list(section).index(equations[1]) + 1]
        self.assertEqual(comparison.tag, 'p')
        self.assertIn(f'Rounded to one decimal place, {estimate:.3f} °/s agrees '
                      f'with the typical value of {typical_rms_deg_per_s:.1f} °/s, '
                      f'about {math.radians(typical_rms_deg_per_s):.5f} rad/s',
                      block_text([comparison]))

    def test_the_variance_plot_follows_the_next_imu_reading_heading_in_theory(self) -> None:
        """Find the time plot in the rendered section for the next IMU reading."""
        section = rendered_section(NOISE_PAGE, NEXT_READING_SECTION)
        self.assertEqual(section[0].tag, 'h3')
        self.assertEqual(section[0].text, NEXT_READING_SECTION)
        self.assert_figure_in_blocks(section[1:], NEXT_READING_INCLUDE)

    def test_measured_record_has_the_values_of_the_pages_table_for_the_teensy_4_0(self) -> None:
        """Compare the record that the script reads with the page's table and its column.

        The variance is compared within TABLE_VARIANCE_RELATIVE_TOLERANCE of the table's value.
        """
        measured = load_script().remo_yaw_rate_at_rest()
        self.assertEqual((measured.robot, measured.board, measured.axis),
                         ('Remo', RESULTS_BOARD, 'z'))
        self.assertEqual(measured.mean, float(remo_z_value(BIAS_ROW)))
        self.assertEqual(measured.standard_deviation, float(remo_z_value(STD_DEV_ROW)))
        table_variance = power_of_ten_value(remo_z_variance_text())
        self.assertAlmostEqual(measured.variance, table_variance,
                               delta=table_variance * TABLE_VARIANCE_RELATIVE_TOLERANCE)

    def test_connection_runs_down_between_boxes_that_stand_above_each_other(self) -> None:
        """Connect the upper example box with the lower one."""
        figures = load_script()
        self.assertEqual(
            figures.connection(connection_boxes(figures).upper, connection_boxes(figures).lower),
            figures.Connection(figures.DrawingPoint(SHARED_X_MIDDLE, UPPER_BOX_BOTTOM),
                               figures.DrawingPoint(SHARED_X_MIDDLE, LOWER_BOX_TOP)))

    def test_connection_runs_up_from_the_lower_box_to_the_upper_one(self) -> None:
        """Connect the lower example box with the upper one."""
        figures = load_script()
        self.assertEqual(
            figures.connection(connection_boxes(figures).lower, connection_boxes(figures).upper),
            figures.Connection(figures.DrawingPoint(SHARED_X_MIDDLE, LOWER_BOX_TOP),
                               figures.DrawingPoint(SHARED_X_MIDDLE, UPPER_BOX_BOTTOM)))

    def test_connection_runs_right_between_boxes_that_stand_beside_each_other(self) -> None:
        """Connect the left example box with the right one."""
        figures = load_script()
        self.assertEqual(
            figures.connection(connection_boxes(figures).left, connection_boxes(figures).right),
            figures.Connection(figures.DrawingPoint(LEFT_BOX_RIGHT, SHARED_Y_MIDDLE),
                               figures.DrawingPoint(RIGHT_BOX_LEFT, SHARED_Y_MIDDLE)))

    def test_connection_runs_left_from_the_right_box_to_the_left_one(self) -> None:
        """Connect the right example box with the left one."""
        figures = load_script()
        self.assertEqual(
            figures.connection(connection_boxes(figures).right, connection_boxes(figures).left),
            figures.Connection(figures.DrawingPoint(RIGHT_BOX_LEFT, SHARED_Y_MIDDLE),
                               figures.DrawingPoint(LEFT_BOX_RIGHT, SHARED_Y_MIDDLE)))

    def test_power_of_ten_text_gives_the_number_its_decimals_and_a_raised_exponent(self) -> None:
        """Format the setting without decimals and the report's variance with three."""
        figures = load_script()
        self.assertEqual(figures.power_of_ten_text(SETTING_VARIANCE, 0), '4 · 10⁻⁴')
        self.assertEqual(figures.power_of_ten_text(REPORT_VARIANCE, REPORT_DECIMALS),
                         '5.317 · 10⁻⁷')

    def test_firmware_standard_deviation_is_the_positive_root_of_the_settings_variance(
            self) -> None:
        """Square the positive standard deviation and compare it with the variance."""
        figures = load_script()
        self.assertGreater(figures.FIRMWARE_STANDARD_DEVIATION, 0)
        self.assertAlmostEqual(figures.FIRMWARE_STANDARD_DEVIATION ** 2,
                               figures.FIRMWARE_ANGULAR_VELOCITY_VARIANCE)


class Drawable(Protocol):
    """A drawing of the script: it returns itself as an SVG element."""

    def svg(self) -> str:
        """Return the drawing as an SVG element."""


def svg_of(figure: Drawable) -> ElementTree.Element:
    """Return a drawing of the script as an element tree."""
    return ElementTree.fromstring(figure.svg())


def texts_of(svg: ElementTree.Element) -> List[str]:
    """Return the texts of a drawing in drawing order."""
    return [''.join(element.itertext()) for element in svg.iter('text')]


def has_wrapped_text(texts: Sequence[str], expected: str) -> bool:
    """Return whether a drawing writes a text on consecutive lines, however it wraps them."""
    for start in range(len(texts)):
        joined = ''
        for line in texts[start:]:
            joined = f'{joined} {line}'.strip()
            if joined == expected:
                return True
            if not expected.startswith(joined):
                break
    return False


def circles_of(svg: ElementTree.Element, css_class: str) -> List[SvgPoint]:
    """Return the middles of a drawing's circles of a class."""
    return [SvgPoint(float(element.attrib['cx']), float(element.attrib['cy']))
            for element in svg.iter('circle') if element.get('class') == css_class]


def rectangles_of(svg: ElementTree.Element, css_class: str) -> List[Frame]:
    """Return a drawing's rectangles of a class by their edges."""
    frames = []
    for element in svg.iter('rect'):
        if element.get('class') == css_class:
            x, y, width, height = (float(element.attrib[name])
                                   for name in ('x', 'y', 'width', 'height'))
            frames.append(Frame(x, y, x + width, y + height))
    return frames


class Segment(NamedTuple):
    """A straight line of a drawing: where it starts and where it ends."""

    start: SvgPoint
    end: SvgPoint


def straight_lines(svg: ElementTree.Element, css_class: str) -> List[Segment]:
    """Return each straight line of a class in a drawing."""
    lines = []
    for element in svg.iter('path'):
        if element.get('class') == css_class:
            found = re.fullmatch(r'M(-?[\d.]+),(-?[\d.]+) L(-?[\d.]+),(-?[\d.]+)',
                                 element.attrib['d'])
            assert found is not None, element.attrib['d']
            start_x, start_y, end_x, end_y = (float(value) for value in found.groups())
            lines.append(Segment(SvgPoint(start_x, start_y), SvgPoint(end_x, end_y)))
    return lines


def label_bounds(text: DrawnText) -> DrawnBox:
    """Estimate a label's extent with half an em per character plus room for bold text."""
    character_width = 6.5  # SVG units at the drawings' 12 px font size
    width = character_width * len(text.content)
    left = text.position.x - width * {'start': 0, 'middle': 0.5, 'end': 1}[text.anchor]
    # Reserve extra space for the math font's superscripts and subscripts.
    ascent, descent = 13, 5
    return DrawnBox(text.content, left, text.position.y - ascent, width, ascent + descent)


class TestReportFigureLayouts(unittest.TestCase):
    """The plots on the report and theory pages have short names and legible labels."""

    def test_layouts_are_300_and_540_units_wide(self) -> None:
        """Read the width of each drawing's viewBox."""
        for name in (REPORT_TO_EKF_INCLUDE, MAGNITUDES_INCLUDE, NEXT_READING_INCLUDE,
                     BANDWIDTH_INCLUDE, EKF_WEIGHT_INCLUDE):
            widths = {layout: int(drawing.attrib['viewBox'].split()[2])
                      for layout, drawing in layout_drawings(name).items()}
            self.assertEqual(widths, LAYOUT_WIDTHS, name)

    def test_each_drawing_has_a_short_accessible_name(self) -> None:
        """Follow aria-labelledby to the drawing's one title and count the title's words."""
        for name in (REPORT_TO_EKF_INCLUDE, MAGNITUDES_INCLUDE, NEXT_READING_INCLUDE,
                     BANDWIDTH_INCLUDE, EKF_WEIGHT_INCLUDE):
            for layout, drawing in layout_drawings(name).items():
                reference = drawing.attrib['aria-labelledby']
                titles = [title for title in drawing.iter('title') if title.get('id') == reference]
                self.assertEqual(len(titles), 1, layout)
                word_count = len((titles[0].text or '').split())
                self.assertGreater(word_count, 0, layout)
                self.assertLessEqual(word_count, LONGEST_NAME_WORDS, layout)

    def test_bandwidth_and_weight_labels_and_noise_strips_fit_inside_each_canvas(self) -> None:
        """Check both corners of every strip and label against the drawing's bounds."""
        for name in (BANDWIDTH_INCLUDE, EKF_WEIGHT_INCLUDE):
            for layout, drawing in layout_drawings(name).items():
                width, height = map(float, drawing.attrib['viewBox'].split()[2:])
                canvas = DrawnBox('', 0, 0, width, height)
                strips = drawn_boxes(drawing, 'noise-strip')
                labels = [label_bounds(label) for label in drawn_texts(drawing)]
                for box in strips + labels:
                    message = f'{box} in {layout}'
                    self.assertTrue(canvas.holds(SvgPoint(box.x, box.y)), message)
                    self.assertTrue(canvas.holds(SvgPoint(box.right, box.bottom)), message)

    def test_plot_labels_clear_the_marks_and_one_another(self) -> None:
        """Check label extents against adjacent labels, dots and noise strips."""
        for name in (MAGNITUDES_INCLUDE, NEXT_READING_INCLUDE, BANDWIDTH_INCLUDE,
                     EKF_WEIGHT_INCLUDE):
            for layout, drawing in layout_drawings(name).items():
                labels = [label_bounds(text) for text in drawn_texts(drawing)]
                strips = drawn_boxes(drawing, 'noise-strip')
                for index, label in enumerate(labels):
                    for other in labels[:index] + strips:
                        self.assertTrue(label.right <= other.x or other.right <= label.x
                                        or label.bottom <= other.y or other.bottom <= label.y,
                                        f'{label} and {other} in {layout}')
                    for dot in drawing.iter('circle'):
                        center = SvgPoint(float(dot.attrib['cx']), float(dot.attrib['cy']))
                        self.assertFalse(label.grown(float(dot.attrib['r'])).holds(center),
                                         f'{label} and {center} in {layout}')


class TestBandwidthFigure(unittest.TestCase):
    """The areas count equal 1 Hz bands and report the resulting spread in each row."""

    def test_both_rows_use_one_equal_strip_per_hertz_on_the_same_scale(self) -> None:
        """Check contiguous strips against the two specified frequency ranges."""
        imu_hz, reference_hz = 32, 47
        for layout, drawing in layout_drawings(BANDWIDTH_INCLUDE).items():
            strips = drawn_boxes(drawing, 'noise-strip')
            first_y, second_y = sorted({strip.y for strip in strips})
            first = min(strips, key=lambda strip: strip.x)
            self.assertGreater(first.width, 0)
            self.assertGreater(first.height, 0)
            self.assertLess(first_y + first.height, second_y)
            for top, bandwidth in ((first_y, imu_hz), (second_y, reference_hz)):
                row = sorted((strip for strip in strips if strip.y == top),
                             key=lambda strip: strip.x)
                self.assertEqual(len(row), bandwidth, layout)
                for index, strip in enumerate(row):
                    self.assertEqual(strip.width, first.width, layout)
                    self.assertEqual(strip.height, first.height, layout)
                    self.assertAlmostEqual(strip.x, first.x + index * first.width,
                                           delta=SVG_COORDINATE_TOLERANCE, msg=layout)

    def test_each_noise_strip_has_visible_fill_and_edges_in_both_themes(self) -> None:
        """Check the fill and stroke of every strip in each layout and color scheme."""
        include = (INCLUDES / BANDWIDTH_INCLUDE).read_text(encoding='utf-8')
        for layout, drawing in layout_drawings(BANDWIDTH_INCLUDE).items():
            strips = drawn_boxes(drawing, 'noise-strip')
            for look, styles in layout_styles(include, 'noise-strip', layout).items():
                self.assertEqual(len(styles), len(strips), look)
                for style in styles:
                    self.assertTrue(fill_shows(style), look)
                    self.assertTrue(stroke_shows(style), look)

    def test_each_band_names_its_source_and_shows_its_own_limits_and_noise(self) -> None:
        """Read each row by position so a swap of labels or values fails in either layout."""
        density_deg_per_s_per_sqrt_hz = 0.014
        imu_hz, reference_hz = 32, 47
        names = {imu_hz: "Estimate for Remo's IMU mode",
                 reference_hz: 'Estimate at datasheet bandwidth'}
        for layout, drawing in layout_drawings(BANDWIDTH_INCLUDE).items():
            height = float(drawing.attrib['viewBox'].split()[3])
            strips = drawn_boxes(drawing, 'noise-strip')
            labels = drawn_texts(drawing)
            for index, bandwidth_hz in enumerate((imu_hz, reference_hz)):
                top = index * height / 2
                bottom = top + height / 2
                row = [strip for strip in strips if top <= strip.y and strip.bottom <= bottom]
                texts = {label.content: label.position for label in labels
                         if top <= label.position.y < bottom}
                variance = density_deg_per_s_per_sqrt_hz ** 2 * bandwidth_hz
                limit = f'{bandwidth_hz} Hz'
                title = f'{names[bandwidth_hz]} ({limit})'
                expected = {title, '0 Hz', 'Frequency →', f'{imu_hz} Hz', limit,
                            f'Variance = {variance:.6f} (°/s)²',
                            f'Standard deviation ≈ {math.sqrt(variance):.4f} °/s'}
                if bandwidth_hz == imu_hz:
                    expected.add('1 Hz wide · adds 0.000196 (°/s)²')
                self.assertEqual(set(texts), expected, layout)
                self.assertLess(texts[title].y, min(strip.y for strip in row))
                self.assertEqual(texts['0 Hz'].x, min(strip.x for strip in row))
                self.assertEqual(texts[limit].x, max(strip.right for strip in row))
                boundary = sorted(strip.right for strip in row)[imu_hz - 1]
                self.assertEqual(texts[f'{imu_hz} Hz'].x, boundary)
                self.assertLess(texts['0 Hz'].x, texts['Frequency →'].x)
                self.assertLess(texts['Frequency →'].x, boundary)
                self.assertEqual(texts['Frequency →'].y, texts[limit].y)

    def test_the_outline_connects_one_strip_to_its_width_and_variance(self) -> None:
        """Follow the label's line to a single outlined strip in the upper row."""
        include = (INCLUDES / BANDWIDTH_INCLUDE).read_text(encoding='utf-8')
        for layout, drawing in layout_drawings(BANDWIDTH_INCLUDE).items():
            outlines = drawn_boxes(drawing, 'strip-outline')
            self.assertEqual(len(outlines), 1, layout)
            outline = outlines[0]
            strips = drawn_boxes(drawing, 'noise-strip')
            self.assertIn(outline._replace(css_class='noise-strip'), strips)
            self.assertEqual(outline.y, min(strip.y for strip in strips))
            label = one_text_position(drawing, '1 Hz wide · adds 0.000196 (°/s)²')
            self.assertAlmostEqual(label.x, outline.middle_x, delta=SVG_COORDINATE_TOLERANCE)
            connectors = drawing.findall("path[@class='strip-outline']")
            self.assertEqual(len(connectors), 1, layout)
            line = VERTICAL_LINE.fullmatch(connectors[0].attrib['d'])
            assert line is not None, connectors[0].attrib['d']
            self.assertEqual(float(line[1]), label.x)
            self.assertLess(label.y, float(line[2]))
            self.assertLess(float(line[2]), outline.y)
            self.assertEqual(float(line[3]), outline.y)
            self.assertFalse(line_is_dashed(include, 'strip-outline', layout))

    def test_the_caption_compares_the_variance_and_standard_deviation_ratios(self) -> None:
        """Check the two factors in print and at a different pair of bandwidths."""
        caption = figure_include(BANDWIDTH_INCLUDE).findtext('./div/figure/figcaption') or ''
        first_sentence = 'Each strip adds the same variance as the outlined strip.'
        self.assertTrue(caption.startswith(first_sentence), caption)
        self.assertIn('15 more strips', caption)
        self.assertIn('variance grows by a factor of 47/32 ≈ 1.47', caption)
        self.assertIn('standard deviation grows by the square root of that factor, '
                      '√(47/32) ≈ 1.21', caption)
        figures = load_script()
        lower_hz, higher_hz = 10, 40
        with patch.object(figures, 'IMU_BANDWIDTH', lower_hz), patch.object(
                figures, 'NOISE_BANDWIDTH', higher_hz):
            comparison = figures.bandwidth_caption()
        self.assertIn('30 more strips', comparison)
        self.assertIn('40/10 ≈ 4.00', comparison)
        self.assertIn('√(40/10) ≈ 2.00', comparison)

    def test_the_lower_row_marks_the_upper_band_limit_in_both_themes(self) -> None:
        """Trace the end of the shorter band down to a visible line across the longer one."""
        include = (INCLUDES / BANDWIDTH_INCLUDE).read_text(encoding='utf-8')
        for layout, drawing in layout_drawings(BANDWIDTH_INCLUDE).items():
            self.assertFalse(line_is_dashed(include, 'band-limit', layout))
            strips = drawn_boxes(drawing, 'noise-strip')
            upper, lower = sorted({strip.y for strip in strips})
            boundary = max(strip.right for strip in strips if strip.y == upper)
            marker, = drawing.findall("path[@class='band-limit']")
            line = VERTICAL_LINE.fullmatch(marker.attrib['d'])
            assert line is not None, marker.attrib['d']
            self.assertEqual(float(line[1]), boundary)
            self.assertLess(float(line[2]), lower)
            self.assertGreater(float(line[3]), max(strip.bottom for strip in strips))

    def test_band_areas_match_the_bandwidth_ratio_at_8_and_47_hz(self) -> None:
        """Compare the areas of the strips after changing only the upper bandwidth."""
        figures = load_script()
        imu_hz, reference_hz = 8, 47
        with patch.object(figures, 'IMU_BANDWIDTH', imu_hz):
            for layout in figures.PLOT_LAYOUTS:
                drawing = ElementTree.fromstring(figures.bandwidth_figure(layout).svg())
                strips = drawn_boxes(drawing, 'noise-strip')
                upper_y, lower_y = sorted({strip.y for strip in strips})
                upper = [strip for strip in strips if strip.y == upper_y]
                lower = [strip for strip in strips if strip.y == lower_y]
                self.assertEqual(len(upper), imu_hz, layout)
                self.assertEqual(len(lower), reference_hz, layout)
                upper_area = sum(strip.width * strip.height for strip in upper)
                lower_area = sum(strip.width * strip.height for strip in lower)
                self.assertGreater(upper_area, 0, layout)
                self.assertEqual(reference_hz * upper_area, imu_hz * lower_area, layout)
                labels = texts_of(drawing)
                self.assertIn(f'{imu_hz} Hz', labels)
                self.assertIn(f"Estimate for Remo's IMU mode ({imu_hz} Hz)", labels)

    def test_both_rows_show_the_noise_for_the_changed_density(self) -> None:
        """Check the 1 Hz contribution and each row's totals at 0.010 °/s per √Hz."""
        figures = load_script()
        density_deg_per_s_per_sqrt_hz = 0.010
        with patch.object(figures, 'GYROSCOPE_NOISE_DENSITY',
                          math.radians(density_deg_per_s_per_sqrt_hz)):
            for layout in figures.PLOT_LAYOUTS:
                drawing = ElementTree.fromstring(figures.bandwidth_figure(layout).svg())
                middle = float(drawing.attrib['viewBox'].split()[3]) / 2
                labels = drawn_texts(drawing)
                upper = {label.content for label in labels if label.position.y < middle}
                lower = {label.content for label in labels if label.position.y >= middle}
                self.assertIn('1 Hz wide · adds 0.000100 (°/s)²', upper, layout)
                self.assertIn('Variance = 0.003200 (°/s)²', upper, layout)
                self.assertIn('Standard deviation ≈ 0.0566 °/s', upper, layout)
                self.assertIn('Variance = 0.004700 (°/s)²', lower, layout)
                self.assertIn('Standard deviation ≈ 0.0686 °/s', lower, layout)


class TestMagnitudesFigure(unittest.TestCase):
    """The measured spread, specifications and setting share one linear axis."""

    def test_each_dot_has_its_own_label_and_value_in_order_from_top_to_bottom(self) -> None:
        """Read the rows by height, independently of the order of the SVG elements."""
        expected = [
            ('Remo at rest, measured s', '0.00073'),
            ('Estimated noise at 32 Hz', '≈ 0.00138'),
            ('Typical RMS noise at 47 Hz', '≈ 0.00175'),
            ('Typical uncorrected offset', '≈ 0.01745'),
            ('Configured σ', '0.02')]
        for layout, drawing in layout_drawings(MAGNITUDES_INCLUDE).items():
            dots = sorted(circles_of(drawing, 'imu-dot'), key=lambda dot: dot.y)
            self.assertEqual(len(dots), len(expected), layout)
            for dot, (label, value) in zip(dots, expected):
                name_at = one_text_position(drawing, label)
                row_values = [text.content for text in drawn_texts(drawing)
                              if text.position.y == name_at.y and text.position.x > name_at.x]
                self.assertEqual(row_values, [value], layout)
                self.assertLessEqual(abs(name_at.y - dot.y), TEXT_ASCENT + TEXT_DESCENT, label)

    def test_each_dot_uses_the_same_linear_scale_from_zero_to_sigma(self) -> None:
        """Compare positions with the report, datasheet and firmware values before rounding."""
        figures = load_script()
        sigma = math.sqrt(figures.FIRMWARE_ANGULAR_VELOCITY_VARIANCE)
        density_deg_per_s_per_sqrt_hz = 0.014
        bandwidth_hz = 32
        rms_noise_deg_per_s = 0.1
        offset_deg_per_s = 1
        values = [figures.remo_yaw_rate_at_rest().standard_deviation,
                  math.radians(density_deg_per_s_per_sqrt_hz * math.sqrt(bandwidth_hz)),
                  math.radians(rms_noise_deg_per_s), math.radians(offset_deg_per_s), sigma]
        for layout, drawing in layout_drawings(MAGNITUDES_INCLUDE).items():
            self.assertIn('Magnitude (rad/s)', texts_of(drawing))
            ticks = tick_positions(drawing)
            self.assertEqual(ticks[0], one_text_position(drawing, '0').x)
            scale = (ticks[-1] - ticks[0]) / sigma
            self.assertGreater(scale, 0, layout)
            for tick in ticks:
                label, = [text.content for text in drawn_texts(drawing)
                          if text.css_class == 'note' and text.position.x == tick]
                self.assertAlmostEqual(tick, ticks[0] + float(label) * scale,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout)
            dots = sorted(circles_of(drawing, 'imu-dot'), key=lambda dot: dot.y)
            for dot, value in zip(dots, values):
                self.assertAlmostEqual(dot.x, ticks[0] + value * scale,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout)

    def test_the_estimated_noise_halves_when_the_bandwidth_falls_to_8_hz(self) -> None:
        """Check the estimate and its label at a quarter of the nominal bandwidth."""
        figures = load_script()
        bandwidth_hz = 8
        expected_rad_per_s = 0.000691115
        with patch.object(figures, 'IMU_BANDWIDTH', bandwidth_hz):
            rows = figures.yaw_rate_magnitudes(figures.remo_yaw_rate_at_rest())
        estimate = rows[1]
        self.assertEqual(estimate.label, f'Estimated noise at {bandwidth_hz} Hz')
        self.assertAlmostEqual(estimate.value, expected_rad_per_s, places=9)


def measurement_arrow(drawing: ElementTree.Element) -> DrawnArrow:
    """Return the single arrow carrying the IMU measurement variance."""
    arrow, = [arrow for arrow in drawn_line_arrows(drawing) if arrow.line_class == 'imu-line']
    return arrow


class TestNextReadingFigure(unittest.TestCase):
    """One prediction spans two IMU time stamps and the correction takes no extra time."""

    def test_the_next_variances_keep_the_exact_fractions_of_both_corrections(self) -> None:
        """Use the product over the sum for each correction and the nominal IMU period."""
        figures = load_script()
        wheel = figures.CORRECTION_PREDICTION.variance
        imu = figures.CORRECTION_MEASUREMENT.variance
        previous = wheel * imu / (wheel + imu)
        process_noise_rad2_per_s3 = Fraction(2, 100)
        prediction = previous + process_noise_rad2_per_s3 / EXPECTED_SAMPLE_RATE_HZ
        variances = figures.next_reading_variances()
        self.assertEqual(variances.previous, previous)
        self.assertEqual(variances.prediction, prediction)
        self.assertEqual(variances.measurement, imu)
        self.assertEqual(variances.corrected, prediction * imu / (prediction + imu))

    def test_halving_process_noise_halves_the_prediction_increase_at_50_hz(self) -> None:
        """Distinguish the variance added over 20 ms from the fixed input variance."""
        figures = load_script()
        process_noise_rad2_per_s3 = Fraction(1, 100)
        increase_rad2_per_s2 = Fraction(1, 5000)
        measurement_rad2_per_s2 = Fraction(1, 2500)
        self.assertEqual(figures.SAMPLE_RATE, EXPECTED_SAMPLE_RATE_HZ)
        with patch.object(figures, 'YAW_RATE_PROCESS_NOISE', process_noise_rad2_per_s3):
            variances = figures.next_reading_variances()
        self.assertEqual(variances.prediction - variances.previous, increase_rad2_per_s2)
        self.assertEqual(variances.measurement, measurement_rad2_per_s2)

    def test_the_prediction_and_correction_share_the_second_stamp_on_a_linear_scale(self) -> None:
        """Check the stamps and read all three estimates and the input on one variance scale."""
        variances = load_script().next_reading_variances()
        unit = 1e-4  # (rad/s)²
        for layout, drawing in layout_drawings(NEXT_READING_INCLUDE).items():
            self.assertIn('Yaw-rate variance in 10⁻⁴ (rad/s)²', texts_of(drawing))
            first_x = one_text_position(drawing, 'tk−1').x
            next_x = one_text_position(drawing, 'tk').x
            self.assertLess(first_x, next_x, layout)
            ticks = [path_start(path) for path in drawing.iter('path')
                     if path.get('class') == 'tick' and path_start(path).x < first_x]
            zero_y = max(tick.y for tick in ticks)
            top_y = min(tick.y for tick in ticks)
            top_value = 8
            scale = (zero_y - top_y) / top_value
            self.assertGreater(scale, 0, layout)
            for tick in ticks:
                label = str(round((zero_y - tick.y) / scale))
                self.assertLess(abs(one_text_position(drawing, label).y - tick.y), TEXT_ASCENT)
            previous, prediction, corrected = sorted(circles_of(drawing, 'estimate-dot'))
            self.assertEqual([previous.x, prediction.x, corrected.x], [first_x, next_x, next_x],
                             layout)
            for mark, variance in ((previous, variances.previous),
                                   (prediction, variances.prediction),
                                   (corrected, variances.corrected),
                                   (measurement_arrow(drawing).tip, variances.measurement)):
                with self.subTest(layout=layout, variance=variance):
                    self.assertAlmostEqual(mark.y, zero_y - float(variance) / unit * scale,
                                           delta=SVG_COORDINATE_TOLERANCE)

    def test_each_estimate_has_its_role_and_formula_above_or_below_its_dot(self) -> None:
        """Read both labels above the prediction and below each correction at its stamp."""
        for layout, drawing in layout_drawings(NEXT_READING_INCLUDE).items():
            previous, prediction, corrected = sorted(circles_of(drawing, 'estimate-dot'))
            first_role, last_role = sorted(text_positions(drawing, 'Correction'))
            prediction_role = one_text_position(drawing, 'Prediction')
            for dot, role, formula in ((previous, first_role, 'Pk−1 ≈ 3.947'),
                                       (prediction, prediction_role, 'Pk⁻ ≈ 7.947'),
                                       (corrected, last_role, 'Pk ≈ 2.661')):
                for label in (role, one_text_position(drawing, formula)):
                    with self.subTest(layout=layout, formula=formula, label=label):
                        self.assertEqual(label.x, dot.x)
                        if dot == prediction:
                            self.assertLess(label.y, dot.y)
                        else:
                            self.assertGreater(label.y, dot.y)

    def test_one_sloping_arrow_spans_the_interval_and_the_other_points_straight_down(self) -> None:
        """Follow both arrows from dot to dot and find the elapsed time between the stamps."""
        for layout, drawing in layout_drawings(NEXT_READING_INCLUDE).items():
            previous, prediction, corrected = sorted(circles_of(drawing, 'estimate-dot'))
            elapsed = one_text_position(drawing, 'Δtk = 20 ms')
            self.assertLess(previous.x, elapsed.x, layout)
            self.assertLess(elapsed.x, prediction.x, layout)
            arrows = [arrow for arrow in drawn_line_arrows(drawing)
                      if arrow.line_class == 'estimate-line']
            rise, drop = sorted(arrows, key=lambda arrow: arrow.start.x)
            self.assertEqual(rise.start, previous)
            self.assertEqual(drop.start, prediction)
            self.assertEqual(drop.tip.x, corrected.x)
            self.assertGreater(drop.tip.y, prediction.y)
            radius, = {float(circle.attrib['r']) for circle in drawing.iter('circle')}
            for tip, mark in ((rise.tip, prediction), (drop.tip, corrected)):
                self.assertAlmostEqual(math.dist(tip, mark), radius,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout)

    def test_the_measurement_variance_enters_beside_the_vertical_correction(self) -> None:
        """Follow the arrow from the IMU input box to the correction between the marks."""
        for layout, drawing in layout_drawings(NEXT_READING_INCLUDE).items():
            box = box_with_text(drawing, 'IMU input')
            self.assertTrue(box.holds(one_text_position(drawing, 'Rk = 4')))
            _, prediction, corrected = sorted(circles_of(drawing, 'estimate-dot'))
            arrow = measurement_arrow(drawing)
            self.assertTrue(box.has_on_its_edge(arrow.start), layout)
            self.assertGreater(arrow.start.x, arrow.tip.x)
            self.assertEqual(arrow.start.y, arrow.tip.y, layout)
            self.assertLess(prediction.y, arrow.tip.y)
            self.assertLess(arrow.tip.y, corrected.y)
            self.assertAlmostEqual(arrow.tip.x, prediction.x, delta=ARROW_LABEL_REACH)


class TestEkfWeightFigure(unittest.TestCase):
    """Both arrows show a correction of the same yaw-rate prediction with one reading."""

    def test_both_arrows_start_at_the_same_prediction_on_one_yaw_rate_axis(self) -> None:
        """Check the guides, the arrow origins and the intermediate ticks on a linear scale."""
        prediction = float(EXPECTED_CORRECTED_RATE)
        reading = EXAMPLE_READING_RAD_PER_S
        for layout, drawing in layout_drawings(EKF_WEIGHT_INCLUDE).items():
            self.assertEqual(texts_of(drawing).count('Yaw rate (rad/s)'), 1, layout)
            left = one_text_position(drawing, 'Prediction').x
            right = one_text_position(drawing, 'Example reading').x
            self.assertLess(left, right, layout)
            ticks = sorted(path_start(path) for path in drawing.iter('path')
                           if path.get('class') == 'tick')
            intermediate_rates_rad_per_s = (0.47, 0.48)
            rates = (prediction, *intermediate_rates_rad_per_s, reading)
            self.assertEqual(len(ticks), len(rates), layout)
            axes = drawing.findall("path[@class='axis']")
            self.assertEqual(len(axes), 1, layout)
            axis = LEVEL_LINE.fullmatch(axes[0].attrib['d'])
            assert axis is not None, axes[0].attrib['d']
            self.assertEqual(SvgPoint(float(axis[1]), float(axis[2])), ticks[0], layout)
            self.assertEqual(float(axis[3]), ticks[-1].x, layout)
            for tick, rate in zip(ticks, rates):
                share = (rate - prediction) / (reading - prediction)
                self.assertAlmostEqual(tick.x, left + share * (right - left),
                                       delta=SVG_COORDINATE_TOLERANCE, msg=layout)
                self.assertEqual(tick.x, one_text_position(drawing, f'{rate:.4g}').x)
                self.assertEqual(tick.y, ticks[0].y)
            guides = straight_lines(drawing, 'reference')
            self.assertEqual(sorted(line.start.x for line in guides), [left, right], layout)
            for arrow in drawn_line_arrows(drawing):
                self.assertEqual(arrow.start.x, left, layout)
                self.assertEqual(arrow.start.y, arrow.tip.y, layout)
                for guide in guides:
                    self.assertEqual(guide.end, SvgPoint(guide.start.x, ticks[0].y))
                    self.assertLess(guide.start.y, arrow.start.y)
                    self.assertLess(arrow.start.y, guide.end.y)

    def assert_correction_distance(self, drawing: ElementTree.Element, arrow: DrawnArrow,
                                   variance: float) -> None:
        """Compare an arrow tip to the gain computed from the two input variances."""
        process_noise_per_second = 0.02
        prediction_variance = float(EXPECTED_CORRECTED_VARIANCE) + (
            process_noise_per_second / EXPECTED_SAMPLE_RATE_HZ)
        gain = prediction_variance / (prediction_variance + variance)
        left = one_text_position(drawing, 'Prediction').x
        right = one_text_position(drawing, 'Example reading').x
        self.assertAlmostEqual(arrow.tip.x, left + gain * (right - left),
                               delta=SVG_COORDINATE_TOLERANCE)

    def test_each_arrow_covers_the_fraction_of_the_gap_given_by_the_gain(self) -> None:
        """Read the actual variances from the firmware setting and the measured table row."""
        configured = float(page_setting().decimal_variance)
        measured = power_of_ten_value(remo_z_variance_text())
        for layout, drawing in layout_drawings(EKF_WEIGHT_INCLUDE).items():
            arrows = sorted(drawn_line_arrows(drawing), key=lambda arrow: arrow.start.y)
            self.assertEqual(len(arrows), 2, layout)
            for arrow, variance in zip(arrows, (configured, measured)):
                with self.subTest(layout=layout, variance=variance):
                    self.assert_correction_distance(drawing, arrow, variance)

    def test_both_arrows_have_visible_shafts_and_heads_in_each_theme(self) -> None:
        """Check the stroke and fill of both corrections in each layout and color scheme."""
        include = (INCLUDES / EKF_WEIGHT_INCLUDE).read_text(encoding='utf-8')
        drawings = layout_drawings(EKF_WEIGHT_INCLUDE)
        self.assertCountEqual(drawings, LAYOUT_WIDTHS)
        for layout, drawing in drawings.items():
            for look, styles in layout_styles(include, 'estimate-line', layout).items():
                self.assertEqual(len(styles), 2, look)
                for style in styles:
                    self.assertTrue(stroke_shows(style), look)
            self.assertEqual(len(drawing.findall("path[@class='estimate-head']")), 2, layout)
            self.assertTrue(heads_are_painted(include, 'estimate-head', layout), layout)

    def test_both_row_labels_clear_the_guides_and_their_arrowhead(self) -> None:
        """Keep the variance and gain boxes between the guides and above the whole head."""
        for layout, drawing in layout_drawings(EKF_WEIGHT_INCLUDE).items():
            left, right = sorted(line.start.x for line in straight_lines(drawing, 'reference'))
            heads = sorted(drawing.findall("path[@class='estimate-head']"),
                           key=lambda path: path_start(path).y)
            self.assertEqual(len(heads), 2, layout)
            for head, name in zip(heads, ('Configured σ²', "Remo's s²")):
                vertices = HEAD.fullmatch(head.attrib['d'])
                assert vertices is not None, head.attrib['d']
                head_top = min(float(vertices[index]) for index in (2, 4, 6))
                baseline = one_text_position(drawing, name).y
                labels = [label_bounds(text) for text in drawn_texts(drawing)
                          if text.position.y == baseline]
                self.assertEqual(len(labels), 2, layout)
                for label in labels:
                    with self.subTest(layout=layout, label=label):
                        self.assertLess(left, label.x)
                        self.assertLess(label.right, right)
                        self.assertLess(label.bottom, head_top)

    def assert_row_labels(self, drawing: ElementTree.Element, configured_gain: str) -> None:
        """Pair the gain and variance labels by their height between successive marks."""
        upper, lower = sorted(drawn_line_arrows(drawing), key=lambda arrow: arrow.start.y)
        top = one_text_position(drawing, 'Prediction').y
        for arrow, name, gain in ((upper, 'Configured σ²', configured_gain),
                                  (lower, "Remo's s²", 'Kk ≈ 0.999')):
            label = one_text_position(drawing, name)
            self.assertLess(top, label.y)
            self.assertLess(label.y, arrow.start.y)
            self.assertEqual(label.y, one_text_position(drawing, gain).y)
            top = arrow.start.y

    def test_each_row_names_its_own_variance_and_gain_above_the_arrow(self) -> None:
        """Read the labels for the configured and measured variances in both layouts."""
        for layout, drawing in layout_drawings(EKF_WEIGHT_INCLUDE).items():
            with self.subTest(layout=layout):
                self.assert_row_labels(drawing, configured_gain='Kk ≈ 0.67')

    def test_doubling_the_firmware_variance_reduces_only_the_configured_weight(self) -> None:
        """Check the arrows and their printed gains with the previous correction fixed."""
        figures = load_script()
        measured = figures.remo_yaw_rate_at_rest()
        larger = 2 * figures.FIRMWARE_ANGULAR_VELOCITY_VARIANCE
        originals = layout_drawings(EKF_WEIGHT_INCLUDE)
        with patch.object(figures, 'FIRMWARE_ANGULAR_VELOCITY_VARIANCE', larger):
            for layout in figures.PLOT_LAYOUTS:
                drawing = svg_of(figures.ekf_weight_figure(layout, measured))
                first, second = drawn_line_arrows(originals[layout.css_class])
                configured, recorded = drawn_line_arrows(drawing)
                self.assertLess(configured.tip.x, first.tip.x)
                self.assert_correction_distance(drawing, configured, float(larger))
                self.assertEqual(recorded, second)
                self.assert_row_labels(drawing, configured_gain='Kk ≈ 0.50')

    def test_the_lower_arrow_uses_the_recorded_variance_even_when_the_spread_is_unchanged(
            self) -> None:
        """Distinguish the recorded variance from the square of the rounded spread."""
        figures = load_script()
        measured = figures.remo_yaw_rate_at_rest()
        quarter_of_setting = float(figures.FIRMWARE_ANGULAR_VELOCITY_VARIANCE) / 4
        changed = measured._replace(variance=quarter_of_setting)
        for layout in figures.PLOT_LAYOUTS:
            drawing = svg_of(figures.ekf_weight_figure(layout, changed))
            _, recorded = drawn_line_arrows(drawing)
            self.assert_correction_distance(drawing, recorded, changed.variance)


class TestStampsFigure(unittest.TestCase):
    """The tool page's figure of what a header stamp holds: example times from the constants.

    The reads start at the stamps of the tests page's figure of the intervals. One read starts
    late and makes the long interval, and one message arrives late and keeps its stamp.
    """

    def test_reads_are_due_every_period_and_one_starts_late(self) -> None:
        """Compare the read period with the sample rate, and the late read with the expected."""
        figures = load_script()
        self.assertEqual(figures.READ_PERIOD, 1000 / EXPECTED_SAMPLE_RATE_HZ)
        self.assertEqual(tuple(figures.late_read()), EXPECTED_LATE_READ)

    def test_page_gives_the_long_interval_as_one_and_a_half_read_periods(self) -> None:
        """Compare the two times in the tool page's sentence with the script's constants."""
        figures = load_script()
        sentence = LONG_INTERVAL_SENTENCE.search(TOOL_PAGE.read_text(encoding='utf-8'))
        self.assertIsNotNone(sentence)
        assert sentence is not None
        self.assertEqual(int(sentence.group(1)), figures.LONG_INTERVAL)
        self.assertEqual(int(sentence.group(2)), figures.READ_PERIOD)
        self.assertEqual(figures.LONG_INTERVAL, 1.5 * figures.READ_PERIOD)

    def test_page_traces_as_many_stamps_as_the_figure_draws(self) -> None:
        """Look for the number of stamps, as a word, in the tool page's sentence."""
        figures = load_script()
        count = figures.NUMBER_WORDS[len(figures.STAMPS_WITH_ONE_LONG_INTERVAL)]
        self.assertIn(f'In the figure, trace each of the {count} stamps from its sample down to '
                      'the bag', TOOL_PAGE.read_text(encoding='utf-8'))

    def test_each_message_arrives_after_its_read_and_before_the_next_message(self) -> None:
        """Check the arrivals' number, their rising order and each one's read before it."""
        figures = load_script()
        arrivals = figures.message_arrivals()
        self.assertEqual(len(arrivals), len(figures.STAMPS_WITH_ONE_LONG_INTERVAL))
        self.assertEqual(arrivals, sorted(set(arrivals)))
        for stamp, arrival in zip(figures.STAMPS_WITH_ONE_LONG_INTERVAL, arrivals):
            self.assertGreater(arrival, stamp + figures.READ_DURATION)

    def test_only_the_message_stamped_20_ms_takes_longer_than_the_others(self) -> None:
        """Compare each message's delay with the shortest one."""
        figures = load_script()
        delays = [arrival - stamp for stamp, arrival
                  in zip(figures.STAMPS_WITH_ONE_LONG_INTERVAL, figures.message_arrivals())]
        late = [stamp for stamp, delay in zip(figures.STAMPS_WITH_ONE_LONG_INTERVAL, delays)
                if delay > min(delays)]
        self.assertEqual(late, [EXPECTED_LATE_MESSAGE_STAMP])

    def test_each_layout_brackets_the_intervals_and_counts_only_the_long_one(self) -> None:
        """Read the interval labels, the long bracket's two ends and the text that counts it."""
        figures = load_script()
        for layout in figures.STAMPS_LAYOUTS:
            svg = svg_of(figures.stamps_figure(layout))
            labels = [label for label in texts_of(svg) if re.fullmatch(r'\d+ ms', label)]
            self.assertEqual(labels, EXPECTED_INTERVAL_LABELS, layout.name)
            long_brackets = [element.attrib['d'] for element in svg.iter('path')
                             if element.get('class') == 'long-interval']
            self.assertEqual(len(long_brackets), 1, layout.name)
            bracket = re.match(r'M([\d.]+),[\d.]+ H([\d.]+)', long_brackets[0])
            assert bracket is not None
            start, end = bracket.groups()
            self.assertAlmostEqual(float(start), layout.x(40), delta=SVG_COORDINATE_TOLERANCE)
            self.assertAlmostEqual(float(end), layout.x(75), delta=SVG_COORDINATE_TOLERANCE)
            self.assertEqual(texts_of(svg).count('longer than 30 ms: counted'), 1, layout.name)

    def test_each_layout_draws_each_stamp_and_its_read_at_its_time(self) -> None:
        """Compare each stamp's dot and each read's two edges with their times on the axis."""
        figures = load_script()
        for layout in figures.STAMPS_LAYOUTS:
            svg = svg_of(figures.stamps_figure(layout))
            reads_y = figures.STAMPS_ROWS[layout.css_class].reads
            dots = [x for x, y in circles_of(svg, 'stamp-dot') if y < reads_y]
            reads = [frame for frame in rectangles_of(svg, 'sensor-read')
                     if frame.top < reads_y < frame.bottom]
            stamps = figures.STAMPS_WITH_ONE_LONG_INTERVAL
            self.assertEqual(len(dots), len(stamps), layout.name)
            self.assertEqual(len(reads), len(stamps), layout.name)
            for stamp, dot_x, read in zip(stamps, dots, reads):
                self.assertAlmostEqual(dot_x, layout.x(stamp), delta=SVG_COORDINATE_TOLERANCE)
                self.assertAlmostEqual(read.left, layout.x(stamp),
                                       delta=SVG_COORDINATE_TOLERANCE)
                self.assertAlmostEqual(read.right, layout.x(stamp + figures.READ_DURATION),
                                       delta=SVG_COORDINATE_TOLERANCE)

    def test_each_layout_marks_where_the_late_read_was_due_and_when_it_started(self) -> None:
        """Compare the mark's place with the due time, and read the text beside it."""
        figures = load_script()
        due, started = EXPECTED_LATE_READ
        for layout in figures.STAMPS_LAYOUTS:
            svg = svg_of(figures.stamps_figure(layout))
            marks = circles_of(svg, 'due-mark')
            self.assertEqual(len(marks), 1, layout.name)
            self.assertAlmostEqual(marks[0].x, layout.x(due), delta=SVG_COORDINATE_TOLERANCE)
            self.assertTrue(has_wrapped_text(texts_of(svg),
                                             f'due at {due}, taken late at {started}'),
                            layout.name)

    def test_each_layout_stores_each_message_at_its_arrival_with_its_stamp(self) -> None:
        """Compare each bag box's middle with its arrival, and read the stamp under it."""
        figures = load_script()
        stamps = figures.STAMPS_WITH_ONE_LONG_INTERVAL
        for layout in figures.STAMPS_LAYOUTS:
            svg = svg_of(figures.stamps_figure(layout))
            bag_y = figures.STAMPS_ROWS[layout.css_class].bag
            boxes = [frame for frame in rectangles_of(svg, 'bag-box')
                     if frame.top < bag_y < frame.bottom]
            self.assertEqual(len(boxes), len(stamps), layout.name)
            for box, arrival in zip(boxes, figures.message_arrivals()):
                self.assertAlmostEqual((box.left + box.right) / 2, layout.x(arrival),
                                       delta=SVG_COORDINATE_TOLERANCE)
            # Each box's label is the nearest text under it that stands within its width
            labels = [min(((float(element.attrib['y']), ''.join(element.itertext()))
                           for element in svg.iter('text')
                           if box.left <= float(element.attrib['x']) <= box.right
                           and float(element.attrib['y']) > box.bottom))[1]
                      for box in boxes]
            self.assertEqual(labels, ['stamp 0'] + [str(stamp) for stamp in stamps[1:]],
                             layout.name)

    def test_late_messages_line_is_dashed_and_the_others_solid_in_both_schemes(self) -> None:
        """Check the stroke that each message's line shows with, in its layout and both schemes.

        The late message's line differs from the others only by its dashes.
        """
        figures = load_script()
        html = (ROOT / 'includes' / 'imu-noise-stamps.html').read_text(encoding='utf-8')
        late = elements_with_class(html, 'path', 'late-message-line')
        others = elements_with_class(html, 'path', 'message-line')
        layouts = len(figures.STAMPS_LAYOUTS)
        self.assertEqual((len(late), len(others)),
                         (layouts, layouts * len(figures.STAMPS_WITH_ONE_LONG_INTERVAL)))
        undashed: Dict[Look, Set[Tuple[Tuple[str, str], ...]]] = defaultdict(set)
        for element in late + others:
            styles = drawn_styles(html, element)
            self.assertEqual({look.dark for look in styles}, {False, True})
            for look, style in styles.items():
                self.assertTrue(stroke_shows(style), look)
                self.assertEqual(style['fill'], 'none', look)
                if element in late:
                    self.assertEqual(len(dash_pattern(style)), 2, look)
                    dash, gap = dash_pattern(style)
                    self.assertGreater(dash, 0, look)
                    self.assertGreater(gap, 0, look)
                else:
                    self.assertEqual(dash_pattern(style), (), look)
                undashed[look].add(tuple(sorted((name, value) for name, value in style.items()
                                                if name != 'stroke-dasharray')))
        for look, found in undashed.items():
            self.assertEqual(len(found), 1, look)

    def test_each_layout_dashes_only_the_late_messages_arrow(self) -> None:
        """Count the solid and the dashed arrows, and compare the dashed one's tip."""
        figures = load_script()
        late_arrival = figures.message_arrivals()[figures.LATE_MESSAGE_INDEX]
        for layout in figures.STAMPS_LAYOUTS:
            svg = svg_of(figures.stamps_figure(layout))
            self.assertEqual(len(straight_lines(svg, 'message-line')),
                             len(figures.STAMPS_WITH_ONE_LONG_INTERVAL), layout.name)
            heads = [element.attrib['d'] for element in svg.iter('path')
                     if element.get('class') == 'late-message-head']
            self.assertEqual(len(straight_lines(svg, 'late-message-line')), 1, layout.name)
            self.assertEqual(len(heads), 1, layout.name)
            tip = HEAD_TIP.match(heads[0])
            assert tip is not None
            self.assertAlmostEqual(float(tip.group(1)), layout.x(late_arrival),
                                   delta=SVG_COORDINATE_TOLERANCE)

    def test_each_layout_writes_arrives_late_left_of_the_dashed_arrow(self) -> None:
        """Compare each word's start with the dashed arrow's x at the word's height."""
        figures = load_script()
        for layout in figures.STAMPS_LAYOUTS:
            svg = svg_of(figures.stamps_figure(layout))
            (start, end), = straight_lines(svg, 'late-message-line')
            for label in ('arrives', 'late'):
                x, y = one_text_position(svg, label)
                arrow_x = start.x + (y - start.y) / (end.y - start.y) * (end.x - start.x)
                self.assertLess(x, arrow_x, f'{layout.name}: {label}')

    def test_each_layout_writes_the_header_the_row_names_the_note_and_the_legend(self) -> None:
        """Check each text in both layouts, on as many lines as the layout wraps it to."""
        figures = load_script()
        for layout in figures.STAMPS_LAYOUTS:
            texts = texts_of(svg_of(figures.stamps_figure(layout)))
            for expected in [EXPECTED_STAMPS_HEADER, EXPECTED_STAMPS_NOTE] + EXPECTED_ROW_NAMES:
                self.assertTrue(has_wrapped_text(texts, expected), f'{layout.name}: {expected}')
            for entry in EXPECTED_STAMPS_LEGEND:
                self.assertEqual(texts.count(entry), 1, f'{layout.name}: {entry}')

    def test_stamps_title_and_caption_give_the_late_read_and_the_late_message(self) -> None:
        """Read both texts' sentences on the late read and message, and the whole caption."""
        figures = load_script()
        due, started = EXPECTED_LATE_READ
        for text in (figures.stamps_title(), figures.stamps_caption()):
            self.assertIn(f'The read due at {due} ms starts at {started} ms', text)
            self.assertIn(f'stamped {EXPECTED_LATE_MESSAGE_STAMP} ms arrives late', text)
        self.assertIn('0, 20, 40, 75 and 95 ms', figures.stamps_title())
        self.assertEqual(
            figures.stamps_caption(),
            'Example times, not a measurement. The read due at 60 ms starts at 75 ms. The '
            'report counts the 35 ms between the stamps 40 ms and 75 ms, because that is longer '
            'than 30 ms. The message stamped 20 ms arrives late but keeps its stamp, so the '
            'intervals between the stamps stay the same.')

    def test_tool_page_shows_the_stamps_figure_once(self) -> None:
        """Count the include's line on the tool page."""
        page = TOOL_PAGE.read_text(encoding='utf-8')
        self.assertEqual(page.count('--8<-- "includes/imu-noise-stamps.html"'), 1)


def signed_number(text: str) -> float:
    """Return the value of a number as a page writes it, with a minus sign or a plus sign."""
    return float(text.strip().replace('−', '-'))


def head_tips(svg: ElementTree.Element, css_class: str) -> List[SvgPoint]:
    """Return the tip of each arrowhead of a class."""
    tips = []
    for element in svg.iter('path'):
        if element.get('class') == css_class:
            tip = HEAD.fullmatch(element.attrib['d'])
            assert tip is not None, element.attrib['d']
            tips.append(SvgPoint(float(tip.group(1)), float(tip.group(2))))
    return tips


class TestTiltFigure(unittest.TestCase):
    """The tool page's figure of a sensor at rest, level and tilted, from the script's constants.

    The force at rest points straight up in both views. Tilted, its parts along z and y form a
    right angle and end at the force's tip.
    """

    def test_tilted_force_has_the_pages_parts_and_keeps_its_length(self) -> None:
        """Compare the two parts, rounded, with the page's values, and their joint length."""
        figures = load_script()
        parts = figures.parts_of_the_force(figures.TILT)
        self.assertEqual(f'{parts.along_y:.3f}', '0.855')
        self.assertEqual(f'{parts.along_z:.3f}', '9.773')
        self.assertAlmostEqual(figures.force_length(parts), figures.FORCE_AT_REST)

    def test_page_gives_the_tilts_numbers_as_the_script_computes_them(self) -> None:
        """Compare the nine numbers of the tool page's sentences with the script's values."""
        figures = load_script()
        sentences = TILT_SENTENCES.search(TOOL_PAGE.read_text(encoding='utf-8'))
        self.assertIsNotNone(sentences)
        assert sentences is not None
        force, tilt, cos_force, cos_tilt, along_z, sin_force, sin_tilt, along_y, length = (
            float(value) for value in sentences.groups())
        parts = figures.parts_of_the_force(figures.TILT)
        self.assertEqual([force, cos_force, sin_force], [figures.FORCE_AT_REST] * 3)
        self.assertEqual([tilt, cos_tilt, sin_tilt], [figures.TILT] * 3)
        self.assertEqual(along_z, round(parts.along_z, 3))
        self.assertEqual(along_y, round(parts.along_y, 3))
        self.assertEqual(length, round(figures.force_length(parts), 3))

    def test_page_gives_remos_x_mean_and_the_tilt_that_alone_would_explain_it(self) -> None:
        """Check the x mean of the BNO055 page's table and the tilt from the force at rest.

        Tilt alone puts the share mean / force of the force on x: the sine of the angle by which
        x points below the horizontal, about 1.35°.
        """
        figures = load_script()
        row = MEASURED_MEANS_ROW.search(DRIVER_PAGE.read_text(encoding='utf-8'))
        sentences = REMO_X_SENTENCES.search(TOOL_PAGE.read_text(encoding='utf-8'))
        self.assertIsNotNone(row)
        self.assertIsNotNone(sentences)
        assert row is not None and sentences is not None
        measured_x = signed_number(row.group(2).split(',')[0])
        tilt = math.degrees(math.asin(-measured_x / figures.FORCE_AT_REST))
        self.assertEqual(f'{tilt:.2f}', '1.35')
        self.assertEqual(signed_number(sentences.group(1)), round(measured_x, 3))
        self.assertEqual(float(sentences.group(2)), round(tilt, 1))
        self.assertEqual(signed_number(sentences.group(3)), round(measured_x, 3))

    def test_each_view_draws_the_force_straight_up_to_scale(self) -> None:
        """Compare the arrow's x at both ends with the origin's, and its length with the scale."""
        figures = load_script()
        force_pixels = figures.FORCE_AT_REST * figures.TILT_PIXELS_PER_FORCE
        for layout in figures.TILT_LAYOUTS:
            svg = svg_of(figures.tilt_figure(layout))
            bands = drawn_curves(svg, 'force-parts')
            tips = head_tips(svg, 'gravity-head')
            self.assertEqual(len(tips), len(figures.TILT_VIEWS), layout.name)
            for line, tip, band in zip(drawn_curves(svg, 'gravity-line'), tips, bands):
                start, end = line
                origin = band[0]
                self.assertEqual([start.x, end.x, tip.x], [origin.x] * 3, layout.name)
                self.assertAlmostEqual(origin.y - tip.y, force_pixels,
                                       delta=SVG_COORDINATE_TOLERANCE)

    def test_tilted_views_parts_meet_at_a_right_angle_at_the_forces_tip(self) -> None:
        """Measure the two parts' lengths and the angle between them on the drawing."""
        figures = load_script()
        parts = figures.parts_of_the_force(figures.TILT)
        scale = figures.TILT_PIXELS_PER_FORCE
        for layout in figures.TILT_LAYOUTS:
            svg = svg_of(figures.tilt_figure(layout))
            level_band, tilted_band = drawn_curves(svg, 'force-parts')
            origin, corner, end = tilted_band
            # Each part of the force as its step on the drawing, to the right and down
            along_z = SvgPoint(corner.x - origin.x, corner.y - origin.y)
            along_y = SvgPoint(end.x - corner.x, end.y - corner.y)
            self.assertAlmostEqual(math.hypot(*along_z), parts.along_z * scale, delta=0.2)
            self.assertAlmostEqual(math.hypot(*along_y), parts.along_y * scale, delta=0.2)
            cosine = ((along_z.x * along_y.x + along_z.y * along_y.y)
                      / (math.hypot(*along_z) * math.hypot(*along_y)))
            self.assertAlmostEqual(cosine, 0, delta=0.02, msg=layout.name)
            self.assertEqual(end, head_tips(svg, 'gravity-head')[1], layout.name)
            self.assertEqual(level_band[1], level_band[2], layout.name)

    def test_tilted_view_lifts_the_y_axis_by_the_tilt(self) -> None:
        """Measure the rise of each view's y axis on the drawing."""
        figures = load_script()
        for layout in figures.TILT_LAYOUTS:
            svg = svg_of(figures.tilt_figure(layout))
            axes = drawn_curves(svg, 'frame-axis-line')
            self.assertEqual(len(axes), 2 * len(figures.TILT_VIEWS), layout.name)
            for view, y_axis in zip(figures.TILT_VIEWS, axes[0::2]):
                (start_x, start_y), (end_x, end_y) = y_axis
                rise = math.degrees(math.atan2(start_y - end_y, end_x - start_x))
                self.assertAlmostEqual(rise, view.tilt, delta=0.1, msg=layout.name)

    def test_each_layout_writes_the_views_titles_means_lengths_and_parts(self) -> None:
        """Count the expected texts, and read the parts' lines in their order."""
        figures = load_script()
        for layout in figures.TILT_LAYOUTS:
            texts = texts_of(svg_of(figures.tilt_figure(layout)))
            for title, means in zip(EXPECTED_TILT_TITLES, EXPECTED_TILT_MEANS):
                self.assertEqual(texts.count(title), 1, f'{layout.name}: {title}')
                self.assertEqual(texts.count(means), 1, f'{layout.name}: {means}')
            self.assertEqual(texts.count(EXPECTED_TILT_LENGTH), 2, layout.name)
            self.assertEqual(texts.count('along y: nothing'), 1, layout.name)
            level_part, tilted_part = texts.index('all of it'), texts.index('then along y:')
            self.assertEqual(texts[level_part - 1:level_part + 1], EXPECTED_LEVEL_PARTS)
            self.assertEqual(texts[tilted_part - 2:tilted_part + 2], EXPECTED_TILTED_PARTS)
            self.assertTrue(has_wrapped_text(texts, EXPECTED_TILT_HEADER), layout.name)

    def test_narrow_layout_stacks_the_views_and_the_wide_one_puts_them_side_by_side(
            self) -> None:
        """Compare the places of the two views' titles in each layout."""
        figures = load_script()
        for layout in figures.TILT_LAYOUTS:
            svg = svg_of(figures.tilt_figure(layout))
            (level_x, level_y), (tilted_x, tilted_y) = (one_text_position(svg, title)
                                                        for title in EXPECTED_TILT_TITLES)
            if layout.side_by_side:
                self.assertEqual(level_y, tilted_y)
                self.assertEqual(tilted_x - level_x, figures.TILT_PANEL_WIDTH)
            else:
                self.assertEqual(level_x, tilted_x)
                self.assertEqual(tilted_y - level_y, figures.TILT_PANEL_HEIGHT)

    def test_tilt_title_and_caption_give_the_parts_and_the_length(self) -> None:
        """Read the title's two phrases with the numbers, and the whole caption."""
        figures = load_script()
        self.assertIn('Tilted, 9.773 m/s² of the force is along z and 0.855 m/s² along y',
                      figures.tilt_title())
        self.assertIn('level and tilted by 5° about its x axis', figures.tilt_title())
        self.assertEqual(
            figures.tilt_caption(),
            'When the sensor tilts, the parts along z and y meet at a right angle. Added '
            'together, they give the upward arrow of the specific force again, with its length '
            'of 9.810 m/s². The x axis reads 0 in both views.')

    def test_tool_page_shows_the_tilt_figure_once(self) -> None:
        """Count the include's line on the tool page."""
        page = TOOL_PAGE.read_text(encoding='utf-8')
        self.assertEqual(page.count('--8<-- "includes/imu-noise-tilt.html"'), 1)


if __name__ == '__main__':
    unittest.main()

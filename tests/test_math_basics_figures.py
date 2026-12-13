"""Tests for scripts/figures/math_basics_figures.py.

The script writes the bell of the Probability page, ten figures of the Noise and Covariance
page and three figures of the Quaternions page, each as one include.

Run from the repository root: python -m unittest discover -s tests
"""

from collections import Counter
from collections import defaultdict
import importlib.util
import math
from pathlib import Path
import re
import statistics
import sys
from types import ModuleType
from typing import Any
from typing import Dict
from typing import Iterator
from typing import List
from typing import NamedTuple
from typing import Sequence
from typing import Tuple
import unittest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tests'))
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))

from board_drawings import convex_hull  # noqa: E402
from board_drawings import cross  # noqa: E402
from board_drawings import dot  # noqa: E402
from board_drawings import Point  # noqa: E402
from board_drawings import Vector3  # noqa: E402
from board_drawings import View  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
from figure_styles import dash_pattern  # noqa: E402
from figure_styles import drawn_styles  # noqa: E402
from figure_styles import elements_with_class  # noqa: E402
from figure_styles import length  # noqa: E402
from figure_styles import Look  # noqa: E402
from figure_styles import LOOKS  # noqa: E402
from figure_styles import PAGE_BACKGROUND  # noqa: E402
from figure_styles import stroke_shows  # noqa: E402
from math_basics_figures import Quaternion  # noqa: E402

FIGURES = ROOT / 'scripts' / 'figures'
SCRIPT = FIGURES / 'math_basics_figures.py'
PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'noise-and-covariance.md'
PROBABILITY_PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'probability.md'
QUATERNIONS_PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'quaternions.md'
# The script's include on the Probability page, its includes on the Noise and Covariance page,
# its five includes on the Quaternions page, and all of them in the order of their names
PROBABILITY_INCLUDE_NAME = 'math-normal-distribution.html'
SIMULATED_NOISE_INCLUDE_NAME = 'imu-noise-normal.html'
NOISE_INCLUDE_NAMES = [SIMULATED_NOISE_INCLUDE_NAME, 'math-correlation-range.html',
                       'math-covariance-axes.html', 'math-covariance-distance.html',
                       'math-covariance-path.html', 'math-covariance-scatter.html',
                       'math-covariance-shapes.html', 'math-covariance-shares.html',
                       'math-covariance-signs.html', 'math-covariance-spread.html']
QUATERNION_INCLUDE_NAME = 'math-quaternion-circle.html'
ROTATION_INCLUDE_NAME = 'math-rotation-axis-angle.html'
GIMBAL_INCLUDE_NAME = 'quaternions-gimbal-lock.html'
FIXED_AXES_INCLUDE_NAME = 'quaternions-fixed-axes.html'
NOSE_HEADING_INCLUDE_NAME = 'quaternions-nose-heading.html'
# The include of scripts/figures/imu_sim_robot_figures.py on that page: Remo's mounting
MOUNTING_INCLUDE_NAME = 'quaternions-remo-mounting.html'
# The picture of the right hand on that page. No figure script writes this include:
# tests/test_right_hand_image.py checks it and its image
RIGHT_HAND_INCLUDE_NAME = 'quaternions-right-hand.html'
INCLUDE_NAMES = sorted(NOISE_INCLUDE_NAMES + [PROBABILITY_INCLUDE_NAME, QUATERNION_INCLUDE_NAME,
                                              ROTATION_INCLUDE_NAME, GIMBAL_INCLUDE_NAME,
                                              FIXED_AXES_INCLUDE_NAME, NOSE_HEADING_INCLUDE_NAME])
# The includes of the Noise and Covariance page from its top. Those that this script doesn't
# write come from scripts/figures/imu_noise_figures.py: the readings during a turn, the
# readings at rest against time, the three readings, their squares and the bandwidth estimate in
# "The noise of one value", the bells during a turn and the histogram in "The noise as a normal
# distribution", and the correction and next reading in "What the EKF does with a variance"
NOISE_PAGE_INCLUDES = [
    'imu-noise-turn.html', 'imu-noise-trace.html', 'imu-noise-three-readings.html',
    'imu-noise-squares.html', 'imu-noise-bandwidth.html', SIMULATED_NOISE_INCLUDE_NAME,
    'imu-noise-bells.html',
    'imu-noise-histogram.html', 'math-covariance-signs.html', 'math-covariance-spread.html',
    'math-correlation-range.html', 'math-covariance-scatter.html', 'math-covariance-shapes.html',
    'math-covariance-path.html', 'math-covariance-distance.html', 'math-covariance-shares.html',
    'math-covariance-axes.html', 'imu-noise-ekf-correction.html', 'imu-noise-next-reading.html']
OTHER_SCRIPTS_INCLUDES = [name for name in NOISE_PAGE_INCLUDES if name not in NOISE_INCLUDE_NAMES]
OTHER_SCRIPTS_COMMENT = '<!-- Written by scripts/figures/imu_noise_figures.py -->\n'
# A row of the page's table of the shares inside: the distance d in standard deviations, then the
# shares for one, two and three values, such as "| $d$ ≤ 1 | 68.3 % | 39.3 % | 19.9 % |"
SHARES_ROW = re.compile(r'\| \$d\$ ≤ (\d) \| ([\d.]+ %) \| ([\d.]+ %) \| ([\d.]+ %) \|')
# The drawings' numbers have one decimal, so a point that the script computed lies up to 0.05 px
# away in the drawing
ROUNDING = 0.05  # px
# The rightmost of an ellipse's points in 360 directions, one degree apart, lies this close to
# the ellipse's rightmost point
ELLIPSE_SAMPLING_TOLERANCE = 0.001  # cm
# The widths at which the page shows a drawing, measured in a browser on the built page: a narrow
# drawing on a phone 390 px wide, and the scatter figure's wide layout in the text column of a
# window 1440 px wide
PHONE_DRAWING_WIDTH = 358  # px
TEXT_COLUMN_DRAWING_WIDTH = 688  # px
# The sample covariance of the cloud without a covariance in the page's text, such as "about
# −0.009 cm²". The page calls that cloud the round one
ROUND_CLOUD_SENTENCE = (r'The round cloud above comes from a distribution with the covariance 0, '
                        r'and its 200 pairs have a sample covariance of about (\S+) cm²')
# An axis of the quaternion figure has its name this close to the tip of its arrowhead
AXIS_NAME_REACH = 20  # px
# The example axis of the rotation figure is tilted from each coordinate axis by more than this,
# and the angle's arc bends by more than this, so that a reader sees both
VISIBLE_TILT = 17  # degrees
VISIBLE_BEND = 2  # px
# Each coordinate axis ends this far outside the shaded plane, in px
VISIBLE_OVERHANG = 4
# A boundary point of the shaded plane this close to a coordinate axis' line belongs to it
CLOSE_TO_THE_AXIS = 8  # px
# An arrowhead points along a line when the cosine of the angle between them is at least this
ALONG = 0.99
# The angle's name stands this close to the arc's middle, in px
ANGLE_NAME_REACH = 25
# The name of an axis of the quaternion figure as the drawing writes it: its place, then q with
# the axis's letter as its subscript
AXIS_NAME = (r'<text x="([\d.]+)" y="([\d.]+)" text-anchor="\w+"><tspan class="variable">q</tspan>'
             r'<tspan class="subscript index" dy="2.5">(\w)</tspan></text>')
# The criteria of the scatter figure's seeds: the sample covariance of a cloud's pairs lies this
# close to the covariance of their distribution, and with the covariance 0, each quadrant holds
# a quarter of the pairs, up to this many more or fewer
COVARIANCE_TOLERANCE = 0.1  # cm²
QUADRANT_TOLERANCE = 5  # pairs
# The tolerance of the sample variances and covariance of 20 000 pairs, about 2.5 times the
# standard error of the sample variance 4 of that test's matrix
MANY_PAIRS_TOLERANCE = 0.1
# The figure of the correlation's range as a reader sees it: the number of pairs in each cloud
# and the clouds' sample correlations from the first cloud to the last
CLOUD_PAIR_COUNT = 200
# The two bells as a reader sees them: the shares of the brackets of the general bell, the
# labels under its axis, and for the bell of the simulated IMU's noise the two lines under its
# axis and its brackets' labels
EXPECTED_NORMAL_SHARES = ['68.3 %', '95.4 %', '99.7 %']
EXPECTED_GENERAL_TICKS = ['μ − 3σ', 'μ − 2σ', 'μ − σ', 'μ', 'μ + σ', 'μ + 2σ', 'μ + 3σ']
EXPECTED_SIGMA_TICKS = ['−3σ', '−2σ', '−σ', '0', 'σ', '2σ', '3σ']
EXPECTED_NOISE_TICKS = ['−0.015', '−0.010', '−0.005', '0', '0.005', '0.010', '0.015']
EXPECTED_NOISE_INTERVALS = ['±0.005', '±0.010', '±0.015']
# The figures of the covariance ellipse as a reader sees them: the matrices of the four shapes
# as variance of x, covariance and variance of y in cm², the line of the arrows' lengths under
# each matrix, how many of the 200 dots lie within the distances 1, 2 and 3, how many dots of
# Stretched have an error of at least 2.83 cm along x and along y, and the list of the shares
EXPECTED_SHAPE_MATRICES = [(5, 0, 5), (8, 0, 2), (5, 3, 5), (5, 5, 5)]
EXPECTED_ARROW_LENGTHS = {'Round': 'arrows: 2.24, 2.24 cm', 'Stretched': 'arrows: 2.83, 1.41 cm',
                          'Turned': 'arrows: 2.83, 1.41 cm', 'Flat': 'arrow: 3.16 cm'}
EXPECTED_COUNTS_WITHIN = [73, 176, 197]
EXPECTED_STRETCHED_TAILS = [64, 9]
EXPECTED_SHARE_LABELS = ['d ≤ 1: 39.3 %', 'd ≤ 2: 86.5 %', 'd ≤ 3: 98.9 %']
EXPECTED_CORRELATION_TEXTS = ['+1', '+0.8', '+0.4', '0', '−0.4', '−0.8', '−1']
# The gimbal figure as a reader sees it: the titles of its two panels, the two lines under each
# panel, the names of the two rings and the three lines of the name of the lost direction
EXPECTED_GIMBAL_TITLES = ['pitch θ = 0°', 'pitch θ = +90°']
EXPECTED_GIMBAL_NOTES = ['three pivot lines:', 'each angle turns the body another way',
                         'two pivot lines on the vertical:',
                         'roll and yaw turn the body about the same line']
EXPECTED_RING_NAMES = ['outer ring: turns with the yaw', 'middle ring: tips with the pitch']
EXPECTED_LOST_NAME = ['lost: no angle', 'turns the body', 'about this line']
# The name of the lost direction starts this close to the upper end of its line, in px
LOST_NAME_REACH = 12
# The frame's three axes, and the small increase of an angle in degrees by which the tests find
# the axis that the angle turns a body about
UNIT_AXES = (Vector3(1.0, 0.0, 0.0), Vector3(0.0, 1.0, 0.0), Vector3(0.0, 0.0, 1.0))
SMALL_ANGLE = 1e-4


def load_script() -> ModuleType:
    """Return the script as a module, without running its main part.

    The script imports other figure scripts from its own folder, which Python finds for a script
    that it runs, and which this function adds for the import.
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


class SharesRow(NamedTuple):
    """A row of the page's table of the shares inside, each share as the page writes it."""

    standard_deviations: int
    one_value: str
    two_values: str
    three_values: str


def page_include_names(page: Path = PAGE) -> List[str]:
    """Return the file names of the includes that a page shows, from the top.

    An include inside a box of the page stands indented.
    """
    return re.findall(r'^ *--8<-- "includes/([^"]+\.html)"$', page.read_text(encoding='utf-8'),
                      re.MULTILINE)


def page_shares() -> List[SharesRow]:
    """Return the rows of the page's table of the shares inside, from the top."""
    rows = []
    for line in PAGE.read_text(encoding='utf-8').splitlines():
        row = SHARES_ROW.match(line)
        if row:
            rows.append(SharesRow(int(row[1]), row[2], row[3], row[4]))
    return rows


def share_within_for_three_values(standard_deviations: float) -> float:
    """Return the share of jointly normal triples inside the ellipsoid of this many σ.

    The chi-squared distribution with three degrees of freedom, at the squared distance.
    """
    return (math.erf(standard_deviations / math.sqrt(2))
            - math.sqrt(2 / math.pi) * standard_deviations
            * math.exp(-standard_deviations ** 2 / 2))


def in_centimeters(figures: ModuleType, plot: Any, x: float, y: float) -> Any:
    """Return the deviations of a point of a plot's drawing, in cm."""
    return figures.Deviation((x - plot.origin.x) / plot.pixels_per_cm,
                             (plot.origin.y - y) / plot.pixels_per_cm)


def remo_imu_yaw(figures: ModuleType) -> float:
    """Return the yaw of Remo's IMU in degrees, from the script's source in rad."""
    return math.degrees(figures.IMU_YAW)


def first_match(pattern: str, text: str) -> 're.Match[str]':
    """Return the first match of pattern in text, and fail when there is none."""
    match = re.search(pattern, text)
    if match is None:
        raise AssertionError(f'{pattern} is not in {text[:80]}')
    return match


def quaternion_numbers(plot: Any, x: float, y: float) -> Tuple[float, float]:
    """Return the numbers w and z of a point of the quaternion figure's drawing."""
    return ((x - plot.center.x) / plot.pixels_per_unit,
            (plot.center.y - y) / plot.pixels_per_unit)


def drawn_point(svg: str, css_class: str) -> Tuple[float, float]:
    """Return the center of the one circle of a class in a drawing."""
    circles = re.findall(rf'<circle class="{css_class}" cx="([\d.]+)" cy="([\d.]+)"', svg)
    if len(circles) != 1:
        raise AssertionError(f'{len(circles)} circles of the class {css_class}')
    return float(circles[0][0]), float(circles[0][1])


def turned_by_quaternion(quaternion: Quaternion, vector: Vector3) -> Vector3:
    """Return a vector turned by a unit quaternion, with the rows of its rotation matrix."""
    x, y, z, w = quaternion
    rows = (Vector3(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            Vector3(2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            Vector3(2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
    return Vector3(*(dot(row, vector) for row in rows))


def points_of_each_path(svg: str, css_class: str) -> List[List[Point]]:
    """Return the points of each path of a class that has only straight lines."""
    return [[Point(float(x), float(y)) for x, y in re.findall(r'(-?[\d.]+),(-?[\d.]+)', path)]
            for path in re.findall(rf'<path class="{css_class}" d="([^"]+)"', svg)]


def path_points(svg: str, css_class: str) -> List[Point]:
    """Return the points of the one path of a class that has only straight lines."""
    paths = points_of_each_path(svg, css_class)
    if len(paths) != 1:
        raise AssertionError(f'{len(paths)} paths of the class {css_class}')
    return paths[0]


def name_position(svg: str, css_class: str, name: str) -> Point:
    """Return where the one text with a name of a class stands on a drawing."""
    positions = re.findall(r'<text[^>]* x="([\d.]+)" y="([\d.]+)"[^>]*>'
                           rf'<tspan class="{css_class}">{name}</tspan></text>', svg)
    if len(positions) != 1:
        raise AssertionError(f'{len(positions)} texts with the name {name}')
    return Point(float(positions[0][0]), float(positions[0][1]))


def drawn_coordinate_axes(svg: str, view: View) -> Dict[str, Point]:
    """Return the tip of the one drawn shaft along each positive axis, by the axis' name.

    The directions come from this module, so they don't depend on what the script calls x.
    """
    tips = {}
    for name, axis in (('x', Vector3(1, 0, 0)), ('y', Vector3(0, 1, 0)), ('z', Vector3(0, 0, 1))):
        direction = view.on_drawing(axis, 1)
        along = [tip for start, tip in points_of_each_path(svg, 'axis')
                 if start == view.origin
                 and cosine(Point(tip.x - start.x, tip.y - start.y), direction) > ALONG]
        if len(along) != 1:
            raise AssertionError(f'{len(along)} drawn shafts along {name}')
        tips[name] = along[0]
    return tips


def cosine(first: Point, second: Point) -> float:
    """Return the cosine of the angle between two offsets on a drawing."""
    return ((first.x * second.x + first.y * second.y)
            / (math.hypot(*first) * math.hypot(*second)))


def head_direction_cosine(svg: str, head_class: str, start: Point, end: Point) -> float:
    """Return the cosine between a line and the one arrowhead with its tip at the line's end."""
    at_the_end = [head for head in points_of_each_path(svg, head_class)
                  if distance_between(head[0], end) < 2 * ROUNDING]
    if len(at_the_end) != 1:
        raise AssertionError(f'{len(at_the_end)} heads of the class {head_class} at {end}')
    tip, left, right = at_the_end[0]
    base = Point((left.x + right.x) / 2, (left.y + right.y) / 2)
    return cosine(Point(end.x - start.x, end.y - start.y), Point(tip.x - base.x, tip.y - base.y))


def on_the_same_side(point: Point, other: Point, center: Point) -> bool:
    """Return whether two points lie in directions from a center less than 90 degrees apart."""
    return ((point.x - center.x) * (other.x - center.x)
            + (point.y - center.y) * (other.y - center.y)) > 0


def signed_distance(point: Point, start: Point, end: Point) -> float:
    """Return a point's distance from the line from start to end, with the side as its sign."""
    along = Point(end.x - start.x, end.y - start.y)
    offset = Point(point.x - start.x, point.y - start.y)
    return (along.x * offset.y - along.y * offset.x) / math.hypot(*along)


def distance_between(first: Point, second: Point) -> float:
    """Return the distance between two points of a drawing."""
    return math.hypot(first.x - second.x, first.y - second.y)


def scatter_layout(figures: ModuleType, css_class: str) -> Any:
    """Return the scatter figure's layout with this CSS class."""
    return next(layout for layout in figures.SCATTER_LAYOUTS if layout.css_class == css_class)


def edge_points(box: Any) -> Iterator[Tuple[float, float]]:
    """Yield points along the four edges of a box, 40 on each."""
    for step in range(41):
        share = step / 40
        yield box.x + share * box.width, box.y
        yield box.x + share * box.width, box.y + box.height
        yield box.x, box.y + share * box.height
        yield box.x + box.width, box.y + share * box.height


class TestIncludes(unittest.TestCase):
    """The script writes the repository's includes, whatever the locale's encoding is.

    The includes have characters outside ASCII, such as the minus sign and the Greek sigma.
    """

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        written = run_with_an_ascii_locale(SCRIPT.name)
        self.assertEqual(sorted(written), INCLUDE_NAMES)
        for include_name in INCLUDE_NAMES:
            committed = (ROOT / 'includes' / include_name).read_bytes()
            self.assertEqual(written[include_name], committed,
                             f'{include_name} is not what {SCRIPT.name} writes')

    def test_each_include_starts_with_the_comment_that_names_the_script(self) -> None:
        for include_name in INCLUDE_NAMES:
            text = (ROOT / 'includes' / include_name).read_text(encoding='utf-8')
            self.assertTrue(text.startswith(
                '<!-- Written by scripts/figures/math_basics_figures.py -->\n'), include_name)

    def test_page_shows_each_of_the_scripts_includes_once(self) -> None:
        shown = page_include_names()
        for include_name in NOISE_INCLUDE_NAMES:
            self.assertEqual(shown.count(include_name), 1, include_name)

    def test_probability_page_shows_the_general_bell_and_the_noise_page_the_simulated_imus(
            self) -> None:
        """Read which of the two bell includes each of the two pages shows."""
        self.assertEqual(page_include_names(PROBABILITY_PAGE), [PROBABILITY_INCLUDE_NAME])
        self.assertNotIn(PROBABILITY_INCLUDE_NAME, page_include_names())
        self.assertIn(SIMULATED_NOISE_INCLUDE_NAME, page_include_names())

    def test_quaternions_page_shows_its_seven_figures_in_order(self) -> None:
        """Check the axis and angle, the right hand, the three turns, the circle, ...

        ... the view from above, the gimbal lock and Remo's mounting.
        """
        self.assertEqual(page_include_names(QUATERNIONS_PAGE),
                         [ROTATION_INCLUDE_NAME, RIGHT_HAND_INCLUDE_NAME,
                          FIXED_AXES_INCLUDE_NAME, QUATERNION_INCLUDE_NAME,
                          NOSE_HEADING_INCLUDE_NAME, GIMBAL_INCLUDE_NAME,
                          MOUNTING_INCLUDE_NAME])

    def test_quaternions_pages_includes_have_no_id_in_common(self) -> None:
        """Compare the ids of the page's includes.

        A figure script writes each of them but the right hand's, which shows an image file
        and so brings the ids of its own text only.
        """
        ids: List[str] = []
        for include_name in page_include_names(QUATERNIONS_PAGE):
            include = ROOT / 'includes' / include_name
            ids += re.findall(r' id="([^"]+)"', include.read_text(encoding='utf-8'))
        self.assertGreater(len(ids), 0)
        self.assertEqual(len(ids), len(set(ids)))

    def test_quaternions_page_puts_each_figures_anchor_right_before_its_include(self) -> None:
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        for anchor, include_name in (('rotation-axis-angle', ROTATION_INCLUDE_NAME),
                                     ('remos-imu-mounting', MOUNTING_INCLUDE_NAME)):
            self.assertEqual(page.count(f'<a id="{anchor}"></a>\n\n'
                                        f'--8<-- "includes/{include_name}"\n'), 1, anchor)

    def test_quaternions_page_links_each_figures_anchor(self) -> None:
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        for anchor in ('rotation-axis-angle', 'remos-imu-mounting'):
            self.assertIn(f'(#{anchor})', page)

    def test_page_shows_its_figures_in_the_order_of_its_sections(self) -> None:
        """Compare the page's include lines, in their order, with the expected list."""
        self.assertEqual(page_include_names(), NOISE_PAGE_INCLUDES)

    def test_pages_other_includes_are_the_nine_that_the_imu_noise_script_writes(self) -> None:
        """Read the first line of each include that this script doesn't write."""
        imu_figure_count = 9
        self.assertEqual(len(OTHER_SCRIPTS_INCLUDES), imu_figure_count)
        for include_name in OTHER_SCRIPTS_INCLUDES:
            text = (ROOT / 'includes' / include_name).read_text(encoding='utf-8')
            self.assertTrue(text.startswith(OTHER_SCRIPTS_COMMENT), include_name)

    def test_pages_includes_have_no_id_in_common(self) -> None:
        """Compare the number of ids in the page's includes with the number of different ones."""
        shown = page_include_names()
        self.assertEqual(len(shown), len(NOISE_PAGE_INCLUDES))
        ids: List[str] = []
        for include_name in shown:
            ids += re.findall(r' id="([^"]+)"',
                              (ROOT / 'includes' / include_name).read_text(encoding='utf-8'))
        self.assertEqual(len(ids), len(set(ids)))


class TestCovarianceMath(unittest.TestCase):
    """The eigenvalues, the Mahalanobis distance and the shares inside, from known values."""

    def test_principal_axes_of_the_example_are_8_and_2_cm2_at_45_degrees(self) -> None:
        figures = load_script()
        axes = figures.principal_axes(figures.EXAMPLE_COVARIANCE)
        self.assertAlmostEqual(axes.major, 8)
        self.assertAlmostEqual(axes.minor, 2)
        self.assertAlmostEqual(axes.angle, 45)

    def test_principal_axes_of_a_diagonal_matrix_lie_along_the_x_axis(self) -> None:
        figures = load_script()
        axes = figures.principal_axes(figures.Covariance(4, 0, 1))
        self.assertEqual((axes.major, axes.minor, axes.angle), (4, 1, 0))

    def test_mahalanobis_distance_of_each_semi_axis_end_of_the_example_is_1(self) -> None:
        figures = load_script()
        for end in (figures.Deviation(2, 2), figures.Deviation(1, -1)):
            self.assertAlmostEqual(
                figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE, end), 1, msg=str(end))

    def test_mahalanobis_distance_counts_each_value_in_its_own_standard_deviation(
            self) -> None:
        figures = load_script()
        covariance = figures.Covariance(4, 0, 1)  # σx = 2, σy = 1
        self.assertAlmostEqual(
            figures.mahalanobis_distance(covariance, figures.Deviation(2, 0)), 1)
        self.assertAlmostEqual(
            figures.mahalanobis_distance(covariance, figures.Deviation(0, 2)), 2)

    def test_example_ellipse_crosses_the_x_axis_at_4_over_root_5_cm(self) -> None:
        figures = load_script()
        crossing = figures.point_in_direction(figures.EXAMPLE_COVARIANCE, 1, 0)
        self.assertAlmostEqual(crossing.x, 4 / math.sqrt(5))
        self.assertAlmostEqual(crossing.y, 0)

    def test_example_ellipse_is_as_wide_as_two_standard_deviations_of_x(self) -> None:
        figures = load_script()
        rightmost = max(figures.point_in_direction(figures.EXAMPLE_COVARIANCE, 1, degrees).x
                        for degrees in range(360))
        self.assertAlmostEqual(rightmost, math.sqrt(figures.EXAMPLE_COVARIANCE.xx),
                               delta=ELLIPSE_SAMPLING_TOLERANCE)

    def test_page_gives_the_example_ellipses_crossing_and_half_width_as_displacements(
            self) -> None:
        """Compare the page's crossing, half width and rightmost point with the matrix."""
        figures = load_script()
        page = PAGE.read_text(encoding='utf-8')
        variance = figures.EXAMPLE_COVARIANCE.xx
        crossing = figures.point_in_direction(figures.EXAMPLE_COVARIANCE, 1, 0).x
        half_width = math.sqrt(variance)
        self.assertIn('the ellipse crosses the $x$ axis nearer to the mean, at '
                      f'$e_x = 4/\\sqrt {variance:g}$ cm ≈ {crossing:.2f} cm.', page)
        self.assertIn("The robot's matrix has the standard deviation "
                      f'$\\sigma_x = \\sqrt {variance:g}$ cm ≈ {half_width:.2f} cm '
                      'for $x$ alone.', page)
        self.assertIn(f'the ellipse ends at $e_x$ = {half_width:.2f} cm, on the dashed line.',
                      page)

    def test_page_gives_no_position_of_the_example_ellipse_without_its_mean(self) -> None:
        """Search the ellipse's section for a position along x in cm."""
        # The example has a covariance matrix and no mean, so only displacements are known
        section = PAGE.read_text(encoding='utf-8').split('### The covariance ellipse\n')[1]
        section = section.split('\n## ')[0]
        self.assertNotRegex(section, r'at \$x\$ = [\d.]+ cm')

    def test_shares_for_one_and_two_values_are_those_of_the_pages_table(self) -> None:
        figures = load_script()
        rows = page_shares()
        self.assertEqual([row.standard_deviations for row in rows],
                         list(figures.STANDARD_DEVIATIONS))
        for row in rows:
            multiple = row.standard_deviations
            self.assertEqual(figures.percent(figures.share_within_for_one_value(multiple)),
                             row.one_value)
            self.assertEqual(figures.percent(figures.share_within_for_two_values(multiple)),
                             row.two_values)

    def test_pages_table_gives_the_chi_squared_shares_for_three_values(self) -> None:
        figures = load_script()
        rows = page_shares()
        self.assertEqual(len(rows), len(figures.STANDARD_DEVIATIONS))
        for row in rows:
            self.assertEqual(
                figures.percent(share_within_for_three_values(row.standard_deviations)),
                row.three_values)

    def test_point_in_direction_lies_on_the_ellipse_of_its_standard_deviations(self) -> None:
        figures = load_script()
        for degrees in (0, 55, 135, 250):
            point = figures.point_in_direction(figures.EXAMPLE_COVARIANCE, 2, degrees)
            self.assertAlmostEqual(
                figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE, point), 2)
            self.assertAlmostEqual(math.degrees(math.atan2(point.y, point.x)) % 360, degrees)


class TestEllipsePath(unittest.TestCase):
    """An ellipse's path has the semi-axes and the turn of the covariance matrix's ellipse."""

    def test_ellipse_path_starts_at_the_end_of_the_major_axis(self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        for multiple in figures.STANDARD_DEVIATIONS:
            path = figures.ellipse_path(plot, figures.EXAMPLE_COVARIANCE, multiple)
            x, y = (float(value) for value in first_match(r'^M([\d.]+),([\d.]+)', path).groups())
            start = in_centimeters(figures, plot, x, y)
            self.assertAlmostEqual(start.x, multiple * 2, delta=ROUNDING)
            self.assertAlmostEqual(start.y, multiple * 2, delta=ROUNDING)

    def test_ellipse_path_has_the_roots_of_the_eigenvalues_as_radii_turned_by_minus_45(
            self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        path = figures.ellipse_path(plot, figures.EXAMPLE_COVARIANCE, 3)
        arcs = re.findall(r'A([\d.]+),([\d.]+) (-?[\d.]+) 0 1', path)
        self.assertEqual(len(arcs), 2)
        for major, minor, turn in arcs:
            self.assertAlmostEqual(float(major), 3 * math.sqrt(8) * plot.pixels_per_cm,
                                   delta=ROUNDING)
            self.assertAlmostEqual(float(minor), 3 * math.sqrt(2) * plot.pixels_per_cm,
                                   delta=ROUNDING)
            # The drawing's y axis points down, so the turn is clockwise in its numbers
            self.assertEqual(float(turn), -45)

    def test_ellipse_path_of_a_matrix_without_covariance_has_the_turn_0_without_a_sign(
            self) -> None:
        figures = load_script()
        path = figures.ellipse_path(figures.OVERVIEW_PLOT, figures.UNCORRELATED_COVARIANCE, 1)
        self.assertEqual(re.findall(r'A[\d.]+,[\d.]+ (\S+) 0 1', path), ['0', '0'])


class TestLabels(unittest.TestCase):
    """A label along a line is turned with the line and reads upright."""

    def test_label_along_turns_its_text_with_the_line_and_keeps_it_upright(self) -> None:
        figures = load_script()
        for end in (figures.Point(110, 0), figures.Point(-90, 200)):
            figure = figures.Figure('test', 'Test', 200)
            figures.label_along(figure, figures.Point(10, 100), end, '1 cm', True)
            self.assertIn('transform="rotate(-45.0 ', figure.elements[0])

    def test_label_along_puts_its_baseline_above_or_below_a_line(self) -> None:
        figures = load_script()
        start, end = figures.Point(0, 50), figures.Point(100, 50)
        baselines = []
        for above in (True, False):
            figure = figures.Figure('test', 'Test', 200)
            figures.label_along(figure, start, end, '1 cm', above)
            baselines.append(float(first_match(r' y="([\d.]+)"', figure.elements[0])[1]))
        self.assertEqual(baselines, [50 - figures.LABEL_GAP,
                                     50 + figures.LABEL_GAP + figures.CAP_HEIGHT])


class TestExamplePairs(unittest.TestCase):
    """The scatter figure's two clouds of pairs are examples, each made here from a seed."""

    def test_example_pairs_are_the_same_in_every_run(self) -> None:
        for cloud in load_script().SCATTER_CLOUDS:
            self.assertEqual(cloud.pairs(), cloud.pairs(), str(cloud))

    def test_example_pairs_lie_inside_the_plot(self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        for cloud in figures.SCATTER_CLOUDS:
            for pair in cloud.pairs():
                self.assertTrue(plot.low < pair.x < plot.high_x, f'{cloud}: {pair}')
                self.assertTrue(plot.low < pair.y < plot.high_y, f'{cloud}: {pair}')

    def test_no_example_pair_lies_under_a_quadrants_sign(self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        for cloud in figures.SCATTER_CLOUDS:
            pairs = cloud.pairs()
            for sign in figures.quadrant_signs(plot):
                box = sign.box
                for pair in pairs:
                    point = plot.at(pair.x, pair.y)
                    self.assertFalse(box.x - figures.PAIR_RADIUS < point.x
                                     < box.x + box.width + figures.PAIR_RADIUS
                                     and box.y - figures.PAIR_RADIUS < point.y
                                     < box.y + box.height + figures.PAIR_RADIUS,
                                     f'{cloud}: {pair}')

    def test_example_pairs_have_a_sample_covariance_near_the_distributions(self) -> None:
        figures = load_script()
        for cloud in figures.SCATTER_CLOUDS:
            sample = figures.sample_covariance(cloud.pairs())
            self.assertAlmostEqual(sample.xy, cloud.covariance.xy, delta=COVARIANCE_TOLERANCE,
                                   msg=str(cloud))

    def test_example_pairs_without_covariance_fill_each_quadrant_with_about_a_quarter(
            self) -> None:
        figures = load_script()
        cloud = next(cloud for cloud in figures.SCATTER_CLOUDS if cloud.covariance.xy == 0)
        quadrants = Counter((pair.x > 0, pair.y > 0) for pair in cloud.pairs())
        self.assertEqual(len(quadrants), 4)
        for quadrant, count in quadrants.items():
            self.assertAlmostEqual(count, figures.SCATTER_COUNT / 4, delta=QUADRANT_TOLERANCE,
                                   msg=str(quadrant))

    def test_example_pairs_of_many_values_have_the_distributions_covariance(self) -> None:
        figures = load_script()
        covariance = figures.Covariance(4, -1.5, 1)
        sample = figures.sample_covariance(figures.example_pairs(covariance, 1, 20000))
        for name in ('xx', 'xy', 'yy'):
            self.assertAlmostEqual(getattr(sample, name), getattr(covariance, name),
                                   delta=MANY_PAIRS_TOLERANCE, msg=name)

    def test_sample_covariance_of_the_pages_six_pairs_is_positive_with_four_negative_products(
            self) -> None:
        figures = load_script()
        pairs = [figures.Deviation(x, y)
                 for x, y in ((3, 3), (-3, -3), (1, -1), (1, -1), (-1, 1), (-1, 1))]
        self.assertEqual(len(pairs) - figures.positive_product_count(pairs), 4)
        self.assertAlmostEqual(figures.sample_covariance(pairs).xy, 2.8)

    def test_positive_product_count_counts_only_pairs_with_the_same_signs(self) -> None:
        figures = load_script()
        pairs = [figures.Deviation(x, y) for x, y in ((1, 2), (-1, -2), (1, -2), (0, 2))]
        self.assertEqual(figures.positive_product_count(pairs), 2)


class Rectangle(NamedTuple):
    """A drawn rectangle: its CSS class, its four edges and its fill."""

    css_class: str
    left: float
    top: float
    right: float
    bottom: float
    fill: str

    def area(self) -> float:
        """Return the rectangle's area in px²."""
        return (self.right - self.left) * (self.bottom - self.top)


def drawn_rectangles(svg: str, class_start: str) -> List[Rectangle]:
    """Return the rectangles whose class starts with class_start, in drawing order."""
    rectangles = []
    for css_class, x, y, width, height, fill in re.findall(
            rf'<rect class="({class_start}[\w-]*)" x="([\d.]+)" y="([\d.]+)" width="([\d.]+)" '
            r'height="([\d.]+)"(?: rx="[\d.]+")?(?: fill="([^"]+)")?/>', svg):
        rectangles.append(Rectangle(css_class, float(x), float(y), float(x) + float(width),
                                    float(y) + float(height), fill))
    return rectangles


def drawn_texts(svg: str) -> List[str]:
    """Return each text of a drawing as a reader sees it, without its markup."""
    return [re.sub(r'<[^>]+>', '', text) for text in re.findall(r'<text[^>]*>(.*?)</text>', svg)]


def table_pairs(first_column: int) -> List[Tuple[int, int, int]]:
    """Return the pairs of a case of the page's table of four readings, in output steps Δ.

    Each row gives the deviation of x, the deviation of y from the column first_column and the
    sign of the product from the column after it.
    """
    signs = {'$-\\Delta$': -1, '$+\\Delta$': 1, '$-\\Delta^2$': -1, '$+\\Delta^2$': 1}
    rows = []
    for line in PAGE.read_text(encoding='utf-8').splitlines():
        cells = [cell.strip() for cell in line.split('|')[1:-1]]
        if len(cells) == 6 and cells[0] in ('1', '2', '3', '4') and cells[1] in signs:
            rows.append((signs[cells[1]], signs[cells[first_column]],
                         signs[cells[first_column + 1]]))
    return rows


class TestPairsFigures(unittest.TestCase):
    """The figures of the four pairs draw each product of two deviations as a rectangle."""

    def test_script_has_the_four_pairs_of_both_cases_of_the_pages_table(self) -> None:
        """Compare the deviations and the products' signs with the table's rows."""
        figures = load_script()
        for pairs, first_column in ((figures.SIGNS_MIX_PAIRS, 2), (figures.SIGNS_AGREE_PAIRS, 4)):
            rows = table_pairs(first_column)
            self.assertEqual(len(rows), 4)
            self.assertEqual([(pair.x, pair.y) for pair in pairs],
                             [(x, y) for x, y, _ in rows])
            self.assertEqual(figures.products(pairs), [product for _, _, product in rows])

    def test_sample_covariance_of_the_pages_four_readings_is_0_or_4_thirds(self) -> None:
        """Compute the sample covariance of the mixed and of the agreeing pairs."""
        figures = load_script()
        self.assertEqual(figures.sample_covariance(figures.SIGNS_MIX_PAIRS).xy, 0)
        self.assertAlmostEqual(figures.sample_covariance(figures.SIGNS_AGREE_PAIRS).xy, 4 / 3)

    def test_page_gives_the_sums_and_covariances_that_the_signs_figure_writes(self) -> None:
        """Compare the figure's two covariance lines with the page's two sentences."""
        figures = load_script()
        page = PAGE.read_text(encoding='utf-8')
        mixed = ''.join(span.content for span in figures.covariance_line(figures.SIGNS_MIX_PAIRS))
        agreeing = ''.join(span.content
                           for span in figures.covariance_line(figures.SIGNS_AGREE_PAIRS))
        self.assertEqual((mixed, agreeing), ('sxy = 0/3 = 0', 'sxy = 4Δ²/3'))
        self.assertIn('They add up to 0, so $s_{xy} = 0/3 = 0$.', page)
        self.assertIn('the sum is $4\\Delta^2$, and $s_{xy} = 4\\Delta^2/3$.', page)

    def test_products_sum_text_writes_every_product_and_the_sum(self) -> None:
        """Read the sum's text for the mixed pairs and for both panels of the spread figure."""
        figures = load_script()
        self.assertEqual(figures.products_sum_text(figures.SIGNS_MIX_PAIRS),
                         'Δ² − Δ² − Δ² + Δ² = 0')
        self.assertEqual([figures.products_sum_text(panel.pairs)
                          for panel in figures.SPREAD_PANELS],
                         ['Δ² + Δ² + Δ² + Δ² = 4Δ²', '4Δ² + 4Δ² + 4Δ² + 4Δ² = 16Δ²'])

    def test_steps_text_writes_whole_steps_with_or_without_a_plus_sign(self) -> None:
        """Read the texts of whole steps, unsigned and signed, and of squared steps."""
        figures = load_script()
        self.assertEqual([figures.steps_text(steps) for steps in (-2, -1, 0, 1, 2)],
                         ['−2Δ', '−Δ', '0', 'Δ', '2Δ'])
        self.assertEqual([figures.steps_text(steps, signed=True) for steps in (-1, 0, 1, 2)],
                         ['−Δ', '0', '+Δ', '+2Δ'])
        self.assertEqual([figures.squared_steps_text(product, signed=True)
                          for product in (-1, 0, 1, 4)], ['−Δ²', '0', '+Δ²', '+4Δ²'])

    def test_second_spread_panel_has_every_deviation_twice_as_large(self) -> None:
        """Compare the second panel's pairs with twice the first panel's, and read the titles."""
        figures = load_script()
        first, second = figures.SPREAD_PANELS
        self.assertEqual(first.pairs, figures.SIGNS_AGREE_PAIRS)
        self.assertEqual([(pair.x, pair.y) for pair in second.pairs],
                         [(2 * pair.x, 2 * pair.y) for pair in first.pairs])
        self.assertEqual((first.title, second.title),
                         ('Case 2, deviations ±Δ', 'Twice as large, ±2Δ'))

    def test_twice_the_deviations_give_four_times_the_covariance_and_the_same_correlation(
            self) -> None:
        """Check the spread figure's numbers against the page's sentences."""
        figures = load_script()
        first, second = figures.SPREAD_PANELS
        small = figures.sample_covariance(first.pairs)
        large = figures.sample_covariance(second.pairs)
        self.assertAlmostEqual(large.xy, 4 * small.xy)
        self.assertAlmostEqual(figures.sample_correlation(first.pairs), 1)
        self.assertAlmostEqual(figures.sample_correlation(second.pairs), 1)
        lines = [''.join(span.content for span in figures.deviations_product_line(panel.pairs))
                 for panel in figures.SPREAD_PANELS]
        self.assertEqual(lines, ['sxy = 4Δ²/3, sx sy = 4Δ²/3', 'sxy = 16Δ²/3, sx sy = 16Δ²/3'])
        page = PAGE.read_text(encoding='utf-8')
        self.assertIn('The sample covariance is four times as large too: $16\\Delta^2/3$ '
                      'instead of $4\\Delta^2/3$.', page)
        self.assertIn(f'$s_x = s_y = \\sqrt{{4\\Delta^2/3}} \\approx '
                      f'{math.sqrt(small.xx):.2f}\\Delta$', page)
        self.assertIn(f'both are twice as large, about ${math.sqrt(large.xx):.2f}\\Delta$', page)

    def test_sample_correlation_of_the_pages_six_pairs_is_about_0_64(self) -> None:
        """Compute the correlation of the page's six pairs, and look for it on the page."""
        figures = load_script()
        pairs = [figures.Deviation(x, y)
                 for x, y in ((3, 3), (-3, -3), (1, -1), (1, -1), (-1, 1), (-1, 1))]
        self.assertAlmostEqual(figures.sample_correlation(pairs), 2.8 / 4.4)
        self.assertIn(f'so $r_{{xy}} = 2.8/4.4 \\approx {figures.sample_correlation(pairs):.2f}$',
                      PAGE.read_text(encoding='utf-8'))

    def test_deviations_product_line_fails_for_a_product_that_is_no_whole_fraction(
            self) -> None:
        """Expect a ValueError for pairs whose squares give a product without a whole root."""
        figures = load_script()
        # The squares of x add up to 2 and those of y to 1: the root of their product isn't whole
        pairs = [figures.Deviation(1, 1), figures.Deviation(-1, 0)]
        with self.assertRaises(ValueError):
            figures.deviations_product_line(pairs)

    def test_pair_numbers_at_counts_the_pairs_of_a_point_from_1(self) -> None:
        """Read the numbers of the pairs at two shared points and at a point without a pair."""
        figures = load_script()
        pairs = figures.SIGNS_AGREE_PAIRS
        self.assertEqual(figures.pair_numbers_at(pairs, figures.Deviation(-1, -1)), [1, 2])
        self.assertEqual(figures.pair_numbers_at(pairs, figures.Deviation(1, 1)), [3, 4])
        self.assertEqual(figures.pair_numbers_at(pairs, figures.Deviation(1, -1)), [])

    def test_each_rectangle_spans_from_the_plots_center_to_its_point(self) -> None:
        """Check every rectangle's corners in both figures and both layouts."""
        figures = load_script()
        for layouts, panels, drawing in (
                (figures.SIGNS_LAYOUTS, figures.SIGNS_PANELS, figures.covariance_signs_figure),
                (figures.SPREAD_LAYOUTS, figures.SPREAD_PANELS,
                 figures.covariance_spread_figure)):
            for layout in layouts:
                rectangles = drawn_rectangles(drawing(layout).svg(), 'product-')
                expected = []
                for panel, origin in zip(panels, layout.origins(panels)):
                    center = panel.at(origin, figures.Deviation(0, 0))
                    for point in dict.fromkeys(panel.pairs):
                        corner = panel.at(origin, point)
                        expected.append((min(center.x, corner.x), min(center.y, corner.y),
                                         max(center.x, corner.x), max(center.y, corner.y)))
                self.assertEqual(len(rectangles), len(expected), layout.name)
                for rectangle, edges in zip(rectangles, expected):
                    for drawn, edge in zip(rectangle[1:5], edges):
                        self.assertAlmostEqual(drawn, edge, delta=2 * ROUNDING, msg=layout.name)

    def test_positive_products_are_hatched_and_negative_ones_have_a_dashed_outline(self) -> None:
        """Check each rectangle's class and fill against the sign of its point's product."""
        figures = load_script()
        rules = dict(figures.PRODUCT_RULES)
        self.assertIn('stroke-dasharray', rules['.lv-math .lv-fig .product-minus'])
        self.assertIn('fill:none', rules['.lv-math .lv-fig .product-minus'])
        self.assertNotIn('stroke-dasharray', rules['.lv-math .lv-fig .product-plus'])
        for layout in figures.SIGNS_LAYOUTS:
            rectangles = drawn_rectangles(figures.covariance_signs_figure(layout).svg(),
                                          'product-')
            signs = [point.x * point.y > 0 for panel in figures.SIGNS_PANELS
                     for point in dict.fromkeys(panel.pairs)]
            self.assertEqual([rectangle.css_class == 'product-plus' for rectangle in rectangles],
                             signs, layout.name)
            for rectangle in rectangles:
                hatched = rectangle.fill == f'url(#{layout.name}-hatch)'
                self.assertEqual(hatched, rectangle.css_class == 'product-plus', layout.name)

    def test_spread_figures_second_panel_has_rectangles_of_four_times_the_area(self) -> None:
        """Compare the drawn rectangles' areas of the two panels, and the panels' scales."""
        figures = load_script()
        for layout in figures.SPREAD_LAYOUTS:
            rectangles = drawn_rectangles(figures.covariance_spread_figure(layout).svg(),
                                          'product-')
            small, large = rectangles[:2], rectangles[2:]
            for first, second in zip(small, large):
                self.assertAlmostEqual(second.area() / first.area(), 4, delta=0.02,
                                       msg=layout.name)
        first_panel, second_panel = figures.SPREAD_PANELS
        self.assertEqual(first_panel.pixels_per_step, second_panel.pixels_per_step)

    def test_each_figure_numbers_its_points_and_writes_each_product_in_its_rectangle(
            self) -> None:
        """Count the points' numbers and the products' texts in both figures."""
        figures = load_script()
        for layout in figures.SIGNS_LAYOUTS:
            texts = drawn_texts(figures.covariance_signs_figure(layout).svg())
            for label, count in (('i = 1', 1), ('i = 2', 1), ('i = 3', 1), ('i = 4', 1),
                                 ('i = 1, 2', 1), ('i = 3, 4', 1), ('+Δ²', 4), ('−Δ²', 2)):
                self.assertEqual(texts.count(label), count, f'{label} {layout.name}')
        for layout in figures.SPREAD_LAYOUTS:
            texts = drawn_texts(figures.covariance_spread_figure(layout).svg())
            for label, count in (('i = 1, 2', 2), ('i = 3, 4', 2), ('+Δ²', 2), ('+4Δ²', 2)):
                self.assertEqual(texts.count(label), count, f'{label} {layout.name}')

    def test_each_panel_labels_its_lines_at_whole_steps_inside_the_plot(self) -> None:
        """Read each panel's ticks, and count the step labels in the spread figure."""
        figures = load_script()
        self.assertEqual([panel.ticks() for panel in figures.SIGNS_PANELS], [[-1, 1]] * 2)
        self.assertEqual([panel.ticks() for panel in figures.SPREAD_PANELS],
                         [[-2, -1, 1, 2]] * 2)
        for layout in figures.SPREAD_LAYOUTS:
            texts = drawn_texts(figures.covariance_spread_figure(layout).svg())
            # Each label stands once along the x axis and once along the y axis, in two panels
            for label in ('−2Δ', '−Δ', '+Δ', '+2Δ'):
                self.assertEqual(texts.count(label), 4, f'{label} {layout.name}')

    def test_each_panel_names_both_axes_with_a_readings_symbol_under_a_tilde(self) -> None:
        """Count the axis names, the two symbols and the tildes' paths in the signs figure."""
        figures = load_script()
        for layout in figures.SIGNS_LAYOUTS:
            svg = figures.covariance_signs_figure(layout).svg()
            texts = drawn_texts(svg)
            self.assertEqual(texts.count('deviation of'), 4, layout.name)
            self.assertEqual((texts.count('ωx'), texts.count('ωy')), (2, 2), layout.name)
            self.assertEqual(svg.count('<path class="accent"'), 4, layout.name)

    def test_only_the_signs_figure_has_the_products_sign_in_each_corner(self) -> None:
        """Read the sign texts of the signs figure, and search the spread figure for one."""
        figures = load_script()
        for layout in figures.SIGNS_LAYOUTS:
            svg = figures.covariance_signs_figure(layout).svg()
            signs = re.findall(r'<text class="sign"[^>]*>([^<]+)</text>', svg)
            self.assertEqual(sorted(signs), ['+'] * 4 + ['−'] * 4, layout.name)
        for layout in figures.SPREAD_LAYOUTS:
            self.assertNotIn('class="sign"', figures.covariance_spread_figure(layout).svg())

    def test_only_a_panel_whose_points_lie_on_one_line_draws_the_rising_line(self) -> None:
        """Count the dashed lines: none in case 1, one in every panel of case 2."""
        figures = load_script()
        mixed, agreeing = figures.SIGNS_PANELS
        self.assertFalse(mixed.is_on_a_rising_line())
        self.assertTrue(agreeing.is_on_a_rising_line())
        for layout in figures.SIGNS_LAYOUTS:
            lines = points_of_each_path(figures.covariance_signs_figure(layout).svg(),
                                        'reference')
            self.assertEqual(len(lines), 1, layout.name)
        for layout in figures.SPREAD_LAYOUTS:
            lines = points_of_each_path(figures.covariance_spread_figure(layout).svg(),
                                        'reference')
            self.assertEqual(len(lines), 2, layout.name)
            for start, end in lines:
                # As far right as up: the line rises at 45°
                self.assertAlmostEqual(end.x - start.x, start.y - end.y, delta=2 * ROUNDING)

    def test_narrow_layouts_stack_the_two_panels_and_wide_ones_put_them_side_by_side(
            self) -> None:
        """Compare the two panels' origins and the drawing's width in each layout."""
        figures = load_script()
        for layouts, panels in ((figures.SIGNS_LAYOUTS, figures.SIGNS_PANELS),
                                (figures.SPREAD_LAYOUTS, figures.SPREAD_PANELS)):
            narrow, wide = layouts
            self.assertEqual((narrow.css_class, wide.css_class),
                             (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT))
            first, second = narrow.origins(panels)
            self.assertEqual(first.x, second.x)
            self.assertGreaterEqual(second.y - first.y, panels[0].height())
            self.assertEqual(narrow.width(), figures.DRAWING_WIDTH)
            first, second = wide.origins(panels)
            self.assertEqual(first.y, second.y)
            self.assertEqual(second.x - first.x, figures.PRODUCT_PANEL_WIDTH)
            self.assertEqual(wide.width(), 2 * figures.DRAWING_WIDTH)

    def test_includes_of_the_four_pairs_have_their_captions(self) -> None:
        """Read the whole caption of each of the two includes."""
        signs = (ROOT / 'includes' / 'math-covariance-signs.html').read_text(encoding='utf-8')
        self.assertIn("<figcaption>Each point is one pair <em>i</em> of the table. A rectangle's "
                      "sides are the sizes of the pair's two deviations, its area the size of "
                      "their product, and its quarter the product's sign: hatched for +, dashed "
                      'for −. In case 2, two pairs share each point.</figcaption>', signs)
        spread = (ROOT / 'includes' / 'math-covariance-spread.html').read_text(encoding='utf-8')
        self.assertIn('<figcaption>Case 2 of the four readings, first with the deviations ±Δ, '
                      'then with every deviation twice as large. Each product of two deviations '
                      'is the area of its rectangle. Twice the deviations give four times the '
                      'area and four times the sample covariance. The points stay on the same '
                      'rising line, and the correlation stays 1.</figcaption>', spread)

    def test_titles_of_the_four_pairs_give_the_sums_of_the_products(self) -> None:
        """Read the sums in both titles, and the end of the spread figure's title."""
        figures = load_script()
        self.assertIn('their sum is 0. In case 2, two pairs lie at each of two points, all four '
                      'products are positive, and their sum is 4Δ²',
                      figures.covariance_signs_title())
        self.assertIn('add up to 4Δ² and to 16Δ², 4 times as much.',
                      figures.covariance_spread_title())
        self.assertTrue(figures.covariance_spread_title().endswith(
            'the sample correlation is 1'))


class TestCorrelationRange(unittest.TestCase):
    """The clouds of the correlation's range have exactly the sample correlations they name."""

    def test_correlations_run_from_plus_1_to_minus_1_through_0(self) -> None:
        """Check the list's ends, its zero, its falling order and its symmetry."""
        correlations = load_script().CORRELATIONS
        self.assertEqual((correlations[0], correlations[-1]), (1, -1))
        self.assertIn(0, correlations)
        self.assertEqual(list(correlations), sorted(correlations, reverse=True))
        self.assertEqual(list(correlations), [-value for value in reversed(correlations)])

    def test_each_cloud_has_200_pairs_with_exactly_its_sample_correlation(self) -> None:
        """Count each cloud's pairs, and compute its sample correlation."""
        figures = load_script()
        clouds = figures.correlation_clouds()
        self.assertEqual(len(clouds), len(figures.CORRELATIONS))
        for correlation, cloud in zip(figures.CORRELATIONS, clouds):
            self.assertEqual(len(cloud), CLOUD_PAIR_COUNT, str(correlation))
            self.assertAlmostEqual(figures.sample_correlation(cloud), correlation, places=9,
                                   msg=str(correlation))

    def test_all_clouds_have_the_sample_standard_deviation_1_in_both_directions(self) -> None:
        """Compute the sample standard deviation and the mean of each cloud's x and y values."""
        figures = load_script()
        for correlation, cloud in zip(figures.CORRELATIONS, figures.correlation_clouds()):
            for values in ([pair.x for pair in cloud], [pair.y for pair in cloud]):
                self.assertAlmostEqual(statistics.stdev(values), 1, places=9,
                                       msg=str(correlation))
                self.assertAlmostEqual(statistics.fmean(values), 0, places=9,
                                       msg=str(correlation))

    def test_correlated_pairs_are_the_same_in_every_run(self) -> None:
        """Check that the same correlation, seed and count give the same pairs in order."""
        figures = load_script()
        correlation, seed, count = 0.4, 3, 50
        self.assertEqual(figures.correlated_pairs(correlation, seed, count),
                         figures.correlated_pairs(correlation, seed, count))

    def test_standardized_values_have_the_sample_mean_0_and_the_sample_variance_1(self) -> None:
        """Compute the mean and the variance of four standardized values, and check their order."""
        values = load_script().standardized([1.0, 2.0, 4.0, 9.0])
        self.assertAlmostEqual(statistics.fmean(values), 0)
        self.assertAlmostEqual(statistics.variance(values), 1)
        self.assertEqual(values, sorted(values))

    def test_correlation_text_writes_the_sign_of_every_correlation_but_0(self) -> None:
        """Compare the text of each of the figure's correlations with the expected one."""
        figures = load_script()
        self.assertEqual([figures.correlation_text(value) for value in figures.CORRELATIONS],
                         EXPECTED_CORRELATION_TEXTS)

    def test_each_layout_draws_every_cloud_with_its_correlation_above_its_box(self) -> None:
        """Check the labels' order and that each stands over the middle of its box."""
        figures = load_script()
        for layout in figures.CLOUDS_LAYOUTS:
            svg = figures.correlation_range_figure(layout).svg()
            labels = re.findall(r'<text class="strong" x="([\d.]+)" y="([\d.]+)"[^>]*>(.*?)'
                                r'</text>', svg)
            self.assertEqual([re.sub(r'<[^>]+>', '', markup) for _, _, markup in labels],
                             [f'rxy = {text}' for text in EXPECTED_CORRELATION_TEXTS],
                             layout.name)
            for index, (x, y, _) in enumerate(labels):
                box = layout.box(index)
                self.assertAlmostEqual(float(x), box.x + box.width / 2, delta=ROUNDING)
                self.assertLess(float(y), box.y, layout.name)

    def test_each_layout_draws_200_dots_inside_the_box_of_every_cloud(self) -> None:
        """Count each cloud's dots, and compare each dot's place with the cloud's box."""
        figures = load_script()
        for layout in figures.CLOUDS_LAYOUTS:
            svg = figures.correlation_range_figure(layout).svg()
            clouds = re.findall(r'<path class="pair-dots" d="([^"]+)"/>', svg)
            self.assertEqual(len(clouds), len(figures.CORRELATIONS), layout.name)
            for index, cloud in enumerate(clouds):
                dots = re.findall(r'M([\d.]+),([\d.]+)h0', cloud)
                self.assertEqual(len(dots), CLOUD_PAIR_COUNT, layout.name)
                box = layout.box(index)
                for x, y in dots:
                    self.assertTrue(box.x < float(x) < box.x + box.width, layout.name)
                    self.assertTrue(box.y < float(y) < box.y + box.height, layout.name)

    def test_clouds_of_plus_and_minus_1_lie_on_a_rising_and_a_falling_line(self) -> None:
        """Check the outer clouds' dots against the diagonals of their boxes."""
        figures = load_script()
        for layout in figures.CLOUDS_LAYOUTS:
            svg = figures.correlation_range_figure(layout).svg()
            clouds = re.findall(r'<path class="pair-dots" d="([^"]+)"/>', svg)
            for index, slope in ((0, 1), (len(clouds) - 1, -1)):
                box = layout.box(index)
                middle = Point(box.x + box.width / 2, box.y + box.height / 2)
                for x, y in re.findall(r'M([\d.]+),([\d.]+)h0', clouds[index]):
                    # The drawing's y points down
                    self.assertAlmostEqual(float(x) - middle.x, slope * (middle.y - float(y)),
                                           delta=4 * ROUNDING, msg=layout.name)

    def test_narrow_layout_wraps_the_clouds_to_4_and_3_and_the_wide_one_has_one_row(
            self) -> None:
        """Read each layout's row sizes, and compare the boxes' tops and edges."""
        figures = load_script()
        narrow, wide = figures.CLOUDS_LAYOUTS
        self.assertEqual(tuple(narrow.row_sizes), (4, 3))
        self.assertEqual(tuple(wide.row_sizes), (len(figures.CORRELATIONS),))
        narrow_tops = [narrow.box(index).y for index in range(len(figures.CORRELATIONS))]
        self.assertEqual(len(set(narrow_tops[:4])), 1)
        self.assertEqual(len(set(narrow_tops[4:])), 1)
        self.assertGreater(narrow_tops[4], narrow_tops[0] + narrow.cloud_size)
        self.assertEqual(len({wide.box(index).y for index in range(len(figures.CORRELATIONS))}),
                         1)
        for layout in (narrow, wide):
            boxes = [layout.box(index) for index in range(len(figures.CORRELATIONS))]
            for box in boxes:
                self.assertGreaterEqual(box.x, 0, layout.name)
                self.assertLessEqual(box.x + box.width, layout.width, layout.name)
                self.assertLessEqual(box.y + box.height, layout.height(), layout.name)
            for first, second in zip(boxes, boxes[1:]):
                if first.y == second.y:
                    self.assertGreaterEqual(second.x, first.x + first.width, layout.name)

    def test_range_include_has_its_caption_with_the_link_to_wikipedias_examples(self) -> None:
        """Read the include's whole caption, and check that the include has no image."""
        text = (ROOT / 'includes' / 'math-correlation-range.html').read_text(encoding='utf-8')
        self.assertIn('<figcaption>Clouds of 200 example pairs, each with its sample correlation '
                      'written above it. All clouds have the same sample standard deviation in '
                      'both directions, so only the correlation differs. The closer it is to +1 '
                      'or −1, the more closely the points follow a rising or falling straight '
                      "line. Wikipedia's <a href=\"https://commons.wikimedia.org/wiki/File:"
                      'Correlation_examples2.svg">Correlation examples</a> also shows lines of '
                      'different slopes, which all have +1 or −1, and curved patterns with the '
                      'correlation 0.</figcaption>', text)
        self.assertNotIn('<img', text)

    def test_range_title_lists_the_seven_correlations(self) -> None:
        """Read the title's first sentence."""
        self.assertTrue(load_script().correlation_range_title().startswith(
            '7 clouds of 200 example pairs with the sample correlations +1, +0.8, +0.4, 0, '
            '−0.4, −0.8 and −1.'))


class TestScatterLayouts(unittest.TestCase):
    """The scatter figure has its two plots one below the other, or side by side where wide."""

    def test_narrow_scatter_layout_has_the_second_plot_below_the_first_one(self) -> None:
        figures = load_script()
        layout = scatter_layout(figures, figures.NARROW_LAYOUT)
        first, second = figures.scatter_plots(layout)
        second_drawing_top = second.at(0, second.high_y).y - figures.PLOT_TOP
        self.assertEqual(layout.width, figures.DRAWING_WIDTH)
        self.assertEqual(second.origin.x, first.origin.x)
        self.assertGreaterEqual(second_drawing_top, first.drawing_bottom())

    def test_wide_scatter_layout_has_the_plots_side_by_side(self) -> None:
        figures = load_script()
        layout = scatter_layout(figures, figures.WIDE_LAYOUT)
        first, second = figures.scatter_plots(layout)
        second_drawing_left = second.at(second.low, 0).x - figures.PLOT_LEFT
        self.assertEqual(layout.width, 2 * figures.DRAWING_WIDTH)
        self.assertEqual(second.origin.y, first.origin.y)
        self.assertEqual(second_drawing_left, figures.DRAWING_WIDTH)

    def test_each_scatter_layout_is_as_high_as_its_lower_plot(self) -> None:
        figures = load_script()
        for layout in figures.SCATTER_LAYOUTS:
            figure = figures.covariance_scatter_figure(layout)
            self.assertEqual(figure.height, figures.scatter_plots(layout)[-1].drawing_bottom(),
                             layout.name)

    def test_each_scatter_label_is_centered_on_its_ellipse(self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        for cloud in figures.SCATTER_CLOUDS:
            labels = figures.scatter_labels(plot, cloud.covariance)
            self.assertEqual(len(labels), len(figures.SCATTER_STANDARD_DEVIATIONS))
            for multiple, label in zip(figures.SCATTER_STANDARD_DEVIATIONS, labels):
                center = in_centimeters(figures, plot, label.center.x, label.center.y)
                self.assertAlmostEqual(
                    figures.mahalanobis_distance(cloud.covariance, center), multiple)

    def test_scatter_figure_leaves_a_gap_in_each_ellipse_for_its_label(self) -> None:
        figures = load_script()
        ellipse_count = len(figures.SCATTER_CLOUDS) * len(figures.SCATTER_STANDARD_DEVIATIONS)
        for layout in figures.SCATTER_LAYOUTS:
            svg = figures.covariance_scatter_figure(layout).svg()
            self.assertEqual(svg.count('fill="black"'), ellipse_count, layout.name)
            self.assertEqual(svg.count('class="ring" d="M'), ellipse_count, layout.name)
            self.assertEqual(svg.count(f'mask="url(#{layout.name}-gaps)"'), ellipse_count,
                             layout.name)

    def test_both_scatter_layouts_have_the_same_accessible_name(self) -> None:
        figures = load_script()
        titles = [figures.covariance_scatter_figure(layout).title
                  for layout in figures.SCATTER_LAYOUTS]
        self.assertEqual(titles, ['Position errors drawn from two Gaussian models with '
                                  'covariance 3 cm² and 0 cm²'] * 2)

    def test_wide_scatter_layout_shows_its_smallest_text_as_large_as_a_phone_does(self) -> None:
        figures = load_script()
        wide = scatter_layout(figures, figures.WIDE_LAYOUT)
        on_a_phone = figures.NOTE_SIZE * PHONE_DRAWING_WIDTH / figures.DRAWING_WIDTH
        in_the_text_column = figures.WIDE_NOTE_SIZE * TEXT_COLUMN_DRAWING_WIDTH / wide.width
        self.assertGreaterEqual(in_the_text_column, on_a_phone)
        self.assertIn((f'.lv-math .lv-fig.{figures.WIDE_LAYOUT} .note',
                       f'font-size:{figures.WIDE_NOTE_SIZE}px'), figures.FIGURE_RULES)

    def test_note_size_is_the_size_that_the_large_figures_rules_set(self) -> None:
        figures = load_script()
        self.assertIn(('.lv-large .lv-fig .note,.lv-grids .lv-fig .note',
                       f'font-size:{figures.NOTE_SIZE}px'), figures.FIGURE_RULES)

    def test_each_scatter_plot_names_the_covariance_of_its_cloud(self) -> None:
        figures = load_script()
        for layout in figures.SCATTER_LAYOUTS:
            svg = figures.covariance_scatter_figure(layout).svg()
            for cloud in figures.SCATTER_CLOUDS:
                self.assertEqual(svg.count(f'> = {cloud.covariance.xy:g} cm²</tspan>'), 1,
                                 f'{layout.name}: {cloud}')


class TestDrawnValues(unittest.TestCase):
    """The drawings show the values that the page's text gives."""

    def test_each_scatter_layout_draws_one_dot_for_each_pair_at_its_deviations(self) -> None:
        figures = load_script()
        for layout in figures.SCATTER_LAYOUTS:
            svg = figures.covariance_scatter_figure(layout).svg()
            dots = re.findall(r'<circle class="pair" cx="([\d.]+)" cy="([\d.]+)"', svg)
            positions = [plot.at(pair.x, pair.y)
                         for plot, cloud in zip(figures.scatter_plots(layout),
                                                figures.SCATTER_CLOUDS)
                         for pair in cloud.pairs()]
            self.assertEqual(len(dots), len(positions), layout.name)
            for (x, y), position in zip(dots, positions):
                self.assertAlmostEqual(float(x), position.x, delta=ROUNDING)
                self.assertAlmostEqual(float(y), position.y, delta=ROUNDING)


def drawn_circles(svg: str, css_class: str) -> List[Point]:
    """Return the middles of the circles of a class in a drawing, in drawing order."""
    return [Point(float(x), float(y)) for x, y in re.findall(
        rf'<circle class="{css_class}" cx="([\d.]+)" cy="([\d.]+)"', svg)]


def text_position(svg: str, label: str) -> Point:
    """Return where the one text with a label stands on a drawing."""
    positions = [Point(float(x), float(y)) for x, y, markup in re.findall(
        r'<text[^>]* x="([\d.]+)" y="([\d.]+)"[^>]*>(.*?)</text>', svg)
        if re.sub(r'<[^>]+>', '', markup) == label]
    if len(positions) != 1:
        raise AssertionError(f'{len(positions)} texts "{label}"')
    return positions[0]


class TestConstructedClouds(unittest.TestCase):
    """The clouds of the ellipse figures are built to have exactly their covariance matrix."""

    def test_white_pairs_have_the_sample_covariance_matrix_of_the_identity(self) -> None:
        """Count the pairs, and compute their sample covariance matrix and their two means."""
        figures = load_script()
        pairs = figures.white_pairs(figures.ELLIPSE_SEED, CLOUD_PAIR_COUNT)
        self.assertEqual(len(pairs), CLOUD_PAIR_COUNT)
        sample = figures.sample_covariance(pairs)
        for value, expected in zip(sample, (1, 0, 1)):
            self.assertAlmostEqual(value, expected, places=9)
        for values in ([pair.x for pair in pairs], [pair.y for pair in pairs]):
            self.assertAlmostEqual(statistics.fmean(values), 0, places=9)

    def test_white_pairs_are_the_same_in_every_run(self) -> None:
        """Check that the same seed and count give the same pairs in order."""
        figures = load_script()
        seed, count = 5, 40
        self.assertEqual(figures.white_pairs(seed, count), figures.white_pairs(seed, count))

    def test_each_shapes_cloud_has_exactly_the_covariance_matrix_of_its_panel(self) -> None:
        """Compare the shapes' matrices with the expected, and compute each cloud's own."""
        figures = load_script()
        self.assertEqual([tuple(shape.covariance) for shape in figures.SHAPES],
                         EXPECTED_SHAPE_MATRICES)
        for shape in figures.SHAPES:
            pairs = figures.shape_pairs(shape)
            self.assertEqual(len(pairs), CLOUD_PAIR_COUNT, shape.name)
            for value, expected in zip(figures.sample_covariance(pairs), shape.covariance):
                self.assertAlmostEqual(value, expected, places=9, msg=shape.name)

    def test_cloud_of_the_flat_shape_lies_on_one_rising_line(self) -> None:
        """Compare x and y of every pair of the flat shape's cloud."""
        figures = load_script()
        flat = figures.SHAPES[-1]
        self.assertEqual(flat.name, 'Flat')
        for pair in figures.shape_pairs(flat):
            self.assertAlmostEqual(pair.x, pair.y, places=9)

    def test_every_dot_of_the_four_shapes_lies_inside_the_view(self) -> None:
        """Compare the farthest value of each cloud with the plot's reach."""
        figures = load_script()
        for shape in figures.SHAPES:
            reach = max(max(abs(pair.x), abs(pair.y)) for pair in figures.shape_pairs(shape))
            self.assertLess(reach, figures.ELLIPSE_REACH, shape.name)

    def test_robots_cloud_is_the_cloud_of_the_shape_turned(self) -> None:
        """Compare the robot's pairs and matrix with those of the third shape."""
        figures = load_script()
        turned = figures.SHAPES[2]
        self.assertEqual(turned.name, 'Turned')
        self.assertEqual(turned.covariance, figures.EXAMPLE_COVARIANCE)
        self.assertEqual(figures.robot_pairs(), figures.shape_pairs(turned))

    def test_page_counts_the_dots_within_each_ellipse_as_the_robots_cloud_has_them(self) -> None:
        """Count the pairs within the distances 1, 2 and 3 and compare with the page's text."""
        figures = load_script()
        pairs = figures.robot_pairs()
        counts = [sum(1 for pair in pairs if figures.mahalanobis_distance(
            figures.EXAMPLE_COVARIANCE, pair) <= distance) for distance in (1, 2, 3)]
        self.assertEqual(counts, EXPECTED_COUNTS_WITHIN)
        self.assertEqual(figures.robot_counts_within(), counts)
        self.assertIn(f'The {len(pairs)} dots of the cloud come close to the model: {counts[0]} '
                      f'lie within $d$ ≤ 1, {counts[1]} within $d$ ≤ 2 and {counts[2]} within '
                      '$d$ ≤ 3:', PAGE.read_text(encoding='utf-8'))

    def test_counts_within_a_distance_are_the_same_for_every_shape_that_is_not_flat(
            self) -> None:
        """Count the pairs within the distances 1, 2 and 3 for the first three shapes."""
        figures = load_script()
        for shape in figures.SHAPES[:3]:
            pairs = figures.shape_pairs(shape)
            self.assertEqual([figures.count_within(pairs, shape.covariance, distance)
                              for distance in (1, 2, 3)], EXPECTED_COUNTS_WITHIN, shape.name)

    def test_stretched_has_64_dots_at_least_one_sigma_of_x_out_along_x_and_9_along_y(
            self) -> None:
        """Count the errors of at least 2.83 cm along each axis from the cloud's pairs."""
        figures = load_script()
        stretched = figures.STRETCHED
        self.assertEqual(stretched.name, 'Stretched')
        size = math.sqrt(stretched.covariance.xx)
        pairs = figures.shape_pairs(stretched)
        counts = [sum(1 for pair in pairs if abs(pair.x) >= size),
                  sum(1 for pair in pairs if abs(pair.y) >= size)]
        self.assertEqual(counts, EXPECTED_STRETCHED_TAILS)
        self.assertEqual(figures.stretched_tail_counts(), counts)
        self.assertIn(f'In Stretched, {counts[0]} of the 200 dots have an error of at least '
                      f'{size:.2f} cm along <em>x</em>, and {counts[1]} have one of at least '
                      f'{size:.2f} cm along <em>y</em>.', figures.covariance_shapes_caption())

    def test_count_at_least_counts_values_on_both_sides_of_zero(self) -> None:
        """Count six values, of which three are at least 2 away from zero."""
        self.assertEqual(load_script().count_at_least([-3, -1, 0, 1, 2.5, 2], 2), 3)

    def test_semi_axes_end_on_the_ellipse_along_its_two_principal_axes(self) -> None:
        """Compare the example's two ends and their distance 1, and the flat shape's one end."""
        figures = load_script()
        major, minor = figures.semi_axes(figures.EXAMPLE_COVARIANCE)
        self.assertAlmostEqual(major.x, 2)
        self.assertAlmostEqual(major.y, 2)
        self.assertAlmostEqual(minor.x, -1)
        self.assertAlmostEqual(minor.y, 1)
        for end in (major, minor):
            self.assertAlmostEqual(
                figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE, end), 1)
        self.assertEqual(len(figures.semi_axes(figures.SHAPES[-1].covariance)), 1)

    def test_page_gives_the_semi_axes_of_the_four_shapes_as_the_script_has_them(self) -> None:
        """Compare the lengths under the panels with the page's sentences."""
        figures = load_script()
        lengths = {shape.name: figures.arrow_lengths_text(shape.covariance)
                   for shape in figures.SHAPES}
        self.assertEqual(lengths, EXPECTED_ARROW_LENGTHS)
        page = PAGE.read_text(encoding='utf-8')
        self.assertIn('Round has $\\sigma_x = \\sigma_y = \\sqrt 5$ cm ≈ 2.24 cm, the radius of '
                      'its circle. Stretched has $\\sigma_x = \\sqrt 8$ cm ≈ 2.83 cm along $x$ '
                      'and $\\sigma_y = \\sqrt 2$ cm ≈ 1.41 cm along $y$.', page)
        self.assertIn('So the semi-axes are $\\sqrt 8$ cm ≈ 2.83 cm and $\\sqrt 2$ cm ≈ 1.41 cm, '
                      'the semi-axes of Stretched.', page)
        self.assertIn('Along the line, the standard deviation is $\\sqrt{10}$ cm ≈ 3.16 cm.',
                      page)

    def test_page_lists_the_four_shapes_in_the_order_of_the_panels(self) -> None:
        """Read the bold labels of the page's list of the shapes."""
        figures = load_script()
        page = PAGE.read_text(encoding='utf-8')
        names = re.findall(r'^- \*\*(Round|Stretched|Turned|Flat):\*\*', page, re.MULTILINE)
        self.assertEqual(names, [shape.name for shape in figures.SHAPES])


class TestShapesFigure(unittest.TestCase):
    """The shapes figure shows four clouds, each with its ellipse, its arrows and its matrix."""

    def test_each_layout_has_two_rows_of_two_panels(self) -> None:
        """Compare the four plots' middles, their spacing and the drawing's width."""
        figures = load_script()
        narrow, wide = figures.SHAPES_LAYOUTS
        self.assertEqual((narrow.css_class, wide.css_class),
                         (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT))
        self.assertEqual((narrow.width(), wide.width()),
                         (figures.DRAWING_WIDTH, 2 * figures.DRAWING_WIDTH))
        for layout in (narrow, wide):
            centers = [layout.plot(index).origin for index in range(len(figures.SHAPES))]
            self.assertEqual(centers[0].y, centers[1].y, layout.name)
            self.assertEqual(centers[2].y, centers[3].y, layout.name)
            self.assertEqual(centers[0].x, centers[2].x, layout.name)
            self.assertEqual(centers[1].x, centers[3].x, layout.name)
            self.assertEqual(centers[1].x - centers[0].x, layout.panel_width, layout.name)
            self.assertEqual(centers[2].y - centers[0].y, layout.panel_height(), layout.name)
            box = 2 * figures.ELLIPSE_REACH * layout.pixels_per_cm
            self.assertLess(box, layout.panel_width, layout.name)

    def test_each_layout_draws_every_cloud_with_200_dots_inside_its_panels_box(self) -> None:
        """Count the drawn dots, and compare each dot's place with its plot's box."""
        figures = load_script()
        for layout in figures.SHAPES_LAYOUTS:
            svg = figures.covariance_shapes_figure(layout).svg()
            dots = drawn_circles(svg, 'pair')
            self.assertEqual(len(dots), len(figures.SHAPES) * CLOUD_PAIR_COUNT, layout.name)
            for index in range(len(figures.SHAPES)):
                plot = layout.plot(index)
                half = figures.ELLIPSE_REACH * plot.pixels_per_cm
                for drawn in dots[index * CLOUD_PAIR_COUNT:(index + 1) * CLOUD_PAIR_COUNT]:
                    self.assertLess(abs(drawn.x - plot.origin.x), half, layout.name)
                    self.assertLess(abs(drawn.y - plot.origin.y), half, layout.name)

    def test_each_layout_draws_an_ellipse_for_three_shapes_and_a_line_for_the_flat_one(
            self) -> None:
        """Count the rings, and measure the flat shape's line through its plot's middle."""
        figures = load_script()
        for layout in figures.SHAPES_LAYOUTS:
            svg = figures.covariance_shapes_figure(layout).svg()
            self.assertEqual(svg.count('<path class="ring" d="M'), 3, layout.name)
            lines = points_of_each_path(svg, 'flat-ellipse')
            self.assertEqual(len(lines), 1, layout.name)
            start, end = lines[0]
            # As far right as up, through the middle of the last panel
            plot = layout.plot(len(figures.SHAPES) - 1)
            self.assertAlmostEqual(end.x - start.x, start.y - end.y, delta=4 * ROUNDING)
            self.assertAlmostEqual((start.x + end.x) / 2, plot.origin.x, delta=2 * ROUNDING)

    def test_each_arrow_leads_from_the_mean_to_the_ellipse_of_its_panel(self) -> None:
        """Check each arrow's start, and that its tip lies one standard deviation out."""
        figures = load_script()
        for layout in figures.SHAPES_LAYOUTS:
            svg = figures.covariance_shapes_figure(layout).svg()
            arrows = points_of_each_path(svg, 'semi-axis')
            expected = [(index, shape) for index, shape in enumerate(figures.SHAPES)
                        for _ in figures.semi_axes(shape.covariance)]
            self.assertEqual(len(arrows), len(expected), layout.name)
            self.assertEqual(len(arrows), 7)
            for (start, tip), (index, shape) in zip(arrows, expected):
                plot = layout.plot(index)
                self.assertLess(distance_between(start, plot.origin), 2 * ROUNDING, shape.name)
                end = in_centimeters(figures, plot, tip.x, tip.y)
                if shape.name == 'Flat':
                    self.assertAlmostEqual(math.hypot(end.x, end.y), math.sqrt(10), delta=0.02)
                else:
                    self.assertAlmostEqual(
                        figures.mahalanobis_distance(shape.covariance, end), 1, delta=0.02,
                        msg=f'{shape.name} {layout.name}')

    def test_each_layout_names_the_shapes_and_writes_matrix_and_arrow_lengths_under_them(
            self) -> None:
        """Count each name and the lines under the plots, and compare their places."""
        figures = load_script()
        for layout in figures.SHAPES_LAYOUTS:
            svg = figures.covariance_shapes_figure(layout).svg()
            texts = drawn_texts(svg)
            for shape in figures.SHAPES:
                self.assertEqual(texts.count(shape.name), 1, f'{shape.name} {layout.name}')
                name = text_position(svg, shape.name)
                lengths = text_position(svg, EXPECTED_ARROW_LENGTHS[shape.name]) if (
                    shape.name in ('Round', 'Flat')) else None
                if lengths is not None:
                    self.assertEqual(lengths.x, name.x, shape.name)
                    self.assertGreater(lengths.y, name.y, shape.name)
            # Round and Turned share their two variances, and two shapes have the same lengths
            self.assertEqual(texts.count('arrows: 2.83, 1.41 cm'), 2, layout.name)
            self.assertEqual(texts.count('Σ ='), len(figures.SHAPES), layout.name)
            self.assertEqual(texts.count('cm²'), len(figures.SHAPES), layout.name)
            numbers = [text for text in texts if re.fullmatch(r'\d', text)]
            self.assertEqual(numbers, [f'{value:g}' for shape in figures.SHAPES
                                       for value in (shape.covariance.xx, shape.covariance.xy,
                                                     shape.covariance.xy, shape.covariance.yy)],
                             layout.name)

    def test_only_the_wide_layout_has_the_note_of_each_shape(self) -> None:
        """Search both layouts' texts for each shape's note."""
        figures = load_script()
        narrow, wide = (drawn_texts(figures.covariance_shapes_figure(layout).svg())
                        for layout in figures.SHAPES_LAYOUTS)
        for shape in figures.SHAPES:
            self.assertNotIn(shape.note, narrow)
            self.assertEqual(wide.count(shape.note), 1, shape.name)

    def test_shapes_caption_says_that_the_dots_are_constructed_examples(self) -> None:
        """Read the caption's first sentence, and count the shapes."""
        caption = load_script().covariance_shapes_caption()
        self.assertTrue(caption.startswith(
            'Four clouds of 200 constructed example positions: the script places the dots so '
            'that each cloud has exactly the covariance matrix under it.'))
        self.assertEqual(len(load_script().SHAPES), 4)

    def test_shapes_title_gives_each_shapes_matrix(self) -> None:
        """Read the title's values of the stretched and of the flat shape."""
        title = load_script().covariance_shapes_title()
        self.assertIn('Stretched with the variances 8 and 2 cm² and the covariance 0 cm²', title)
        self.assertIn('Flat with the variances 5 and 5 cm² and the covariance 5 cm²', title)


class TestRobotEllipseFigures(unittest.TestCase):
    """The figures of the robot's example: its path, the distance, the shares and the width."""

    def test_positions_a_and_b_lie_2_83_cm_from_the_mean_at_the_distances_1_and_2(self) -> None:
        """Check A and B against the page's two bullets."""
        figures = load_script()
        covariance = figures.EXAMPLE_COVARIANCE
        a, b = figures.POSITION_A, figures.POSITION_B
        self.assertAlmostEqual(math.hypot(*a), math.sqrt(8))
        self.assertAlmostEqual(math.hypot(*b), math.sqrt(8))
        self.assertAlmostEqual(figures.mahalanobis_distance(covariance, a), 1)
        self.assertAlmostEqual(figures.mahalanobis_distance(covariance, b), 2)
        page = PAGE.read_text(encoding='utf-8')
        self.assertIn(f'- **{figures.position_text("A", a)}:**', page)
        self.assertIn(f'- **{figures.position_text("B", b)}:**', page)
        self.assertIn('So A has $d = \\sqrt 8 / \\sqrt 8 = 1$ and lies on the first ellipse.',
                      page)
        self.assertIn('So B has $d = \\sqrt 8 / \\sqrt 2 = 2$ and lies on the second ellipse.',
                      page)

    def test_three_figures_show_the_robots_cloud_on_one_plot_with_the_shapes_reach(self) -> None:
        """Compare every drawn dot with the robot's pairs on the plot, inside the drawing."""
        figures = load_script()
        plot = figures.ELLIPSE_PLOT
        self.assertEqual((plot.high_x, plot.high_y, -plot.low), (figures.ELLIPSE_REACH,) * 3)
        for drawing in (figures.covariance_path_figure(), figures.covariance_distance_figure(),
                        figures.covariance_shares_figure()):
            svg = drawing.svg()
            dots = drawn_circles(svg, 'pair') + drawn_circles(svg, 'pair-open')
            expected = [plot.at(pair.x, pair.y) for pair in figures.robot_pairs()]
            self.assertEqual(len(dots), len(expected), drawing.name)
            for drawn in dots:
                self.assertTrue(any(distance_between(drawn, point) < 2 * ROUNDING
                                    for point in expected), drawing.name)
                self.assertTrue(0 < drawn.x < drawing.width and 0 < drawn.y < drawing.height,
                                drawing.name)

    def test_path_figure_leads_the_path_at_45_degrees_to_the_estimated_position(self) -> None:
        """Measure the driven path's end and slope, and the direction of the path ahead."""
        figures = load_script()
        plot = figures.ELLIPSE_PLOT
        svg = figures.covariance_path_figure().svg()
        start, end = path_points(svg, 'path-driven')
        self.assertLess(distance_between(end, plot.origin), 2 * ROUNDING)
        self.assertAlmostEqual(end.x - start.x, start.y - end.y, delta=2 * ROUNDING)
        self.assertLess(start.x, end.x)
        ahead_start, ahead_end = path_points(svg, 'path-ahead')
        self.assertLess(distance_between(ahead_start, plot.origin), 2 * ROUNDING)
        self.assertGreater(ahead_end.x, ahead_start.x)
        self.assertLess(ahead_end.y, ahead_start.y)

    def test_path_figure_marks_a_at_the_end_of_the_long_arrow_and_of_the_triangle(self) -> None:
        """Check A's dot, the two arrows' tips and the triangle of 2 cm along x and y."""
        figures = load_script()
        plot = figures.ELLIPSE_PLOT
        svg = figures.covariance_path_figure().svg()
        place = plot.at(figures.POSITION_A.x, figures.POSITION_A.y)
        points = drawn_circles(svg, 'point')
        self.assertEqual(len(points), 2)
        self.assertLess(distance_between(points[0], place), 2 * ROUNDING)
        self.assertLess(distance_between(points[1], plot.origin), 2 * ROUNDING)
        arrows = points_of_each_path(svg, 'semi-axis')
        self.assertEqual(len(arrows), 2)
        self.assertLess(distance_between(arrows[0][1], place), 2 * ROUNDING)
        short_end = in_centimeters(figures, plot, arrows[1][1].x, arrows[1][1].y)
        self.assertAlmostEqual(short_end.x, -1, delta=0.01)
        self.assertAlmostEqual(short_end.y, 1, delta=0.01)
        triangle = first_match(r'<path class="reference" d="M([\d.]+),([\d.]+) H([\d.]+) '
                               r'V([\d.]+)"/>', svg)
        start_x, start_y, corner_x, end_y = (float(value) for value in triangle.groups())
        self.assertEqual((start_x, start_y), (plot.origin.x, plot.origin.y))
        self.assertAlmostEqual(corner_x, place.x, delta=ROUNDING)
        self.assertAlmostEqual(end_y, place.y, delta=ROUNDING)
        self.assertAlmostEqual((corner_x - start_x) / plot.pixels_per_cm, 2, delta=0.01)
        self.assertAlmostEqual((start_y - end_y) / plot.pixels_per_cm, 2, delta=0.01)

    def test_path_figure_labels_what_the_page_tells_the_reader_to_trace(self) -> None:
        """Count each expected label in the drawing's texts."""
        texts = drawn_texts(load_script().covariance_path_figure().svg())
        # Each leg of the triangle and the scale bar are 2 cm long
        for label, count in (('A', 1), ('2 cm', 3), ('estimated position', 1),
                             ('drove less far', 1), ('path from the start,', 1),
                             ('at 45° to the x axis', 1), ('x', 1), ('y', 1)):
            self.assertEqual(texts.count(label), count, label)

    def test_path_caption_gives_both_semi_axes_and_the_two_errors_covariance(self) -> None:
        """Read the caption's sentences on the dots, the two lengths and the place A."""
        caption = load_script().covariance_path_caption()
        self.assertIn('Each small dot is a place where the robot stopped in one of 200 drives, '
                      'as constructed examples. The large dot is the estimated position, the '
                      'mean of the cloud.', caption)
        self.assertIn('2.83 cm along the path and 1.41 cm across the path. The error along the '
                      'path and the error across the path have the covariance 0.', caption)
        self.assertTrue(caption.endswith('A is the place of a robot that drove 2.83 cm farther '
                                         'than estimated. Example values.'))

    def test_distance_figure_draws_a_and_b_on_the_dashed_circle_and_on_their_ellipses(
            self) -> None:
        """Check the two dots, the circle's radius and the labels with the distances."""
        figures = load_script()
        plot = figures.ELLIPSE_PLOT
        svg = figures.covariance_distance_figure().svg()
        circle = first_match(r'<circle class="reference" cx="([\d.]+)" cy="([\d.]+)" '
                             r'r="([\d.]+)"/>', svg)
        self.assertEqual((float(circle[1]), float(circle[2])), (plot.origin.x, plot.origin.y))
        radius = float(circle[3])
        self.assertAlmostEqual(radius / plot.pixels_per_cm, math.sqrt(8), delta=0.01)
        dots = drawn_circles(svg, 'point')
        self.assertEqual(len(dots), 3)
        for drawn, distance in zip(dots, (1, 2)):
            self.assertAlmostEqual(distance_between(drawn, plot.origin), radius,
                                   delta=4 * ROUNDING)
            position = in_centimeters(figures, plot, drawn.x, drawn.y)
            self.assertAlmostEqual(
                figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE, position), distance,
                delta=0.01)
        self.assertEqual(dots[2], plot.origin)
        texts = drawn_texts(svg)
        # Each of the first two distances stands at its ellipse and at its position
        for label, count in (('A = (2, 2) cm', 1), ('B = (2, −2) cm', 1), ('d = 1', 2),
                             ('d = 2', 2), ('d = 3', 1), ('dashed circle:', 1),
                             ('2.83 cm from the mean', 1)):
            self.assertEqual(texts.count(label), count, label)

    def test_distance_and_shares_figures_draw_the_three_ellipses_and_values_every_2_cm(
            self) -> None:
        """Count the rings, the axes' numbers and the axes' names in both drawings."""
        figures = load_script()
        for drawing in (figures.covariance_distance_figure(), figures.covariance_shares_figure()):
            svg = drawing.svg()
            self.assertEqual(svg.count('<path class="ring" d="M'), 3, drawing.name)
            texts = drawn_texts(svg)
            # Once along each axis
            for value in ('−6', '−4', '−2', '2', '4', '6'):
                self.assertEqual(texts.count(value), 2, f'{value} {drawing.name}')
            self.assertEqual(texts.count('ex in cm'), 1, drawing.name)
            self.assertEqual(texts.count('ey in cm'), 1, drawing.name)

    def test_shares_figure_lists_the_models_share_of_each_ellipse_outside_the_ellipses(
            self) -> None:
        """Check the list's lines from the innermost ellipse outward, in the free corner."""
        figures = load_script()
        plot = figures.ELLIPSE_PLOT
        drawing = figures.covariance_shares_figure()
        svg = drawing.svg()
        heights = []
        for label in EXPECTED_SHARE_LABELS:
            position = text_position(svg, label)
            start = in_centimeters(figures, plot, position.x, position.y)
            self.assertGreater(
                figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE, start), 3, label)
            self.assertLess(position.x + len(label) * figures.TEXT_SIZE * figures.CHARACTER_WIDTH,
                            drawing.width, label)
            self.assertLess(position.y, drawing.height, label)
            heights.append(position.y)
        self.assertEqual(heights, sorted(heights))
        self.assertEqual([''.join(span.content for span in figures.share_label_spans(multiple))
                          for multiple in figures.STANDARD_DEVIATIONS], EXPECTED_SHARE_LABELS)

    def test_shares_figure_fills_the_dots_within_the_first_ellipse_and_leaves_the_others_open(
            self) -> None:
        """Count the filled and the open dots, and compute each dot's distance."""
        figures = load_script()
        plot = figures.ELLIPSE_PLOT
        svg = figures.covariance_shares_figure().svg()
        filled, opened = drawn_circles(svg, 'pair'), drawn_circles(svg, 'pair-open')
        self.assertEqual(len(filled), EXPECTED_COUNTS_WITHIN[0])
        self.assertEqual(len(opened), CLOUD_PAIR_COUNT - EXPECTED_COUNTS_WITHIN[0])
        # A dot's position has one decimal, so a dot near the ellipse may round across it
        for dots, inside in ((filled, True), (opened, False)):
            for drawn in dots:
                distance = figures.mahalanobis_distance(
                    figures.EXAMPLE_COVARIANCE, in_centimeters(figures, plot, drawn.x, drawn.y))
                self.assertEqual(distance < 1.01 if inside else distance > 0.99, True)
        rules = dict(figures.ELLIPSE_RULES)
        self.assertIn('stroke:', rules['.lv-math .lv-fig .pair-open'])

    def test_shares_caption_gives_the_models_shares_and_the_clouds_counts(self) -> None:
        """Read the caption's sentences with the three shares and the three counts."""
        caption = load_script().covariance_shares_caption().replace(' ', ' ')
        self.assertIn("The list gives the model's share for each: the probability that a "
                      'jointly normal position lies within that distance, 39.3 %, 86.5 % and '
                      "98.9 %. Of the cloud's 200 example positions, 73, 176 and 197 lie "
                      'inside.', caption)
        self.assertTrue(caption.endswith('The filled dots are those within <em>d</em> ≤ 1.'))

    def test_rightmost_point_lies_on_the_ellipse_one_sigma_of_x_from_the_mean(self) -> None:
        """Compare the point with its formula, its distance 1 and the ellipse's sampled reach."""
        figures = load_script()
        covariance = figures.EXAMPLE_COVARIANCE
        point = figures.rightmost_point(covariance)
        self.assertAlmostEqual(point.x, math.sqrt(5))
        self.assertAlmostEqual(point.y, 3 / math.sqrt(5))
        self.assertAlmostEqual(figures.mahalanobis_distance(covariance, point), 1)
        farthest = max(figures.point_in_direction(covariance, 1, degrees).x
                       for degrees in range(360))
        self.assertAlmostEqual(point.x, farthest, delta=ELLIPSE_SAMPLING_TOLERANCE)

    def test_axes_figure_draws_each_semi_axis_from_the_mean_to_its_eigenvector_end(self) -> None:
        """Read both drawn lines: each starts at the plot's middle and ends as expected, in cm."""
        figures = load_script()
        plot = figures.AXES_PLOT
        svg = figures.covariance_axes_figure().svg()
        semi_axes = re.findall(r'class="semi-axis" d="M([\d.]+),([\d.]+) L([\d.]+),([\d.]+)"', svg)
        expected_ends = [(2, 2), (-1, 1)]  # cm: √8 along (1, 1) and √2 along (−1, 1)
        self.assertEqual(len(semi_axes), len(expected_ends))
        for (start_x, start_y, end_x, end_y), expected in zip(semi_axes, expected_ends):
            self.assertEqual((float(start_x), float(start_y)), (plot.origin.x, plot.origin.y))
            end = in_centimeters(figures, plot, float(end_x), float(end_y))
            self.assertAlmostEqual(end.x, expected[0], delta=ROUNDING / plot.pixels_per_cm)
            self.assertAlmostEqual(end.y, expected[1], delta=ROUNDING / plot.pixels_per_cm)

    def test_axes_figure_touches_the_ellipse_with_a_dashed_line_at_plus_and_minus_sigma_of_x(
            self) -> None:
        """Check the two dashed lines, the dimension between them and the two marked points."""
        figures = load_script()
        plot = figures.AXES_PLOT
        svg = figures.covariance_axes_figure().svg()
        lines = re.findall(r'<path class="reference" d="M([\d.]+),[\d.]+ V[\d.]+"/>', svg)
        half_width = math.sqrt(figures.EXAMPLE_COVARIANCE.xx)
        self.assertEqual(len(lines), 2)
        for line_x, side in zip(lines, (-1, 1)):
            self.assertAlmostEqual((float(line_x) - plot.origin.x) / plot.pixels_per_cm,
                                   side * half_width, delta=0.01)
        dimension = first_match(r'<path class="dimension-line" d="M([\d.]+),\S+ v8 M\S+ '
                                r'H([\d.]+) ', svg)
        self.assertEqual(dimension[1], lines[0])
        self.assertEqual(dimension[2], lines[1])
        # The rightmost point's dot is drawn before the mean's
        rightmost_dot, mean_dot = drawn_circles(svg, 'point')
        self.assertEqual(mean_dot, plot.origin)
        rightmost = in_centimeters(figures, plot, rightmost_dot.x, rightmost_dot.y)
        self.assertAlmostEqual(rightmost.x, half_width, delta=0.01)
        crossing = in_centimeters(figures, plot, *drawn_point(svg, 'open-point'))
        self.assertAlmostEqual(crossing.x, 4 / math.sqrt(5), delta=0.01)
        self.assertAlmostEqual(crossing.y, 0, delta=0.01)
        for point in (rightmost, crossing):
            self.assertAlmostEqual(
                figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE, point), 1, delta=0.01)

    def test_axes_figure_labels_the_semi_axes_the_width_and_the_two_points(self) -> None:
        """Count each expected label in the drawing's texts."""
        texts = drawn_texts(load_script().covariance_axes_figure().svg())
        for label in ('2.83 cm', '1.41 cm', 'width along x: 2 · 2.24 cm', 'rightmost point:',
                      'ex = 2.24 cm', 'crossing of', 'the x axis:', 'ex = 1.79 cm', 'ex in cm',
                      'ey in cm'):
            self.assertEqual(texts.count(label), 1, label)

    def test_axes_caption_marks_each_rounded_root_as_approximate(self) -> None:
        """Count the two rounded roots in the caption, and search it for an equals sign in cm."""
        caption = load_script().covariance_axes_caption()
        for rounded_root in ('√5 cm ≈ 2.24 cm', '4/√5 cm ≈ 1.79 cm'):
            self.assertEqual(caption.count(rounded_root), 1, rounded_root)
        self.assertNotIn(' cm = ', caption)

    def test_titles_of_the_robots_figures_give_their_values(self) -> None:
        """Read the values in the titles of the path, the distance and the axes figure."""
        figures = load_script()
        self.assertIn('reaches 2.83 cm along the path and 1.41 cm across it.',
                      figures.covariance_path_title())
        self.assertIn('A = (2, 2) cm lies on the circle and on the first ellipse, B = (2, −2) cm '
                      'on the circle and on the second ellipse',
                      figures.covariance_distance_title())
        self.assertIn('two dashed vertical lines 2.24 cm from the mean',
                      figures.covariance_axes_title())
        self.assertTrue(figures.covariance_axes_title().endswith('at 1.79 cm'))


class TestNormalDistribution(unittest.TestCase):
    """One drawing function draws the bell of any normal distribution and the simulated IMU's."""

    def labels_of_both_bells(self) -> List[Any]:
        """Return the labels of the general bell and of the bell of the simulated IMU's noise."""
        figures = load_script()
        return [figures.general_bell_labels(), figures.simulated_noise_bell_labels()]

    def test_each_bell_ends_each_bracket_at_its_standard_deviations(self) -> None:
        """Compare each bracket's two ends with its multiple of the standard deviation."""
        figures = load_script()
        for labels in self.labels_of_both_bells():
            svg = figures.normal_distribution_figure(labels).svg()
            brackets = re.findall(
                r'class="share-bracket" d="M([\d.]+),\S+ V\S+ H\S+ M\S+ H([\d.]+) ', svg)
            self.assertEqual(len(brackets), len(figures.STANDARD_DEVIATIONS), labels.name)
            for multiple, (left, right) in zip(figures.STANDARD_DEVIATIONS, brackets):
                half = multiple * figures.BELL_PIXELS_PER_SIGMA
                self.assertAlmostEqual(float(left), figures.BELL_CENTER_X - half, delta=ROUNDING)
                self.assertAlmostEqual(float(right), figures.BELL_CENTER_X + half, delta=ROUNDING)

    def test_general_bell_labels_its_brackets_with_the_shares_of_the_area(self) -> None:
        """Count each expected share in the drawing, and compare the computed shares."""
        figures = load_script()
        svg = figures.normal_distribution_figure(figures.general_bell_labels()).svg()
        for share in EXPECTED_NORMAL_SHARES:
            self.assertEqual(svg.count(f'>{share}</text>'), 1, share)
        self.assertEqual(figures.normal_shares(), EXPECTED_NORMAL_SHARES)

    def test_simulated_noise_bell_labels_its_brackets_with_the_noise_at_their_ends(self) -> None:
        """Build the three intervals from the constant, and count each in the drawing."""
        figures = load_script()
        svg = figures.normal_distribution_figure(figures.simulated_noise_bell_labels()).svg()
        intervals = [f'±{multiple * figures.SIMULATED_IMU_NOISE_SIGMA:.3f}'
                     for multiple in figures.STANDARD_DEVIATIONS]
        self.assertEqual(intervals, EXPECTED_NOISE_INTERVALS)
        for interval in intervals:
            self.assertEqual(svg.count(f'>{interval}</text>'), 1, interval)
        for share in EXPECTED_NORMAL_SHARES:
            self.assertNotIn(share, svg)

    def test_general_bell_names_its_axis_x_from_the_mean_minus_3_sigma_to_plus_3_sigma(
            self) -> None:
        """Check the label under each standard deviation, the curve's name and the axis' name."""
        figures = load_script()
        texts = drawn_texts(figures.normal_distribution_figure(
            figures.general_bell_labels()).svg())
        for label in EXPECTED_GENERAL_TICKS + ['p(x)', 'x']:
            self.assertEqual(texts.count(label), 1, label)

    def test_simulated_noise_bell_gives_each_standard_deviation_in_rad_per_s(self) -> None:
        """Check the two lines under each standard deviation and the axis' name."""
        figures = load_script()
        texts = drawn_texts(figures.normal_distribution_figure(
            figures.simulated_noise_bell_labels()).svg())
        for label in EXPECTED_SIGMA_TICKS + EXPECTED_NOISE_TICKS + ['noise n in rad/s']:
            # The middle has a 0 in both lines
            self.assertEqual(texts.count(label), 2 if label == '0' else 1, label)
        self.assertNotIn('p(n)', texts)
        self.assertEqual(figures.SIMULATED_IMU_NOISE_SIGMA, float(EXPECTED_NOISE_TICKS[-3]))

    def test_each_bell_writes_each_label_under_the_tick_of_its_standard_deviation(self) -> None:
        """Compare the x of each tick's label with the place of its standard deviation."""
        figures = load_script()
        for labels, ticks in zip(self.labels_of_both_bells(),
                                 (EXPECTED_GENERAL_TICKS, EXPECTED_SIGMA_TICKS)):
            svg = figures.normal_distribution_figure(labels).svg()
            positions = re.findall(r'<text x="([\d.]+)" y="([\d.]+)" text-anchor="middle">(.*?)'
                                   r'</text>', svg)
            by_label = {re.sub(r'<[^>]+>', '', markup): float(x) for x, _, markup in positions}
            for multiple, label in zip(range(-3, 4), ticks):
                self.assertAlmostEqual(
                    by_label[label],
                    figures.BELL_CENTER_X + multiple * figures.BELL_PIXELS_PER_SIGMA,
                    delta=ROUNDING, msg=label)

    def test_both_bells_have_the_same_curve_bands_and_brackets(self) -> None:
        """Compare the two drawings' paths: one function draws both, only the labels differ."""
        figures = load_script()
        general, simulated = (figures.normal_distribution_figure(labels).svg()
                              for labels in self.labels_of_both_bells())
        for css_class in ('noise-band', 'band-edge', 'noise-curve', 'tick'):
            paths = re.findall(rf'<path class="{css_class}" d="([^"]+)"', general)
            self.assertTrue(paths, css_class)
            self.assertEqual(paths, re.findall(rf'<path class="{css_class}" d="([^"]+)"',
                                               simulated), css_class)
        self.assertEqual(len(re.findall(r'class="share-bracket"', general)),
                         len(re.findall(r'class="share-bracket"', simulated)))

    def test_bells_have_different_names_for_their_two_pages(self) -> None:
        """Read the two drawings' names and a phrase of each title."""
        general, simulated = self.labels_of_both_bells()
        self.assertEqual((general.name, simulated.name),
                         ('math-normal-distribution', 'imu-noise-normal'))
        self.assertIn('with the shares 68.3 %, 95.4 % and 99.7 % of the area', general.title)
        self.assertIn('within ±0.005, ±0.010 and ±0.015 rad/s', simulated.title)

    def test_mean_plus_sigmas_writes_the_mean_alone_and_with_a_multiple_of_sigma(self) -> None:
        """Read the labels of minus three to three standard deviations."""
        figures = load_script()
        self.assertEqual([''.join(span.content for span in figures.mean_plus_sigmas(multiple))
                          for multiple in range(-3, 4)], EXPECTED_GENERAL_TICKS)

    def test_general_bells_caption_gives_each_bracket_as_a_share_of_the_area(self) -> None:
        """Read the Probability include's caption: the brackets and the area shares they span."""
        text = (ROOT / 'includes' / PROBABILITY_INCLUDE_NAME).read_text(encoding='utf-8')
        self.assertIn('<figcaption>Each bracket under the axis spans one, two or three standard '
                      'deviations on both sides of the mean. Its number is the share of the area '
                      "under the curve between the bracket's ends.</figcaption>", text)

    def test_simulated_noise_caption_gives_the_three_shares_with_their_intervals(self) -> None:
        """Read the caption's standard deviation and its sentences on the three shares."""
        caption = load_script().simulated_noise_caption().replace(' ', ' ')
        self.assertIn('the standard deviation σ = 0.005 rad/s.', caption)
        self.assertIn('Within each interval lies its share of the noise values: 68.3 % within '
                      '±0.005 rad/s, 95.4 % within ±0.010 rad/s and 99.7 % within ±0.015 rad/s. '
                      "Each interval contains the smaller ones, so the three shares don't add "
                      'up.', caption)

    def test_simulated_noise_caption_keeps_each_share_with_its_percent_sign(self) -> None:
        """Count the non-breaking spaces before a percent sign, and search for a breaking one."""
        caption = load_script().simulated_noise_caption()
        self.assertNotRegex(caption, r'\d %')
        self.assertEqual(caption.count(' %'), 3)

    def test_probability_page_gives_the_shares_and_the_bracket_that_the_bell_draws(self) -> None:
        """Look for the computed shares in two sentences of the Probability page."""
        figures = load_script()
        one, two, three = figures.normal_shares()
        page = PROBABILITY_PAGE.read_text(encoding='utf-8')
        self.assertIn(f'{one} of the values lie within one standard deviation of the mean, '
                      f'between $\\mu - \\sigma$ and $\\mu + \\sigma$, {two} within two and '
                      f'{three} within three.', page)
        self.assertIn('Trace the bracket from $\\mu - \\sigma$ to $\\mu + \\sigma$: the area '
                      f'above that interval holds about {one} of the total probability.', page)

    def test_noise_page_gives_the_simulated_imus_standard_deviation_as_the_bell_does(
            self) -> None:
        """Look for the script's standard deviation in two sentences of the noise page."""
        sigma = load_script().SIMULATED_IMU_NOISE_SIGMA
        page = PAGE.read_text(encoding='utf-8')
        self.assertIn(f'with the standard deviation $\\sigma$ = {sigma} rad/s. The noise value '
                      'runs along the bottom.', page)
        self.assertIn(f'Trace the curve from 0 out to ±{sigma} rad/s:', page)

    def test_bell_height_at_one_standard_deviation_is_the_peak_times_e_to_minus_a_half(
            self) -> None:
        """Evaluate the height at one standard deviation."""
        figures = load_script()
        self.assertAlmostEqual(figures.bell_height(1), figures.BELL_PEAK * math.exp(-0.5))

    def test_bell_band_spans_its_standard_deviations_on_both_sides(self) -> None:
        """Read where the band's path of two standard deviations starts and ends."""
        figures = load_script()
        path = figures.bell_band(2)
        half = 2 * figures.BELL_PIXELS_PER_SIGMA
        self.assertTrue(path.startswith(
            f'M{figures.BELL_CENTER_X - half:.1f},{figures.BELL_BASE_Y} '))
        self.assertTrue(path.endswith(
            f' L{figures.BELL_CENTER_X + half:.1f},{figures.BELL_BASE_Y} z'))


class TestRotationAxisAngle(unittest.TestCase):
    """The example rotation of the Quaternions page's opening, and what its figure draws."""

    def test_example_axis_has_the_length_1(self) -> None:
        axis = load_script().EXAMPLE_AXIS
        self.assertAlmostEqual(dot(axis, axis), 1)

    def test_example_axis_lies_along_no_coordinate_axis(self) -> None:
        figures = load_script()
        for name, coordinate_axis in figures.COORDINATE_AXES.items():
            across = cross(figures.EXAMPLE_AXIS, coordinate_axis)
            tilt = math.degrees(math.asin(math.sqrt(dot(across, across))))
            self.assertGreater(tilt, VISIBLE_TILT, name)

    def test_page_formulas_quaternion_turns_the_first_arrow_to_the_second(self) -> None:
        figures = load_script()
        half_angle = math.radians(figures.EXAMPLE_ANGLE) / 2
        axis = figures.EXAMPLE_AXIS
        quaternion = Quaternion(axis.x * math.sin(half_angle), axis.y * math.sin(half_angle),
                                axis.z * math.sin(half_angle), math.cos(half_angle))
        before = figures.direction_across(axis, figures.EXAMPLE_START)
        after = figures.direction_across(axis, figures.EXAMPLE_START + figures.EXAMPLE_ANGLE)
        for turned, drawn in zip(turned_by_quaternion(quaternion, before), after):
            self.assertAlmostEqual(turned, drawn)

    def test_arc_points_of_a_span_below_one_step_are_its_two_ends(self) -> None:
        figures = load_script()
        radius, first, last = 1, 0, figures.ARC_STEP / 5
        self.assertEqual(figures.arc_points(radius, first, last),
                         [figures.projected_rotation_point(first, radius),
                          figures.projected_rotation_point(last, radius)])

    def test_arrow_before_ends_at_v_and_arrow_after_ends_at_v_prime(self) -> None:
        figures = load_script()
        svg = figures.rotation_axis_angle_figure().svg()
        for css_class, degrees in (('arrow-before', figures.EXAMPLE_START),
                                   ('arrow-after',
                                    figures.EXAMPLE_START + figures.EXAMPLE_ANGLE)):
            start, end = path_points(svg, css_class)
            self.assertEqual(start, figures.ROTATION_VIEW.origin)
            expected = figures.projected_rotation_point(degrees, figures.EXAMPLE_ARROW_LENGTH)
            self.assertLess(distance_between(end, expected), 2 * ROUNDING, css_class)

    def test_only_the_arrow_before_the_rotation_is_dashed(self) -> None:
        rules = dict(load_script().ROTATION_RULES)
        self.assertIn('stroke-dasharray', rules['.lv-math .lv-fig .arrow-before'])
        self.assertNotIn('stroke-dasharray', rules['.lv-math .lv-fig .arrow-after'])

    def test_axis_arrow_ends_at_the_tip_of_n(self) -> None:
        figures = load_script()
        start, end = path_points(figures.rotation_axis_angle_figure().svg(), 'axis-arrow')
        self.assertEqual(start, figures.ROTATION_VIEW.origin)
        tip = figures.ROTATION_VIEW.project(figures.EXAMPLE_AXIS)
        self.assertLess(distance_between(end, tip), 2 * ROUNDING)

    def test_shaded_plane_is_a_closed_line_through_the_tips_of_both_arrows(self) -> None:
        svg = load_script().rotation_axis_angle_figure().svg()
        self.assertRegex(svg, r'<path class="rotation-plane" d="[^"]+ z"/>')
        boundary = path_points(svg, 'rotation-plane')
        for css_class in ('arrow-before', 'arrow-after'):
            tip = path_points(svg, css_class)[-1]
            nearest = min(distance_between(tip, point) for point in boundary)
            self.assertLess(nearest, 2 * ROUNDING, css_class)

    def test_opposite_plane_boundary_points_have_the_origin_as_their_midpoint(self) -> None:
        figures = load_script()
        boundary = path_points(figures.rotation_axis_angle_figure().svg(), 'rotation-plane')[:-1]
        center = figures.ROTATION_VIEW.origin
        half = len(boundary) // 2
        for point, opposite in zip(boundary[:half], boundary[half:]):
            middle = Point((point.x + opposite.x) / 2, (point.y + opposite.y) / 2)
            self.assertLess(distance_between(middle, center), 2 * ROUNDING)

    def test_curved_arrow_starts_on_the_first_arrow_and_its_tip_lies_on_the_second(self) -> None:
        figures = load_script()
        svg = figures.rotation_axis_angle_figure().svg()
        arc = path_points(svg, 'angle-arc')
        share = figures.ANGLE_ARROW_RADIUS / figures.EXAMPLE_ARROW_LENGTH
        for drawn, css_class in ((arc[0], 'arrow-before'), (arc[-1], 'arrow-after')):
            start, end = path_points(svg, css_class)
            on_shaft = Point(start.x + share * (end.x - start.x),
                             start.y + share * (end.y - start.y))
            self.assertLess(distance_between(drawn, on_shaft), 3 * ROUNDING, css_class)

    def test_curved_arrow_bends_away_from_the_origin(self) -> None:
        """Check that the arc's middle lies across the line between its ends from the origin."""
        figures = load_script()
        arc = path_points(figures.rotation_axis_angle_figure().svg(), 'angle-arc')
        self.assertGreater(len(arc), 2)
        origin_side = signed_distance(figures.ROTATION_VIEW.origin, arc[0], arc[-1])
        middle_side = signed_distance(arc[len(arc) // 2], arc[0], arc[-1])
        self.assertLess(origin_side * middle_side, 0)
        self.assertGreater(abs(middle_side), VISIBLE_BEND)

    def test_curved_arrow_runs_counterclockwise_because_n_points_at_the_viewer(self) -> None:
        figures = load_script()
        self.assertGreater(figures.ROTATION_VIEW.toward_viewer(figures.EXAMPLE_AXIS), 0)
        center = figures.ROTATION_VIEW.origin
        arc = path_points(figures.rotation_axis_angle_figure().svg(), 'angle-arc')
        # The drawing's y points down, so a negative cross product is a counterclockwise step
        for first, second in zip(arc, arc[1:]):
            self.assertLess((first.x - center.x) * (second.y - center.y)
                            - (first.y - center.y) * (second.x - center.x), 0)

    def test_curved_arrows_head_has_its_tip_at_the_arcs_end_and_points_along_it(self) -> None:
        figures = load_script()
        svg = figures.rotation_axis_angle_figure().svg()
        before, last = path_points(svg, 'angle-arc')[-2:]
        self.assertGreater(head_direction_cosine(svg, 'angle-head', before, last), ALONG)

    def test_each_straight_arrows_head_has_its_tip_at_the_end_and_points_away_from_the_origin(
            self) -> None:
        svg = load_script().rotation_axis_angle_figure().svg()
        for shaft_class, head_class in (('arrow-before', 'estimate-head'),
                                        ('arrow-after', 'estimate-head'),
                                        ('axis-arrow', 'angle-head')):
            start, end = path_points(svg, shaft_class)
            self.assertGreater(head_direction_cosine(svg, head_class, start, end), ALONG,
                               shaft_class)

    def test_rotation_figure_draws_one_shaft_along_each_positive_coordinate_axis(self) -> None:
        figures = load_script()
        svg = figures.rotation_axis_angle_figure().svg()
        self.assertEqual(sorted(drawn_coordinate_axes(svg, figures.ROTATION_VIEW)),
                         ['x', 'y', 'z'])
        self.assertEqual(len(points_of_each_path(svg, 'axis')), 3)

    def test_each_coordinate_axis_head_has_its_tip_at_the_end_and_points_away_from_the_origin(
            self) -> None:
        figures = load_script()
        svg, view = figures.rotation_axis_angle_figure().svg(), figures.ROTATION_VIEW
        for name, tip in drawn_coordinate_axes(svg, view).items():
            self.assertGreater(head_direction_cosine(svg, 'axis-head', view.origin, tip), ALONG,
                               name)

    def test_each_vectors_name_stands_nearest_to_its_own_arrows_tip(self) -> None:
        svg = load_script().rotation_axis_angle_figure().svg()
        tips = {'v': path_points(svg, 'arrow-before')[-1],
                'v′': path_points(svg, 'arrow-after')[-1],
                'n': path_points(svg, 'axis-arrow')[-1]}
        for name in tips:
            position = name_position(svg, 'vector', name)
            nearest = min(tips, key=lambda other: distance_between(position, tips[other]))
            self.assertEqual(nearest, name)

    def test_each_coordinate_axis_name_stands_nearest_to_its_own_axis_end(self) -> None:
        figures = load_script()
        svg = figures.rotation_axis_angle_figure().svg()
        tips = drawn_coordinate_axes(svg, figures.ROTATION_VIEW)
        for name, tip in tips.items():
            position = name_position(svg, 'variable', name)
            nearest = min(tips, key=lambda other: distance_between(position, tips[other]))
            self.assertEqual(nearest, name)
            self.assertLess(distance_between(position, tip), AXIS_NAME_REACH, name)

    def test_coordinate_axes_end_outside_the_shaded_plane_so_that_none_looks_like_its_radius(
            self) -> None:
        figures = load_script()
        svg, center = figures.rotation_axis_angle_figure().svg(), figures.ROTATION_VIEW.origin
        boundary = path_points(svg, 'rotation-plane')
        for name, tip in drawn_coordinate_axes(svg, figures.ROTATION_VIEW).items():
            reach = max(distance_between(point, center) for point in boundary
                        if abs(signed_distance(point, center, tip)) < CLOSE_TO_THE_AXIS
                        and on_the_same_side(point, tip, center))
            self.assertGreater(distance_between(tip, center), reach + VISIBLE_OVERHANG, name)

    def test_angles_name_stands_beside_the_middle_of_its_arc(self) -> None:
        svg = load_script().rotation_axis_angle_figure().svg()
        arc = path_points(svg, 'angle-arc')
        self.assertLess(distance_between(name_position(svg, 'variable', 'α'),
                                         arc[len(arc) // 2]), ANGLE_NAME_REACH)

    def test_rotation_drawing_is_an_image_that_its_title_names(self) -> None:
        svg = load_script().rotation_axis_angle_figure().svg()
        image = first_match(r'<svg[^>]*>', svg)[0]
        self.assertIn('role="img"', image)
        title_id = first_match(r'aria-labelledby="([^"]+)"', image)[1]
        title = first_match(rf'<title id="{title_id}">([^<]+)</title>', svg)[1]
        self.assertIn('angle α about an axis n', title)
        self.assertIn('v turns to v′', title)

    def test_rotation_caption_says_which_arrow_is_dashed_and_which_is_solid(self) -> None:
        self.assertIn('<strong>v</strong> (dashed) to <strong>v′</strong> (solid)',
                      load_script().rotation_axis_angle_caption())

    def test_rotation_caption_says_that_the_drawing_is_an_example(self) -> None:
        self.assertIn('example', load_script().rotation_axis_angle_caption())


def quaternion_of_angles(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Return the quaternion of a roll, a pitch and a yaw in degrees, by the page's formulas."""
    half_roll, half_pitch, half_yaw = (math.radians(angle) / 2 for angle in (roll, pitch, yaw))
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    return Quaternion(sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                      cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def small_turn_axis(angles: Tuple[float, float, float], which: int) -> Vector3:
    """Return the axis about which a small increase of one of three angles turns a body.

    angles are a roll, a pitch and a yaw in degrees, and which is the index of the angle that
    grows. A small turn by δ about a unit axis n moves a direction b by δ n × b. The sum of
    b × (δ n × b) over the body's three axes is 2 δ n, so its direction is the axis. The
    orientations come from the quaternion of the page's formulas, not from the script.
    """
    raised = list(angles)
    raised[which] += SMALL_ANGLE
    before, after = quaternion_of_angles(*angles), quaternion_of_angles(*raised)
    total = [0.0, 0.0, 0.0]
    for axis in UNIT_AXES:
        start, end = turned_by_quaternion(before, axis), turned_by_quaternion(after, axis)
        moved = Vector3(*(end_part - start_part for start_part, end_part in zip(start, end)))
        total = [part + added for part, added in zip(total, cross(start, moved))]
    length = math.hypot(*total)
    return Vector3(*(part / length for part in total))


def head_direction(corners: List[Point]) -> Point:
    """Return the direction of an arrowhead from the middle of its base to its tip."""
    tip, left, right = corners
    return Point(tip.x - (left.x + right.x) / 2, tip.y - (left.y + right.y) / 2)


def head_middle(corners: List[Point]) -> Point:
    """Return the point halfway between an arrowhead's tip and the middle of its base."""
    tip, left, right = corners
    return Point((2 * tip.x + left.x + right.x) / 4, (2 * tip.y + left.y + right.y) / 4)


class TestGimbalLock(unittest.TestCase):
    """The gimbal figure of the Quaternions page: its rotations, its lines and what it draws."""

    def assert_same_vector(self, first: Vector3, second: Vector3, message: str = '') -> None:
        """Fail unless two vectors agree in each of their three numbers."""
        for first_part, second_part in zip(first, second):
            self.assertAlmostEqual(first_part, second_part, places=9, msg=message)

    def panel_views(self, figures: ModuleType, layout: Any) -> List[Tuple[Any, View]]:
        """Return each panel of a layout with its view."""
        return [(panel, figures.gimbal_view(panel, layout.panel_corner(index)))
                for index, panel in enumerate(figures.GIMBAL_PANELS)]

    def test_turned_follows_the_right_hand_rule(self) -> None:
        """Turn unit axes by a quarter turn about other axes, in both directions."""
        figures = load_script()
        x, y, z = UNIT_AXES
        self.assert_same_vector(figures.turned(x, z, 90), y)
        self.assert_same_vector(figures.turned(y, x, 90), z)
        self.assert_same_vector(figures.turned(x, y, 90), Vector3(0, 0, -1))
        self.assert_same_vector(figures.turned(x, z, -90), Vector3(0, -1, 0))

    def test_turned_leaves_a_vector_along_the_axis_and_turns_another_by_the_angle(self) -> None:
        """Turn a vector along the axis, a tilted vector by 60 degrees and one by 0 degrees."""
        figures = load_script()
        x, _, z = UNIT_AXES
        self.assert_same_vector(figures.turned(Vector3(0, 0, 2.5), z, 77), Vector3(0, 0, 2.5))
        tilted = figures.turned(Vector3(1, 0, 1), z, 60)
        self.assert_same_vector(tilted, Vector3(0.5, math.sqrt(0.75), 1))
        self.assert_same_vector(figures.turned(x, z, 0), x)

    def test_orient_gives_the_rotation_of_the_pages_quaternion_formulas(self) -> None:
        """Check the order roll, pitch, yaw about the fixed axes against the page's box."""
        figures = load_script()
        for angles in ((0, 0, 0), (30, 0, 0), (0, 40, 0), (0, 0, 50), (30, 90, 30),
                       (25, -35, 140), (-170, 80, -20)):
            quaternion = quaternion_of_angles(*angles)
            for axis in UNIT_AXES + (Vector3(0.3, -0.5, 0.8),):
                self.assert_same_vector(figures.Angles(*angles).orient(axis),
                                        turned_by_quaternion(quaternion, axis), str(angles))

    def test_nose_points_straight_down_at_plus_90_and_straight_up_at_minus_90(self) -> None:
        """Orient the nose with both pitches, and look for the page's two sentences."""
        figures = load_script()
        self.assert_same_vector(figures.Angles(0, 90, 0).orient(figures.BODY_NOSE),
                                Vector3(0, 0, -1))
        self.assert_same_vector(figures.Angles(0, -90, 0).orient(figures.BODY_NOSE),
                                Vector3(0, 0, 1))
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        self.assertIn('At a pitch of +90° the nose points straight down.', page)
        self.assertIn('At a pitch of −90° the nose points straight up', page)

    def test_panels_show_the_body_level_and_at_a_pitch_of_plus_90(self) -> None:
        """Read the two panels' angles and their titles."""
        figures = load_script()
        self.assertEqual([tuple(panel.angles) for panel in figures.GIMBAL_PANELS],
                         [(0, 0, 0), (0, 90, 0)])
        self.assertEqual([figures.gimbal_panel_title(panel) for panel in figures.GIMBAL_PANELS],
                         EXPECTED_GIMBAL_TITLES)

    def test_pivot_lines_are_the_axes_of_a_small_change_of_each_angle(self) -> None:
        """Check the page's definition of the lines at the panels' and at other orientations."""
        figures = load_script()
        for angles in ((0, 0, 0), (0, 90, 0), (25, 90, 40), (20, -35, 60), (-50, 70, 200)):
            lines = figures.pivot_lines(figures.Angles(*angles))
            for which, line in enumerate((lines.roll, lines.pitch, lines.yaw)):
                for part, expected in zip(line, small_turn_axis(angles, which)):
                    self.assertAlmostEqual(part, expected, places=5,
                                           msg=f'angle {which} at {angles}')

    def test_level_body_has_its_pivot_lines_along_x_y_and_z(self) -> None:
        """Compare the three pivot lines of the level body with the unit axes."""
        figures = load_script()
        lines = figures.pivot_lines(figures.Angles(0, 0, 0))
        for line, axis in zip((lines.roll, lines.pitch, lines.yaw), UNIT_AXES):
            self.assert_same_vector(line, axis)

    def test_roll_turns_about_minus_z_and_yaw_about_plus_z_at_a_pitch_of_plus_90(self) -> None:
        """Check that the two lines coincide and that the two angles turn in opposite ways."""
        figures = load_script()
        lines = figures.pivot_lines(figures.Angles(0, 90, 0))
        self.assert_same_vector(lines.roll, Vector3(0, 0, -1))
        self.assert_same_vector(lines.pitch, Vector3(0, 1, 0))
        self.assert_same_vector(lines.yaw, Vector3(0, 0, 1))
        self.assertIn('A small change of the roll and a small change of the yaw then turn the '
                      'body about the same line, in opposite directions',
                      QUATERNIONS_PAGE.read_text(encoding='utf-8'))

    def test_no_direction_is_lost_while_the_pitch_is_not_plus_or_minus_90(self) -> None:
        """Expect no lost direction for four orientations with other pitches."""
        figures = load_script()
        for angles in ((0, 0, 0), (0, 45, 0), (30, 89, 60), (10, -60, 20)):
            self.assertIsNone(figures.lost_direction(figures.pivot_lines(figures.Angles(*angles))),
                              str(angles))

    def test_lost_direction_is_the_level_line_at_a_right_angle_to_the_pitchs_line(self) -> None:
        """Check that none of the three pivot lines has a part along the lost direction."""
        figures = load_script()
        for angles, expected in (((0, 90, 0), Vector3(1, 0, 0)),
                                 ((0, -90, 0), Vector3(1, 0, 0)),
                                 ((25, 90, 40), figures.turned(Vector3(1, 0, 0),
                                                               Vector3(0, 0, 1), 40))):
            lines = figures.pivot_lines(figures.Angles(*angles))
            lost = figures.lost_direction(lines)
            assert lost is not None
            self.assert_same_vector(lost, expected, str(angles))
            for line in lines:
                self.assertAlmostEqual(dot(line, lost), 0, places=9, msg=str(angles))
            self.assertAlmostEqual(lost.z, 0, places=9, msg=str(angles))

    def test_only_the_difference_of_yaw_and_roll_counts_at_plus_90_and_their_sum_at_minus_90(
            self) -> None:
        """Check the page's example of a roll of 30°, a pitch of 90° and a yaw of 30°."""
        figures = load_script()
        for first, second in (((30, 90, 30), (0, 90, 0)), ((10, 90, 50), (0, 90, 40)),
                              ((30, -90, 50), (0, -90, 80))):
            for axis in UNIT_AXES:
                self.assert_same_vector(figures.Angles(*first).orient(axis),
                                        figures.Angles(*second).orient(axis), str(first))
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        self.assertIn('a roll of 30°, a pitch of 90° and a yaw of 30° give the same orientation '
                      'as the pitch of 90° alone', page)
        for number, expected in zip(quaternion_of_angles(30, 90, 30),
                                    (0, math.sqrt(0.5), 0, math.sqrt(0.5))):
            self.assertAlmostEqual(number, expected)

    def test_tipping_the_locked_body_about_the_lost_line_takes_the_pages_three_angles(
            self) -> None:
        """Check the roll of 90°, the pitch of 80° and the yaw of 90° for a tip by 10°."""
        figures = load_script()
        locked = figures.GIMBAL_PANELS[1].angles
        lost = figures.lost_direction(figures.pivot_lines(locked))
        assert lost is not None
        for axis in UNIT_AXES:
            self.assert_same_vector(figures.turned(locked.orient(axis), lost, 10),
                                    figures.Angles(90, 80, 90).orient(axis))
        self.assertIn('In the panel at a pitch of +90°, the roll, the pitch and the yaw are 0°, '
                      '90° and 0°. Tipping the body by 10° about the long-dashed line gives a '
                      'roll of 90°, a pitch of 80° and a yaw of 90°.',
                      QUATERNIONS_PAGE.read_text(encoding='utf-8'))

    def test_ring_position_runs_from_its_first_direction_to_its_second(self) -> None:
        """Read the positions at 0, 90 and 180 degrees of a ring with a known middle."""
        figures = load_script()
        x, y, _ = UNIT_AXES
        ring = figures.Ring(Vector3(1, 2, 3), x, y, 2)
        self.assert_same_vector(ring.position(0), Vector3(3, 2, 3))
        self.assert_same_vector(ring.position(90), Vector3(1, 4, 3))
        self.assert_same_vector(ring.position(180), Vector3(-1, 2, 3))

    def test_ring_halves_meet_where_the_ring_turns_away_from_the_viewer(self) -> None:
        """Check that the near half lies toward the viewer and the other half behind."""
        figures = load_script()
        view = figures.gimbal_view(figures.GIMBAL_PANELS[0], Point(0, 0))
        for lines in (figures.pivot_lines(panel.angles) for panel in figures.GIMBAL_PANELS):
            for ring in figures.gimbal_rings(lines).values():
                nearest = figures.nearest_angle(view, ring)
                depths = [view.toward_viewer(ring.position(nearest + offset))
                          for offset in range(-180, 181, 30)]
                self.assertEqual(max(depths), depths[6])
                self.assertAlmostEqual(depths[3], 0)
                self.assertAlmostEqual(depths[9], 0)
                near = figures.ring_half(view, ring, near=True)
                far = figures.ring_half(view, ring, near=False)
                self.assertLess(distance_between(near[-1], far[0]), 1e-9)
                self.assertLess(distance_between(far[-1], near[0]), 1e-9)
                self.assertEqual(near[len(near) // 2], view.project(ring.position(nearest)))

    def test_rings_stand_at_right_angles_when_level_and_lie_in_one_plane_at_plus_90(
            self) -> None:
        """Check the planes of the outer and the middle ring in both panels."""
        figures = load_script()
        alignments = []
        for panel in figures.GIMBAL_PANELS:
            rings = figures.gimbal_rings(figures.pivot_lines(panel.angles))
            outer, middle = rings['outer-ring'], rings['middle-ring']
            alignments.append(abs(dot(cross(outer.first, outer.second),
                                      cross(middle.first, middle.second))))
            self.assertGreater(outer.radius, middle.radius)
        self.assertAlmostEqual(alignments[0], 0)
        self.assertAlmostEqual(alignments[1], 1)
        self.assertIn('The middle ring lies in the plane of the outer ring',
                      QUATERNIONS_PAGE.read_text(encoding='utf-8'))

    def test_curved_arrows_head_points_the_way_a_positive_angle_turns(self) -> None:
        """Check each head against a point of its circle that a small positive turn moves."""
        figures = load_script()
        layout = figures.GIMBAL_LAYOUTS[0]
        for panel, view in self.panel_views(figures, layout):
            for axis in figures.pivot_lines(panel.angles):
                ring = figures.turn_arrow_ring(axis)
                corners = figures.turn_arrow_head(view, ring)
                middle = head_middle(corners)
                on_ring = min((ring.position(degrees) for degrees in range(360)),
                              key=lambda position: distance_between(view.project(position),
                                                                    middle))
                from_center = Vector3(*(part - center_part
                                        for part, center_part in zip(on_ring, ring.center)))
                self.assertGreater(view.toward_viewer(from_center), 0)
                moved = figures.offset_point(ring.center, figures.turned(from_center, axis, 1))
                start, end = view.project(on_ring), view.project(moved)
                self.assertGreater(cosine(head_direction(corners),
                                          Point(end.x - start.x, end.y - start.y)), ALONG,
                                   f'{axis} {panel.angles}')

    def test_curved_arrows_head_is_longer_than_wide(self) -> None:
        """Check the gimbal figure's head: longer than wide, and drawn at its size."""
        figures = load_script()
        self.assertGreater(figures.TURN_HEAD.length, figures.TURN_HEAD.width)
        panel, view = self.panel_views(figures, figures.GIMBAL_LAYOUTS[0])[0]
        tip, left, right = figures.turn_arrow_head(
            view, figures.turn_arrow_ring(figures.pivot_lines(panel.angles).yaw))
        self.assertAlmostEqual(distance_between(left, right), figures.TURN_HEAD.width)
        self.assertAlmostEqual(math.hypot(*head_direction([tip, left, right])),
                               figures.TURN_HEAD.length)

    def test_locked_panel_turns_the_yaw_to_the_right_and_the_roll_to_the_left_in_front(
            self) -> None:
        """Check that the two curved arrows on the vertical line run in opposite directions."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            svg = figures.gimbal_lock_figure(layout).svg()
            # The second head of a class is the locked panel's
            yaw_head = points_of_each_path(svg, 'yaw-head')[1]
            roll_head = points_of_each_path(svg, 'roll-head')[1]
            self.assertGreater(head_direction(yaw_head).x, 0, layout.name)
            self.assertLess(head_direction(roll_head).x, 0, layout.name)
            center = figures.gimbal_view(figures.GIMBAL_PANELS[1], layout.panel_corner(1)).origin
            self.assertLess(head_middle(yaw_head).y, center.y, layout.name)
            self.assertGreater(head_middle(roll_head).y, center.y, layout.name)

    def test_level_panel_draws_three_whole_lines_through_the_middle(self) -> None:
        """Check that the roll's, the pitch's and the yaw's line cross at the rings' center."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            svg = figures.gimbal_lock_figure(layout).svg()
            panel, view = self.panel_views(figures, layout)[0]
            for css_class, axis in zip(('roll-line', 'pitch-line', 'yaw-line'), UNIT_AXES):
                start, end = points_of_each_path(svg, css_class)[0]
                self.assertTrue(on_the_same_side(end, view.project(axis), view.origin),
                                css_class)
                self.assertFalse(on_the_same_side(start, end, view.origin), css_class)
                self.assertLess(abs(signed_distance(view.origin, start, end)), 2 * ROUNDING,
                                css_class)

    def test_locked_panel_draws_the_yaw_upward_and_the_roll_downward_from_the_middle(
            self) -> None:
        """Check that the two lines share the vertical line and that neither covers the other."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            svg = figures.gimbal_lock_figure(layout).svg()
            center = self.panel_views(figures, layout)[1][1].origin
            yaw_start, yaw_end = points_of_each_path(svg, 'yaw-line')[1]
            roll_start, roll_end = points_of_each_path(svg, 'roll-line')[1]
            for point in (yaw_start, roll_start):
                self.assertLess(distance_between(point, center), 2 * ROUNDING, layout.name)
            for point in (yaw_end, roll_end):
                self.assertAlmostEqual(point.x, center.x, delta=2 * ROUNDING, msg=layout.name)
            self.assertLess(yaw_end.y, center.y, layout.name)
            self.assertGreater(roll_end.y, center.y, layout.name)

    def test_only_the_locked_panel_draws_the_long_dashed_line_of_the_lost_direction(
            self) -> None:
        """Check the line's direction, its middle and the name at its upper end."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            svg = figures.gimbal_lock_figure(layout).svg()
            view = self.panel_views(figures, layout)[1][1]
            start, end = path_points(svg, 'lost-line')
            self.assertLess(distance_between(Point((start.x + end.x) / 2, (start.y + end.y) / 2),
                                             view.origin), 2 * ROUNDING, layout.name)
            self.assertGreater(abs(cosine(Point(end.x - start.x, end.y - start.y),
                                          view.on_drawing(Vector3(1, 0, 0), 1))), ALONG)
            upper = min(start, end, key=lambda point: point.y)
            name = text_position(svg, 'lost: no angle')
            self.assertLess(distance_between(name, upper), LOST_NAME_REACH, layout.name)
            self.assertEqual([text for text in drawn_texts(svg) if text in EXPECTED_LOST_NAME],
                             EXPECTED_LOST_NAME, layout.name)

    def test_four_lines_differ_in_their_pattern(self) -> None:
        """Check that the roll's line is solid and the three others have dashes of their own."""
        rules = dict(load_script().GIMBAL_RULES)
        self.assertNotIn('stroke-dasharray', rules['.lv-math .lv-fig .roll-line'])
        patterns = [re.search(r'stroke-dasharray:([\d. ]+)',
                              rules[f'.lv-math .lv-fig .{name}-line'])
                    for name in ('pitch', 'yaw', 'lost')]
        self.assertTrue(all(patterns))
        self.assertEqual(len({pattern.group(1) for pattern in patterns if pattern}), 3)
        longest = max((float(pattern.group(1).split()[0]), name)
                      for pattern, name in zip(patterns, ('pitch', 'yaw', 'lost')) if pattern)
        self.assertEqual(longest[1], 'lost')

    def test_roll_pitch_and_yaw_have_the_colors_of_x_y_and_z_in_the_pages_other_figures(
            self) -> None:
        """Compare the light and the dark colors with those of the axes in two figures.

        The figure of the three turns draws x, y and z, and so does Remo's mounting.
        """
        rules = dict(load_script().GIMBAL_RULES)
        turns = (ROOT / 'includes' / FIXED_AXES_INCLUDE_NAME).read_text(encoding='utf-8')
        mounting = (ROOT / 'includes' / MOUNTING_INCLUDE_NAME).read_text(encoding='utf-8')
        for selector, turns_scheme, mounting_scheme in (
                ('.lv-math .lv-fig', r'\n\.lv-math \.lv-fig\{', r'\.imu-fig\{'),
                ('[data-md-color-scheme=slate] .lv-math .lv-fig',
                 r'\[data-md-color-scheme=slate\] \.lv-math \.lv-fig\{',
                 r'\[data-md-color-scheme=slate\] \.imu-fig\{')):
            for angle, axis in (('roll', 'x'), ('pitch', 'y'), ('yaw', 'z')):
                color = first_match(rf'--lv-{angle}:(#\w+)', rules[selector])[1]
                self.assertRegex(turns, rf'{turns_scheme}[^}}]*--lv-{axis}:{color}[;}}]')
                self.assertRegex(mounting, rf'{mounting_scheme}[^}}]*--imu-{axis}:{color}[;}}]')

    def test_each_panel_hangs_the_outer_ring_and_the_body_on_two_pivots_each(self) -> None:
        """Check the four pivots' dots and the nose's dot against the lines in space."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            dots = drawn_circles(figures.gimbal_lock_figure(layout).svg(), 'pivot')
            self.assertEqual(len(dots), 5 * len(figures.GIMBAL_PANELS), layout.name)
            for index, (panel, view) in enumerate(self.panel_views(figures, layout)):
                lines = figures.pivot_lines(panel.angles)
                expected = [figures.offset_point(figures.ORIGIN, line, side * radius)
                            for line, radius in ((lines.yaw, figures.OUTER_RING_RADIUS),
                                                 (lines.roll, figures.MIDDLE_RING_RADIUS))
                            for side in (-1, 1)]
                expected.append(figures.offset_point(figures.ORIGIN, lines.roll,
                                                     figures.BODY_LENGTH))
                for position in expected:
                    drawn = view.project(position)
                    self.assertEqual(sum(1 for dot_center in dots[5 * index:5 * index + 5]
                                         if distance_between(dot_center, drawn) < 2 * ROUNDING),
                                     1, f'{position} {layout.name}')

    def test_rolls_pivots_stand_on_the_yaws_vertical_line_only_in_the_locked_panel(self) -> None:
        """Count each panel's pivot dots on the vertical line through its middle."""
        figures = load_script()
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        self.assertIn("the roll's pivots stand on the yaw's vertical line", page)
        layout = figures.GIMBAL_LAYOUTS[0]
        dots = drawn_circles(figures.gimbal_lock_figure(layout).svg(), 'pivot')
        on_the_vertical = []
        for index, (_, view) in enumerate(self.panel_views(figures, layout)):
            on_the_vertical.append(sum(1 for dot_center in dots[5 * index:5 * index + 5]
                                       if abs(dot_center.x - view.origin.x) < 2 * ROUNDING))
        # Level: the outer ring's two pivots. Locked: also the body's two and the nose
        self.assertEqual(on_the_vertical, [2, 5])

    def test_pins_join_the_two_rings_on_the_pitchs_line(self) -> None:
        """Measure each pin's two ends from the middle against the two rings' radii."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            pins = points_of_each_path(figures.gimbal_lock_figure(layout).svg(), 'pivot-pin')
            self.assertEqual(len(pins), 2 * len(figures.GIMBAL_PANELS), layout.name)
            for index, (panel, view) in enumerate(self.panel_views(figures, layout)):
                pitch = figures.pivot_lines(panel.angles).pitch
                for start, end in pins[2 * index:2 * index + 2]:
                    lengths = sorted(distance_between(point, view.origin)
                                     for point in (start, end))
                    reach = math.hypot(*view.on_drawing(pitch, view.scale))
                    self.assertAlmostEqual(lengths[0], figures.MIDDLE_RING_RADIUS * reach,
                                           delta=2 * ROUNDING)
                    self.assertAlmostEqual(lengths[1], figures.OUTER_RING_RADIUS * reach,
                                           delta=2 * ROUNDING)

    def test_fin_is_drawn_over_the_plate_only_where_the_bodys_upper_side_faces_the_viewer(
            self) -> None:
        """Check the level body, seen from above, and the body at +90°, seen from below."""
        figures = load_script()
        panels = self.panel_views(figures, figures.GIMBAL_LAYOUTS[0])
        orders = [[css_class for css_class, _ in figures.body_shapes(view, panel.angles)]
                  for panel, view in panels]
        self.assertEqual(orders, [['body-plate', 'body-fin'], ['body-fin', 'body-plate']])
        level_view, locked = panels[0][1], panels[1][0].angles
        self.assertGreater(level_view.toward_viewer(Vector3(0, 0, 1)), 0)
        self.assertLess(level_view.toward_viewer(locked.orient(Vector3(0, 0, 1))), 0)

    def test_each_layout_names_the_angles_the_nose_and_the_rings(self) -> None:
        """Count the angles' names, the titles, the notes and the rings' names in the drawing."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            texts = Counter(drawn_texts(figures.gimbal_lock_figure(layout).svg()))
            for name in ('yaw ψ', 'pitch θ', 'roll φ', 'nose'):
                self.assertEqual(texts[name], len(figures.GIMBAL_PANELS), f'{name} {layout.name}')
            for text in EXPECTED_GIMBAL_TITLES + EXPECTED_GIMBAL_NOTES + EXPECTED_RING_NAMES:
                self.assertEqual(texts[text], 1, f'{text} {layout.name}')

    def test_each_angles_name_stands_at_its_curved_arrow(self) -> None:
        """Measure each name's distance from the middle of its angle's curved arrow."""
        figures = load_script()
        for layout in figures.GIMBAL_LAYOUTS:
            svg = figures.gimbal_lock_figure(layout).svg()
            for index, (panel, view) in enumerate(self.panel_views(figures, layout)):
                lines = figures.pivot_lines(panel.angles)
                for angle, axis in (('roll', lines.roll), ('pitch', lines.pitch),
                                    ('yaw', lines.yaw)):
                    center = view.project(figures.turn_arrow_ring(axis).center)
                    x, y = re.findall(rf'<text class="{angle}-name strong halo" x="([\d.]+)" '
                                      r'y="([\d.]+)"', svg)[index]
                    self.assertLess(distance_between(Point(float(x), float(y)), center),
                                    ANGLE_NAME_REACH + 10, f'{angle} {layout.name}')

    def test_narrow_layout_stacks_the_panels_and_the_wide_one_puts_them_side_by_side(
            self) -> None:
        """Compare the layouts' widths and panel corners, and the drawings' sizes."""
        figures = load_script()
        narrow, wide = figures.GIMBAL_LAYOUTS
        self.assertEqual((narrow.css_class, wide.css_class),
                         (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT))
        self.assertEqual((narrow.width(), wide.width()),
                         (figures.DRAWING_WIDTH, 2 * figures.DRAWING_WIDTH))
        self.assertEqual([narrow.panel_corner(index) for index in range(2)],
                         [Point(0, 0), Point(0, figures.GIMBAL_PANEL_HEIGHT)])
        self.assertEqual([wide.panel_corner(index) for index in range(2)],
                         [Point(0, 0), Point(figures.GIMBAL_PANEL_WIDTH, 0)])
        for layout in figures.GIMBAL_LAYOUTS:
            figure = figures.gimbal_lock_figure(layout)
            self.assertEqual(figure.width, layout.width())
            self.assertGreater(figure.height, layout.panels_bottom())

    def test_narrow_legend_has_a_row_for_each_ring_and_the_wide_one_a_single_row(self) -> None:
        """Count the different heights of the rings' names in each layout."""
        figures = load_script()
        rows = []
        for layout in figures.GIMBAL_LAYOUTS:
            svg = figures.gimbal_lock_figure(layout).svg()
            rows.append(len({text_position(svg, name).y for name in EXPECTED_RING_NAMES}))
        self.assertEqual(rows, [2, 1])

    def test_signed_degrees_writes_a_sign_except_for_zero(self) -> None:
        """Read the texts of 0, 90, minus 90 and 12.5 degrees."""
        figures = load_script()
        self.assertEqual([figures.signed_degrees(degrees) for degrees in (0, 90, -90, 12.5)],
                         ['0°', '+90°', '−90°', '+12.5°'])

    def test_caption_names_each_panel_by_its_pitch_and_not_by_its_place(self) -> None:
        """Read the caption's sentences on the two pitches, and search it for words of place."""
        caption = load_script().gimbal_lock_caption()
        self.assertIn('At a pitch of 0°, the three pivot lines differ. At a pitch of +90°, the '
                      "two rings lie in one plane, and the roll's pivots stand on the yaw's "
                      'line. No small change of the three angles turns the body about the '
                      'long-dashed line.', caption)
        for word in ('left', 'right', 'upper', 'lower', 'first', 'second'):
            self.assertNotIn(word, caption.lower())

    def test_title_describes_both_panels(self) -> None:
        """Read the title's phrases on the two pitches and on the locked panel."""
        title = load_script().gimbal_title()
        self.assertIn('at a pitch of 0° and of +90°', title)
        self.assertIn("At +90° the nose points down, the roll's line lies on the yaw's vertical "
                      'line', title)


class TestQuaternionCircle(unittest.TestCase):
    """The quaternion figure shows a yaw's quaternion at half the yaw on the unit circle."""

    def test_yaw_only_quaternion_of_no_yaw_is_the_identity(self) -> None:
        self.assertEqual(load_script().yaw_only_quaternion(0), (0, 0, 0, 1))

    def test_yaw_only_quaternion_of_remos_imu_is_minus_and_plus_the_root_of_a_half(self) -> None:
        """Compute the quaternion of Remo's mounting yaw, and compare its four numbers."""
        figures = load_script()
        quaternion = figures.yaw_only_quaternion(remo_imu_yaw(figures))
        self.assertEqual((quaternion.x, quaternion.y), (0, 0))
        self.assertAlmostEqual(quaternion.z, -math.sqrt(0.5))
        self.assertAlmostEqual(quaternion.w, math.sqrt(0.5))

    def test_yaw_only_quaternion_has_the_length_1(self) -> None:
        figures = load_script()
        for yaw in (-170, -90, 30, 180, 400):
            self.assertAlmostEqual(math.hypot(*figures.yaw_only_quaternion(yaw)), 1, msg=str(yaw))

    def test_yaw_only_quaternion_of_a_full_turn_more_is_the_opposite_quaternion(self) -> None:
        """Compare z and w of the quaternions of a yaw and of that yaw plus 360 degrees."""
        figures = load_script()
        quaternion = figures.yaw_only_quaternion(remo_imu_yaw(figures))
        turned_once_more = figures.yaw_only_quaternion(remo_imu_yaw(figures) + 360)
        self.assertAlmostEqual(turned_once_more.z, -quaternion.z)
        self.assertAlmostEqual(turned_once_more.w, -quaternion.w)

    def test_remos_yaw_is_the_angle_in_the_quaternions_pages_heading(self) -> None:
        """Look for the script's yaw, as text, in the heading of the page's section."""
        figures = load_script()
        self.assertIn(f"## Remo's IMU, turned by {figures.degrees_text(remo_imu_yaw(figures))}\n",
                      QUATERNIONS_PAGE.read_text(encoding='utf-8'))

    def test_quaternions_page_gives_the_quaternion_that_the_figure_draws(self) -> None:
        """Look for the computed z and w, with four decimals, in the page's formula."""
        figures = load_script()
        quaternion = figures.yaw_only_quaternion(remo_imu_yaw(figures))
        self.assertIn(f'(0,\\ 0,\\ {quaternion.z:.4f},\\ {quaternion.w:.4f})',
                      QUATERNIONS_PAGE.read_text(encoding='utf-8'))

    def test_quaternion_figure_draws_the_unit_circle_around_the_plots_center(self) -> None:
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        svg = figures.quaternion_circle_figure().svg()
        self.assertEqual(drawn_point(svg, 'unit-circle'), (plot.center.x, plot.center.y))
        self.assertIn(f'<circle class="unit-circle" cx="{plot.center.x:.1f}" '
                      f'cy="{plot.center.y:.1f}" r="{plot.pixels_per_unit}"/>', svg)

    def test_quaternion_figure_draws_the_point_on_the_unit_circle_at_half_the_yaw(self) -> None:
        """Compare the drawn dot's two numbers with the cosine and the sine of half the yaw."""
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        w, z = quaternion_numbers(
            plot, *drawn_point(figures.quaternion_circle_figure().svg(), 'estimate-dot'))
        half_yaw = math.radians(remo_imu_yaw(figures) / 2)
        self.assertAlmostEqual(w, math.cos(half_yaw), delta=ROUNDING / plot.pixels_per_unit)
        self.assertAlmostEqual(z, math.sin(half_yaw), delta=ROUNDING / plot.pixels_per_unit)

    def test_quaternion_figure_draws_the_opposite_point_across_the_center(self) -> None:
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        svg = figures.quaternion_circle_figure().svg()
        w, z = quaternion_numbers(plot, *drawn_point(svg, 'estimate-dot'))
        opposite_w, opposite_z = quaternion_numbers(plot, *drawn_point(svg, 'opposite-dot'))
        self.assertAlmostEqual(opposite_w, -w, delta=2 * ROUNDING / plot.pixels_per_unit)
        self.assertAlmostEqual(opposite_z, -z, delta=2 * ROUNDING / plot.pixels_per_unit)

    def test_quaternion_figure_draws_a_solid_line_to_the_point_and_a_dashed_one_opposite(
            self) -> None:
        figures = load_script()
        svg = figures.quaternion_circle_figure().svg()
        center = figures.QUATERNION_PLOT.center
        for line_class, dot_class in (('quaternion-radius', 'estimate-dot'),
                                      ('opposite-radius', 'opposite-dot')):
            x, y = drawn_point(svg, dot_class)
            self.assertIn(f'<path class="{line_class}" d="M{center.x:.1f},{center.y:.1f} '
                          f'L{x:.1f},{y:.1f}"/>', svg)
        rules = dict(figures.MATH_RULES)
        self.assertNotIn('stroke-dasharray', rules['.lv-math .lv-fig .quaternion-radius'])
        self.assertIn('stroke-dasharray', rules['.lv-math .lv-fig .opposite-radius'])

    def assert_half_yaw_arc_turns(self, half_yaw: float, sweep_flag: str) -> None:
        """Assert that the arc runs from the w axis to half_yaw, with this SVG sweep flag."""
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        figure = figures.Figure('test', 'Test', 300)
        figures.add_half_yaw_arc(figure, plot, half_yaw)
        arc = first_match(r'class="angle-arc" d="M([\d.]+),([\d.]+) A[\d.]+,[\d.]+ 0 0 (\d) '
                          r'([\d.]+),([\d.]+)"', figure.elements[0])
        start_x, start_y, end_x, end_y = (float(arc[index]) for index in (1, 2, 4, 5))
        self.assertEqual((start_x, start_y),
                         (plot.center.x + figures.HALF_YAW_ARC_RADIUS, plot.center.y))
        self.assertEqual(arc[3], sweep_flag)
        end_angle = math.degrees(math.atan2(plot.center.y - end_y, end_x - plot.center.x))
        self.assertAlmostEqual(end_angle, half_yaw, delta=0.2)

    def test_half_yaw_arc_of_a_negative_yaw_turns_clockwise_on_the_screen(self) -> None:
        """Read the sweep of the arc for half of Remo's negative yaw."""
        self.assert_half_yaw_arc_turns(remo_imu_yaw(load_script()) / 2, '1')

    def test_half_yaw_arc_of_a_positive_yaw_turns_counterclockwise_on_the_screen(self) -> None:
        self.assert_half_yaw_arc_turns(60, '0')

    def test_half_yaw_arcs_arrowhead_has_its_tip_at_the_arcs_end(self) -> None:
        """Compare the start of the arrowhead's path with the end of the arc's path."""
        figures = load_script()
        figure = figures.Figure('test', 'Test', 300)
        figures.add_half_yaw_arc(figure, figures.QUATERNION_PLOT, remo_imu_yaw(figures) / 2)
        arc_end = first_match(r' ([\d.]+,[\d.]+)"/>$', figure.elements[0])[1]
        self.assertTrue(figure.elements[1].startswith(f'<path class="angle-head" d="M{arc_end} '))

    def test_quaternion_figure_ends_the_horizontal_axis_to_the_right_and_the_vertical_one_up(
            self) -> None:
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        svg = figures.quaternion_circle_figure().svg()
        right_end = plot.at(plot.axis_reach, 0)
        upper_end = plot.at(0, plot.axis_reach)
        tips = re.findall(r'<path class="axis-head" d="M([\d.]+),([\d.]+) ', svg)
        self.assertEqual([(float(x), float(y)) for x, y in tips],
                         [(round(right_end.x, 1), round(right_end.y, 1)),
                          (round(upper_end.x, 1), round(upper_end.y, 1))])

    def test_quaternion_figure_names_the_horizontal_axis_w_and_the_vertical_axis_z(self) -> None:
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        names = {letter: (float(x), float(y)) for x, y, letter in re.findall(
            AXIS_NAME, figures.quaternion_circle_figure().svg())}
        self.assertEqual(sorted(names), ['w', 'z'])
        # The point's w is its distance to the right of the center, and its z the distance up
        for letter, arrow_tip in (('w', plot.at(plot.axis_reach, 0)),
                                  ('z', plot.at(0, plot.axis_reach))):
            distance = math.hypot(names[letter][0] - arrow_tip.x, names[letter][1] - arrow_tip.y)
            self.assertLess(distance, AXIS_NAME_REACH, letter)

    def test_quaternion_figure_writes_each_number_at_its_axis(self) -> None:
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        svg = figures.quaternion_circle_figure().svg()
        x, y = drawn_point(svg, 'estimate-dot')
        # The w number stands over the point's x on the w axis, the z number beside the z axis
        self.assertEqual(svg.count(f'<text class="note" x="{x:.1f}" y="{plot.center.y - 7:.1f}" '
                                   'text-anchor="middle">0.7071</text>'), 1)
        self.assertEqual(svg.count(f'<text class="note" x="{plot.center.x - 7:.1f}" '
                                   f'y="{y + 4:.1f}" text-anchor="end">−0.7071</text>'), 1)

    def test_quaternion_figure_leads_dashed_lines_from_the_point_to_both_axes(self) -> None:
        figures = load_script()
        center = figures.QUATERNION_PLOT.center
        svg = figures.quaternion_circle_figure().svg()
        x, y = drawn_point(svg, 'estimate-dot')
        self.assertIn(f'<path class="reference" d="M{x:.1f},{center.y:.1f} V{y:.1f} '
                      f'H{center.x:.1f}"/>', svg)

    def test_quaternion_figure_has_a_short_accessible_name_with_both_angles(self) -> None:
        """Read the drawing's whole accessible name."""
        self.assertEqual(load_script().quaternion_circle_figure().title,
                         'A yaw of −90° as a quaternion: a point on the unit circle at −45°, an '
                         'arrow along the circle to it from (1, 0), and the opposite point')

    def test_quaternion_figure_names_the_yaw_and_half_of_it_under_the_plot(self) -> None:
        svg = load_script().quaternion_circle_figure().svg()
        self.assertIn('<tspan> = −90°, half of it: </tspan>', svg)
        self.assertIn('<tspan>/2 = −45°</tspan>', svg)

    def test_quaternion_caption_opens_with_the_yaw_alone_and_its_two_coordinates(self) -> None:
        caption = load_script().quaternion_circle_caption()
        self.assertTrue(caption.startswith(
            'For a rotation about the <em>z</em> axis alone, <em>q<sub>x</sub></em> = '
            '<em>q<sub>y</sub></em> = 0. The coordinates <em>q<sub>w</sub></em> = '
            'cos(<em>ψ</em>/2) and <em>q<sub>z</sub></em> = sin(<em>ψ</em>/2) give a point on the '
            'unit circle at half the yaw. '))

    def test_quaternion_caption_doesnt_say_that_both_coordinates_differ_from_zero(self) -> None:
        # A yaw of 0 has z = 0, and a yaw of 180° has w = 0
        figures = load_script()
        self.assertEqual(figures.yaw_only_quaternion(0).z, 0)
        self.assertAlmostEqual(figures.yaw_only_quaternion(180).w, 0)
        self.assertNotRegex(figures.quaternion_circle_caption(), r"aren't 0|nonzero|not 0")

    def test_quaternion_caption_gives_remos_yaw_half_of_it_and_the_two_numbers(self) -> None:
        """Look for the yaw, half of it and the computed two numbers in the caption."""
        figures = load_script()
        half_yaw = math.radians(remo_imu_yaw(figures) / 2)
        w = f'{math.cos(half_yaw):.4f}'
        z = f'{math.sin(half_yaw):.4f}'.replace('-', '−')
        self.assertIn(f"For the yaw of Remo's IMU, −90°, the point <strong>q</strong> lies at "
                      f'−45°: <em>q<sub>w</sub></em> ≈ {w} and <em>q<sub>z</sub></em> ≈ {z}.',
                      figures.quaternion_circle_caption())

    def test_four_decimals_writes_a_minus_sign_but_not_before_zero(self) -> None:
        figures = load_script()
        self.assertEqual(figures.four_decimals(-math.sqrt(0.5)), '−0.7071')
        self.assertEqual(figures.four_decimals(-0.00004), '0.0000')

    def test_degrees_text_writes_a_minus_sign_and_the_degree_sign(self) -> None:
        figures = load_script()
        self.assertEqual(figures.degrees_text(-45), '−45°')
        self.assertEqual(figures.degrees_text(90), '90°')


class TestTexts(unittest.TestCase):
    """The figures' texts are built from the script's values."""

    def test_listed_joins_the_last_value_with_and(self) -> None:
        self.assertEqual(load_script().listed(['1', '2', '3']), '1, 2 and 3')

    def test_listed_gives_a_single_value_alone(self) -> None:
        self.assertEqual(load_script().listed(['1']), '1')

    def test_multiple_of_sigma_writes_one_sigma_without_a_factor(self) -> None:
        figures = load_script()
        self.assertEqual([[span.content for span in figures.multiple_of_sigma(multiple)]
                          for multiple in (-2, -1, 0, 1)],
                         [['−2', 'σ'], ['−', 'σ'], ['0'], ['', 'σ']])

    def test_minus_signed_writes_a_minus_sign(self) -> None:
        self.assertEqual(load_script().minus_signed(-15), '−15')

    def test_three_decimals_writes_a_minus_sign_but_not_before_zero(self) -> None:
        figures = load_script()
        self.assertEqual(figures.three_decimals(-0.009064), '−0.009')
        self.assertEqual(figures.three_decimals(3.013933), '3.014')
        self.assertEqual(figures.three_decimals(-0.0004), '0.000')

    def test_scatter_caption_counts_each_clouds_pairs_with_deviations_of_the_same_sign(
            self) -> None:
        """Count each cloud's pairs with equal signs, and look for both counts in the caption."""
        figures = load_script()
        counts = [sum(1 for pair in cloud.pairs() if (pair.x > 0) == (pair.y > 0))
                  for cloud in figures.SCATTER_CLOUDS]
        self.assertEqual(counts, [151, 100])
        self.assertIn(f'The deviations have the same sign for {counts[0]} pairs in the cloud '
                      f'with <em>σ<sub>xy</sub></em> = 3 cm² and {counts[1]} pairs in the cloud '
                      'with <em>σ<sub>xy</sub></em> = 0 cm².', figures.scatter_caption())

    def test_scatter_caption_names_each_cloud_by_its_covariance_and_not_by_its_place(
            self) -> None:
        """Search the caption for words of place."""
        caption = load_script().scatter_caption()
        for word in ('left', 'right', 'upper', 'lower', 'first', 'second'):
            self.assertNotIn(word, caption)

    def test_scatter_caption_gives_each_clouds_sample_covariance_to_three_decimals(
            self) -> None:
        figures = load_script()
        covariances = []
        for cloud in figures.SCATTER_CLOUDS:
            pairs = cloud.pairs()
            covariance = statistics.covariance([pair.x for pair in pairs],
                                               [pair.y for pair in pairs])
            covariances.append(f'{covariance:.3f}'.replace('-', '−'))
        self.assertIn(f'The sample covariances are about {covariances[0]} cm² and '
                      f'{covariances[1]} cm².', figures.scatter_caption())

    def test_scatter_caption_shows_that_the_round_clouds_sample_covariance_is_not_zero(
            self) -> None:
        self.assertIn('about 3.014 cm² and −0.009 cm²', load_script().scatter_caption())

    def test_scatter_caption_names_the_pairs_the_variance_and_what_the_two_ellipses_reach(
            self) -> None:
        """Check the caption's first and last sentence, and the ellipses that the last one fits."""
        figures = load_script()
        caption = figures.scatter_caption()
        self.assertTrue(caption.startswith('Each cloud contains 200 simulated pairs from a model '
                                           'with the variance 5 cm² on each axis.'))
        self.assertTrue(caption.endswith(
            "Along each of the ellipse's own axes, the inner ellipse reaches one standard "
            "deviation from the distribution's mean, the outer one twice as far."))
        self.assertEqual(tuple(figures.SCATTER_STANDARD_DEVIATIONS), (1, 2))

    def test_page_gives_the_round_clouds_sample_covariance_as_the_caption_does(self) -> None:
        """Compare the value in the page's sentence with the round cloud's computed one."""
        figures = load_script()
        round_cloud = next(cloud for cloud in figures.SCATTER_CLOUDS if cloud.covariance.xy == 0)
        sentence = first_match(ROUND_CLOUD_SENTENCE, PAGE.read_text(encoding='utf-8'))
        self.assertEqual(sentence[1], figures.three_decimals(
            figures.sample_covariance(round_cloud.pairs()).xy))


class TestCircleStart(unittest.TestCase):
    """The circle figure marks its start (1, 0) and leads along the circle to the point."""

    def test_quaternion_figure_marks_the_start_1_0_with_an_open_dot_and_its_name(self) -> None:
        """Compare the start dot's place with (1, 0) on the plot, and find its name near it."""
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        svg = figures.quaternion_circle_figure().svg()
        self.assertEqual(drawn_point(svg, 'start-dot'), tuple(plot.at(1, 0)))
        name = text_position(svg, '(1, 0)')
        self.assertLess(distance_between(name, plot.at(1, 0)), 20)

    def test_start_is_an_open_dot_and_the_quaternion_a_filled_one_in_both_schemes(self) -> None:
        """Check the start's background fill and visible outline against the point's fill.

        The figure has one drawing, which shows in a narrow and in a wide block.
        """
        html = (ROOT / 'includes' / QUATERNION_INCLUDE_NAME).read_text(encoding='utf-8')
        (start,) = elements_with_class(html, 'circle', 'start-dot')
        (point,) = elements_with_class(html, 'circle', 'estimate-dot')
        start_styles, point_styles = drawn_styles(html, start), drawn_styles(html, point)
        self.assertEqual(set(start_styles), set(LOOKS))
        self.assertEqual(set(point_styles), set(LOOKS))
        for look in LOOKS:
            self.assertEqual(start_styles[look]['fill'], PAGE_BACKGROUND, look)
            self.assertTrue(stroke_shows(start_styles[look]), look)
            self.assertGreater(length(start_styles[look]['stroke-width']), 1, look)
            self.assertEqual(dash_pattern(start_styles[look]), (), look)
            self.assertNotIn(point_styles[look]['fill'], ('none', PAGE_BACKGROUND), look)

    def test_path_runs_along_the_circle_from_the_start_the_way_of_half_the_yaw(self) -> None:
        """Check that each point lies on the circle and that the angle runs from 0 toward ψ/2."""
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        points = path_points(figures.quaternion_circle_figure().svg(), 'circle-path')
        angles = [math.degrees(math.atan2(plot.center.y - point.y, point.x - plot.center.x))
                  for point in points]
        for point in points:
            self.assertAlmostEqual(distance_between(point, plot.center), plot.pixels_per_unit,
                                   delta=ROUNDING * 2)
        self.assertAlmostEqual(angles[0], 0, delta=0.1)
        half_yaw = remo_imu_yaw(figures) / 2
        self.assertTrue(all(math.copysign(1, half_yaw) * (later - earlier) > 0
                            for earlier, later in zip(angles, angles[1:])), angles)

    def test_path_ends_with_its_arrowhead_at_the_quaternions_dot(self) -> None:
        """Measure the nearest arrowhead tip's distance from the quaternion's dot."""
        figures = load_script()
        svg = figures.quaternion_circle_figure().svg()
        heads = points_of_each_path(svg, 'angle-head')
        point = Point(*drawn_point(svg, 'estimate-dot'))
        tips = [head[0] for head in heads]
        nearest = min(distance_between(tip, point) for tip in tips)
        self.assertLessEqual(nearest, figures.QUATERNION_DOT_RADIUS + 1.5)

    def test_page_and_caption_follow_the_circle_clockwise_from_1_0(self) -> None:
        """Read the direction's word, and look for it in the page's and the caption's sentence."""
        figures = load_script()
        self.assertEqual(figures.clockwise_text(remo_imu_yaw(figures)), 'clockwise')
        self.assertIn('follow the circle clockwise from (1, 0) to the filled point',
                      QUATERNIONS_PAGE.read_text(encoding='utf-8'))
        self.assertIn('The arrow along the circle runs from (1, 0) to <strong>q</strong>, '
                      'clockwise.', figures.quaternion_circle_caption())


# The example of the figure of the three turns, as the page gives it: the angles in degrees and
# the quaternion rounded to three decimals
EXPECTED_TURNS_ANGLES = (40, 30, 50)
EXPECTED_TURNS_QUATERNION = (0.197, 0.360, 0.303, 0.860)
EXPECTED_TURN_TITLES = ['Start: the body lies along the axes', '1. Roll φ = 40° about x',
                        '2. Pitch θ = 30° about the fixed y', '3. Yaw ψ = 50° about the fixed z']
EXPECTED_TURN_NOTES = ['The body’s left is on your right.', 'the left side lifts',
                       'the nose goes down', 'the nose turns to the left, toward y']
# The figure of the nose's shadow, in drawing order: the texts of its first panel, the nose
# above the floor, and of its second, the floor from straight above. The values are rounded as
# the page gives them
EXPECTED_NOSE_TEXTS = ['The nose and its shadow on the floor', 'x', 'y',
                       'light from straight above', 'the nose,', 'length 1', 'θ = 30°',
                       'its shadow,', 'cos θ ≈ 0.87', 'ψ', 'floor']
EXPECTED_SHADOW_TEXTS = ['The floor, seen from straight above', 'from where the light comes', 'x',
                         'y', 'cos ψ · cos θ', '≈ 0.56', 'sin ψ · cos θ ≈ 0.66', 'ψ = 50°',
                         'the nose’s', 'shadow,', 'length', 'cos θ ≈ 0.87']
# The ring and its head in the four panels, in SVG units: the radius 0.21 at 80 units per unit
# of length, and the head's length and width
RING_RADIUS_ON_DRAWING = 16.8
RING_HEAD_LENGTH = 13
RING_HEAD_WIDTH = 10.5
# The least gap between a ring's head and its axis's own head in the same color, in SVG units:
# about 5 px on the page in both layouts
HEAD_GAP = 4
# A point this close to a line counts as on it, in SVG units, far below the drawings' rounding
ON_THE_LINE = 1e-9
# A head whose middle lies this close to the drawn near half of its ring sits on that half, in
# SVG units: the half's points lie RING_STEP = 6 degrees apart, and the axis's own head lies
# farther away
ON_THE_NEAR_HALF = 1
# How much the widest reach of a drawn ring may fall short of its radius: the ring's points lie
# RING_STEP = 6 degrees apart, so the widest one lies at most 3 degrees from the longer half
# axis, where the reach is cos 3° ≈ 0.9986 of the radius, and the coordinates are rounded
RING_SAMPLING = 0.01
# The body's shadow keeps this distance from the floor's edges: in the floor's unit of length,
# the nose's, and in px on each panel's drawing
FLOOR_MARGIN = 0.1
FLOOR_MARGIN_ON_DRAWING = 4  # px


# The classes of the faces of the body in the figure of the three turns
BODY_FACE_CLASSES = ('left-top', 'right-top', 'left-side', 'right-side', 'rear', 'under')


def distance_to_segment(point: Point, start: Point, end: Point) -> float:
    """Return the distance of a point from the straight segment between start and end."""
    along = Point(end.x - start.x, end.y - start.y)
    length_squared = along.x ** 2 + along.y ** 2
    share = max(0.0, min(1.0, ((point.x - start.x) * along.x + (point.y - start.y) * along.y)
                         / length_squared))
    return distance_between(point, Point(start.x + share * along.x, start.y + share * along.y))


def panel_elements(elements: List[str]) -> List[List[str]]:
    """Return a drawing's elements in groups, one per panel: each starts with its frame."""
    panels: List[List[str]] = []
    for element in elements:
        if 'class="panel-frame"' in element:
            panels.append([])
        if panels:
            panels[-1].append(element)
    return panels


def panel_paths(elements: List[str], css_class: str) -> List[List[Point]]:
    """Return the points of each path of a class among a panel's elements."""
    return [[Point(float(x), float(y)) for x, y in re.findall(r'(-?[\d.]+),(-?[\d.]+)', path)]
            for element in elements
            for path in re.findall(rf'<path class="{css_class}" d="([^"]+)"', element)]


def lightness(color: str) -> float:
    """Return the mean of a color's red, green and blue from 0 to 255, from #rgb or #rrggbb."""
    digits = color.lstrip('#')
    if len(digits) == 3:
        digits = ''.join(digit * 2 for digit in digits)
    return statistics.fmean(int(digits[index:index + 2], 16) for index in (0, 2, 4))


def ring_and_axis_heads(elements: List[str], name: str) -> Tuple[List[Point], List[Point]]:
    """Return the two heads in a turned axis's color in a panel: the ring's, then the axis's.

    The ring's head has its middle on the ring's near half. The axis's own head doesn't. A
    ValueError from the unpacking says that the panel has another number of heads in the color,
    or that not exactly one of them lies on the near half.
    """
    near_half = one_path(elements, f'{name}-turn')
    heads = panel_paths(elements, f'{name}-head')
    first, second = heads
    (ring_head,) = [head for head in heads
                    if min(distance_to_segment(head_middle(head), start, end)
                           for start, end in zip(near_half, near_half[1:]))
                    < ON_THE_NEAR_HALF]
    return ring_head, second if ring_head is first else first


def segments_cross(first: Tuple[Point, Point], second: Tuple[Point, Point]) -> bool:
    """Return whether two straight segments of a drawing cross or touch.

    Two segments on one line meet only where an end of one lies on the other.
    """
    second_sides = [signed_distance(point, *first) for point in second]
    first_sides = [signed_distance(point, *second) for point in first]
    if all(abs(side) < ON_THE_LINE for side in second_sides + first_sides):
        return any(distance_to_segment(point, *other) < ON_THE_LINE
                   for ends, other in ((first, second), (second, first)) for point in ends)
    return (second_sides[0] * second_sides[1] <= 0) and (first_sides[0] * first_sides[1] <= 0)


def polygon_gap(first: List[Point], second: List[Point]) -> float:
    """Return the shortest distance between two convex polygons of a drawing, 0 where they meet."""
    first_edges, second_edges = (list(zip(polygon, polygon[1:] + polygon[:1]))
                                 for polygon in (first, second))
    if (any(segments_cross(edge, other) for edge in first_edges for other in second_edges)
            or any(distance_inside(second, corner) >= 0 for corner in first)
            or any(distance_inside(first, corner) >= 0 for corner in second)):
        return 0.0
    return min([distance_to_segment(corner, *edge) for corner in first for edge in second_edges]
               + [distance_to_segment(corner, *edge) for corner in second for edge in first_edges])


class TestFixedAxes(unittest.TestCase):
    """The figure of the three turns: a roll about x, then a pitch and a yaw about the fixed axes.

    Each panel draws the fixed axes, the body after its turn and, dashed, before it.
    """

    def test_example_is_the_pages_and_gives_its_rounded_quaternion(self) -> None:
        """Compare the example's angles and their quaternion with the page's sentence."""
        figures = load_script()
        self.assertEqual(tuple(figures.TURNS_EXAMPLE), EXPECTED_TURNS_ANGLES)
        rounded = tuple(round(number, 3) for number in quaternion_of_angles(
            *EXPECTED_TURNS_ANGLES))
        self.assertEqual(rounded, EXPECTED_TURNS_QUATERNION)
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        self.assertIn('a roll of 40°, a pitch of 30° and a yaw of 50°, the angles of the figure '
                      r'of the three turns, give $\mathbf q$ ≈ (0.197, 0.360, 0.303, 0.860)',
                      page)

    def test_panels_turn_the_body_by_the_roll_then_the_pitch_and_the_yaw(self) -> None:
        """Read each panel's angles, its turned axis and the angles before its turn."""
        figures = load_script()
        panels = figures.turn_panels(figures.TURNS_EXAMPLE)
        self.assertEqual([tuple(panel.angles) for panel in panels],
                         [(0, 0, 0), (40, 0, 0), (40, 30, 0), (40, 30, 50)])
        self.assertEqual([panel.axis for panel in panels],
                         [None, figures.FixedAxis.X, figures.FixedAxis.Y, figures.FixedAxis.Z])
        self.assertEqual([axis.value for axis in figures.FixedAxis],
                         list(figures.COORDINATE_AXES))
        self.assertIsNone(panels[0].before)
        for before, panel in zip(panels, panels[1:]):
            self.assertEqual(panel.before, before.angles)

    def test_panels_have_the_titles_and_notes_that_the_page_refers_to(self) -> None:
        """Compare the panels' titles and notes with the ones that the page names."""
        figures = load_script()
        panels = figures.turn_panels(figures.TURNS_EXAMPLE)
        self.assertEqual([panel.title for panel in panels], EXPECTED_TURN_TITLES)
        self.assertEqual([panel.note for panel in panels], EXPECTED_TURN_NOTES)
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        self.assertIn('In the panel "2. Pitch", compare the fixed y axis with the dashed axis',
                      page)
        self.assertIn('Take the nose in the panel "3. Yaw" as an arrow of length 1', page)
        self.assertIn("so the body's left is on your right", page)

    def test_nose_after_the_three_turns_points_as_the_pages_formula_says(self) -> None:
        """Compare the oriented nose with the formula's three parts."""
        figures = load_script()
        _, pitch, yaw = (math.radians(angle) for angle in EXPECTED_TURNS_ANGLES)
        nose = figures.TURNS_EXAMPLE.orient(figures.BOX_NOSE)
        expected = (math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch),
                    -math.sin(pitch))
        for part, expected_part in zip(nose, expected):
            self.assertAlmostEqual(part, expected_part)

    def test_each_panel_draws_the_nose_where_its_orientation_takes_it(self) -> None:
        """Compare each panel's nose dot with the projected end of its oriented nose."""
        figures = load_script()
        for layout in figures.TURNS_LAYOUTS:
            dots = drawn_circles(figures.fixed_axes_figure(layout).svg(), 'nose-dot')
            panels = figures.turn_panels(figures.TURNS_EXAMPLE)
            self.assertEqual(len(dots), len(panels), layout.name)
            for index, (dot_middle, panel) in enumerate(zip(dots, panels)):
                expected = figures.turns_view(layout.panel_corner(index)).project(
                    figures.offset_point(
                        figures.ORIGIN, panel.angles.orient(figures.BOX_NOSE),
                        figures.TURNS_BODY_SIZE))
                self.assertAlmostEqual(dot_middle.x, expected.x, delta=ROUNDING)
                self.assertAlmostEqual(dot_middle.y, expected.y, delta=ROUNDING)

    def test_pitch_panel_draws_the_childs_y_axis_from_the_end_of_the_roll(self) -> None:
        """Compare the ray's two ends with the origin and the rolled y axis, and read its name."""
        figures = load_script()
        rolled_y = Vector3(0, math.cos(math.radians(40)), math.sin(math.radians(40)))
        for layout in figures.TURNS_LAYOUTS:
            svg = figures.fixed_axes_figure(layout).svg()
            start, end = path_points(svg, 'child-axis')
            view = figures.turns_view(layout.panel_corner(2))
            expected = view.project(figures.offset_point(figures.ORIGIN, rolled_y,
                                                         figures.CHILD_AXIS_REACH))
            self.assertEqual(start, Point(round(view.origin.x, 1), round(view.origin.y, 1)))
            self.assertAlmostEqual(end.x, expected.x, delta=ROUNDING)
            self.assertAlmostEqual(end.y, expected.y, delta=ROUNDING)
            texts = drawn_texts(svg)
            first = texts.index('child y before')
            self.assertEqual(' '.join(texts[first:first + 2]), 'child y before the pitch')

    def test_each_turn_panel_marks_its_axis_as_turned_and_rings_it(self) -> None:
        """Read which axis each panel marks, and count each axis's ring and its far side."""
        figures = load_script()
        for layout in figures.TURNS_LAYOUTS:
            svg = figures.fixed_axes_figure(layout).svg()
            active = re.findall(r'<path class="(\w)-line active-line"', svg)
            self.assertEqual(active, ['x', 'y', 'z'], layout.name)
            for name in ('x', 'y', 'z'):
                self.assertEqual(len(points_of_each_path(svg, f'{name}-turn')), 1, layout.name)
                self.assertEqual(len(points_of_each_path(svg, f'{name}-turn far-side')), 1,
                                 layout.name)

    def test_turned_axis_is_thicker_than_the_same_axis_elsewhere_in_both_schemes(self) -> None:
        """Compare the widths that each axis' lines show with, in their layout and scheme."""
        html = (ROOT / 'includes' / FIXED_AXES_INCLUDE_NAME).read_text(encoding='utf-8')
        for name in ('x', 'y', 'z'):
            widths: Dict[Tuple[Look, bool], List[float]] = defaultdict(list)
            for line in elements_with_class(html, 'path', f'{name}-line'):
                turned = 'active-line' in line.attributes['class'].split()
                for look, style in drawn_styles(html, line).items():
                    self.assertTrue(stroke_shows(style), (name, look))
                    widths[look, turned].append(length(style['stroke-width']))
            self.assertEqual(set(widths), {(look, turned) for look in LOOKS
                                           for turned in (False, True)}, name)
            for look in LOOKS:
                self.assertGreater(min(widths[look, True]), 1.5 * max(widths[look, False]),
                                   (name, look))

    def test_each_ring_lies_around_its_axis_beyond_the_body(self) -> None:
        """Check each ring's middle on its axis and its plane across it, beyond the body."""
        figures = load_script()
        for name, axis in figures.COORDINATE_AXES.items():
            ring = figures.turn_arrow_ring(axis, figures.TURN_RING_DISTANCE,
                                           figures.TURN_RING_RADIUS)
            self.assertEqual(ring.center, figures.offset_point(figures.ORIGIN, axis,
                                                               figures.TURN_RING_DISTANCE))
            self.assertAlmostEqual(dot(ring.first, axis), 0, msg=name)
            self.assertAlmostEqual(dot(cross(ring.first, ring.second), axis), 1, msg=name)
        self.assertGreater(figures.TURN_RING_DISTANCE, figures.TURNS_BODY_SIZE)

    def turned_rings(self, figures: ModuleType,
                     layout: Any) -> Iterator[Tuple[str, Point, List[str]]]:
        """Yield each turn's axis name, its ring's drawn center and its panel's elements."""
        panels = panel_elements(figures.fixed_axes_figure(layout).elements)
        for index, panel in enumerate(figures.turn_panels(figures.TURNS_EXAMPLE)):
            if panel.axis is None:
                continue
            ring = figures.turn_arrow_ring(figures.COORDINATE_AXES[panel.axis.value],
                                           figures.TURN_RING_DISTANCE, figures.TURN_RING_RADIUS)
            view = figures.turns_view(layout.panel_corner(index))
            yield panel.axis.value, view.project(ring.center), panels[index]

    def test_each_ring_reaches_its_radius_on_the_drawing(self) -> None:
        """Check the widest reach of each drawn ring from its center, in both layouts.

        Seen at an angle, a circle is an ellipse whose longer half axis is the circle's radius.
        """
        figures = load_script()
        for layout in figures.TURNS_LAYOUTS:
            for name, center, elements in self.turned_rings(figures, layout):
                points = [point for css_class in (f'{name}-turn', f'{name}-turn far-side')
                          for point in one_path(elements, css_class)]
                reach = max(distance_between(point, center) for point in points)
                self.assertAlmostEqual(reach, RING_RADIUS_ON_DRAWING,
                                       delta=RING_SAMPLING * RING_RADIUS_ON_DRAWING,
                                       msg=f'{layout.name}: {name}')

    def test_each_rings_head_has_the_expected_length_and_width(self) -> None:
        """Measure the drawn head on each ring: its width at the base and its length."""
        figures = load_script()
        for layout in figures.TURNS_LAYOUTS:
            for name, _, elements in self.turned_rings(figures, layout):
                ring_head, _ = ring_and_axis_heads(elements, name)
                tip, left, right = ring_head
                self.assertAlmostEqual(distance_between(left, right), RING_HEAD_WIDTH,
                                       delta=3 * ROUNDING, msg=f'{layout.name}: {name}')
                self.assertAlmostEqual(math.hypot(*head_direction(ring_head)), RING_HEAD_LENGTH,
                                       delta=3 * ROUNDING, msg=f'{layout.name}: {name}')

    def test_each_rings_head_stands_clear_of_its_axiss_own_head(self) -> None:
        """Check the gap between the two heads in a turned axis's color, in both layouts."""
        figures = load_script()
        for layout in figures.TURNS_LAYOUTS:
            for name, _, elements in self.turned_rings(figures, layout):
                ring_head, axis_head = ring_and_axis_heads(elements, name)
                self.assertGreater(polygon_gap(ring_head, axis_head), HEAD_GAP,
                                   f'{layout.name}: {name}')

    def test_rings_head_is_larger_than_the_gimbal_figures_and_longer_than_wide(self) -> None:
        """Compare the rings' head with the gimbal figure's head and its own width."""
        figures = load_script()
        self.assertGreater(figures.TURN_RING_HEAD.length, figures.TURN_HEAD.length)
        self.assertGreater(figures.TURN_RING_HEAD.width, figures.TURN_HEAD.width)
        self.assertGreater(figures.TURN_RING_HEAD.length, figures.TURN_RING_HEAD.width)

    def test_body_before_each_turn_is_a_dashed_outline_without_a_fill(self) -> None:
        """Check the stroke that each outline shows with, in its layout and both schemes."""
        figures = load_script()
        html = (ROOT / 'includes' / FIXED_AXES_INCLUDE_NAME).read_text(encoding='utf-8')
        outlines = elements_with_class(html, 'path', 'before-turn')
        self.assertEqual(len(outlines), len(figures.TURNS_LAYOUTS) * len(figures.FixedAxis))
        for outline in outlines:
            styles = drawn_styles(html, outline)
            self.assertEqual({look.dark for look in styles}, {False, True})
            for look, style in styles.items():
                self.assertTrue(stroke_shows(style), look)
                self.assertEqual(style['fill'], 'none', look)
                self.assertEqual(len(dash_pattern(style)), 2, look)
                dash, gap = dash_pattern(style)
                self.assertGreater(dash, 0, look)
                self.assertGreater(gap, 0, look)

    def test_outline_before_each_turn_is_the_body_of_the_panel_before(self) -> None:
        """Compare each outline with the outline around the faces drawn in the panel before.

        Each panel draws the fixed axes from the same place, so the body of the panel before,
        moved by the distance between the two panels, lies where the outline is.
        """
        figures = load_script()
        for layout in figures.TURNS_LAYOUTS:
            panels = panel_elements(figures.fixed_axes_figure(layout).elements)
            self.assertEqual(len(panels), 4, layout.name)
            for index in range(1, len(panels)):
                outlines = panel_paths(panels[index], 'before-turn')
                self.assertEqual(len(outlines), 1, f'{layout.name}, panel {index + 1}')
                before, now = layout.panel_corner(index - 1), layout.panel_corner(index)
                faces = [Point(point.x + now.x - before.x, point.y + now.y - before.y)
                         for css_class in BODY_FACE_CLASSES
                         for points in panel_paths(panels[index - 1], css_class)
                         for point in points]
                expected = convex_hull(faces)
                name = f'{layout.name}, panel {index + 1}'
                # Each corner of one outline lies on the other's boundary: rounded corners can
                # add a corner on a straight edge to either of them
                for corners, other in ((outlines[0], expected), (expected, outlines[0])):
                    edges = list(zip(other, other[1:] + other[:1]))
                    for corner in corners:
                        nearest = min(distance_to_segment(corner, start, end)
                                      for start, end in edges)
                        self.assertLess(nearest, 2 * ROUNDING, name)

    def test_body_shows_the_faces_toward_the_viewer_and_hides_its_underside(self) -> None:
        """Check that the level body, seen from above, shows its top and hides its underside."""
        figures = load_script()
        view = figures.view_from_behind(80, Point(150, 150), figures.TURNS_VIEW_AZIMUTH,
                                        figures.TURNS_VIEW_ELEVATION)
        figure = figures.Figure('body', 'A body', 300, 300)
        figures.add_box_body(figure, view, figures.Angles(0, 0, 0))
        drawn = [found for element in figure.elements
                 for found in re.findall(r'<path class="([\w-]+)"', element)]
        self.assertIn('left-top', drawn)
        self.assertIn('right-top', drawn)
        self.assertNotIn('under', drawn)
        self.assertNotIn('rear', drawn)

    def test_left_half_of_the_body_is_darker_in_both_color_schemes(self) -> None:
        """Compare the lightness of the left and the right half's colors in both schemes."""
        rules = dict(load_script().FIXED_AXES_RULES)
        for selector in ('.lv-math .lv-fig', '[data-md-color-scheme=slate] .lv-math .lv-fig'):
            colors = dict(re.findall(r'--lv-([\w-]+):(#\w+)', rules[selector]))
            self.assertLess(lightness(colors['left-top']), lightness(colors['right-top']))
            self.assertLess(lightness(colors['left-side']), lightness(colors['right-side']))

    def test_start_panel_names_the_nose_and_the_darker_left_half(self) -> None:
        """Count the two labels in the drawing, in both layouts."""
        figures = load_script()
        for layout in figures.TURNS_LAYOUTS:
            texts = drawn_texts(figures.fixed_axes_figure(layout).svg())
            self.assertEqual(texts.count('nose'), 1, layout.name)
            self.assertEqual(texts.count('left half, darker'), 1, layout.name)

    def test_narrow_layout_stacks_the_panels_and_the_wide_one_has_two_rows_of_two(self) -> None:
        """Compare the four panels' corners in each layout, and the drawings' widths."""
        figures = load_script()
        narrow, wide = figures.TURNS_LAYOUTS
        self.assertEqual([narrow.panel_corner(index).x for index in range(4)], [0] * 4)
        tops = [narrow.panel_corner(index).y for index in range(4)]
        self.assertTrue(all(later - earlier >= figures.TURN_PANEL_HEIGHT
                            for earlier, later in zip(tops, tops[1:])), tops)
        width, height = figures.TURN_PANEL_WIDTH, figures.TURN_PANEL_HEIGHT
        self.assertEqual({wide.panel_corner(index) for index in range(4)},
                         {Point(0, 0), Point(width, 0), Point(0, height), Point(width, height)})
        self.assertEqual(figures.fixed_axes_figure(narrow).width, figures.DRAWING_WIDTH)
        self.assertEqual(figures.fixed_axes_figure(wide).width, 2 * figures.DRAWING_WIDTH)

    def test_fixed_axes_caption_names_the_rings_the_outline_and_the_ray(self) -> None:
        """Look for the caption's phrases on the rings, the outline, the ray and the angles."""
        caption = load_script().fixed_axes_caption(load_script().TURNS_EXAMPLE)
        self.assertIn('Each ring shows the positive direction of its turn', caption)
        self.assertIn('the dashed outline is the body before the turn', caption)
        self.assertIn('is the child’s y axis before the pitch', caption)
        self.assertIn('The angles 40°, 30° and 50° are example values.', caption)


def same_outline(drawn: List[Point], expected: List[Point], tolerance: float) -> bool:
    """Return whether two closed outlines have the same corners in the same order around them.

    Each drawn corner lies within tolerance of the expected corner at its place. The drawn
    outline may start at another corner and run the other way round.
    """
    if len(drawn) != len(expected):
        return False
    for direction in (expected, expected[::-1]):
        for start in range(len(direction)):
            if all(distance_between(point, corner) <= tolerance
                   for point, corner in zip(drawn, direction[start:] + direction[:start])):
                return True
    return False


def distance_inside(outline: Sequence[Point], point: Point) -> float:
    """Return how far a point lies inside a convex outline on a drawing, negative outside."""
    edges = list(zip(outline, list(outline[1:]) + [outline[0]]))
    # The sign of the outline's area tells in which direction its corners run
    clockwise = sum((second.x - first.x) * (second.y + first.y) for first, second in edges) < 0
    return min(signed_distance(point, first, second) * (1 if clockwise else -1)
               for first, second in edges)


def shadow_panels(figures: ModuleType, layout: Any) -> Tuple[List[str], List[str]]:
    """Return the elements of the two panels of a layout of the figure of the nose's shadow.

    A ValueError from the unpacking says that the layout has another number of panels.
    """
    nose_panel, shadow_panel = panel_elements(
        figures.nose_heading_figure(layout, figures.TURNS_EXAMPLE).elements)
    return nose_panel, shadow_panel


def one_path(elements: List[str], css_class: str) -> List[Point]:
    """Return the points of the one path of a class among a panel's elements.

    A ValueError from the unpacking says that the panel has no such path, or more.
    """
    (path,) = panel_paths(elements, css_class)
    return path


def overhead_view_of(figures: ModuleType, layout: Any) -> View:
    """Return the view of a layout's second panel, the floor from straight above."""
    if layout.columns == 2:
        return figures.overhead_view(Point(figures.SHADOW_PANEL_WIDTH, 0),
                                     max(figures.OBLIQUE_HEIGHT, figures.OVERHEAD_HEIGHT))
    return figures.overhead_view(Point(0, figures.OBLIQUE_HEIGHT), figures.OVERHEAD_HEIGHT)


class TestPolygonGap(unittest.TestCase):
    """polygon_gap() gives the shortest distance between two convex polygons of a drawing."""

    LEFT = [Point(0, 0), Point(2, 0), Point(0, 2)]

    def test_triangles_apart_on_one_line_have_the_gap_between_their_nearest_corners(
            self) -> None:
        """Check two triangles with an edge each on the x axis, 8 units apart."""
        right = [Point(10, 0), Point(12, 0), Point(10, 2)]
        self.assertAlmostEqual(polygon_gap(self.LEFT, right), 8)

    def test_triangles_that_touch_on_one_line_have_no_gap(self) -> None:
        """Check two triangles with an edge each on the x axis that share a corner."""
        touching = [Point(2, 0), Point(4, 0), Point(2, 2)]
        self.assertEqual(polygon_gap(self.LEFT, touching), 0)

    def test_triangles_whose_edges_cross_have_no_gap(self) -> None:
        """Check two triangles in a star, where no corner of one lies inside the other."""
        upward = [Point(0, 0), Point(6, 0), Point(3, 5.2)]
        downward = [Point(0, 3.5), Point(6, 3.5), Point(3, -1.7)]
        self.assertEqual(polygon_gap(upward, downward), 0)

    def test_triangle_inside_another_has_no_gap(self) -> None:
        """Check a triangle whose edges don't meet the other's, because it lies inside it."""
        outer = [Point(-1, -1), Point(5, -1), Point(-1, 5)]
        self.assertEqual(polygon_gap(outer, self.LEFT), 0)


class TestSameOutline(unittest.TestCase):
    """same_outline() compares two closed outlines corner by corner around them."""

    SQUARE = [Point(0, 0), Point(4, 0), Point(4, 4), Point(0, 4)]
    TOLERANCE = 0.1  # how far a drawn corner may lie from the expected one, in SVG units

    def test_outline_from_another_corner_and_the_other_way_round_is_the_same(self) -> None:
        """Check the square from its third corner backward, with one corner 0.05 off."""
        drawn = [Point(4, 4.05), Point(4, 0), Point(0, 0), Point(0, 4)]
        self.assertTrue(same_outline(drawn, self.SQUARE, self.TOLERANCE))

    def test_outline_with_two_neighboring_corners_swapped_differs(self) -> None:
        """Check the square with its first two corners swapped, so that it crosses itself."""
        drawn = [Point(4, 0), Point(0, 0), Point(4, 4), Point(0, 4)]
        self.assertFalse(same_outline(drawn, self.SQUARE, self.TOLERANCE))

    def test_outline_with_a_corner_repeated_in_place_of_another_differs(self) -> None:
        """Check the square with its third corner in place of its fourth."""
        drawn = [Point(0, 0), Point(4, 0), Point(4, 4), Point(4, 4)]
        self.assertFalse(same_outline(drawn, self.SQUARE, self.TOLERANCE))


class TestNoseHeading(unittest.TestCase):
    """The figure of the nose's shadow: the body above a level floor, and the floor from above.

    The first panel shows the unit nose, the light rays through its ends and its shadow. The
    second shows the shadow from straight above, with its parts and its angle from x, the yaw.
    """

    def test_shadow_has_the_pages_parts_length_and_angle(self) -> None:
        """Compute the shadow's two parts, its length and its heading for the example."""
        figures = load_script()
        shadow = figures.nose_shadow(figures.TURNS_EXAMPLE)
        self.assertEqual((round(shadow.along_x, 2), round(shadow.along_y, 2),
                          round(shadow.length, 2)), (0.56, 0.66, 0.87))
        self.assertAlmostEqual(shadow.length, math.cos(math.radians(30)))
        self.assertAlmostEqual(figures.shadow_heading(figures.TURNS_EXAMPLE), 50)

    def test_pages_formula_gives_the_shadows_parts_from_the_quaternion(self) -> None:
        """Check both parts from the exact quaternion and the page's from the rounded one."""
        figures = load_script()
        shadow = figures.nose_shadow(figures.TURNS_EXAMPLE)
        for quaternion, along_x, along_y, places in (
                (quaternion_of_angles(*EXPECTED_TURNS_ANGLES), shadow.along_x, shadow.along_y,
                 9),
                (Quaternion(*EXPECTED_TURNS_QUATERNION), 0.557, 0.663, 3)):
            x, y, z, w = quaternion
            self.assertAlmostEqual(1 - 2 * (y * y + z * z), along_x, places=places)
            self.assertAlmostEqual(2 * (w * z + x * y), along_y, places=places)
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        self.assertIn(r'$\operatorname{atan2}(0.663, 0.557)$ ≈ 50°', page)

    def test_each_panel_has_its_texts_in_both_layouts(self) -> None:
        """Read the texts of each panel in drawing order, in both layouts."""
        figures = load_script()
        for layout in figures.SHADOW_LAYOUTS:
            nose_panel, shadow_panel = shadow_panels(figures, layout)
            self.assertEqual(drawn_texts(''.join(nose_panel)), EXPECTED_NOSE_TEXTS, layout.name)
            self.assertEqual(drawn_texts(''.join(shadow_panel)), EXPECTED_SHADOW_TEXTS,
                             layout.name)

    def test_wide_layout_has_the_panels_side_by_side_and_the_narrow_one_below(self) -> None:
        """Check where the second panel's frame stands in each layout."""
        figures = load_script()
        for layout, second_corner in zip(
                figures.SHADOW_LAYOUTS, (Point(0, figures.OBLIQUE_HEIGHT),
                                         Point(figures.SHADOW_PANEL_WIDTH, 0))):
            svg = figures.nose_heading_figure(layout, figures.TURNS_EXAMPLE).svg()
            frames = drawn_rectangles(svg, 'panel-frame')
            self.assertEqual([(frame.left, frame.top) for frame in frames],
                             [(4, 4), (second_corner.x + 4, second_corner.y + 4)], layout.name)

    def test_nose_is_an_arrow_of_length_1_from_the_bodys_middle(self) -> None:
        """Check the nose's direction in 3D and its arrow from the first panel's origin."""
        figures = load_script()
        ends = figures.nose_ends(figures.TURNS_EXAMPLE)
        self.assertAlmostEqual(math.hypot(*ends.tip), 1)
        view = figures.oblique_view(Point(0, 0))
        for layout in figures.SHADOW_LAYOUTS:
            nose_panel, _ = shadow_panels(figures, layout)
            line = one_path(nose_panel, 'nose-line')
            tip = one_path(nose_panel, 'nose-head')[0]
            self.assertEqual(line[0], view.origin, layout.name)
            self.assertLess(distance_between(tip, view.project(ends.tip)), 2 * ROUNDING,
                            layout.name)

    def test_light_rays_fall_straight_down_through_the_nose_to_the_floor(self) -> None:
        """Check each dashed ray: it is vertical and ends on the floor below an end of the nose.

        The first ray starts at the nose's start. The second starts level with it and passes
        the nose's tip.
        """
        figures = load_script()
        ends = figures.nose_ends(figures.TURNS_EXAMPLE)
        view = figures.oblique_view(Point(0, 0))
        for layout in figures.SHADOW_LAYOUTS:
            nose_panel, _ = shadow_panels(figures, layout)
            rays = panel_paths(nose_panel, 'light-ray')
            self.assertEqual(len(rays), 2, layout.name)
            for (top, bottom), below in zip(rays, (ends.under_start, ends.under_tip)):
                self.assertAlmostEqual(top.x, bottom.x, delta=ROUNDING, msg=layout.name)
                self.assertLess(distance_between(bottom, view.project(below)), 2 * ROUNDING,
                                layout.name)
            self.assertEqual(rays[0][0], view.origin, layout.name)
            self.assertLess(distance_between(rays[1][0], view.project(ends.above_tip)),
                            2 * ROUNDING, layout.name)
            self.assertLess(distance_to_segment(view.project(ends.tip), *rays[1]), ROUNDING,
                            layout.name)

    def test_shadow_is_as_long_as_the_level_side_of_the_pitchs_triangle(self) -> None:
        """Compare the shadow's arrow on the floor with the level line from the nose's start."""
        figures = load_script()
        ends = figures.nose_ends(figures.TURNS_EXAMPLE)
        view = figures.oblique_view(Point(0, 0))
        for layout in figures.SHADOW_LAYOUTS:
            nose_panel, _ = shadow_panels(figures, layout)
            start, corner = one_path(nose_panel, 'reference')
            shadow_start = one_path(nose_panel, 'shadow-line')[0]
            shadow_tip = one_path(nose_panel, 'shadow-head')[0]
            self.assertLess(distance_between(shadow_start, view.project(ends.under_start)),
                            2 * ROUNDING, layout.name)
            self.assertLess(distance_between(shadow_tip, view.project(ends.under_tip)),
                            2 * ROUNDING, layout.name)
            self.assertAlmostEqual(distance_between(shadow_start, shadow_tip),
                                   distance_between(start, corner), delta=2 * ROUNDING,
                                   msg=layout.name)

    def test_right_angle_mark_follows_the_level_line_and_the_ray(self) -> None:
        """Check the mark's ends on the two sides that meet at the triangle's right angle."""
        figures = load_script()
        ends = figures.nose_ends(figures.TURNS_EXAMPLE)
        view = figures.oblique_view(Point(0, 0))
        corner, tip = view.project(ends.above_tip), view.project(ends.tip)
        for layout in figures.SHADOW_LAYOUTS:
            nose_panel, _ = shadow_panels(figures, layout)
            on_level, _, on_ray = one_path(nose_panel, 'right-angle')
            for end, side_end in ((on_level, view.origin), (on_ray, tip)):
                self.assertLess(distance_to_segment(end, corner, side_end), ROUNDING,
                                layout.name)
                self.assertAlmostEqual(distance_between(end, corner),
                                       figures.RIGHT_ANGLE_SIZE, delta=2 * ROUNDING,
                                       msg=layout.name)

    def test_shadow_from_above_has_the_parts_and_the_angle_of_the_yaw(self) -> None:
        """Read the shadow's parts from its drawn arrow: x points up and y to the left."""
        figures = load_script()
        shadow = figures.nose_shadow(figures.TURNS_EXAMPLE)
        for layout in figures.SHADOW_LAYOUTS:
            view = overhead_view_of(figures, layout)
            _, shadow_panel = shadow_panels(figures, layout)
            start = one_path(shadow_panel, 'shadow-line')[0]
            tip = one_path(shadow_panel, 'shadow-head')[0]
            self.assertEqual(start, view.origin, layout.name)
            along_x = (view.origin.y - tip.y) / view.scale
            along_y = (view.origin.x - tip.x) / view.scale
            self.assertAlmostEqual(along_x, shadow.along_x, delta=ROUNDING / view.scale * 2)
            self.assertAlmostEqual(along_y, shadow.along_y, delta=ROUNDING / view.scale * 2)
            self.assertAlmostEqual(math.degrees(math.atan2(along_y, along_x)),
                                   figures.TURNS_EXAMPLE.yaw, delta=0.1)

    def test_parts_guides_run_from_the_arrows_tip_to_x_and_to_y(self) -> None:
        """Check the two dashed guides from above: each ends where the tip meets an axis.

        x points up and y to the left. So the tip's part along x lies on the x arrow at the
        tip's height, to the right of the tip, and its part along y lies on the y arrow straight
        below the tip.
        """
        figures = load_script()
        for layout in figures.SHADOW_LAYOUTS:
            origin = overhead_view_of(figures, layout).origin
            _, shadow_panel = shadow_panels(figures, layout)
            tip = one_path(shadow_panel, 'shadow-head')[0]
            from_tip, on_x, from_tip_again, on_y = one_path(shadow_panel, 'reference')
            for point, expected in ((from_tip, tip), (from_tip_again, tip),
                                    (on_x, Point(origin.x, tip.y)),
                                    (on_y, Point(tip.x, origin.y))):
                self.assertLess(distance_between(point, expected), 2 * ROUNDING, layout.name)

    def test_parts_measures_span_from_the_origin_to_the_guides_ends(self) -> None:
        """Check the measuring line beside each part: it is as long as the part on its axis."""
        figures = load_script()
        for layout in figures.SHADOW_LAYOUTS:
            origin = overhead_view_of(figures, layout).origin
            _, shadow_panel = shadow_panels(figures, layout)
            tip = one_path(shadow_panel, 'shadow-head')[0]
            along_x, along_y = (measure[:2] for measure in
                                panel_paths(shadow_panel, 'dimension'))
            self.assertAlmostEqual(along_x[0].x, along_x[1].x, delta=ROUNDING)
            self.assertAlmostEqual(along_x[0].y, origin.y, delta=ROUNDING)
            self.assertAlmostEqual(along_x[1].y, tip.y, delta=2 * ROUNDING)
            self.assertAlmostEqual(along_y[0].y, along_y[1].y, delta=ROUNDING)
            self.assertAlmostEqual(along_y[0].x, origin.x, delta=ROUNDING)
            self.assertAlmostEqual(along_y[1].x, tip.x, delta=2 * ROUNDING)

    def test_darker_area_is_the_shadow_of_every_corner_of_the_body(self) -> None:
        """Compare the drawn footprint with the hull of the body's corners dropped to the floor.

        The test turns the corners with the quaternion of the page's formulas, not with the
        script's turns, in both panels and both layouts.
        """
        figures = load_script()
        quaternion = quaternion_of_angles(*EXPECTED_TURNS_ANGLES)
        dropped = [Vector3(turned.x, turned.y, -figures.FLOOR_DEPTH)
                   for turned in (turned_by_quaternion(quaternion, corner)
                                  for corner in figures.box_corners())]
        for layout in figures.SHADOW_LAYOUTS:
            views = (figures.oblique_view(Point(0, 0)), overhead_view_of(figures, layout))
            for view, panel in zip(views, shadow_panels(figures, layout)):
                expected = convex_hull([view.project(corner) for corner in dropped])
                drawn = one_path(panel, 'body-shadow')
                self.assertTrue(same_outline(drawn, expected, 2 * ROUNDING),
                                f'{layout.name}: {drawn} against {expected}')

    def test_x_points_up_and_y_to_the_left_on_the_view_from_above(self) -> None:
        """Check the drawn arrows of x and y: each tip and each name in its direction."""
        figures = load_script()
        for layout in figures.SHADOW_LAYOUTS:
            view = overhead_view_of(figures, layout)
            _, shadow_panel = shadow_panels(figures, layout)
            for name, direction in (('x', Point(0, -1)), ('y', Point(-1, 0))):
                tip = one_path(shadow_panel, f'{name}-head')[0]
                offset = Point(tip.x - view.origin.x, tip.y - view.origin.y)
                self.assertGreater(cosine(offset, direction), ALONG, name)
                self.assertAlmostEqual(math.hypot(*offset),
                                       figures.FLOOR_AXIS_REACH * view.scale,
                                       delta=2 * ROUNDING, msg=name)
                named = text_position(''.join(shadow_panel), name)
                self.assertGreater(cosine(Point(named.x - view.origin.x,
                                                named.y - view.origin.y), direction),
                                   ALONG - 0.01, name)

    def test_body_shadow_keeps_its_margin_from_the_floors_edges(self) -> None:
        """Check each corner of the body's shadow against the ends of the drawn floor."""
        figures = load_script()
        floor = figures.FLOOR
        for corner in figures.body_shadow_corners(figures.TURNS_EXAMPLE):
            self.assertGreaterEqual(min(corner.x - floor.low_x, floor.high_x - corner.x,
                                        corner.y - floor.low_y, floor.high_y - corner.y),
                                    FLOOR_MARGIN, corner)

    def test_body_shadow_lies_inside_the_drawn_floor_in_both_panels(self) -> None:
        """Check each corner of the drawn shadow against the drawn floor, in both layouts."""
        figures = load_script()
        for layout in figures.SHADOW_LAYOUTS:
            for index, panel in enumerate(shadow_panels(figures, layout)):
                floor = one_path(panel, 'floor')
                for vertex in one_path(panel, 'body-shadow'):
                    self.assertGreaterEqual(distance_inside(floor, vertex),
                                            FLOOR_MARGIN_ON_DRAWING,
                                            f'{layout.name}, panel {index + 1}: {vertex}')

    def test_caption_says_what_the_dashed_rays_and_the_darker_area_are(self) -> None:
        """Check that the caption names the light rays, the whole body's shadow and the view."""
        caption = load_script().nose_heading_caption()
        self.assertIn('The two dashed vertical lines are the light rays through the two ends of '
                      'the nose', caption)
        self.assertIn('the darker area on the floor is the shadow of the whole body', caption)
        self.assertIn('The second panel shows the floor from straight above.', caption)

    def test_caption_leaves_the_values_to_the_text_and_the_drawing(self) -> None:
        """Check that the caption has no number and ends with the words Example values."""
        caption = load_script().nose_heading_caption()
        self.assertIsNone(re.search(r'\d', caption), caption)
        self.assertTrue(caption.endswith('Example values.'), caption)

    def test_title_gives_the_angles_the_nose_and_the_shadows_parts(self) -> None:
        """Check that the accessible name has the angles, the lengths and the parts."""
        figures = load_script()
        title = figures.nose_heading_title(figures.TURNS_EXAMPLE)
        for part in ('the roll of 40°, the pitch of 30° and the yaw of 50°',
                     'an arrow of the length 1, tipped down by 30°', 'the length 0.87',
                     'the parts 0.56 along x and 0.66 along y', 'at 50° from the x direction'):
            self.assertIn(part, title)


if __name__ == '__main__':
    unittest.main()

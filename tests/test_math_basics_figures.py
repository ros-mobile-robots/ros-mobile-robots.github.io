"""Tests for scripts/figures/math_basics_figures.py.

The script writes the figures of the Noise and Covariance page as four includes and two figures
of the Quaternions page as one include each.

Run from the repository root: python -m unittest discover -s tests
"""

from collections import Counter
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
from typing import Tuple
import unittest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tests'))
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))

from board_drawings import cross  # noqa: E402
from board_drawings import dot  # noqa: E402
from board_drawings import Point  # noqa: E402
from board_drawings import Vector3  # noqa: E402
from board_drawings import View  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
from math_basics_figures import Quaternion  # noqa: E402

FIGURES = ROOT / 'scripts' / 'figures'
SCRIPT = FIGURES / 'math_basics_figures.py'
PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'noise-and-covariance.md'
QUATERNIONS_PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'quaternions.md'
# The script's includes on the Noise and Covariance page, its two includes on the Quaternions
# page, and all of them in the order of their names
NOISE_INCLUDE_NAMES = ['math-covariance-axes.html', 'math-covariance-scatter.html',
                       'math-covariance-shares.html', 'math-normal-distribution.html']
QUATERNION_INCLUDE_NAME = 'math-quaternion-circle.html'
ROTATION_INCLUDE_NAME = 'math-rotation-axis-angle.html'
# The include of scripts/figures/imu_sim_robot_figures.py with Remo's mounting, on that page
MOUNTING_INCLUDE_NAME = 'quaternions-remo-mounting.html'
INCLUDE_NAMES = NOISE_INCLUDE_NAMES + [QUATERNION_INCLUDE_NAME, ROTATION_INCLUDE_NAME]
# The includes of scripts/figures/imu_noise_figures.py that the page shows first, in "The noise
# of one value": the readings during a turn, the readings at rest against time, and the three
# readings of the worked example
OTHER_SCRIPTS_INCLUDES = ['imu-noise-turn.html', 'imu-noise-trace.html',
                          'imu-noise-three-readings.html']
# A row of the page's table of the shares inside: the standard deviations, then the shares for
# one, two and three values, such as "| 1 standard deviation | 68.3 % | 39.3 % | 19.9 % |"
SHARES_ROW = re.compile(r'\| (\d) standard deviations? \| ([\d.]+ %) \| ([\d.]+ %) \| '
                        r'([\d.]+ %) \|')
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
# The round cloud's sample covariance in the page's text, such as "about −0.009 cm²"
ROUND_CLOUD_SENTENCE = r'its 200 pairs have a sample covariance \$s_\{xy\}\$ of about (\S+) cm²'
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
    """Return the file names of the includes that a page shows, from the top."""
    return re.findall(r'^--8<-- "includes/([^"]+\.html)"$', page.read_text(encoding='utf-8'),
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

    def test_quaternions_page_shows_its_four_figures_in_order(self) -> None:
        """Check the axis and angle, the roll, pitch and yaw, Remo's mounting and the circle."""
        self.assertEqual(page_include_names(QUATERNIONS_PAGE),
                         [ROTATION_INCLUDE_NAME, 'quaternions-roll-pitch-yaw.html',
                          MOUNTING_INCLUDE_NAME, QUATERNION_INCLUDE_NAME])

    def test_quaternions_pages_includes_have_no_id_in_common(self) -> None:
        ids: List[str] = []
        for include_name in page_include_names(QUATERNIONS_PAGE):
            ids += re.findall(r' id="([^"]+)"',
                              (ROOT / 'includes' / include_name).read_text(encoding='utf-8'))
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

    def test_page_shows_the_turn_the_trace_and_the_three_readings_before_the_scripts_figures(
            self) -> None:
        self.assertEqual(page_include_names()[:len(OTHER_SCRIPTS_INCLUDES)],
                         OTHER_SCRIPTS_INCLUDES)

    def test_pages_includes_have_no_id_in_common(self) -> None:
        # The page shows this script's figures and three of imu_noise_figures.py
        shown = page_include_names()
        self.assertEqual(len(shown), len(NOISE_INCLUDE_NAMES) + len(OTHER_SCRIPTS_INCLUDES))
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
        self.assertIn('the ellipse crosses at a positive displacement of '
                      f'$4/\\sqrt{{{variance:g}}}$ cm, about {crossing:.2f} cm.', page)
        self.assertIn('The standard deviation of $x$ is '
                      f'$\\sigma_x = \\sqrt{{{variance:g}}}$ cm, about {half_width:.2f} cm.', page)
        self.assertIn("At the ellipse's rightmost point, "
                      f'$x - \\mu_x = \\sqrt{{{variance:g}}}$ cm.', page)

    def test_page_gives_no_position_of_the_example_ellipse_without_its_mean(self) -> None:
        # The example has a covariance matrix and no mean, so only displacements are known
        section = PAGE.read_text(encoding='utf-8').split('### The covariance ellipsoid\n')[1]
        section = section.split('\n## ')[0]
        self.assertNotRegex(section, r'at \$x\$ = [\d.]+ cm')

    def test_axes_caption_marks_each_rounded_root_as_approximate(self) -> None:
        caption = load_script().covariance_axes_caption()
        for rounded_root in ('√8 cm ≈ 2.83 cm', '√2 cm ≈ 1.41 cm', '√5 cm ≈ 2.24 cm'):
            self.assertEqual(caption.count(rounded_root), 1, rounded_root)
        self.assertNotIn(' cm = ', caption)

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
    """A label on an ellipse stands on its ellipse and leaves the neighboring ones free."""

    def test_each_share_label_is_centered_on_its_ellipse(self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        labels = figures.share_labels(plot, figures.EXAMPLE_COVARIANCE)
        for multiple, label in zip(figures.STANDARD_DEVIATIONS, labels):
            center = in_centimeters(figures, plot, label.center.x, label.center.y)
            self.assertAlmostEqual(
                figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE, center), multiple)

    def test_each_share_label_lies_between_the_ellipses_inside_and_outside_its_own(
            self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        labels = figures.share_labels(plot, figures.EXAMPLE_COVARIANCE)
        for multiple, label in zip(figures.STANDARD_DEVIATIONS, labels):
            for x, y in edge_points(label.box):
                distance = figures.mahalanobis_distance(figures.EXAMPLE_COVARIANCE,
                                                        in_centimeters(figures, plot, x, y))
                self.assertGreater(distance, multiple - 1, f'{multiple} σ at {x:.1f}, {y:.1f}')
                self.assertLess(distance, multiple + 1, f'{multiple} σ at {x:.1f}, {y:.1f}')

    def test_each_share_label_stays_inside_the_plot(self) -> None:
        figures = load_script()
        plot = figures.OVERVIEW_PLOT
        left, bottom = plot.at(plot.low, plot.low)
        right, top = plot.at(plot.high_x, plot.high_y)
        for label in figures.share_labels(plot, figures.EXAMPLE_COVARIANCE):
            self.assertGreater(label.box.x, left)
            self.assertLess(label.box.x + label.box.width, right)
            self.assertGreater(label.box.y, top)
            self.assertLess(label.box.y + label.box.height, bottom)

    def test_share_label_names_its_standard_deviations_and_the_share_inside(self) -> None:
        spans = load_script().share_label_spans(2)
        self.assertEqual([span.content for span in spans], ['2', 'σ', ': 86.5 %'])

    def test_shares_figure_leaves_a_gap_in_each_ellipse_for_its_label(self) -> None:
        svg = load_script().covariance_shares_figure().svg()
        self.assertEqual(svg.count('fill="black"'), 3)
        self.assertEqual(svg.count('class="ring" d="M'), 3)
        self.assertEqual(svg.count('mask="url(#math-covariance-shares-gaps)"'), 3)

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

    def test_sample_covariance_of_the_pages_four_readings_is_0_or_4_thirds(self) -> None:
        figures = load_script()
        signs_apart = [figures.Deviation(x, y) for x, y in ((-1, -1), (-1, 1), (1, -1), (1, 1))]
        signs_together = [figures.Deviation(x, y) for x, y in ((-1, -1), (-1, -1), (1, 1),
                                                               (1, 1))]
        self.assertEqual(figures.sample_covariance(signs_apart).xy, 0)
        self.assertAlmostEqual(figures.sample_covariance(signs_together).xy, 4 / 3)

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

    def test_axes_figure_draws_each_semi_axis_from_the_mean_to_its_eigenvector_end(self) -> None:
        figures = load_script()
        plot = figures.CLOSE_PLOT
        svg = figures.covariance_axes_figure().svg()
        semi_axes = re.findall(r'class="semi-axis" d="M([\d.]+),([\d.]+) L([\d.]+),([\d.]+)"', svg)
        expected_ends = [(2, 2), (1, -1)]  # cm: √8 along (1, 1) and √2 along (1, −1)
        self.assertEqual(len(semi_axes), len(expected_ends))
        for (start_x, start_y, end_x, end_y), expected in zip(semi_axes, expected_ends):
            self.assertEqual((float(start_x), float(start_y)), (plot.origin.x, plot.origin.y))
            end = in_centimeters(figures, plot, float(end_x), float(end_y))
            self.assertAlmostEqual(end.x, expected[0], delta=ROUNDING / plot.pixels_per_cm)
            self.assertAlmostEqual(end.y, expected[1], delta=ROUNDING / plot.pixels_per_cm)

    def test_axes_figure_labels_the_semi_axes_the_angle_and_the_circle(self) -> None:
        svg = load_script().covariance_axes_figure().svg()
        for label in ('2.83 cm', '1.41 cm', '45°', '2.24 cm'):
            self.assertEqual(svg.count(f'>{label}</'), 1, label)

    def test_normal_distribution_figure_ends_each_bracket_at_its_standard_deviations(
            self) -> None:
        figures = load_script()
        svg = figures.normal_distribution_figure().svg()
        brackets = re.findall(
            r'class="share-bracket" d="M([\d.]+),\S+ V\S+ H\S+ M\S+ H([\d.]+) ', svg)
        self.assertEqual(len(brackets), len(figures.STANDARD_DEVIATIONS))
        for multiple, (left, right) in zip(figures.STANDARD_DEVIATIONS, brackets):
            half = multiple * figures.BELL_PIXELS_PER_SIGMA
            self.assertAlmostEqual(float(left), figures.BELL_CENTER_X - half, delta=ROUNDING)
            self.assertAlmostEqual(float(right), figures.BELL_CENTER_X + half, delta=ROUNDING)

    def test_normal_distribution_figure_labels_the_brackets_with_the_shares(self) -> None:
        svg = load_script().normal_distribution_figure().svg()
        for share in ('68.3 %', '95.4 %', '99.7 %'):
            self.assertEqual(svg.count(f'>{share}</text>'), 1, share)

    def test_bell_height_at_one_standard_deviation_is_the_peak_times_e_to_minus_a_half(
            self) -> None:
        figures = load_script()
        self.assertAlmostEqual(figures.bell_height(1), figures.BELL_PEAK * math.exp(-0.5))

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


class TestQuaternionCircle(unittest.TestCase):
    """The quaternion figure shows a yaw's quaternion at half the yaw on the unit circle."""

    def test_yaw_only_quaternion_of_no_yaw_is_the_identity(self) -> None:
        self.assertEqual(load_script().yaw_only_quaternion(0), (0, 0, 0, 1))

    def test_yaw_only_quaternion_of_remos_imu_is_minus_and_plus_the_root_of_a_half(self) -> None:
        figures = load_script()
        quaternion = figures.yaw_only_quaternion(figures.REMO_IMU_YAW)
        self.assertEqual((quaternion.x, quaternion.y), (0, 0))
        self.assertAlmostEqual(quaternion.z, -math.sqrt(0.5))
        self.assertAlmostEqual(quaternion.w, math.sqrt(0.5))

    def test_yaw_only_quaternion_has_the_length_1(self) -> None:
        figures = load_script()
        for yaw in (-170, -90, 30, 180, 400):
            self.assertAlmostEqual(math.hypot(*figures.yaw_only_quaternion(yaw)), 1, msg=str(yaw))

    def test_yaw_only_quaternion_of_a_full_turn_more_is_the_opposite_quaternion(self) -> None:
        figures = load_script()
        quaternion = figures.yaw_only_quaternion(figures.REMO_IMU_YAW)
        turned_once_more = figures.yaw_only_quaternion(figures.REMO_IMU_YAW + 360)
        self.assertAlmostEqual(turned_once_more.z, -quaternion.z)
        self.assertAlmostEqual(turned_once_more.w, -quaternion.w)

    def test_remos_yaw_is_the_angle_in_the_quaternions_pages_heading(self) -> None:
        figures = load_script()
        self.assertIn(f"## Remo's IMU, turned by {figures.degrees_text(figures.REMO_IMU_YAW)}\n",
                      QUATERNIONS_PAGE.read_text(encoding='utf-8'))

    def test_quaternions_page_gives_the_quaternion_that_the_figure_draws(self) -> None:
        figures = load_script()
        quaternion = figures.yaw_only_quaternion(figures.REMO_IMU_YAW)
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
        figures = load_script()
        plot = figures.QUATERNION_PLOT
        w, z = quaternion_numbers(
            plot, *drawn_point(figures.quaternion_circle_figure().svg(), 'estimate-dot'))
        half_yaw = math.radians(figures.REMO_IMU_YAW / 2)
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
        self.assert_half_yaw_arc_turns(load_script().REMO_IMU_YAW / 2, '1')

    def test_half_yaw_arc_of_a_positive_yaw_turns_counterclockwise_on_the_screen(self) -> None:
        self.assert_half_yaw_arc_turns(60, '0')

    def test_half_yaw_arcs_arrowhead_has_its_tip_at_the_arcs_end(self) -> None:
        figures = load_script()
        figure = figures.Figure('test', 'Test', 300)
        figures.add_half_yaw_arc(figure, figures.QUATERNION_PLOT, figures.REMO_IMU_YAW / 2)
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
        self.assertEqual(load_script().quaternion_circle_figure().title,
                         'A yaw of −90° as a quaternion: a point on the unit circle at −45°, and '
                         'the opposite point')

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
        figures = load_script()
        half_yaw = math.radians(figures.REMO_IMU_YAW / 2)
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
        figures = load_script()
        counts = [sum(1 for pair in cloud.pairs() if (pair.x > 0) == (pair.y > 0))
                  for cloud in figures.SCATTER_CLOUDS]
        self.assertIn(f'The deviations have the same sign for {counts[0]} pairs in the tilted '
                      f'cloud and {counts[1]} pairs in the round cloud.',
                      figures.scatter_caption())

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

    def test_scatter_caption_names_the_pairs_the_variance_and_the_ellipses_distances(
            self) -> None:
        caption = load_script().scatter_caption()
        self.assertTrue(caption.startswith('Each cloud contains 200 simulated pairs from a model '
                                           'with the variance 5 cm² on each axis.'))
        self.assertTrue(caption.endswith('The ellipses show distances of 1 and 2 from each '
                                         "model's mean."))

    def test_page_gives_the_round_clouds_sample_covariance_as_the_caption_does(self) -> None:
        figures = load_script()
        round_cloud = next(cloud for cloud in figures.SCATTER_CLOUDS if cloud.shape == 'round')
        sentence = first_match(ROUND_CLOUD_SENTENCE, PAGE.read_text(encoding='utf-8'))
        self.assertEqual(sentence[1], figures.three_decimals(
            figures.sample_covariance(round_cloud.pairs()).xy))

    def test_normal_distribution_axis_shows_the_noise_in_thousandths(self) -> None:
        svg = load_script().normal_distribution_figure().svg()
        self.assertIn('>−15</text>', svg)
        self.assertIn('> in 10⁻³ rad/s</tspan>', svg)

    def test_bell_band_spans_its_standard_deviations_on_both_sides(self) -> None:
        figures = load_script()
        path = figures.bell_band(2)
        half = 2 * figures.BELL_PIXELS_PER_SIGMA
        self.assertTrue(path.startswith(
            f'M{figures.BELL_CENTER_X - half:.1f},{figures.BELL_BASE_Y} '))
        self.assertTrue(path.endswith(
            f' L{figures.BELL_CENTER_X + half:.1f},{figures.BELL_BASE_Y} z'))


if __name__ == '__main__':
    unittest.main()

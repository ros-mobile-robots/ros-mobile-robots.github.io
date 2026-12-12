"""Generate the figures of the pages with the math basics of the IMU pages as inline SVG.

The pages are docs/theory/preliminaries/probability.md, which shows the first include,
docs/theory/preliminaries/noise-and-covariance.md, which shows the others up to the figure of
the ellipse's width, and docs/theory/preliminaries/quaternions.md, which shows the last five.
The script writes these includes, which follow the site's light and dark colors:

- includes/math-normal-distribution.html, in "Normal distribution" on the Probability page: the
  bell of a normal distribution with its mean μ and its standard deviation σ, with bands of one,
  two and three standard deviations and the share of the area in each.
- includes/imu-noise-normal.html, in "The noise as a normal distribution": the same drawing for
  the noise of the simulated IMU, a normal distribution with the mean 0 and the standard
  deviation of the plugin's gaussianNoise, with the noise values in rad/s. Its caption gives the
  three shares.
- includes/math-covariance-signs.html, in "The covariance of two values": the four pairs of
  readings of the page's table as points, in its two cases. The rectangle between a point and the
  plot's center is the product of the pair's two deviations: hatched for a positive product,
  with a dashed outline for a negative one. Under each plot stand the products' sum and the
  sample covariance.
- includes/math-covariance-spread.html, in the same section: case 2 of the four pairs, and the
  same case with every deviation twice as large, on one scale. Under each plot stand the sum,
  the sample covariance, the product of the two sample standard deviations and the sample
  correlation. Both figures have their two panels one below the other in the narrow layout and
  side by side in the wide one.
- includes/math-correlation-range.html, in the same section: seven clouds of example pairs whose
  sample correlations run from +1 to −1, with the same sample standard deviation in both
  directions. The narrow layout wraps the clouds to four and three, the wide one has one row.
- includes/math-covariance-scatter.html, in "The covariance of two values": two clouds of example
  pairs of deviations, drawn from normal distributions with a positive covariance and with the
  covariance 0, the sign of their product in each quadrant, and the ellipses of one and two
  standard deviations over each cloud. The caption gives each cloud's number of positive products
  and its sample covariance. The figure has a narrow layout with the two plots one below the
  other and a wide one with the plots side by side.
- includes/math-covariance-shapes.html, in "The covariance ellipse": four clouds of constructed
  example positions, each with exactly the covariance matrix under it, its ellipse of one
  standard deviation and the ellipse's semi-axes as arrows. Two rows of two panels in both
  layouts, larger in the wide one.
- includes/math-covariance-path.html, in the same section: the cloud of the example matrix as
  the places where a robot stopped after a drive at 45°, with its path, its estimated position,
  the ellipse and the place A at the end of the long semi-axis.
- includes/math-covariance-distance.html, in the same section: the ellipses of the distances 1,
  2 and 3 over the same cloud, a dashed circle around the mean, and the positions A and B on
  the circle, which lie on the first and on the second ellipse.
- includes/math-covariance-shares.html, in the same section: the same ellipses with the share
  of a jointly normal model within each distance as a list, and the cloud's dots filled within
  the first ellipse and open beyond it. The caption gives the cloud's own counts.
- includes/math-covariance-axes.html, in the last box of that section: the ellipse of one
  standard deviation between two dashed lines at the standard deviation of x, with its
  rightmost point, its crossing of the x axis and its semi-axes along the eigenvectors.
- includes/math-rotation-axis-angle.html, in the opening of the Quaternions page: an arrow, the
  arrow after the rotation by an example angle α about an example axis n, and the curved arrow
  of α. The axis is tilted, so that it is none of the coordinate axes.
- includes/quaternions-fixed-axes.html, in "Roll, pitch and yaw" on the Quaternions page: a
  body with a nose and a darker left half in four panels, seen from the front right and from
  above: at the start along the fixed axes x, y and z, then after the example's roll about x,
  pitch about the fixed y and yaw about the fixed z, each with the body before the turn as a
  dashed outline and a ring with an arrowhead about the turn's axis. The pitch's panel draws
  the child's y axis from the end of the roll as a dashed ray. The four panels stand one below
  the other in the narrow layout and in two rows of two in the wide one.
- includes/math-quaternion-circle.html, in the same section: the numbers w and z of the
  quaternion of a rotation about the z axis alone, as a point on the unit circle at half the
  yaw, for the yaw of Remo's IMU, with an arrow along the circle from its start (1, 0) to the
  point, and the opposite point, which is the same rotation.
- includes/quaternions-nose-heading.html, in the same section: the body of the figure of the
  three turns above a level floor, in light from straight above, in two panels. The first shows
  the nose as an arrow of length 1, the pitch between it and a level line, the light rays
  through its ends and its shadow on the floor. The second shows the floor from straight above:
  the nose's shadow, its two parts along x and y and its angle from x, the yaw. The panels stand
  one below the other or side by side.
- includes/quaternions-gimbal-lock.html, in the same section: a body with a nose in two gimbal
  rings, level and at a pitch of +90°, with the pivot lines of the roll, the pitch and the yaw.
  At +90° the roll's line lies on the yaw's, and a long-dashed line marks the direction about
  which no small change of the angles turns the body. The two panels stand one below the other
  in the narrow layout and side by side in the wide one.

Each include holds one figure of one section, and one function writes it.

Every drawing is 300 units wide, so that its text is readable on a phone. The wide layouts of
the scatter figure, of the figures of the four pairs, of the correlation's range, of the four
shapes, of the three turns and of the gimbal lock are two such drawings wide, and the CSS of
LAYOUT_RULES in localization_figures.py shows them where the text column has room for them.
Explanations are HTML text in the caption.
Figure, the CSS rules, the colors BG, FG and FG_LIGHT, bell() and the functions that write an
include come from localization_figures.py. IMU_YAW, the yaw of Remo's IMU in rad, comes from
imu_sim_robot_figures.py. escape(), Point, Box, convex_hull(), the outline of a body before a
turn, normal_values(), the random values of the example pairs, hatch_pattern(), the hatch of a
positive product, and the vectors and the view of the Quaternions page's drawings in space come
from board_drawings.py. add_tilde(), the tilde over a reading's symbol, comes from
imu_noise_figures.py.

Run from the repository root after changing a figure:

    python3 scripts/figures/math_basics_figures.py
"""

from enum import Enum
import math
import statistics
from typing import Callable
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Tuple

from board_drawings import Box
from board_drawings import convex_hull
from board_drawings import cross
from board_drawings import direction_across
from board_drawings import dot
from board_drawings import escape
from board_drawings import hatch_pattern
from board_drawings import hatch_pattern_id
from board_drawings import normal_values
from board_drawings import normalized
from board_drawings import offset_point
from board_drawings import Point
from board_drawings import point_beyond
from board_drawings import ROTATION_VIEW_AZIMUTH
from board_drawings import ROTATION_VIEW_ELEVATION
from board_drawings import Vector3
from board_drawings import View
from board_drawings import view_from_behind
from imu_noise_figures import add_tilde
from imu_sim_robot_figures import IMU_YAW
from localization_figures import arrow_head
from localization_figures import bell
from localization_figures import BG
from localization_figures import DRAWING_RULES
from localization_figures import FG
from localization_figures import FG_LIGHT
from localization_figures import Figure
from localization_figures import LARGE_RULES
from localization_figures import NARROW_LAYOUT
from localization_figures import RULES
from localization_figures import Span
from localization_figures import SYMBOL_RULES
from localization_figures import WIDE_LAYOUT
from localization_figures import write_layout_parts
from localization_figures import write_parts

DRAWING_WIDTH = 300
# The size of the drawings' text, as in LARGE_RULES, of a variable, as in DRAWING_RULES, and of
# the signs in the quadrants of the example pairs
TEXT_SIZE = 12  # px
VARIABLE_SIZE = 14  # px
SIGN_SIZE = 17  # px
# The size of the smallest text, the numbers along the axes: in a narrow drawing as in LARGE_RULES,
# and in the wide layout of the scatter figure. The text column shows that layout a little
# smaller than its largest width, so its smallest text is set larger. It is then as large on the
# page as a narrow drawing's on a phone, which tests/test_math_basics_figures.py checks
NOTE_SIZE = 11  # px
WIDE_NOTE_SIZE = 11.5  # px
# The widest character of the drawings' text, as a share of its size: an upper bound, so that
# a label's box is never smaller than the label
CHARACTER_WIDTH = 0.62
# Where a line of text has its baseline, below the middle of its letters, as a share of its size
BASELINE_SHIFT = 0.38
# The noise is the IMU's series color, the example position estimate the estimate's
MATH_RULES = (
    ('.lv-math .lv-fig .noise-band', 'fill:var(--lv-imu);fill-opacity:.17;stroke:none'),
    ('.lv-math .lv-fig .noise-curve', 'fill:none;stroke:var(--lv-imu);stroke-width:2'),
    ('.lv-math .lv-fig .band-edge', 'fill:none;stroke:var(--lv-imu);stroke-width:1'),
    ('.lv-math .lv-fig .share-bracket', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.1'),
    ('.lv-math .lv-fig .ring-fill', 'fill:var(--lv-estimate);fill-opacity:.11;stroke:none'),
    ('.lv-math .lv-fig .ring', 'fill:none;stroke:var(--lv-estimate);stroke-width:1.6'),
    ('.lv-math .lv-fig .semi-axis', f'fill:none;stroke:{FG};stroke-width:2.2'),
    ('.lv-math .lv-fig .zero-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:.9'),
    ('.lv-math .lv-fig .pair', f'fill:{FG};fill-opacity:.7;stroke:none'),
    ('.lv-math .lv-fig .point', f'fill:{FG};stroke:{BG};stroke-width:1.5'),
    ('.lv-math .lv-fig .sign', f'font-size:{SIGN_SIZE}px;font-weight:700'),
    ('.lv-math .lv-fig .angle-arc', f'fill:none;stroke:{FG};stroke-width:1.2'),
    ('.lv-math .lv-fig .angle-head', f'fill:{FG};stroke:none'),
    ('.lv-math .lv-fig .axis-head', f'fill:{FG_LIGHT};stroke:none'),
    ('.lv-math .lv-fig .unit-circle', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.3'),
    # The quaternion's line is solid and the opposite one's dashed, and each point has its name
    ('.lv-math .lv-fig .quaternion-radius', 'fill:none;stroke:var(--lv-estimate);'
                                            'stroke-width:2.2'),
    ('.lv-math .lv-fig .opposite-radius', 'fill:none;stroke:var(--lv-estimate);'
                                          'stroke-width:1.5;stroke-dasharray:5 3'),
    ('.lv-math .lv-fig .opposite-dot', f'fill:{BG};stroke:var(--lv-estimate);stroke-width:1.6'),
    # A label over the example pairs: a band in the page's color around its letters keeps the
    # label readable, and the dots stay visible around the letters
    ('.lv-math .lv-fig .halo', f'paint-order:stroke;stroke:{BG};stroke-width:3px;'
                               'stroke-linejoin:round'),
    (f'.lv-math .lv-fig.{WIDE_LAYOUT} .note', f'font-size:{WIDE_NOTE_SIZE}px'),
)
FIGURE_RULES = RULES + LARGE_RULES + DRAWING_RULES + SYMBOL_RULES + MATH_RULES
FIGURE_CLASSES = 'lv-large lv-drawing lv-symbols lv-math'
INCLUDE_COMMENT = '<!-- Written by scripts/figures/math_basics_figures.py -->'

# The noise of the simulated IMU: the plugin's parameter gaussianNoise in
# diffbot_description/urdf/include/common_sensors.xacro of the diffbot repository, in rad/s
SIMULATED_IMU_NOISE_SIGMA = 0.005
STANDARD_DEVIATIONS = (1, 2, 3)

# The two figures of the normal distribution. The name of the curve stands next to the curve at
# CURVE_NAME_POSITION standard deviations. The scale leaves room for a label such as μ − 3σ
# under each standard deviation
CURVE_NAME_POSITION = 1.35
BELL_CENTER_X = 150
BELL_PIXELS_PER_SIGMA = 41
BELL_PEAK = 112
BELL_BASE_Y = 150
TICK_LINE_HEIGHT = 15  # between two lines of a label under the axis
NO_BREAK_SPACE = '\u00a0'
BRACKET_SPACING = 18
BRACKET_LABEL_GAP = 25  # half the gap in a bracket's line for its label


class Covariance(NamedTuple):
    """The covariance matrix of two values x and y: ((xx, xy), (xy, yy))."""

    xx: float  # the variance of x
    xy: float  # the covariance of x and y
    yy: float  # the variance of y


class PrincipalAxes(NamedTuple):
    """The eigenvalues of a covariance matrix of two values, and its ellipses' angle."""

    major: float  # the larger eigenvalue
    minor: float  # the smaller eigenvalue
    angle: float  # degrees from the x axis to the larger one's eigenvector, counterclockwise


class Deviation(NamedTuple):
    """A pair of deviations from the mean, in the unit of the figure that draws them.

    The clouds of example positions have them in cm, and the four pairs of readings in output
    steps Δ.
    """

    x: float
    y: float


# The example covariance matrix of a position estimate (x, y) on the page, in cm², and the same
# matrix without its covariance
EXAMPLE_COVARIANCE = Covariance(xx=5.0, xy=3.0, yy=5.0)
UNCORRELATED_COVARIANCE = EXAMPLE_COVARIANCE._replace(xy=0.0)


class ExampleCloud(NamedTuple):
    """The example pairs of one plot of the scatter figure: their distribution and their seed."""

    covariance: Covariance  # the matrix of the normal distribution that the pairs come from
    seed: int  # for Python's generator

    def pairs(self) -> List[Deviation]:
        """Return the cloud's SCATTER_COUNT pairs, the same in every run."""
        return example_pairs(self.covariance, self.seed, SCATTER_COUNT)


# The example pairs of deviations: their number, and a cloud of pairs for each plot. With each
# cloud's seed, every pair lies inside the plot and off the quadrants' signs, and the pairs'
# sample covariance lies within COVARIANCE_TOLERANCE of the distribution's, which
# tests/test_math_basics_figures.py checks. In the cloud without the covariance, each quadrant
# also holds a quarter of the pairs, within the tests' QUADRANT_TOLERANCE
SCATTER_COUNT = 200
SCATTER_CLOUDS = (ExampleCloud(EXAMPLE_COVARIANCE, seed=150),
                  ExampleCloud(UNCORRELATED_COVARIANCE, seed=494))
# The ellipses over the example pairs
SCATTER_STANDARD_DEVIATIONS = STANDARD_DEVIATIONS[:2]


class Plot(NamedTuple):
    """A plot of the deviations of two values in cm, with the same scale on both axes."""

    origin: Point  # where both deviations are 0
    pixels_per_cm: float
    low: float  # cm, where both axes start
    high_x: float  # cm, where the x axis ends
    high_y: float  # cm, where the y axis ends
    tick_spacing: float  # cm

    def at(self, x: float, y: float) -> Point:
        """Return the drawing's position of the deviations x and y."""
        return Point(self.origin.x + x * self.pixels_per_cm,
                     self.origin.y - y * self.pixels_per_cm)

    def shifted(self, offset: Point) -> 'Plot':
        """Return the same plot, moved by offset in the drawing."""
        return self._replace(origin=Point(self.origin.x + offset.x, self.origin.y + offset.y))

    def drawing_bottom(self) -> int:
        """Return the y under the plot's x axis with its labels and name."""
        return round(self.at(0, self.low).y) + X_AXIS_SPACE


PLOT_LEFT = 34  # the y axis' labels stand to the left of the plot
PLOT_TOP = 26  # the y axis' name and the plot's title stand above the plot
# Where the y axis' name starts, from the top left corner of the plot
Y_NAME_OFFSET = Point(4 - PLOT_LEFT, 14 - PLOT_TOP)
X_AXIS_SPACE = 44  # px under the plot for the x axis' labels and name
# The plots of the two clouds of example pairs: the ellipse of two standard deviations fits
OVERVIEW_PLOT = Plot(origin=Point(PLOT_LEFT + 7 * 18.5, PLOT_TOP + 7.5 * 18.5),
                     pixels_per_cm=18.5, low=-7, high_x=7, high_y=7.5, tick_spacing=2)
# The direction in which the ellipses over the example pairs carry their labels: across the cloud
# with the positive covariance, as the labels of the axes figure
SCATTER_LABEL_DIRECTION = 135  # degrees


class ScatterLayout(NamedTuple):
    """One of the scatter figure's two layouts, each with the two plots of the example pairs."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    second_plot_offset: Point  # where the second plot stands, from the first one


# The narrow layout has the second plot below the first one, PLOT_SPACING apart. The wide layout
# has the plots side by side and is two drawings wide: at its figure's largest width of 36rem,
# its text is as large as the narrow layout's at that layout's largest width of 18rem
PLOT_SPACING = 16  # px
SCATTER_LAYOUTS = (
    ScatterLayout('math-covariance-scatter', NARROW_LAYOUT, DRAWING_WIDTH,
                  Point(0, OVERVIEW_PLOT.drawing_bottom() + PLOT_SPACING)),
    ScatterLayout('math-covariance-scatter-wide', WIDE_LAYOUT, 2 * DRAWING_WIDTH,
                  Point(DRAWING_WIDTH, 0)),
)
# The example pairs' dots, and the signs of their products, which stand this far from both axes
PAIR_RADIUS = 2
QUADRANT_SIGN_POSITION = 6.2  # cm
# A label along a line: the gap between the two, and the height of the label's letters
LABEL_GAP = 4  # px
CAP_HEIGHT = 9  # px


def principal_axes(covariance: Covariance) -> PrincipalAxes:
    """Return the eigenvalues of a covariance matrix and the angle of its ellipses."""
    mean = (covariance.xx + covariance.yy) / 2
    radius = math.hypot((covariance.xx - covariance.yy) / 2, covariance.xy)
    angle = math.degrees(math.atan2(2 * covariance.xy, covariance.xx - covariance.yy)) / 2
    return PrincipalAxes(mean + radius, mean - radius, angle)


def mahalanobis_distance(covariance: Covariance, deviation: Deviation) -> float:
    """Return the Mahalanobis distance of a deviation from the mean.

    The distance is the deviation's length when each of its components along a principal axis
    of the covariance matrix counts in units of that axis's standard deviation. The matrix has
    to be positive definite, so that its determinant isn't 0.
    """
    determinant = covariance.xx * covariance.yy - covariance.xy ** 2
    squared = (covariance.yy * deviation.x ** 2 - 2 * covariance.xy * deviation.x * deviation.y
               + covariance.xx * deviation.y ** 2) / determinant
    return math.sqrt(squared)


def share_within_for_one_value(standard_deviations: float) -> float:
    """Return the share of a normally distributed value within this many standard deviations."""
    return math.erf(standard_deviations / math.sqrt(2))


def share_within_for_two_values(standard_deviations: float) -> float:
    """Return the share of jointly normal pairs inside the ellipse of this many σ.

    The squared Mahalanobis distance of a pair follows the chi-squared distribution with two
    degrees of freedom.
    """
    return 1 - math.exp(-standard_deviations ** 2 / 2)


def listed(values: Sequence[str]) -> str:
    """Return values as a list in words, such as "1, 2 and 3"."""
    return ', '.join(values[:-1]) + ' and ' + values[-1] if len(values) > 1 else values[0]


def percent(share: float) -> str:
    """Return a share as a percentage with one decimal, such as "68.3 %"."""
    return f'{100 * share:.1f} %'


def minus_signed(value: float) -> str:
    """Return a number with a minus sign instead of a hyphen."""
    return f'{value:g}'.replace('-', '−')


def three_decimals(value: float) -> str:
    """Return a number with three decimals and a minus sign, such as "−0.009"."""
    return f'{round(value, 3) + 0:.3f}'.replace('-', '−')


def multiple_of_sigma(multiple: int) -> Sequence[Span]:
    """Return the spans of a multiple of σ, such as −2σ, 0 or σ."""
    if multiple == 0:
        return (Span('0'),)
    factor = '' if abs(multiple) == 1 else str(abs(multiple))
    sign = '−' if multiple < 0 else ''
    return (Span(f'{sign}{factor}'), Span('σ', 'variable'))


def text_width(text: str, size: float = TEXT_SIZE) -> float:
    """Return an upper bound of the width of a line of text in px."""
    return len(text) * size * CHARACTER_WIDTH


def write_figure(path: str, figure: Figure, caption: str) -> None:
    """Write an include with one drawing and its caption, in this script's style.

    The include starts with a comment that names this script.
    """
    write_parts(path, [figure.svg()], caption, FIGURE_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


def write_layout_figure(path: str, layouts: Sequence[Figure], caption: str) -> None:
    """Write an include with a drawing's narrow and wide layout and its caption.

    The include starts with a comment that names this script. write_layout_parts() puts the
    figure into the block whose width decides which layout shows.
    """
    write_layout_parts(path, [layout.svg() for layout in layouts], caption, FIGURE_RULES,
                       FIGURE_CLASSES, INCLUDE_COMMENT)


def bell_band(standard_deviations: float) -> str:
    """Return the path of the area under the bell curve within this many standard deviations."""
    half = standard_deviations * BELL_PIXELS_PER_SIGMA
    points = []
    steps = round(standard_deviations * 10)
    for step in range(-steps, steps + 1):
        multiple = step / 10
        points.append(f'{BELL_CENTER_X + multiple * BELL_PIXELS_PER_SIGMA:.1f},'
                      f'{BELL_BASE_Y - bell_height(multiple):.1f}')
    return (f'M{BELL_CENTER_X - half:.1f},{BELL_BASE_Y} L' + ' L'.join(points)
            + f' L{BELL_CENTER_X + half:.1f},{BELL_BASE_Y} z')


def bell_height(multiple: float) -> float:
    """Return the height of the bell curve in px, at this many standard deviations."""
    return BELL_PEAK * math.exp(-multiple ** 2 / 2)


def share_bracket(figure: Figure, standard_deviations: int, y: float, label: str) -> None:
    """Add a bracket from −k σ to +k σ under the axis, with its label in a gap in its middle."""
    left = BELL_CENTER_X - standard_deviations * BELL_PIXELS_PER_SIGMA
    right = BELL_CENTER_X + standard_deviations * BELL_PIXELS_PER_SIGMA
    figure.path(f'M{left:.1f},{y - 5} V{y} H{BELL_CENTER_X - BRACKET_LABEL_GAP} '
                f'M{BELL_CENTER_X + BRACKET_LABEL_GAP},{y} H{right:.1f} V{y - 5}',
                'share-bracket')
    figure.text(BELL_CENTER_X, y + 4, label, 'strong', 'middle')


def normal_shares() -> List[str]:
    """Return the shares of a normally distributed value within 1, 2 and 3 σ, as percentages."""
    return [percent(share_within_for_one_value(multiple)) for multiple in STANDARD_DEVIATIONS]


class BellLabels(NamedTuple):
    """What a drawing of the normal distribution writes: one set of labels for each include."""

    name: str  # the drawing's name, unique on its page
    title: str  # the drawing's accessible name
    curve_name: Sequence[Span]  # beside the curve, or nothing
    # The label under the axis for each of the standard deviations −3 … 3, in one or two lines
    tick_labels: Callable[[int], Sequence[Sequence[Span]]]
    axis_name: Sequence[Span]
    bracket_labels: Sequence[str]  # of the brackets of 1, 2 and 3 standard deviations


def mean_plus_sigmas(multiple: int) -> Sequence[Span]:
    """Return the spans of the mean plus a multiple of σ, such as μ − 2σ, μ or μ + σ."""
    mean = Span('μ', 'variable')
    if multiple == 0:
        return (mean,)
    factor = '' if abs(multiple) == 1 else str(abs(multiple))
    return (mean, Span(f' {"−" if multiple < 0 else "+"} {factor}'), Span('σ', 'variable'))


def general_bell_labels() -> BellLabels:
    """Return the labels of the bell of any normal distribution, with its mean μ and its σ.

    Each bracket has the share of the values within its standard deviations.
    """
    shares = normal_shares()
    return BellLabels(
        name='math-normal-distribution',
        title=('The bell curve of a normal distribution around its mean μ, with the shares '
               f'{listed(shares)} of the area within one, two and three standard deviations σ '
               'of the mean'),
        curve_name=(Span('p', 'variable'), Span('('), Span('x', 'variable'), Span(')')),
        tick_labels=lambda multiple: (mean_plus_sigmas(multiple),),
        axis_name=(Span('x', 'variable'),),
        bracket_labels=shares)


def simulated_noise_text(multiple: int) -> str:
    """Return a multiple of the simulated IMU's σ in rad/s, such as −0.010, 0 or 0.005."""
    return '0' if multiple == 0 else three_decimals(multiple * SIMULATED_IMU_NOISE_SIGMA)


def simulated_noise_bell_labels() -> BellLabels:
    """Return the labels of the bell of the simulated IMU's noise, with its values in rad/s.

    Each bracket has the noise values at its two ends. The shares stand in the caption.
    """
    intervals = [f'±{multiple * SIMULATED_IMU_NOISE_SIGMA:.3f}'
                 for multiple in STANDARD_DEVIATIONS]
    return BellLabels(
        name='imu-noise-normal',
        title=("The bell curve of the simulated IMU's noise around 0, with bands of one, two "
               f'and three standard deviations: within {listed(intervals)} rad/s'),
        curve_name=(),
        tick_labels=lambda multiple: (multiple_of_sigma(multiple),
                                      (Span(simulated_noise_text(multiple), 'note'),)),
        axis_name=(Span('noise '), Span('n', 'variable'), Span(' in rad/s')),
        bracket_labels=intervals)


def normal_distribution_figure(labels: BellLabels) -> Figure:
    """Return the drawing of a normal distribution with bands and brackets of 1, 2 and 3 σ.

    The labels say which distribution the bell stands for: the general one or the noise of the
    simulated IMU.
    """
    tick_lines = max(len(labels.tick_labels(multiple))
                     for multiple in range(-STANDARD_DEVIATIONS[-1], STANDARD_DEVIATIONS[-1] + 1))
    axis_name_y = BELL_BASE_Y + 19 + tick_lines * TICK_LINE_HEIGHT
    first_bracket_y = axis_name_y + 17
    height = first_bracket_y + (len(STANDARD_DEVIATIONS) - 1) * BRACKET_SPACING + 10
    figure = Figure(labels.name, labels.title, height, DRAWING_WIDTH)
    for multiple in reversed(STANDARD_DEVIATIONS):
        figure.path(bell_band(multiple), 'noise-band')
    for multiple in STANDARD_DEVIATIONS:
        for sign in (-1, 1):
            x = BELL_CENTER_X + sign * multiple * BELL_PIXELS_PER_SIGMA
            figure.path(f'M{x:.1f},{BELL_BASE_Y} V{BELL_BASE_Y - bell_height(multiple):.1f}',
                        'band-edge')
    figure.path(bell(BELL_CENTER_X, BELL_PIXELS_PER_SIGMA, BELL_PEAK, BELL_BASE_Y),
                'noise-curve')
    if labels.curve_name:
        figure.rich_text(BELL_CENTER_X + CURVE_NAME_POSITION * BELL_PIXELS_PER_SIGMA + 8,
                         BELL_BASE_Y - bell_height(CURVE_NAME_POSITION) - 4, labels.curve_name)
    figure.path(f'M4,{BELL_BASE_Y} H{DRAWING_WIDTH - 4}', 'axis')
    for multiple in range(-STANDARD_DEVIATIONS[-1], STANDARD_DEVIATIONS[-1] + 1):
        x = BELL_CENTER_X + multiple * BELL_PIXELS_PER_SIGMA
        figure.path(f'M{x:.1f},{BELL_BASE_Y} v4', 'tick')
        for line, spans in enumerate(labels.tick_labels(multiple)):
            figure.rich_text(x, BELL_BASE_Y + 18 + line * TICK_LINE_HEIGHT, spans, 'middle')
    figure.rich_text(BELL_CENTER_X, axis_name_y, labels.axis_name, 'middle', 'note')
    for row, (multiple, label) in enumerate(zip(STANDARD_DEVIATIONS, labels.bracket_labels)):
        share_bracket(figure, multiple, first_bracket_y + row * BRACKET_SPACING, label)
    return figure


def write_normal_distribution() -> None:
    """Write the bell of any normal distribution, in "Normal distribution" on Probability."""
    write_figure(
        'includes/math-normal-distribution.html',
        normal_distribution_figure(general_bell_labels()),
        'Each bracket under the axis spans one, two or three standard deviations on both sides '
        'of the mean. Its number is the share of the area under the curve between the '
        "bracket's ends.")


def simulated_noise_caption() -> str:
    """Return the caption of the bell of the simulated IMU's noise, with the three shares."""
    sigma = SIMULATED_IMU_NOISE_SIGMA
    # A no-break space keeps a share's number and its percent sign on one line
    shares = listed([f'{share.replace(" ", NO_BREAK_SPACE)} within ±{multiple * sigma:.3f} rad/s'
                     for multiple, share in zip(STANDARD_DEVIATIONS, normal_shares())])
    return ('The noise that the simulated IMU adds to one reading of the angular velocity: a '
            'normal distribution with the expected value 0 and the standard deviation σ = '
            f'{sigma} rad/s. A share of the noise values is the area under the curve within an '
            'interval. The three bands mark the intervals of one, two and three standard '
            'deviations around 0. Within each interval lies its share of the noise values: '
            f"{shares}. Each interval contains the smaller ones, so the three shares don't add "
            'up.')


def write_simulated_noise() -> None:
    """Write the bell of the simulated IMU's noise, in "The noise as a normal distribution"."""
    write_figure('includes/imu-noise-normal.html',
                 normal_distribution_figure(simulated_noise_bell_labels()),
                 simulated_noise_caption())


def plot_axes(figure: Figure, plot: Plot) -> None:
    """Add the plot's two axes along its left and bottom edges, with ticks and names.

    The axes are the deviations of x and y from their means μ, in cm.
    """
    left, bottom = plot.at(plot.low, plot.low)
    right, top = plot.at(plot.high_x, plot.high_y)
    figure.path(f'M{left:.1f},{top:.1f} V{bottom:.1f} H{right:.1f}', 'axis')
    ticks = math.floor(plot.high_x / plot.tick_spacing)
    for multiple in range(-ticks, ticks + 1):
        value = multiple * plot.tick_spacing
        x, y = plot.at(value, value)
        figure.path(f'M{x:.1f},{bottom:.1f} v4', 'tick')
        figure.text(x, bottom + 17, minus_signed(value), 'note', 'middle')
        figure.path(f'M{left:.1f},{y:.1f} h-4', 'tick')
        figure.text(left - 7, y + 4, minus_signed(value), 'note', 'end')
    figure.rich_text(right, bottom + 36, (Span('x', 'variable'), Span(' − '),
                                          Span('μ', 'variable'), Span('x', 'subscript index'),
                                          Span(' in cm')), 'end')
    figure.rich_text(left + Y_NAME_OFFSET.x, top + Y_NAME_OFFSET.y,
                     (Span('y', 'variable'), Span(' − '), Span('μ', 'variable'),
                      Span('y', 'subscript index'), Span(' in cm')))


def ellipse_path(plot: Plot, covariance: Covariance, standard_deviations: float) -> str:
    """Return the path of the ellipse of this many standard deviations around the mean."""
    axes = principal_axes(covariance)
    major = standard_deviations * math.sqrt(axes.major) * plot.pixels_per_cm
    minor = standard_deviations * math.sqrt(axes.minor) * plot.pixels_per_cm
    angle = math.radians(axes.angle)
    # The drawing's y points down, so the ellipse turns clockwise in its numbers
    offset_x, offset_y = major * math.cos(angle), -major * math.sin(angle)
    start = Point(plot.origin.x + offset_x, plot.origin.y + offset_y)
    end = Point(plot.origin.x - offset_x, plot.origin.y - offset_y)
    arc = f'A{major:.1f},{minor:.1f} {-axes.angle + 0:g} 0 1'
    return (f'M{start.x:.1f},{start.y:.1f} {arc} {end.x:.1f},{end.y:.1f} '
            f'{arc} {start.x:.1f},{start.y:.1f} z')


def point_in_direction(covariance: Covariance, standard_deviations: float,
                       degrees: float) -> Deviation:
    """Return the point of the ellipse of this many standard deviations in a direction.

    degrees is the direction from the mean, counterclockwise from the x axis.
    """
    direction = Deviation(math.cos(math.radians(degrees)), math.sin(math.radians(degrees)))
    distance = standard_deviations / mahalanobis_distance(covariance, direction)
    return Deviation(distance * direction.x, distance * direction.y)


class LineLabel(NamedTuple):
    """A label centered on a point, such as a point of a line: its text and the space it takes."""

    center: Point
    spans: Sequence[Span]
    size: float  # px, of its text
    box: Box  # at most, so that a gap in a line of this size is never too small


def line_label(center: Point, spans: Sequence[Span], size: float = TEXT_SIZE) -> LineLabel:
    """Return a label centered on a point."""
    width = text_width(''.join(span.content for span in spans), size)
    height = max(size, VARIABLE_SIZE) + 2
    return LineLabel(center, tuple(spans), size,
                     Box(center.x - width / 2, center.y - height / 2, width, height))


def add_line_label(figure: Figure, label: LineLabel, css_class: str = 'strong') -> None:
    """Add a label centered on its point."""
    baseline = label.center.y + BASELINE_SHIFT * max(label.size, VARIABLE_SIZE)
    figure.rich_text(label.center.x, baseline, label.spans, 'middle', css_class)


def add_gap_mask(figure: Figure, boxes: Sequence[Box]) -> str:
    """Add a mask that leaves gaps for labels, and return its reference for a path.

    A path that the mask applies to shows everywhere but in the boxes, as the lines of a contour
    map do around their labels. The mask's id starts with the drawing's name, which is unique
    on the page.
    """
    mask_id = f'{figure.name}-gaps'
    holes = ''.join(f'<rect x="{box.x:.1f}" y="{box.y:.1f}" width="{box.width:.1f}" '
                    f'height="{box.height:.1f}" rx="3" fill="black"/>' for box in boxes)
    figure.elements.append(
        f'<defs><mask id="{mask_id}" maskUnits="userSpaceOnUse" x="0" y="0" '
        f'width="{figure.width}" height="{figure.height}"><rect x="0" y="0" '
        f'width="{figure.width}" height="{figure.height}" fill="white"/>{holes}</mask></defs>')
    return f'url(#{mask_id})'


def add_masked_path(figure: Figure, commands: str, css_class: str, mask: str) -> None:
    """Add a path that shows only where the mask lets it."""
    figure.elements.append(f'<path class="{css_class}" d="{commands}" mask="{mask}"/>')


def sigma_label_spans(standard_deviations: int) -> Sequence[Span]:
    """Return the label of an ellipse of this many standard deviations, such as 2σ."""
    return (Span(str(standard_deviations)), Span('σ', 'variable'))


def share_label_spans(standard_deviations: int) -> Sequence[Span]:
    """Return the label of an ellipse of the shares figure, such as d ≤ 2: 86.5 %."""
    share = percent(share_within_for_two_values(standard_deviations))
    return (Span('d', 'variable'), Span(f' ≤ {standard_deviations}: {share}'))


def label_along(figure: Figure, start: Point, end: Point, text: str,
                above: bool) -> None:
    """Add a label along a line from start to end, turned with the line so that it reads upright.

    above puts the label on the side of the line above the text's baseline, otherwise below it.
    """
    angle = math.degrees(math.atan2(end.y - start.y, end.x - start.x))
    if angle > 90:
        angle -= 180
    elif angle < -90:
        angle += 180
    # The direction in which the turned text's letters stand up from their baseline
    up_x, up_y = math.sin(math.radians(angle)), -math.cos(math.radians(angle))
    offset = LABEL_GAP if above else -(LABEL_GAP + CAP_HEIGHT)
    x = (start.x + end.x) / 2 + up_x * offset
    y = (start.y + end.y) / 2 + up_y * offset
    figure.elements.append(f'<text class="strong halo" x="{x:.1f}" y="{y:.1f}" '
                           f'text-anchor="middle" transform="rotate({angle:.1f} {x:.1f} '
                           f'{y:.1f})">{escape(text)}</text>')


def length_text(centimeters: float) -> str:
    """Return a length in cm with two decimals, such as "2.83 cm"."""
    return f'{centimeters:.2f} cm'


def rounded_root_text(square: float) -> str:
    """Return the root of a square in cm² with its rounded value, such as "√8 cm ≈ 2.83 cm"."""
    return f'√{square:g} cm ≈ {length_text(math.sqrt(square))}'


def standardized(values: Sequence[float]) -> List[float]:
    """Return values shifted and scaled to the sample mean 0 and the sample variance 1."""
    mean = statistics.fmean(values)
    deviation = statistics.stdev(values)
    return [(value - mean) / deviation for value in values]


def white_pairs(seed: int, count: int) -> List[Deviation]:
    """Return count example pairs with exactly the sample covariance matrix of the identity.

    Both values of the pairs have the sample mean 0 and the sample variance 1, and their sample
    covariance is 0. The first values are standardized normal values. From the second values,
    the first values' part is taken out before they are standardized, so that the two are
    uncorrelated in this sample and not only on average.
    """
    values = normal_values(seed, 2 * count)
    first = standardized(values[0::2])
    other = values[1::2]
    other_mean = statistics.fmean(other)
    shared = sum(a * (b - other_mean) for a, b in zip(first, other)) / sum(a * a for a in first)
    independent = standardized([b - shared * a for a, b in zip(first, other)])
    return [Deviation(a, b) for a, b in zip(first, independent)]


def pairs_with_covariance(covariance: Covariance, seed: int, count: int) -> List[Deviation]:
    """Return count example pairs whose sample covariance matrix is exactly the given one.

    White pairs are stretched by the standard deviations along the matrix's two principal axes
    and turned by the angle of its ellipse. A matrix whose smaller eigenvalue is 0 puts all
    pairs on one line.
    """
    axes = principal_axes(covariance)
    major, minor = math.sqrt(axes.major), math.sqrt(max(0.0, axes.minor))
    cosine, sine = math.cos(math.radians(axes.angle)), math.sin(math.radians(axes.angle))
    return [Deviation(cosine * major * pair.x - sine * minor * pair.y,
                      sine * major * pair.x + cosine * minor * pair.y)
            for pair in white_pairs(seed, count)]


def count_within(pairs: Sequence[Deviation], covariance: Covariance, distance: float) -> int:
    """Return how many pairs lie at most distance standard deviations from the mean."""
    return sum(1 for pair in pairs if mahalanobis_distance(covariance, pair) <= distance)


def count_at_least(values: Sequence[float], size: float) -> int:
    """Return how many values are at least size away from 0, on either side."""
    return sum(1 for value in values if abs(value) >= size)


# The figures of the covariance ellipse. Their rules are those of these figures alone
ELLIPSE_RULES = (
    ('.lv-math .lv-fig .pair-open', f'fill:{BG};stroke:{FG};stroke-opacity:.7;stroke-width:.8'),
    ('.lv-math .lv-fig .plot-box', f'fill:none;stroke:{FG_LIGHT};stroke-width:.8;'
                                   'stroke-opacity:.6'),
    ('.lv-math .lv-fig .matrix-bracket', f'fill:none;stroke:{FG};stroke-width:1.2'),
    ('.lv-math .lv-fig .flat-ellipse', 'fill:none;stroke:var(--lv-estimate);stroke-width:2.6'),
    ('.lv-math .lv-fig .path-driven', f'fill:none;stroke:{FG};stroke-width:2;'
                                      'stroke-dasharray:8 4'),
    ('.lv-math .lv-fig .path-ahead', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.1;'
                                     'stroke-dasharray:2 4'),
    ('.lv-math .lv-fig .dimension-line', f'fill:none;stroke:{FG};stroke-width:1.2'),
    ('.lv-math .lv-fig .open-point', f'fill:{BG};stroke:{FG};stroke-width:1.8'),
)


class Shape(NamedTuple):
    """A panel of the shapes figure: its name on the page, its matrix and what sets it apart."""

    name: str
    covariance: Covariance  # in cm²
    note: str  # the last line under the panel in the wide layout


# The four clouds of the shapes figure, in the order of the page's list. Turned has the
# example matrix of the robot's position, whose cloud the three figures after it show again
SHAPES = (
    Shape('Round', Covariance(5.0, 0.0, 5.0), 'equal variances, covariance 0'),
    Shape('Stretched', Covariance(8.0, 0.0, 2.0), 'different variances, covariance 0'),
    Shape('Turned', EXAMPLE_COVARIANCE, 'variances as in Round, covariance 3'),
    Shape('Flat', Covariance(5.0, 5.0, 5.0), 'variances as in Round, covariance 5'),
)
STRETCHED = SHAPES[1]
# The seed of the white pairs that every cloud of these figures is made from. With this seed,
# the pairs give the page's numbers, which tests/test_math_basics_figures.py checks: 73, 176 and
# 197 of the 200 pairs lie within the distances 1, 2 and 3. In Stretched, 64 pairs have an error
# of at least one standard deviation of x along x, and 9 have one that large along y. Every
# pair of the four clouds lies inside the plots
ELLIPSE_SEED = 675901
# The positions A and B of the robot's example, in cm from the mean: both as far from the mean
# as the long semi-axis, A along the path and B across it
POSITION_A = Deviation(2.0, 2.0)
POSITION_B = Deviation(2.0, -2.0)
# The plot of the cloud with its ellipses, in the figures of the path, the distance and the
# shares: the mean in the middle, and the same reach as the panels of the shapes figure
ELLIPSE_REACH = 8  # cm
ELLIPSE_PLOT = Plot(origin=Point(150, 150), pixels_per_cm=17.5, low=-ELLIPSE_REACH,
                    high_x=ELLIPSE_REACH, high_y=ELLIPSE_REACH, tick_spacing=2)
ELLIPSE_DRAWING_HEIGHT = 300
# The plot of the ellipse of one standard deviation, enlarged, left of its two points' labels
AXES_PLOT = Plot(origin=Point(118, 136), pixels_per_cm=40, low=-2.9, high_x=4.45, high_y=2.9,
                 tick_spacing=1)
SEMI_AXIS_HEAD = 6  # px, the size of a semi-axis' arrowhead
POSITION_RADIUS = 5  # px, of the dots of A, B and the estimated position
SHAPE_PAIR_RADIUS = 1.3  # px, of a dot in the small panels of the shapes figure
SHAPE_PLOT_TOP = 22  # px from a panel's top to its plot, for the shape's name
SHAPE_TEXT_HEIGHT = 66  # px under a panel's plot for its matrix and the arrows' lengths
SHAPE_NOTE_HEIGHT = 17  # px more for a panel's note
PATH_HEAD_POSITION = -5.2  # cm along x and y, where the robot's path has its arrowhead
MEAN_RADIUS = 3.5  # px, of the dot of the mean where no robot stands on it
# Where the list of the shares starts, in the lower right corner that the ellipses leave free
SHARES_LIST_CORNER = Point(196, 250)
SHARES_LIST_SPACING = 17  # px between two lines of the list
# The symbols of a position's two deviations from the mean, as the page's text has them
DEVIATION_X_SPANS = (Span('e', 'variable'), Span('x', 'subscript index'))
DEVIATION_Y_SPANS = (Span('e', 'variable'), Span('y', 'subscript index'))


def shape_pairs(shape: Shape) -> List[Deviation]:
    """Return the 200 constructed example positions of a shape's cloud."""
    return pairs_with_covariance(shape.covariance, ELLIPSE_SEED, SCATTER_COUNT)


def robot_pairs() -> List[Deviation]:
    """Return the cloud of the robot's example: 200 positions with the example matrix."""
    return pairs_with_covariance(EXAMPLE_COVARIANCE, ELLIPSE_SEED, SCATTER_COUNT)


def semi_axes(covariance: Covariance) -> List[Deviation]:
    """Return the ends of the ellipse's semi-axes from the mean, the longer one first.

    The ellipse is the one of one standard deviation. A matrix whose smaller eigenvalue is 0
    has one semi-axis only.
    """
    axes = principal_axes(covariance)
    ends = []
    for eigenvalue, degrees in ((axes.major, axes.angle), (axes.minor, axes.angle + 90)):
        if eigenvalue > 0:
            length = math.sqrt(eigenvalue)
            ends.append(Deviation(length * math.cos(math.radians(degrees)),
                                  length * math.sin(math.radians(degrees))))
    return ends


def add_center_axes(figure: Figure, plot: Plot) -> None:
    """Add the two axes through the mean in the plot's middle."""
    left, bottom = plot.at(plot.low, plot.low)
    right, top = plot.at(plot.high_x, plot.high_y)
    figure.path(f'M{left:.1f},{plot.origin.y:.1f} H{right:.1f} M{plot.origin.x:.1f},{bottom:.1f} '
                f'V{top:.1f}', 'zero-line')


def add_axis_values(figure: Figure, plot: Plot) -> None:
    """Add a tick with its value in cm every tick spacing along both axes through the mean."""
    center = plot.origin
    ticks = math.ceil(plot.high_x / plot.tick_spacing) - 1
    for multiple in range(-ticks, ticks + 1):
        if multiple == 0:
            continue
        value = multiple * plot.tick_spacing
        x, y = plot.at(value, value)
        figure.path(f'M{x:.1f},{center.y - 3:.1f} v6 M{center.x - 3:.1f},{y:.1f} h6', 'tick')
        figure.text(x, center.y + 15, minus_signed(value), 'note halo', 'middle')
        figure.text(center.x - 6, y + 4, minus_signed(value), 'note halo', 'end')


def add_axis_names(figure: Figure, plot: Plot) -> None:
    """Add the names of the two axes through the mean: e_x at the right end, e_y at the top."""
    right, top = plot.at(plot.high_x, plot.high_y)
    figure.rich_text(right, plot.origin.y - 7, DEVIATION_X_SPANS + (Span(' in cm'),), 'end',
                     'note halo')
    figure.rich_text(plot.origin.x + 7, top + 10, DEVIATION_Y_SPANS + (Span(' in cm'),),
                     css_class='note halo')


def add_cloud(figure: Figure, plot: Plot, pairs: Sequence[Deviation], radius: float,
              filled_within: float = math.inf) -> None:
    """Add a cloud's positions as dots, filled up to a distance from the mean and open beyond.

    The distance is in standard deviations of the robot's example matrix. Without it, every
    dot is filled.
    """
    for pair in pairs:
        point = plot.at(pair.x, pair.y)
        is_filled = (filled_within == math.inf
                     or mahalanobis_distance(EXAMPLE_COVARIANCE, pair) <= filled_within)
        figure.circle(point.x, point.y, radius, 'pair' if is_filled else 'pair-open')


def add_semi_axis(figure: Figure, plot: Plot, end: Deviation) -> None:
    """Add a semi-axis as an arrow from the mean to its end on the ellipse."""
    tip = plot.at(end.x, end.y)
    center = plot.origin
    figure.path(f'M{center.x:.1f},{center.y:.1f} L{tip.x:.1f},{tip.y:.1f}', 'semi-axis')
    figure.path(arrow_head(tip.x, tip.y, tip.x - center.x, tip.y - center.y, SEMI_AXIS_HEAD),
                'angle-head')


def add_ellipse(figure: Figure, plot: Plot, covariance: Covariance,
                standard_deviations: float = 1) -> None:
    """Add the filled ellipse of a covariance matrix, or the line of a flat one."""
    axes = principal_axes(covariance)
    if axes.minor > 0:
        path = ellipse_path(plot, covariance, standard_deviations)
        figure.path(path, 'ring-fill')
        figure.path(path, 'ring')
        return
    (end,) = semi_axes(covariance)
    start, stop = plot.at(-end.x, -end.y), plot.at(end.x, end.y)
    figure.path(f'M{start.x:.1f},{start.y:.1f} L{stop.x:.1f},{stop.y:.1f}', 'flat-ellipse')


def add_matrix(figure: Figure, center_x: float, top: float, covariance: Covariance) -> None:
    """Add a covariance matrix in cm² as two rows in brackets, its middle at center_x."""
    half_width, row_height = 26, 17
    figure.path(f'M{center_x - half_width + 5:.1f},{top - 12:.1f} h-5 v{row_height + 18} h5 '
                f'M{center_x + half_width - 5:.1f},{top - 12:.1f} h5 v{row_height + 18} h-5',
                'matrix-bracket')
    for row, values in enumerate(((covariance.xx, covariance.xy),
                                  (covariance.xy, covariance.yy))):
        for column, value in zip((-1, 1), values):
            figure.text(center_x + column * 12, top + row * row_height, f'{value:g}', '',
                        'middle')
    middle = top + row_height / 2
    figure.rich_text(center_x - half_width - 5, middle, (Span('Σ', 'vector'), Span(' =')), 'end')
    figure.text(center_x + half_width + 5, middle, 'cm²', 'note')


class ShapesLayout(NamedTuple):
    """One of the two layouts of the shapes figure: two rows of two panels."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    panel_width: float
    pixels_per_cm: float
    has_notes: bool  # whether a panel has its shape's note as a last line

    def plot(self, index: int) -> Plot:
        """Return the plot of the panel with this index, counted from 0 along the rows."""
        half = ELLIPSE_REACH * self.pixels_per_cm
        column, row = index % 2, index // 2
        center = Point(column * self.panel_width + self.panel_width / 2,
                       row * self.panel_height() + SHAPE_PLOT_TOP + half)
        return Plot(center, self.pixels_per_cm, -ELLIPSE_REACH, ELLIPSE_REACH, ELLIPSE_REACH,
                    ELLIPSE_PLOT.tick_spacing)

    def panel_height(self) -> float:
        """Return a panel's height: its name, its plot, its matrix and the lines under it."""
        lines = SHAPE_TEXT_HEIGHT + (SHAPE_NOTE_HEIGHT if self.has_notes else 0)
        return SHAPE_PLOT_TOP + 2 * ELLIPSE_REACH * self.pixels_per_cm + lines

    def width(self) -> int:
        """Return the drawing's width: two panels."""
        return round(2 * self.panel_width)

    def height(self) -> int:
        """Return the drawing's height: two rows of panels."""
        return round(2 * self.panel_height())


SHAPES_LAYOUTS = (
    ShapesLayout('math-covariance-shapes', NARROW_LAYOUT, DRAWING_WIDTH / 2, 8.5,
                 has_notes=False),
    ShapesLayout('math-covariance-shapes-wide', WIDE_LAYOUT, DRAWING_WIDTH, 13.5,
                 has_notes=True),
)


def arrow_lengths_text(covariance: Covariance) -> str:
    """Return the lengths of a shape's semi-axes, such as "arrows: 2.83, 1.41 cm"."""
    lengths = [f'{math.hypot(end.x, end.y):.2f}' for end in semi_axes(covariance)]
    return f'arrow{"s" if len(lengths) > 1 else ""}: {", ".join(lengths)} cm'


def add_shape_panel(figure: Figure, layout: ShapesLayout, index: int, shape: Shape) -> None:
    """Add a panel of the shapes figure: the cloud with its ellipse and arrows, then the matrix.

    Under the matrix stand the lengths of the arrows, the ellipse's semi-axes. The arrows are
    too short for a label of their own.
    """
    plot = layout.plot(index)
    half = ELLIPSE_REACH * plot.pixels_per_cm
    center = plot.origin
    figure.text(center.x, center.y - half - 7, shape.name, 'strong', 'middle')
    figure.rect(center.x - half, center.y - half, 2 * half, 2 * half, 'plot-box')
    add_center_axes(figure, plot)
    add_cloud(figure, plot, shape_pairs(shape), SHAPE_PAIR_RADIUS)
    add_ellipse(figure, plot, shape.covariance)
    for end in semi_axes(shape.covariance):
        add_semi_axis(figure, plot, end)
    add_matrix(figure, center.x, center.y + half + 22, shape.covariance)
    lengths_y = center.y + half + 60
    figure.text(center.x, lengths_y, arrow_lengths_text(shape.covariance), '', 'middle')
    if layout.has_notes:
        figure.text(center.x, lengths_y + SHAPE_NOTE_HEIGHT, shape.note, 'note', 'middle')


def stretched_tail_counts() -> List[int]:
    """Return how many dots of Stretched have an error of at least σ of x along x, and along y."""
    pairs = shape_pairs(STRETCHED)
    size = math.sqrt(STRETCHED.covariance.xx)
    return [count_at_least([pair.x for pair in pairs], size),
            count_at_least([pair.y for pair in pairs], size)]


def covariance_shapes_title() -> str:
    """Return the accessible name of the shapes figure, the same for both of its layouts."""
    matrices = listed([f'{shape.name} with the variances {shape.covariance.xx:g} and '
                       f'{shape.covariance.yy:g} cm² and the covariance {shape.covariance.xy:g} '
                       'cm²' for shape in SHAPES])
    return (f'{len(SHAPES)} clouds of {SCATTER_COUNT} example positions, each with its ellipse '
            f'of one standard deviation and its covariance matrix: {matrices}. Round is a '
            'circle, Stretched is longer along x, Turned is tilted by 45 degrees, and the dots '
            'of Flat lie on one line')


def covariance_shapes_figure(layout: ShapesLayout) -> Figure:
    """Return a layout of the four clouds with their ellipses, semi-axes and matrices."""
    figure = Figure(layout.name, covariance_shapes_title(), layout.height(), layout.width(),
                    layout.css_class)
    for index, shape in enumerate(SHAPES):
        add_shape_panel(figure, layout, index, shape)
    return figure


def covariance_shapes_caption() -> str:
    """Return the caption of the shapes figure, with the counts of the dots of Stretched."""
    along_x, along_y = stretched_tail_counts()
    size = length_text(math.sqrt(STRETCHED.covariance.xx))
    return (f'Four clouds of {SCATTER_COUNT} constructed example '
            'positions: the script places the dots so that each cloud has exactly the '
            "covariance matrix under it. The line around a cloud's middle is the ellipse of one "
            "standard deviation, and the arrows are the ellipse's semi-axes. Round, Turned and "
            'Flat have the same variances and differ only in the covariance. Turned is the '
            'ellipse of Stretched, turned by 45°. In Stretched, '
            f'{along_x} of the {SCATTER_COUNT} dots have an error of at least {size} along '
            f'<em>x</em>, and {along_y} have one of at least {size} along <em>y</em>.')


def write_covariance_shapes() -> None:
    """Write the figure of the four shapes, in "The covariance ellipse"."""
    write_layout_parts('includes/math-covariance-shapes.html',
                       [covariance_shapes_figure(layout).svg() for layout in SHAPES_LAYOUTS],
                       covariance_shapes_caption(), FIGURE_RULES + ELLIPSE_RULES, FIGURE_CLASSES,
                       INCLUDE_COMMENT)


def add_position(figure: Figure, plot: Plot, position: Deviation,
                 css_class: str = 'point') -> Point:
    """Add the dot of a named position and return where it lies on the drawing."""
    point = plot.at(position.x, position.y)
    figure.circle(point.x, point.y, POSITION_RADIUS, css_class)
    return point


def add_floor_directions(figure: Figure, corner: Point) -> None:
    """Add the floor's x direction to the right and its y direction upward, from a corner."""
    length = 30
    for end, name, offset in ((Point(corner.x + length, corner.y), 'x', Point(8, 4)),
                              (Point(corner.x, corner.y - length), 'y', Point(0, -6))):
        figure.path(f'M{corner.x:.1f},{corner.y:.1f} L{end.x:.1f},{end.y:.1f}', 'axis')
        figure.path(arrow_head(end.x, end.y, end.x - corner.x, end.y - corner.y,
                               SEMI_AXIS_HEAD), 'axis-head')
        figure.rich_text(end.x + offset.x, end.y + offset.y, (Span(name, 'variable'),),
                         'middle')


def add_scale_bar(figure: Figure, plot: Plot, end: Point, centimeters: float) -> None:
    """Add a bar of a length in cm with an end stroke on each side and its length above it."""
    start_x = end.x - centimeters * plot.pixels_per_cm
    figure.path(f'M{start_x:.1f},{end.y - 4:.1f} v8 M{start_x:.1f},{end.y:.1f} H{end.x:.1f} '
                f'M{end.x:.1f},{end.y - 4:.1f} v8', 'dimension-line')
    figure.text((start_x + end.x) / 2, end.y - 7, f'{centimeters:g} cm', 'note', 'middle')


def add_driven_path(figure: Figure, plot: Plot) -> None:
    """Add the robot's path at 45° through the estimated position, with its direction.

    The path is dashed up to the estimated position in the plot's middle and dotted beyond it.
    """
    start = plot.at(plot.low, plot.low)
    beyond = plot.at(plot.high_x, plot.high_y)
    center = plot.origin
    figure.path(f'M{center.x:.1f},{center.y:.1f} L{beyond.x:.1f},{beyond.y:.1f}', 'path-ahead')
    figure.path(f'M{start.x:.1f},{start.y:.1f} L{center.x:.1f},{center.y:.1f}', 'path-driven')
    head = plot.at(PATH_HEAD_POSITION, PATH_HEAD_POSITION)
    figure.path(arrow_head(head.x, head.y, 1, -1, 10), 'angle-head')


def covariance_path_title() -> str:
    """Return the accessible name of the path figure."""
    major, minor = (math.hypot(end.x, end.y) for end in semi_axes(EXAMPLE_COVARIANCE))
    return ('A robot drove at 45 degrees to the x axis to its estimated position, the middle of '
            f'a cloud of {SCATTER_COUNT} places where it stopped. The ellipse of one standard '
            f'deviation reaches {length_text(major)} along the path and {length_text(minor)} '
            f'across it. The place A lies {POSITION_A.x:g} cm along x and {POSITION_A.y:g} cm '
            'along y from the estimated position, at the end of the long semi-axis')


def covariance_path_figure() -> Figure:
    """Return the drawing of the robot's path, its cloud, its ellipse and the place A.

    A dashed triangle shows A's deviation along x and along y, each leg with its length. The
    two arrows are the ellipse's semi-axes, whose lengths the caption gives.
    """
    plot = ELLIPSE_PLOT
    center = plot.origin
    figure = Figure('math-covariance-path', covariance_path_title(), ELLIPSE_DRAWING_HEIGHT,
                    DRAWING_WIDTH)
    add_cloud(figure, plot, robot_pairs(), PAIR_RADIUS)
    add_driven_path(figure, plot)
    add_ellipse(figure, plot, EXAMPLE_COVARIANCE)
    corner = plot.at(POSITION_A.x, 0)
    place = plot.at(POSITION_A.x, POSITION_A.y)
    figure.path(f'M{center.x:.1f},{center.y:.1f} H{corner.x:.1f} V{place.y:.1f}', 'reference')
    for end in semi_axes(EXAMPLE_COVARIANCE):
        add_semi_axis(figure, plot, end)
    # The triangle's two legs are too short for more than their lengths
    figure.text((center.x + corner.x) / 2 + 2, center.y + 15, f'{POSITION_A.x:g} cm', 'halo',
                'middle')
    figure.text(corner.x + 6, (center.y + place.y) / 2 + 6, f'{POSITION_A.y:g} cm', 'halo')
    add_position(figure, plot, POSITION_A)
    figure.text(place.x + 9, place.y - 6, 'A', 'strong halo')
    add_position(figure, plot, Deviation(0, 0))
    figure.path(f'M{center.x + 5:.1f},{center.y + 7:.1f} l14,26', 'tick')
    figure.text(center.x + 24, center.y + 46, 'estimated position', 'halo')
    less_far = plot.at(-3.4, -3.4)
    figure.text(less_far.x - 8, less_far.y - 4, 'drove less far', 'note halo', 'end')
    path_label = plot.at(-4.4, -6.2)
    figure.text(path_label.x, path_label.y, 'path from the start,', 'halo')
    figure.text(path_label.x, path_label.y + 15, 'at 45° to the x axis', 'halo')
    add_floor_directions(figure, Point(22, 58))
    add_scale_bar(figure, plot, Point(DRAWING_WIDTH - 14, ELLIPSE_DRAWING_HEIGHT - 14), 2)
    return figure


def covariance_path_caption() -> str:
    """Return the caption of the path figure, with the lengths of the two semi-axes."""
    major, minor = (math.hypot(end.x, end.y) for end in semi_axes(EXAMPLE_COVARIANCE))
    return ('A robot drove at 45° to the <em>x</em> axis. Each small dot is a place where the '
            f'robot stopped in one of {SCATTER_COUNT} drives, as constructed examples. The large '
            'dot is the estimated position, the mean of the cloud. The ellipse reaches one '
            f'standard deviation: {length_text(major)} along the path and {length_text(minor)} '
            'across the path. The error along the path and the error across the path have the '
            f'covariance 0. A is the place of a robot that drove {length_text(major)} farther '
            'than estimated. Example values.')


def write_covariance_path() -> None:
    """Write the figure of the robot's path, in "The covariance ellipse"."""
    write_parts('includes/math-covariance-path.html', [covariance_path_figure().svg()],
                covariance_path_caption(), FIGURE_RULES + ELLIPSE_RULES, FIGURE_CLASSES,
                INCLUDE_COMMENT)


def add_contours(figure: Figure, plot: Plot, filled_within: float = math.inf) -> None:
    """Add what the distance and the shares figure share.

    These are the axes with their values and names, the cloud, and the ellipses of the
    distances 1, 2 and 3, each with its distance at its lower left end.
    """
    add_center_axes(figure, plot)
    add_cloud(figure, plot, robot_pairs(), PAIR_RADIUS, filled_within)
    for multiple in reversed(STANDARD_DEVIATIONS):
        figure.path(ellipse_path(plot, EXAMPLE_COVARIANCE, multiple), 'ring-fill')
    for multiple in STANDARD_DEVIATIONS:
        figure.path(ellipse_path(plot, EXAMPLE_COVARIANCE, multiple), 'ring')
    add_axis_values(figure, plot)
    add_axis_names(figure, plot)
    major = semi_axes(EXAMPLE_COVARIANCE)[0]
    for multiple in STANDARD_DEVIATIONS:
        tip = plot.at(-multiple * major.x, -multiple * major.y)
        figure.rich_text(tip.x - 5, tip.y + 12, (Span('d', 'variable'), Span(f' = {multiple}')),
                         'end', 'strong halo')


def distance_text(position: Deviation) -> str:
    """Return a position's distance from the mean in standard deviations, such as d = 2."""
    distance = round(mahalanobis_distance(EXAMPLE_COVARIANCE, position), 6)
    return f' = {distance:g}'


def position_text(name: str, position: Deviation) -> str:
    """Return a position with its two deviations in cm, such as B = (2, −2) cm."""
    return f'{name} = ({minus_signed(position.x)}, {minus_signed(position.y)}) cm'


def covariance_distance_title() -> str:
    """Return the accessible name of the distance figure."""
    radius = math.hypot(POSITION_A.x, POSITION_A.y)
    return ('The ellipses of the distances 1, 2 and 3 around the mean, over the cloud of the '
            f"robot's positions. A dashed circle joins the positions {length_text(radius)} from "
            f'the mean. {position_text("A", POSITION_A)} lies on the circle and on the first '
            f'ellipse, {position_text("B", POSITION_B)} on the circle and on the second ellipse')


def covariance_distance_figure() -> Figure:
    """Return the drawing of the ellipses of the distances 1, 2 and 3 with A and B."""
    plot = ELLIPSE_PLOT
    center = plot.origin
    figure = Figure('math-covariance-distance', covariance_distance_title(),
                    ELLIPSE_DRAWING_HEIGHT, DRAWING_WIDTH)
    add_contours(figure, plot)
    radius = math.hypot(POSITION_A.x, POSITION_A.y)
    figure.circle(center.x, center.y, radius * plot.pixels_per_cm, 'reference')
    figure.text(6, 14, 'dashed circle:', 'halo')
    figure.text(6, 29, f'{length_text(radius)} from the mean', 'halo')
    for name, position in (('A', POSITION_A), ('B', POSITION_B)):
        point = plot.at(position.x, position.y)
        figure.path(f'M{center.x:.1f},{center.y:.1f} L{point.x:.1f},{point.y:.1f}', 'semi-axis')
        add_position(figure, plot, position)
        first_line = point.y - 10 if position.y > 0 else point.y + 20
        figure.text(point.x + 9, first_line, position_text(name, position), 'strong halo')
        figure.rich_text(point.x + 9, first_line + 15,
                         (Span('d', 'variable'), Span(distance_text(position))),
                         css_class='strong halo')
    figure.circle(center.x, center.y, MEAN_RADIUS, 'point')
    return figure


def write_covariance_distance() -> None:
    """Write the figure of the distance in standard deviations, in "The covariance ellipse"."""
    radius = length_text(math.hypot(POSITION_A.x, POSITION_A.y))
    distances = listed([str(multiple) for multiple in STANDARD_DEVIATIONS])
    write_parts(
        'includes/math-covariance-distance.html', [covariance_distance_figure().svg()],
        f'The ellipses with the distances <em>d</em> = {distances} from the mean, for the '
        f"robot's covariance matrix. A and B are both {radius} from the mean, on the dashed "
        'circle. A lies on the first ellipse and B on the second.',
        FIGURE_RULES + ELLIPSE_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


def covariance_shares_figure() -> Figure:
    """Return the drawing of the ellipses of the distances 1, 2 and 3 with the share in each.

    The shares stand as a list in the corner that the ellipses leave free, from the innermost
    ellipse outward. The dots within the first ellipse are filled and the others are open, so
    that the cloud shows which positions an ellipse holds.
    """
    plot = ELLIPSE_PLOT
    shares = listed([percent(share_within_for_two_values(multiple))
                     for multiple in STANDARD_DEVIATIONS])
    figure = Figure('math-covariance-shares', 'The ellipses of the distances 1, 2 and 3 around '
                    f'the mean, with the shares of a jointly normal model inside: {shares}. '
                    'The dots inside the first ellipse are filled', ELLIPSE_DRAWING_HEIGHT,
                    DRAWING_WIDTH)
    add_contours(figure, plot, filled_within=STANDARD_DEVIATIONS[0])
    for row, multiple in enumerate(STANDARD_DEVIATIONS):
        figure.rich_text(SHARES_LIST_CORNER.x, SHARES_LIST_CORNER.y + row * SHARES_LIST_SPACING,
                         share_label_spans(multiple), css_class='strong')
    figure.circle(plot.origin.x, plot.origin.y, MEAN_RADIUS, 'point')
    return figure


def robot_counts_within() -> List[int]:
    """Return how many of the robot's example positions lie within the distances 1, 2 and 3."""
    pairs = robot_pairs()
    return [count_within(pairs, EXAMPLE_COVARIANCE, multiple) for multiple in STANDARD_DEVIATIONS]


def covariance_shares_caption() -> str:
    """Return the caption of the shares figure: the model's shares and the cloud's counts."""
    shares = listed([percent(share_within_for_two_values(multiple)).replace(' ', NO_BREAK_SPACE)
                     for multiple in STANDARD_DEVIATIONS])
    counts = listed([str(count) for count in robot_counts_within()])
    return ("The same three ellipses. The list gives the model's share for each: the "
            'probability that a jointly normal position lies within that distance, '
            f"{shares}. Of the cloud's {SCATTER_COUNT} example positions, {counts} lie "
            'inside. The filled dots are those within <em>d</em> ≤ '
            f'{STANDARD_DEVIATIONS[0]}.')


def write_covariance_shares() -> None:
    """Write the figure of the shares inside the ellipses, in "The covariance ellipse"."""
    write_parts('includes/math-covariance-shares.html', [covariance_shares_figure().svg()],
                covariance_shares_caption(), FIGURE_RULES + ELLIPSE_RULES, FIGURE_CLASSES,
                INCLUDE_COMMENT)


def rightmost_point(covariance: Covariance) -> Deviation:
    """Return the rightmost point of the ellipse of one standard deviation.

    The point lies the standard deviation of x from the mean along x. Along y, it lies the
    covariance divided by that standard deviation from the mean.
    """
    deviation_x = math.sqrt(covariance.xx)
    return Deviation(deviation_x, covariance.xy / deviation_x)


def covariance_axes_title() -> str:
    """Return the accessible name of the axes figure."""
    rightmost = rightmost_point(EXAMPLE_COVARIANCE)
    crossing = point_in_direction(EXAMPLE_COVARIANCE, 1, 0)
    return ("The ellipse of one standard deviation of the robot's covariance matrix between "
            f'two dashed vertical lines {length_text(rightmost.x)} from the mean. The ellipse '
            f'touches the right line at its rightmost point and crosses the x axis nearer to '
            f'the mean, at {length_text(crossing.x)}')


def add_points_of_the_width(figure: Figure, plot: Plot) -> None:
    """Add the ellipse's rightmost point and its crossing of the x axis, each with its label.

    The labels stand right of the dashed line through the rightmost point.
    """
    rightmost = rightmost_point(EXAMPLE_COVARIANCE)
    crossing = point_in_direction(EXAMPLE_COVARIANCE, 1, 0)
    filled = add_position(figure, plot, rightmost)
    label_x = filled.x + 8
    figure.text(label_x, filled.y - 2, 'rightmost point:')
    figure.rich_text(label_x, filled.y + 13,
                     DEVIATION_X_SPANS + (Span(f' = {length_text(rightmost.x)}'),))
    opened = add_position(figure, plot, crossing, 'open-point')
    for line, text in enumerate(('crossing of', 'the x axis:')):
        figure.text(label_x, opened.y + 16 + line * 15, text)
    figure.rich_text(label_x, opened.y + 46,
                     DEVIATION_X_SPANS + (Span(f' = {length_text(crossing.x)}'),))


def covariance_axes_figure() -> Figure:
    """Return the drawing of the ellipse of one σ between the lines of its width along x.

    Two dashed vertical lines touch the ellipse at its leftmost and its rightmost point, the
    standard deviation of x from the mean. The ellipse crosses the x axis nearer to the mean.
    The semi-axes lie along the eigenvectors of the covariance matrix.
    """
    covariance, plot = EXAMPLE_COVARIANCE, AXES_PLOT
    center = plot.origin
    half_width = math.sqrt(covariance.xx)
    bottom = plot.at(0, plot.low).y
    figure = Figure('math-covariance-axes', covariance_axes_title(), round(bottom) + 42,
                    DRAWING_WIDTH)
    add_center_axes(figure, plot)
    add_ellipse(figure, plot, covariance)
    for side in (-1, 1):
        x = plot.at(side * half_width, 0).x
        figure.path(f'M{x:.1f},{plot.at(0, plot.high_y).y:.1f} V{bottom:.1f}', 'reference')
    left, right = plot.at(-half_width, 0).x, plot.at(half_width, 0).x
    dimension_y = bottom + 10
    figure.path(f'M{left:.1f},{dimension_y - 4:.1f} v8 M{left:.1f},{dimension_y:.1f} '
                f'H{right:.1f} M{right:.1f},{dimension_y - 4:.1f} v8', 'dimension-line')
    figure.text(center.x, dimension_y + 18, f'width along x: 2 · {length_text(half_width)}',
                '', 'middle')
    for position, end in enumerate(semi_axes(covariance)):
        add_semi_axis(figure, plot, end)
        label_along(figure, center, plot.at(end.x, end.y),
                    length_text(math.hypot(end.x, end.y)), above=position == 0)
    add_points_of_the_width(figure, plot)
    figure.circle(center.x, center.y, MEAN_RADIUS, 'point')
    add_axis_names(figure, plot)
    return figure


def covariance_axes_caption() -> str:
    """Return the caption of the axes figure, with the rounded lengths marked as approximate."""
    covariance = EXAMPLE_COVARIANCE
    crossing = point_in_direction(covariance, 1, 0)
    return ("The ellipse of one standard deviation of the robot's covariance matrix. The dashed "
            'lines touch the ellipse at its leftmost and its rightmost point, '
            f'{rounded_root_text(covariance.xx)} from the mean. The ellipse crosses the '
            f'<em>x</em> axis at 4/√{covariance.xx:g} cm ≈ {length_text(crossing.x)}.')


def write_covariance_axes() -> None:
    """Write the figure of the ellipse's width, in the last box of "The covariance ellipse"."""
    write_parts('includes/math-covariance-axes.html', [covariance_axes_figure().svg()],
                covariance_axes_caption(), FIGURE_RULES + ELLIPSE_RULES, FIGURE_CLASSES,
                INCLUDE_COMMENT)


def example_pairs(covariance: Covariance, seed: int, count: int) -> List[Deviation]:
    """Return count pairs of deviations, normally distributed with the covariance matrix.

    Two independent standard normal values a and b become x = √xx a and y = c a + d b, with
    c and d chosen so that y has the variance yy and the covariance xy with x (the matrix's
    Cholesky factor).
    """
    values = normal_values(seed, 2 * count)
    scale_x = math.sqrt(covariance.xx)
    shared = covariance.xy / scale_x
    own = math.sqrt(covariance.yy - shared ** 2)
    return [Deviation(scale_x * first, shared * first + own * second)
            for first, second in zip(values[0::2], values[1::2])]


def sample_covariance(pairs: Sequence[Deviation]) -> Covariance:
    """Return the sample variances and the sample covariance of pairs, divided by N − 1."""
    xs = [pair.x for pair in pairs]
    ys = [pair.y for pair in pairs]
    return Covariance(statistics.variance(xs), statistics.covariance(xs, ys),
                      statistics.variance(ys))


def positive_product_count(pairs: Sequence[Deviation]) -> int:
    """Return how many pairs have deviations with the same sign: a positive product."""
    return sum(1 for pair in pairs if pair.x * pair.y > 0)


# The figures of the four pairs of readings: a pair is a point, and the product of its two
# deviations is the rectangle between the point and the plot's center. The rules are those of
# these figures alone. A positive product is hatched and a negative one has a dashed outline, so
# that the sign shows without a color
PRODUCT_RULES = (
    ('.lv-math .lv-fig .product-hatch-ground', 'fill:var(--lv-wheels);fill-opacity:.13;'
                                               'stroke:none'),
    ('.lv-math .lv-fig .product-hatch-stroke', 'fill:none;stroke:var(--lv-wheels);'
                                               'stroke-width:1.1;stroke-opacity:.6'),
    ('.lv-math .lv-fig .product-plus', 'stroke:var(--lv-wheels);stroke-width:1.6'),
    ('.lv-math .lv-fig .product-minus', 'fill:none;stroke:var(--lv-wheels);stroke-width:1.6;'
                                        'stroke-dasharray:5 3'),
    ('.lv-math .lv-fig .grid-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:.6;'
                                    'stroke-opacity:.5'),
    ('.lv-math .lv-fig .accent', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.1'),
)
PRODUCT_PANEL_WIDTH = DRAWING_WIDTH
PRODUCT_PLOT_CENTER = Point(158, 128)  # from a panel's top left corner
PRODUCT_PLOT_REACH = 90  # px from the center to each edge of the plot
POINT_RADIUS = 4.5
QUADRANT_SIGN_INSET = 10  # px from the plot's edges to the middle of a corner's sign
SUM_LINE_HEIGHT = 18
PANEL_SPACING = 14  # px between two panels, one below the other


class PairsPanel(NamedTuple):
    """One panel of a figure of the four pairs: its title, its pairs and its plot's scale."""

    title: str
    pairs: Sequence[Deviation]  # in output steps Δ, in the order of the page's table
    pixels_per_step: float
    has_quadrant_signs: bool  # the sign of a product in each corner of the plot
    sum_lines: int  # the lines of text under the plot

    def height(self) -> float:
        """Return the panel's height, with the lines of text under its plot."""
        return PRODUCT_PLOT_CENTER.y + PRODUCT_PLOT_REACH + 50 + self.sum_lines * SUM_LINE_HEIGHT

    def at(self, origin: Point, pair: Deviation) -> Point:
        """Return where a pair of deviations lies on the drawing, for a panel at origin."""
        return Point(origin.x + PRODUCT_PLOT_CENTER.x + pair.x * self.pixels_per_step,
                     origin.y + PRODUCT_PLOT_CENTER.y - pair.y * self.pixels_per_step)

    def ticks(self) -> List[int]:
        """Return the steps other than 0 at which the plot has a line and a label.

        A step on the plot's edge has none: its two labels would meet in the plot's corner.
        """
        farthest = math.ceil(PRODUCT_PLOT_REACH / self.pixels_per_step) - 1
        return [steps for steps in range(-farthest, farthest + 1) if steps != 0]

    def is_on_a_rising_line(self) -> bool:
        """Return whether every pair has two equal deviations: the points lie on one line."""
        return all(pair.x == pair.y for pair in self.pairs)


class PanelsLayout(NamedTuple):
    """One of the two layouts of a figure with two panels."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    side_by_side: bool  # the two panels beside each other. Otherwise the second one below

    def width(self) -> int:
        """Return the drawing's width: one panel, or two side by side."""
        return 2 * PRODUCT_PANEL_WIDTH if self.side_by_side else PRODUCT_PANEL_WIDTH

    def origins(self, panels: Sequence[PairsPanel]) -> List[Point]:
        """Return where each panel has its top left corner."""
        if self.side_by_side:
            return [Point(index * PRODUCT_PANEL_WIDTH, 0) for index in range(len(panels))]
        tops = [sum(panel.height() + PANEL_SPACING for panel in panels[:index])
                for index in range(len(panels))]
        return [Point(0, top) for top in tops]

    def height(self, panels: Sequence[PairsPanel]) -> int:
        """Return the drawing's height for the panels."""
        if self.side_by_side:
            return round(max(panel.height() for panel in panels))
        return round(sum(panel.height() for panel in panels)
                     + PANEL_SPACING * (len(panels) - 1))


# The two cases of the page's table of four pairs of readings, in output steps Δ
SIGNS_MIX_PAIRS = (Deviation(-1, -1), Deviation(-1, 1), Deviation(1, -1), Deviation(1, 1))
SIGNS_AGREE_PAIRS = (Deviation(-1, -1), Deviation(-1, -1), Deviation(1, 1), Deviation(1, 1))
TWICE = 2  # the second panel of the spread figure has every deviation twice as large
SIGNS_PANELS = (
    PairsPanel('Case 1: the signs mix', SIGNS_MIX_PAIRS, pixels_per_step=50,
               has_quadrant_signs=True, sum_lines=2),
    PairsPanel('Case 2: the signs agree', SIGNS_AGREE_PAIRS, pixels_per_step=50,
               has_quadrant_signs=True, sum_lines=2),
)
SPREAD_PANELS = (
    PairsPanel('Case 2, deviations ±Δ', SIGNS_AGREE_PAIRS, pixels_per_step=30,
               has_quadrant_signs=False, sum_lines=3),
    PairsPanel(f'Twice as large, ±{TWICE}Δ',
               tuple(Deviation(TWICE * pair.x, TWICE * pair.y) for pair in SIGNS_AGREE_PAIRS),
               pixels_per_step=30, has_quadrant_signs=False, sum_lines=3),
)
SIGNS_LAYOUTS = (PanelsLayout('math-covariance-signs', NARROW_LAYOUT, side_by_side=False),
                 PanelsLayout('math-covariance-signs-wide', WIDE_LAYOUT, side_by_side=True))
SPREAD_LAYOUTS = (PanelsLayout('math-covariance-spread', NARROW_LAYOUT, side_by_side=False),
                  PanelsLayout('math-covariance-spread-wide', WIDE_LAYOUT, side_by_side=True))
SAMPLE_COVARIANCE_SPANS = (Span('s', 'variable'), Span('xy', 'subscript index'))
SAMPLE_DEVIATIONS_SPANS = (Span('s', 'variable'), Span('x', 'subscript index'), Span(' '),
                           Span('s', 'variable'), Span('y', 'subscript index'))
SAMPLE_CORRELATION_SPANS = (Span('r', 'variable'), Span('xy', 'subscript index'))


def steps_text(steps: float, signed: bool = False) -> str:
    """Return a number of output steps as a multiple of Δ, such as −Δ, 0 or 2Δ.

    With signed, a positive number has a plus sign.
    """
    if steps == 0:
        return '0'
    sign = '−' if steps < 0 else '+' if signed else ''
    return f'{sign}{"" if abs(steps) == 1 else f"{abs(steps):g}"}Δ'


def squared_steps_text(squared_steps: float, signed: bool = False) -> str:
    """Return a product of two deviations in squared output steps, such as −Δ², 0 or 4Δ²."""
    return steps_text(squared_steps, signed) + ('' if squared_steps == 0 else '²')


def products(pairs: Sequence[Deviation]) -> List[float]:
    """Return the product of the two deviations of each pair."""
    return [pair.x * pair.y for pair in pairs]


def products_sum_text(pairs: Sequence[Deviation]) -> str:
    """Return the sum of the pairs' products written out, such as Δ² − Δ² − Δ² + Δ² = 0."""
    terms = products(pairs)
    text = squared_steps_text(terms[0])
    for term in terms[1:]:
        text += f' {"−" if term < 0 else "+"} {squared_steps_text(abs(term))}'
    return f'{text} = {squared_steps_text(sum(terms))}'


def over_one_less_text(total: float, count: int) -> str:
    """Return a sum of squared steps divided by one less than a number of pairs, as a fraction."""
    return f'{squared_steps_text(total)}/{count - 1}'


def covariance_line(pairs: Sequence[Deviation]) -> Sequence[Span]:
    """Return the line of the pairs' sample covariance, such as s_xy = 4Δ²/3 or s_xy = 0/3 = 0."""
    total = sum(products(pairs))
    value = over_one_less_text(total, len(pairs)) + (' = 0' if total == 0 else '')
    return SAMPLE_COVARIANCE_SPANS + (Span(f' = {value}'),)


def deviations_product_line(pairs: Sequence[Deviation]) -> Sequence[Span]:
    """Return the line of the sample covariance and of the two standard deviations' product.

    Raise a ValueError when the product isn't a whole number of squared steps over N − 1: the
    figure writes both values as such fractions.
    """
    squares = math.sqrt(sum(pair.x ** 2 for pair in pairs) * sum(pair.y ** 2 for pair in pairs))
    if abs(squares - round(squares)) > 1e-9:
        raise ValueError('the product of the standard deviations is no whole fraction')
    return (tuple(covariance_line(pairs)) + (Span(', '),) + SAMPLE_DEVIATIONS_SPANS
            + (Span(f' = {over_one_less_text(round(squares), len(pairs))}'),))


def sample_correlation(pairs: Sequence[Deviation]) -> float:
    """Return the sample correlation of pairs: their covariance over their standard deviations."""
    sample = sample_covariance(pairs)
    return sample.xy / math.sqrt(sample.xx * sample.yy)


def correlation_line(pairs: Sequence[Deviation]) -> Sequence[Span]:
    """Return the line of the pairs' sample correlation, such as r_xy = 1."""
    correlation = round(sample_correlation(pairs), 6)
    return SAMPLE_CORRELATION_SPANS + (Span(f' = {minus_signed(correlation)}'),)


def pair_numbers_at(pairs: Sequence[Deviation], point: Deviation) -> List[int]:
    """Return the numbers of the pairs that lie at a point, counted from 1 as in the table."""
    return [number for number, pair in enumerate(pairs, start=1) if pair == point]


def add_reading_axis_name(figure: Figure, x: float, y: float, axis: str) -> None:
    """Add the name of an axis of the pairs' plots: the deviation of a reading about an axis.

    The reading's symbol starts at x, y: an ω with a tilde and the axis as its index. The words
    stand before it.
    """
    figure.text(x - 3, y, 'deviation of', 'note', 'end')
    figure.rich_text(x, y, (Span('ω', 'variable'), Span(axis, 'subscript index')),
                     css_class='note')
    add_tilde(figure, x, y)


def add_product_grid(figure: Figure, origin: Point, panel: PairsPanel) -> None:
    """Add a panel's title, its plot's lines with their labels, and the two axes' names."""
    center = Point(origin.x + PRODUCT_PLOT_CENTER.x, origin.y + PRODUCT_PLOT_CENTER.y)
    reach = PRODUCT_PLOT_REACH
    figure.text(origin.x + PRODUCT_PANEL_WIDTH / 2, origin.y + 14, panel.title, 'strong',
                'middle')
    for steps in panel.ticks():
        offset = steps * panel.pixels_per_step
        figure.path(f'M{center.x + offset:.1f},{center.y - reach:.1f} V{center.y + reach:.1f} '
                    f'M{center.x - reach:.1f},{center.y - offset:.1f} H{center.x + reach:.1f}',
                    'grid-line')
        label = steps_text(steps, signed=True)
        figure.text(center.x + offset, center.y + reach + 15, label, 'note', 'middle')
        figure.text(center.x - reach - 5, center.y - offset + 4, label, 'note', 'end')
    figure.path(f'M{center.x - reach:.1f},{center.y:.1f} H{center.x + reach:.1f} '
                f'M{center.x:.1f},{center.y - reach:.1f} V{center.y + reach:.1f}', 'zero-line')
    add_reading_axis_name(figure, center.x + 30, center.y + reach + 33, 'x')
    add_reading_axis_name(figure, center.x + 78, center.y - reach - 9, 'y')
    if panel.has_quadrant_signs:
        for sign_x in (-1, 1):
            for sign_y in (-1, 1):
                figure.text(center.x + sign_x * (reach - QUADRANT_SIGN_INSET),
                            center.y - sign_y * (reach - QUADRANT_SIGN_INSET) + 6,
                            '+' if sign_x == sign_y else '−', 'sign', 'middle')
    if panel.is_on_a_rising_line():
        # The line ends before the corners' signs
        end = reach - (2 * QUADRANT_SIGN_INSET if panel.has_quadrant_signs else 0)
        figure.path(f'M{center.x - end:.1f},{center.y + end:.1f} '
                    f'L{center.x + end:.1f},{center.y - end:.1f}', 'reference')


def add_product_rectangle(figure: Figure, origin: Point, panel: PairsPanel,
                          point: Deviation) -> None:
    """Add the rectangle between a point and the plot's center: the product of two deviations.

    A positive product is hatched, and a negative one has a dashed outline.
    """
    corner, center = panel.at(origin, point), panel.at(origin, Deviation(0, 0))
    left, top = min(corner.x, center.x), min(corner.y, center.y)
    size = f'width="{abs(corner.x - center.x):.1f}" height="{abs(corner.y - center.y):.1f}"'
    if point.x * point.y > 0:
        figure.elements.append(f'<rect class="product-plus" x="{left:.1f}" y="{top:.1f}" {size} '
                               f'fill="url(#{hatch_pattern_id(figure.name)})"/>')
    else:
        figure.elements.append(f'<rect class="product-minus" x="{left:.1f}" y="{top:.1f}" '
                               f'{size}/>')


def add_pair_point(figure: Figure, origin: Point, panel: PairsPanel, point: Deviation) -> None:
    """Add a point with the numbers of its pairs beside it and its product in its rectangle.

    The numbers stand above the point, on its side of the plot's center. When the points lie on
    one rising line, the numbers of a point of the lower half stand right below it instead:
    the line runs above the point, and the plot's labels stand left of it.
    """
    position, center = panel.at(origin, point), panel.at(origin, Deviation(0, 0))
    figure.circle(position.x, position.y, POINT_RADIUS, 'point')
    numbers = ', '.join(str(number) for number in pair_numbers_at(panel.pairs, point))
    below = point.y < 0 and panel.is_on_a_rising_line()
    side = 1 if point.x > 0 or below else -1
    figure.rich_text(position.x + side * 9, position.y + (17 if below else -7),
                     (Span('i', 'variable'), Span(f' = {numbers}')),
                     'start' if side > 0 else 'end', 'strong halo')
    figure.text((position.x + center.x) / 2, (position.y + center.y) / 2 + 4,
                squared_steps_text(point.x * point.y, signed=True), 'strong halo', 'middle')


def add_product_panel(figure: Figure, origin: Point, panel: PairsPanel,
                      sum_lines: Sequence[Sequence[Span]]) -> None:
    """Add a panel of the four pairs: its plot, its rectangles, its points and its sums.

    The last of the sum lines is bold.
    """
    add_product_grid(figure, origin, panel)
    points = list(dict.fromkeys(panel.pairs))
    for point in points:
        add_product_rectangle(figure, origin, panel, point)
    for point in points:
        add_pair_point(figure, origin, panel, point)
    first_line = origin.y + PRODUCT_PLOT_CENTER.y + PRODUCT_PLOT_REACH + 58
    for index, line in enumerate(sum_lines):
        figure.rich_text(origin.x + PRODUCT_PANEL_WIDTH / 2,
                         first_line + index * SUM_LINE_HEIGHT, line, 'middle',
                         'strong' if index == len(sum_lines) - 1 else '')


def panels_figure(layout: PanelsLayout, title: str, panels: Sequence[PairsPanel],
                  sum_lines: Sequence[Sequence[Sequence[Span]]]) -> Figure:
    """Return a layout of a figure of the four pairs, with each panel's lines under its plot."""
    figure = Figure(layout.name, title, layout.height(panels), layout.width(), layout.css_class)
    figure.elements.append(hatch_pattern(figure.name, 'product-hatch'))
    for panel, origin, lines in zip(panels, layout.origins(panels), sum_lines):
        add_product_panel(figure, origin, panel, lines)
    return figure


def covariance_signs_title() -> str:
    """Return the accessible name of the signs figure, the same for both of its layouts."""
    mixed, agreeing = (sum(products(panel.pairs)) for panel in SIGNS_PANELS)
    return ('Four pairs of deviations as points, twice, each with the rectangle between the '
            'point and the center as the product of its two deviations. In case 1, two '
            'products are positive and two negative, and their sum is '
            f'{squared_steps_text(mixed)}. In case 2, two pairs lie at each of two points, all '
            f'four products are positive, and their sum is {squared_steps_text(agreeing)}')


def covariance_signs_figure(layout: PanelsLayout) -> Figure:
    """Return a layout of the signs figure: the two cases of the four pairs side by side."""
    lines = [((Span(products_sum_text(panel.pairs)),), covariance_line(panel.pairs))
             for panel in SIGNS_PANELS]
    return panels_figure(layout, covariance_signs_title(), SIGNS_PANELS, lines)


def write_covariance_signs() -> None:
    """Write the figure of the products' signs, in "The covariance of two values"."""
    caption = ("Each point is one pair <em>i</em> of the table. A rectangle's sides are the "
               "sizes of the pair's two deviations, its area the size of their product, and its "
               "quarter the product's sign: hatched for +, dashed for −. In case 2, two pairs "
               'share each point.')
    write_layout_parts('includes/math-covariance-signs.html',
                       [covariance_signs_figure(layout).svg() for layout in SIGNS_LAYOUTS],
                       caption, FIGURE_RULES + PRODUCT_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


def covariance_spread_title() -> str:
    """Return the accessible name of the spread figure, the same for both of its layouts."""
    small, large = (sum(products(panel.pairs)) for panel in SPREAD_PANELS)
    return ('Case 2 of the four pairs twice, with deviations of one step and of two steps. The '
            f'rectangles of the products add up to {squared_steps_text(small)} and to '
            f'{squared_steps_text(large)}, {large / small:g} times as much. In both panels the '
            'points lie on the same rising line, and the sample correlation is '
            f'{minus_signed(round(sample_correlation(SPREAD_PANELS[0].pairs), 6))}')


def covariance_spread_figure(layout: PanelsLayout) -> Figure:
    """Return a layout of the spread figure: case 2, and case 2 with twice the deviations."""
    lines = [((Span(products_sum_text(panel.pairs)),), deviations_product_line(panel.pairs),
              correlation_line(panel.pairs)) for panel in SPREAD_PANELS]
    return panels_figure(layout, covariance_spread_title(), SPREAD_PANELS, lines)


def write_covariance_spread() -> None:
    """Write the figure of the covariance's size, in "The covariance of two values"."""
    caption = ('Case 2 of the four readings, first with the deviations ±Δ, then with every '
               'deviation twice as large. Each product of two deviations is the area of its '
               'rectangle. Twice the deviations give four times the area and four times the '
               'sample covariance. The points stay on the same rising line, and the correlation '
               'stays 1.')
    write_layout_parts('includes/math-covariance-spread.html',
                       [covariance_spread_figure(layout).svg() for layout in SPREAD_LAYOUTS],
                       caption, FIGURE_RULES + PRODUCT_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


# The figure of the correlation's range: clouds of example pairs from the sample correlation +1
# to −1. The rules are those of this figure alone. A cloud is one path of dots: a short stroke
# with round ends for each pair, which keeps the include small
CORRELATION_RULES = (
    ('.lv-math .lv-fig .pair-dots', f'fill:none;stroke:{FG};stroke-opacity:.7;'
                                    'stroke-width:2.4;stroke-linecap:round'),
    ('.lv-math .lv-fig .cloud-box', f'fill:none;stroke:{FG_LIGHT};stroke-width:.8;'
                                    'stroke-opacity:.6'),
)
CORRELATIONS = (1, 0.8, 0.4, 0, -0.4, -0.8, -1)
CORRELATION_SEED = 31
# Wikipedia's figure of correlation examples, which the caption links
CORRELATION_EXAMPLES_URL = ('https://commons.wikimedia.org/wiki/'
                            'File:Correlation_examples2.svg')
CLOUD_LABEL_HEIGHT = 18  # px above a cloud's box for its sample correlation
CLOUD_PADDING = 5  # px between a cloud's box and its outermost pair


class CloudsLayout(NamedTuple):
    """One of the two layouts of the figure of the correlation's range."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    row_sizes: Sequence[int]  # the number of clouds in each row
    cloud_size: float  # px, of a cloud's box
    spacing: float  # px between two boxes

    def box(self, index: int) -> Box:
        """Return the box of the cloud with this index, counted from 0 along the rows."""
        row = 0
        while index >= self.row_sizes[row]:
            index -= self.row_sizes[row]
            row += 1
        row_width = self.row_sizes[row] * (self.cloud_size + self.spacing) - self.spacing
        return Box((self.width - row_width) / 2 + index * (self.cloud_size + self.spacing),
                   CLOUD_LABEL_HEIGHT + row * (self.cloud_size + CLOUD_LABEL_HEIGHT + 8),
                   self.cloud_size, self.cloud_size)

    def height(self) -> int:
        """Return the drawing's height: its rows of clouds, each with its labels."""
        last = self.box(sum(self.row_sizes) - 1)
        return round(last.y + last.height + 4)


CLOUDS_LAYOUTS = (
    CloudsLayout('math-correlation-range', NARROW_LAYOUT, DRAWING_WIDTH, (4, 3), 66, 8),
    CloudsLayout('math-correlation-range-wide', WIDE_LAYOUT, 2 * DRAWING_WIDTH,
                 (len(CORRELATIONS),), 76, 10),
)


def correlated_pairs(correlation: float, seed: int, count: int) -> List[Deviation]:
    """Return count example pairs whose sample correlation is exactly the given one.

    Both values of the pairs have the sample mean 0 and the sample standard deviation 1. The
    second value of a pair mixes the two values of a white pair, which are uncorrelated in
    their sample.
    """
    own = math.sqrt(1 - correlation ** 2)
    return [Deviation(pair.x, correlation * pair.x + own * pair.y)
            for pair in white_pairs(seed, count)]


def correlation_clouds() -> List[List[Deviation]]:
    """Return the figure's clouds of example pairs, one for each of CORRELATIONS."""
    return [correlated_pairs(correlation, CORRELATION_SEED, SCATTER_COUNT)
            for correlation in CORRELATIONS]


def correlation_text(correlation: float) -> str:
    """Return a correlation with its sign, such as +0.8, 0 or −1."""
    if correlation == 0:
        return '0'
    return ('+' if correlation > 0 else '−') + f'{abs(correlation):g}'


def cloud_dots(pairs: Sequence[Deviation], box: Box, reach: float) -> str:
    """Return the path of a cloud's dots in a box whose edges lie reach from its middle.

    reach is in the pairs' unit, with CLOUD_PADDING px between the edges and that distance.
    """
    scale = (box.width / 2 - CLOUD_PADDING) / reach
    middle = Point(box.x + box.width / 2, box.y + box.height / 2)
    return ' '.join(f'M{middle.x + pair.x * scale:.1f},{middle.y - pair.y * scale:.1f}h0'
                    for pair in pairs)


def correlation_range_title() -> str:
    """Return the accessible name of the range figure, the same for both of its layouts."""
    values = listed([correlation_text(correlation) for correlation in CORRELATIONS])
    return (f'{len(CORRELATIONS)} clouds of {SCATTER_COUNT} example pairs with the sample '
            f'correlations {values}. At +1 the points lie on a rising straight line, at 0 they '
            'form a round cloud, and at −1 they lie on a falling straight line')


def correlation_range_figure(layout: CloudsLayout) -> Figure:
    """Return a layout of the clouds of example pairs from the correlation +1 to −1."""
    clouds = correlation_clouds()
    reach = max(max(abs(pair.x), abs(pair.y)) for cloud in clouds for pair in cloud)
    figure = Figure(layout.name, correlation_range_title(), layout.height(), layout.width,
                    layout.css_class)
    for index, (correlation, cloud) in enumerate(zip(CORRELATIONS, clouds)):
        box = layout.box(index)
        figure.rect(box.x, box.y, box.width, box.height, 'cloud-box')
        figure.path(cloud_dots(cloud, box, reach), 'pair-dots')
        figure.rich_text(box.x + box.width / 2, box.y - 5, SAMPLE_CORRELATION_SPANS
                         + (Span(f' = {correlation_text(correlation)}'),), 'middle', 'strong')
    return figure


def write_correlation_range() -> None:
    """Write the figure of the correlation's range, in "The covariance of two values"."""
    caption = (f'Clouds of {SCATTER_COUNT} example pairs, each with its sample correlation '
               'written above it. All clouds have the same sample standard deviation in both '
               'directions, so only the correlation differs. The closer it is to +1 or −1, the '
               "more closely the points follow a rising or falling straight line. Wikipedia's "
               f'<a href="{CORRELATION_EXAMPLES_URL}">'
               'Correlation examples</a> also shows lines of different slopes, which all have '
               '+1 or −1, and curved patterns with the correlation 0.')
    write_layout_parts('includes/math-correlation-range.html',
                       [correlation_range_figure(layout).svg() for layout in CLOUDS_LAYOUTS],
                       caption, FIGURE_RULES + CORRELATION_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


def quadrant_signs(plot: Plot) -> List[LineLabel]:
    """Return the signs of the product of the deviations, one in each quadrant's outer corner."""
    signs = []
    for sign_x in (-1, 1):
        for sign_y in (-1, 1):
            center = plot.at(sign_x * QUADRANT_SIGN_POSITION, sign_y * QUADRANT_SIGN_POSITION)
            signs.append(line_label(center, (Span('+' if sign_x == sign_y else '−'),),
                                    SIGN_SIZE))
    return signs


def scatter_labels(plot: Plot, covariance: Covariance) -> List[LineLabel]:
    """Return the labels of the ellipses over a cloud of example pairs, each on its ellipse."""
    labels = []
    for multiple in SCATTER_STANDARD_DEVIATIONS:
        point = point_in_direction(covariance, multiple, SCATTER_LABEL_DIRECTION)
        labels.append(line_label(plot.at(point.x, point.y), sigma_label_spans(multiple)))
    return labels


def add_plot_title(figure: Figure, plot: Plot, covariance: Covariance) -> None:
    """Add the covariance of the plot's distribution above the plot, such as σxy = 3 cm²."""
    left, top = plot.at(plot.low, plot.high_y)
    right = plot.at(plot.high_x, 0).x
    figure.rich_text((left + right) / 2, top + Y_NAME_OFFSET.y,
                     (Span('σ', 'variable'), Span('xy', 'subscript index'),
                      Span(f' = {covariance.xy:g} cm²')), 'middle', 'strong')


def add_scatter_plot(figure: Figure, plot: Plot, cloud: ExampleCloud, mask: str) -> None:
    """Add one plot of the scatter figure: a cloud of example pairs with its ellipses and signs.

    The plot's title names the covariance of the cloud's distribution. The ellipses' lines have
    gaps for their labels where the mask leaves them.
    """
    left, bottom = plot.at(plot.low, plot.low)
    right, top = plot.at(plot.high_x, plot.high_y)
    figure.path(f'M{left:.1f},{plot.origin.y:.1f} H{right:.1f} '
                f'M{plot.origin.x:.1f},{bottom:.1f} V{top:.1f}', 'zero-line')
    for pair in cloud.pairs():
        point = plot.at(pair.x, pair.y)
        figure.circle(point.x, point.y, PAIR_RADIUS, 'pair')
    for multiple in SCATTER_STANDARD_DEVIATIONS:
        add_masked_path(figure, ellipse_path(plot, cloud.covariance, multiple), 'ring', mask)
    for sign in quadrant_signs(plot):
        add_line_label(figure, sign, 'sign')
    plot_axes(figure, plot)
    add_plot_title(figure, plot, cloud.covariance)
    for label in scatter_labels(plot, cloud.covariance):
        add_line_label(figure, label, 'strong halo')


def scatter_plots(layout: ScatterLayout) -> List[Plot]:
    """Return the plots of a layout of the scatter figure, one for each cloud of SCATTER_CLOUDS."""
    return [OVERVIEW_PLOT, OVERVIEW_PLOT.shifted(layout.second_plot_offset)]


def scatter_title() -> str:
    """Return the scatter figure's accessible name, the same for both of its layouts."""
    covariances = listed([f'{cloud.covariance.xy:g} cm²' for cloud in SCATTER_CLOUDS])
    return f'Position errors drawn from two Gaussian models with covariance {covariances}'


def covariance_scatter_figure(layout: ScatterLayout) -> Figure:
    """Return a layout of the drawing of the two clouds of example pairs."""
    plots = scatter_plots(layout)
    figure = Figure(layout.name, scatter_title(), plots[-1].drawing_bottom(), layout.width,
                    layout.css_class)
    mask = add_gap_mask(figure, [label.box for plot, cloud in zip(plots, SCATTER_CLOUDS)
                                 for label in scatter_labels(plot, cloud.covariance)])
    for plot, cloud in zip(plots, SCATTER_CLOUDS):
        add_scatter_plot(figure, plot, cloud, mask)
    return figure


def scatter_caption() -> str:
    """Return the scatter figure's caption, with the counts and sample covariances of the pairs.

    The caption names each cloud by the covariance of its distribution, as the plots' titles do.
    Its last sentence holds for ellipses of one and two standard deviations.
    """
    same_signs = listed([f'{positive_product_count(cloud.pairs())} pairs in the cloud with '
                         f'<em>σ<sub>xy</sub></em> = {cloud.covariance.xy:g} cm²'
                         for cloud in SCATTER_CLOUDS])
    sample_covariances = listed([f'{three_decimals(sample_covariance(cloud.pairs()).xy)} cm²'
                                 for cloud in SCATTER_CLOUDS])
    return (f'Each cloud contains {SCATTER_COUNT} simulated pairs from a model with the variance '
            f'{EXAMPLE_COVARIANCE.xx:g} cm² on each axis. The deviations have the same sign for '
            f'{same_signs}. The sample covariances are about {sample_covariances}. Along each '
            "of the ellipse's own axes, the inner ellipse reaches one standard deviation from "
            "the distribution's mean, the outer one twice as far.")


def write_covariance_scatter() -> None:
    """Write the figure of the two clouds of example pairs, in "The covariance of two values"."""
    write_layout_figure('includes/math-covariance-scatter.html',
                        [covariance_scatter_figure(layout) for layout in SCATTER_LAYOUTS],
                        scatter_caption())


# The rules of the figure of the axis and the angle, which the other includes don't need. The
# arrow before the rotation is dashed and the arrow after it solid, and each has its name
ROTATION_RULES = (
    ('.lv-math .lv-fig .rotation-plane', 'fill:var(--lv-estimate);fill-opacity:.11;'
                                         f'stroke:{FG_LIGHT};stroke-width:.9'),
    ('.lv-math .lv-fig .axis-arrow', f'fill:none;stroke:{FG};stroke-width:2.4'),
    ('.lv-math .lv-fig .arrow-before', 'fill:none;stroke:var(--lv-estimate);stroke-width:2;'
                                       'stroke-dasharray:5 3'),
    ('.lv-math .lv-fig .arrow-after', 'fill:none;stroke:var(--lv-estimate);stroke-width:2.4'),
)
# The example rotation: an axis between z and the robot's left, and an angle in degrees
EXAMPLE_AXIS = normalized(Vector3(-0.25, 0.43, 0.87))
EXAMPLE_ANGLE = 75
# The direction that the arrow before the rotation has, seen about the axis, in degrees
EXAMPLE_START = -205
# The viewpoint is that of the roll, pitch and yaw drawings. The lengths are in the length of n
ROTATION_VIEW = view_from_behind(104, Point(156, 152), ROTATION_VIEW_AZIMUTH,
                                 ROTATION_VIEW_ELEVATION)
COORDINATE_AXIS_REACH = 1.45
EXAMPLE_AXIS_REACH = 1.42  # the end of the dashed line along n
EXAMPLE_ARROW_LENGTH = 0.95
ANGLE_ARROW_RADIUS = 0.42
ANGLE_NAME_RADIUS = 0.6
ARC_STEP = 5  # degrees between the points of an arc
# The size of the arrows' heads, and how far a name stands beyond its arrow's end, in px. The name
# of n stands beside its arrow, because the dashed line of the axis goes on beyond the end
ARROW_HEAD_SIZE = 9
ANGLE_HEAD_SIZE = 8
AXIS_NAME_DISTANCE = 10
BEFORE_NAME_DISTANCE = 11
AFTER_NAME_DISTANCE = 13
AXIS_VECTOR_NAME_OFFSET = Point(-12, 2)
ORIGIN = Vector3(0.0, 0.0, 0.0)
COORDINATE_AXES = {'x': Vector3(1.0, 0.0, 0.0), 'y': Vector3(0.0, 1.0, 0.0),
                   'z': Vector3(0.0, 0.0, 1.0)}
ROTATION_DRAWING_HEIGHT = 244


def projected_rotation_point(degrees: float, length: float) -> Point:
    """Return the drawn point at a right angle to the example axis, at an angle about it.

    The angle is in degrees, and length is the distance from the axis.
    """
    direction = direction_across(EXAMPLE_AXIS, degrees)
    return ROTATION_VIEW.project(offset_point(ORIGIN, direction, length))


def path_through(points: Sequence[Point]) -> str:
    """Return the path commands of straight lines through the points."""
    return 'M' + ' L'.join(f'{point.x:.1f},{point.y:.1f}' for point in points)


def arc_points(radius: float, first: float, last: float) -> List[Point]:
    """Return the drawn points of an arc about the example axis between two angles in degrees."""
    steps = max(1, round(abs(last - first) / ARC_STEP))
    return [projected_rotation_point(first + (last - first) * step / steps, radius)
            for step in range(steps + 1)]


def add_arrow_from_origin(figure: Figure, end: Point, css_class: str, head_class: str) -> None:
    """Add an arrow from the drawing's origin to end, with its head."""
    start = ROTATION_VIEW.origin
    figure.path(f'M{start.x:.1f},{start.y:.1f} L{end.x:.1f},{end.y:.1f}', css_class)
    figure.path(arrow_head(end.x, end.y, end.x - start.x, end.y - start.y, ARROW_HEAD_SIZE),
                head_class)


def add_name_beyond(figure: Figure, end: Point, spans: Sequence[Span], distance: float) -> None:
    """Add a name at a distance in px beyond an arrow's end, away from the drawing's origin."""
    beyond = point_beyond(ROTATION_VIEW.origin, end, distance)
    figure.rich_text(beyond.x, beyond.y + BASELINE_SHIFT * VARIABLE_SIZE, spans, 'middle', 'halo')


def add_coordinate_axes(figure: Figure) -> None:
    """Add the x, y and z axes as thin arrows with their names."""
    for name, direction in COORDINATE_AXES.items():
        end = ROTATION_VIEW.project(offset_point(ORIGIN, direction, COORDINATE_AXIS_REACH))
        add_arrow_from_origin(figure, end, 'axis', 'axis-head')
        add_name_beyond(figure, end, (Span(name, 'variable'),), AXIS_NAME_DISTANCE)


def add_example_angle_arrow(figure: Figure) -> None:
    """Add the curved arrow of the example angle, with its head and the name α."""
    last = EXAMPLE_START + EXAMPLE_ANGLE
    points = arc_points(ANGLE_ARROW_RADIUS, EXAMPLE_START, last)
    figure.path(path_through(points), 'angle-arc')
    tip, before = points[-1], points[-2]
    figure.path(arrow_head(tip.x, tip.y, tip.x - before.x, tip.y - before.y, ANGLE_HEAD_SIZE),
                'angle-head')
    middle = projected_rotation_point(EXAMPLE_START + EXAMPLE_ANGLE / 2, ANGLE_NAME_RADIUS)
    figure.rich_text(middle.x, middle.y + BASELINE_SHIFT * VARIABLE_SIZE,
                     (Span('α', 'variable'),), 'middle')


def rotation_axis_angle_figure() -> Figure:
    """Return the drawing of an arrow before and after a rotation by α about the axis n."""
    figure = Figure('math-rotation-axis-angle',
                    'A rotation by an angle α about an axis n: the arrow v turns to v′',
                    ROTATION_DRAWING_HEIGHT, DRAWING_WIDTH)
    plane = path_through(arc_points(EXAMPLE_ARROW_LENGTH, 0, 360))
    figure.path(f'{plane} z', 'rotation-plane')
    add_coordinate_axes(figure)
    axis_end = ROTATION_VIEW.project(offset_point(ORIGIN, EXAMPLE_AXIS, EXAMPLE_AXIS_REACH))
    figure.path(path_through([ROTATION_VIEW.origin, axis_end]), 'reference')
    add_example_angle_arrow(figure)
    before = projected_rotation_point(EXAMPLE_START, EXAMPLE_ARROW_LENGTH)
    after = projected_rotation_point(EXAMPLE_START + EXAMPLE_ANGLE, EXAMPLE_ARROW_LENGTH)
    add_arrow_from_origin(figure, before, 'arrow-before', 'estimate-head')
    add_arrow_from_origin(figure, after, 'arrow-after', 'estimate-head')
    add_name_beyond(figure, before, (Span('v', 'vector'),), BEFORE_NAME_DISTANCE)
    add_name_beyond(figure, after, (Span('v′', 'vector'),), AFTER_NAME_DISTANCE)
    tip = ROTATION_VIEW.project(EXAMPLE_AXIS)
    add_arrow_from_origin(figure, tip, 'axis-arrow', 'angle-head')
    figure.rich_text(tip.x + AXIS_VECTOR_NAME_OFFSET.x, tip.y + AXIS_VECTOR_NAME_OFFSET.y,
                     (Span('n', 'vector'),), 'end', 'halo')
    return figure


def rotation_axis_angle_caption() -> str:
    """Return the caption of the figure of the axis and the angle."""
    return ('The thin arrows <em>x</em>, <em>y</em> and <em>z</em> are the coordinate axes. The '
            'arrow <strong>n</strong> is the axis of the rotation. In this example it lies along '
            'none of them. A turn on a level floor has its axis along <em>z</em>, '
            '<strong>n</strong> = (0, 0, 1). '
            'The rotation by the angle <em>α</em> turns the arrow <strong>v</strong> (dashed) to '
            '<strong>v′</strong> (solid). In this example, both lie in the shaded plane, which '
            'is perpendicular to <strong>n</strong>.')


def write_rotation_axis_angle() -> None:
    """Write the figure of the axis and the angle, in the opening of the Quaternions page."""
    write_parts('includes/math-rotation-axis-angle.html', [rotation_axis_angle_figure().svg()],
                rotation_axis_angle_caption(), FIGURE_RULES + ROTATION_RULES, FIGURE_CLASSES,
                INCLUDE_COMMENT)


# The figure of the gimbal lock, in "Roll, pitch and yaw" on the Quaternions page. The rules are
# those of this figure alone. The roll, the pitch and the yaw have the colors of the x, y and z
# axes in the page's figure of the three turns. The three pivot lines differ in their
# pattern, the two rings in their size, and each has its name, so that no color carries a
# meaning alone
# The colors of the x, y and z axes in the Quaternions page's drawings, in the light and the dark
# color scheme: ROS's red, green and blue, as in the page's figure of Remo's mounting
LIGHT_AXIS_COLORS = {'x': '#d32f2f', 'y': '#2e7d32', 'z': '#1565c0'}
DARK_AXIS_COLORS = {'x': '#ff7b72', 'y': '#6fcf73', 'z': '#6cb2ff'}
GIMBAL_RULES = (
    ('.lv-math .lv-fig', f'--lv-roll:{LIGHT_AXIS_COLORS["x"]};--lv-pitch:{LIGHT_AXIS_COLORS["y"]};'
                         f'--lv-yaw:{LIGHT_AXIS_COLORS["z"]};--lv-body:#a6a6a6;--lv-fin:#cbcbcb'),
    ('[data-md-color-scheme=slate] .lv-math .lv-fig',
     f'--lv-roll:{DARK_AXIS_COLORS["x"]};--lv-pitch:{DARK_AXIS_COLORS["y"]};'
     f'--lv-yaw:{DARK_AXIS_COLORS["z"]};--lv-body:#7c838c;--lv-fin:#a5acb5'),
    ('.lv-math .lv-fig .outer-ring', 'fill:none;stroke:var(--lv-yaw);stroke-width:3.8;'
                                     'stroke-linecap:round'),
    ('.lv-math .lv-fig .middle-ring', 'fill:none;stroke:var(--lv-pitch);stroke-width:3.8;'
                                      'stroke-linecap:round'),
    ('.lv-math .lv-fig .roll-line', 'fill:none;stroke:var(--lv-roll);stroke-width:1.9'),
    ('.lv-math .lv-fig .pitch-line', 'fill:none;stroke:var(--lv-pitch);stroke-width:1.9;'
                                     'stroke-dasharray:6 3.5'),
    ('.lv-math .lv-fig .yaw-line', 'fill:none;stroke:var(--lv-yaw);stroke-width:2.4;'
                                   'stroke-dasharray:1.6 3.4'),
    ('.lv-math .lv-fig .lost-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.9;'
                                    'stroke-dasharray:12 4.5'),
    ('.lv-math .lv-fig .roll-turn', 'fill:none;stroke:var(--lv-roll);stroke-width:2.1'),
    ('.lv-math .lv-fig .pitch-turn', 'fill:none;stroke:var(--lv-pitch);stroke-width:2.1'),
    ('.lv-math .lv-fig .yaw-turn', 'fill:none;stroke:var(--lv-yaw);stroke-width:2.1'),
    # The half of a ring or of a curved arrow that lies behind is thin and faint
    ('.lv-math .lv-fig .far-side', 'stroke-width:1.3;stroke-opacity:.5'),
    ('.lv-math .lv-fig .roll-head,.lv-math .lv-fig .roll-name', 'fill:var(--lv-roll);'
                                                                'stroke:none'),
    ('.lv-math .lv-fig .pitch-head,.lv-math .lv-fig .pitch-name', 'fill:var(--lv-pitch);'
                                                                  'stroke:none'),
    ('.lv-math .lv-fig .yaw-head,.lv-math .lv-fig .yaw-name', 'fill:var(--lv-yaw);stroke:none'),
    ('.lv-math .lv-fig .body-plate', f'fill:var(--lv-body);stroke:{FG};stroke-width:1.1;'
                                     'stroke-linejoin:round'),
    ('.lv-math .lv-fig .body-fin', f'fill:var(--lv-fin);stroke:{FG};stroke-width:1.1;'
                                   'stroke-linejoin:round'),
    ('.lv-math .lv-fig .pivot', f'fill:{FG};stroke:{BG};stroke-width:1'),
    ('.lv-math .lv-fig .pivot-pin', f'fill:none;stroke:{FG};stroke-width:3.4'),
)
# The lengths of the gimbal drawing in space, in a unit of their own: the rings' radii, how
# far a pivot line reaches from the middle, how far the long-dashed line of the lost direction
# reaches, and where the curved arrow of an angle lies on its line
GIMBAL_SCALE = 64  # SVG units per unit of the lengths below
OUTER_RING_RADIUS = 1.3
MIDDLE_RING_RADIUS = 1.06
PIVOT_LINE_REACH = 1.62
ROLL_LINE_TAIL_REACH = 1.2  # of the roll's line behind the body, where it isn't on the yaw's
LOST_LINE_REACH = 1.85
TURN_ARROW_DISTANCE = PIVOT_LINE_REACH  # the curved arrow circles the end of its line
TURN_ARROW_RADIUS = 0.2


class HeadSize(NamedTuple):
    """The size of a curved arrow's head on the drawing, in px."""

    length: float
    width: float


# The head of a curved arrow is longer than it is wide, so that its direction shows at its small
# size. It sits on the half toward the viewer, this many degrees on from the nearest point, so
# that it stands clear of the pivot line that runs through the arrow's circle
TURN_HEAD = HeadSize(length=9.5, width=7.5)
TURN_HEAD_ANGLE = 35
PIVOT_DOT_RADIUS = 3.2  # px
NOSE_DOT_RADIUS = 2.6  # px
RING_STEP = 6  # degrees between the points of a ring's half
# The roll's line counts as lying in the plane of the pitch's and the yaw's below this value of
# the three lines' triple product, which is 1 for three lines at right angles
LOCK_TOLERANCE = 1e-9
# The body in its own axes, x from the tail to the nose and z to its upper side: a flat dart and
# a fin on the tail's upper side, which shows which side is up. In units of BODY_LENGTH
BODY_LENGTH = 0.72  # from the body's middle to its nose
BODY_NOSE = Vector3(1.0, 0.0, 0.0)
BODY_PLATE = (BODY_NOSE, Vector3(-0.62, -0.5, 0.0), Vector3(-0.36, 0.0, 0.0),
              Vector3(-0.62, 0.5, 0.0))
BODY_FIN = (Vector3(-0.62, 0.0, 0.0), Vector3(-0.12, 0.0, 0.0), Vector3(-0.62, 0.0, 0.34))
GIMBAL_PANEL_WIDTH = DRAWING_WIDTH
GIMBAL_PANEL_HEIGHT = 254
GIMBAL_LEGEND_SWATCH = 22  # px, the length of a ring's line in the legend
GIMBAL_LEGEND_ROW_HEIGHT = 18


def turned(vector: Vector3, axis: Vector3, degrees: float) -> Vector3:
    """Return a vector after a rotation by an angle in degrees about a unit axis.

    A positive angle turns by the right-hand rule.
    """
    angle = math.radians(degrees)
    across = cross(axis, vector)
    along = dot(axis, vector) * (1 - math.cos(angle))
    return Vector3(*(math.cos(angle) * vector_part + math.sin(angle) * across_part
                     + along * axis_part
                     for vector_part, across_part, axis_part in zip(vector, across, axis)))


class Angles(NamedTuple):
    """An orientation as three angles in degrees about the fixed x, y and z axes."""

    roll: float
    pitch: float
    yaw: float

    def orient(self, direction: Vector3) -> Vector3:
        """Return where the orientation takes a direction of the body.

        The order is the page's: first the roll about x, then the pitch about y, then the yaw
        about z, R = Rz(yaw) Ry(pitch) Rx(roll).
        """
        rolled = turned(direction, COORDINATE_AXES['x'], self.roll)
        pitched = turned(rolled, COORDINATE_AXES['y'], self.pitch)
        return turned(pitched, COORDINATE_AXES['z'], self.yaw)


class PivotLines(NamedTuple):
    """The lines of the gimbal's three pairs of pivots, each as a unit vector.

    A small increase of an angle turns the body about that angle's line, by the right-hand
    rule.
    """

    roll: Vector3
    pitch: Vector3
    yaw: Vector3


def pivot_lines(angles: Angles) -> PivotLines:
    """Return the three pivot lines of a body at an orientation.

    The outer ring turns about the vertical line, the yaw's. The outer ring holds the middle
    ring's pivots on a level line, the pitch's, which the yaw has turned. The middle ring holds
    the body's pivots on the body's long axis, the roll's, which the pitch and the yaw have
    turned.
    """
    return PivotLines(roll=angles.orient(COORDINATE_AXES['x']),
                      pitch=turned(COORDINATE_AXES['y'], COORDINATE_AXES['z'], angles.yaw),
                      yaw=COORDINATE_AXES['z'])


def lost_direction(lines: PivotLines) -> Optional[Vector3]:
    """Return the direction about which no small change of the angles turns the body, or None.

    Three pivot lines that don't lie in one plane give every small turn, so nothing is lost.
    When the roll's line lies in the plane of the other two, the lost direction stands at a
    right angle to that plane.
    """
    across = cross(lines.pitch, lines.yaw)
    if abs(dot(lines.roll, across)) > LOCK_TOLERANCE:
        return None
    return across


class Ring(NamedTuple):
    """A circle in space, in the plane of two unit vectors at a right angle to each other."""

    center: Vector3
    first: Vector3  # the direction from the center to the point at 0 degrees
    second: Vector3  # the direction to the point at 90 degrees
    radius: float

    def position(self, degrees: float) -> Vector3:
        """Return the ring's point at an angle in degrees."""
        angle = math.radians(degrees)
        along_first = offset_point(self.center, self.first, self.radius * math.cos(angle))
        return offset_point(along_first, self.second, self.radius * math.sin(angle))


def nearest_angle(view: View, ring: Ring) -> float:
    """Return the angle in degrees of the ring's point that lies closest to the viewer."""
    return math.degrees(math.atan2(view.toward_viewer(ring.second),
                                   view.toward_viewer(ring.first)))


def ring_half(view: View, ring: Ring, near: bool) -> List[Point]:
    """Return the drawn points of a ring's half toward the viewer, or of its half behind."""
    middle = nearest_angle(view, ring) + (0 if near else 180)
    return [view.project(ring.position(middle - 90 + step))
            for step in range(0, 181, RING_STEP)]


def gimbal_rings(lines: PivotLines) -> Dict[str, Ring]:
    """Return the two gimbal rings by their CSS class.

    The outer ring holds the yaw's pivots and the pitch's. The middle ring holds the pitch's
    pivots and the roll's.
    """
    return {'outer-ring': Ring(ORIGIN, lines.pitch, lines.yaw, OUTER_RING_RADIUS),
            'middle-ring': Ring(ORIGIN, lines.pitch, lines.roll, MIDDLE_RING_RADIUS)}


def add_ring_halves(figure: Figure, view: View, rings: Dict[str, Ring], near: bool) -> None:
    """Add the halves of the gimbal rings toward the viewer, or the faint halves behind."""
    for css_class, ring in rings.items():
        figure.path(path_through(ring_half(view, ring, near)),
                    css_class if near else f'{css_class} far-side')


def line_between(view: View, direction: Vector3, start: float, end: float) -> str:
    """Return the path of the line through the middle along a direction, between two reaches."""
    return path_through([view.project(offset_point(ORIGIN, direction, start)),
                         view.project(offset_point(ORIGIN, direction, end))])


def add_pivot_lines(figure: Figure, view: View, lines: PivotLines) -> None:
    """Add the pitch's dashed line, the yaw's dotted line and the roll's solid line.

    Where the roll's line lies on the yaw's, each is drawn on one side of the middle: the yaw's
    upward and the roll's toward the nose, so that neither covers the other. The long-dashed
    line of the lost direction is added there too.
    """
    reach = PIVOT_LINE_REACH
    figure.path(line_between(view, lines.pitch, -reach, reach), 'pitch-line')
    lost = lost_direction(lines)
    if lost is None:
        figure.path(line_between(view, lines.yaw, -reach, reach), 'yaw-line')
        figure.path(line_between(view, lines.roll, -ROLL_LINE_TAIL_REACH, reach), 'roll-line')
        return
    figure.path(line_between(view, lost, -LOST_LINE_REACH, LOST_LINE_REACH), 'lost-line')
    figure.path(line_between(view, lines.yaw, 0, reach), 'yaw-line')
    figure.path(line_between(view, lines.roll, 0, reach), 'roll-line')


def body_shapes(view: View, angles: Angles) -> List[Tuple[str, List[Point]]]:
    """Return the body's plate and fin as a CSS class and drawn corners, the one in front last.

    The fin stands on the plate's upper side. It is in front of the plate where that side faces
    the viewer, and behind the plate where the viewer sees the body from below.
    """
    shapes = [(css_class, [view.project(offset_point(ORIGIN, angles.orient(corner), BODY_LENGTH))
                           for corner in corners])
              for css_class, corners in (('body-plate', BODY_PLATE), ('body-fin', BODY_FIN))]
    upper_side_faces_viewer = view.toward_viewer(angles.orient(COORDINATE_AXES['z'])) > 0
    return shapes if upper_side_faces_viewer else shapes[::-1]


def add_body(figure: Figure, view: View, angles: Angles) -> None:
    """Add the body at an orientation, with a dot on its nose."""
    for css_class, corners in body_shapes(view, angles):
        figure.path(f'{path_through(corners)} z', css_class)
    nose = view.project(offset_point(ORIGIN, angles.orient(BODY_NOSE), BODY_LENGTH))
    figure.circle(nose.x, nose.y, NOSE_DOT_RADIUS, 'pivot')


def add_pivots(figure: Figure, view: View, lines: PivotLines) -> None:
    """Add the three pairs of pivots.

    A dot stands where the outer ring hangs on the yaw's line and where the body's axle meets
    the middle ring on the roll's line. A short pin on the pitch's line joins the two rings.
    """
    for side in (-1, 1):
        figure.path(line_between(view, lines.pitch, side * MIDDLE_RING_RADIUS,
                                 side * OUTER_RING_RADIUS), 'pivot-pin')
        for direction, radius in ((lines.yaw, OUTER_RING_RADIUS),
                                  (lines.roll, MIDDLE_RING_RADIUS)):
            pivot = view.project(offset_point(ORIGIN, direction, side * radius))
            figure.circle(pivot.x, pivot.y, PIVOT_DOT_RADIUS, 'pivot')


def turn_arrow_ring(axis: Vector3, distance: float = TURN_ARROW_DISTANCE,
                    radius: float = TURN_ARROW_RADIUS) -> Ring:
    """Return the small circle about an axis on which the curved arrow of its angle lies.

    The circle lies distance along the axis. A growing angle of the ring runs in the direction
    of a positive turn about the axis.
    """
    return Ring(offset_point(ORIGIN, axis, distance), direction_across(axis, 0),
                direction_across(axis, 90), radius)


def turn_arrow_head(view: View, ring: Ring, head: HeadSize = TURN_HEAD,
                    from_nearest: float = TURN_HEAD_ANGLE) -> List[Point]:
    """Return the three corners of a curved arrow's head on the drawing, its tip first.

    The head sits on the ring's half toward the viewer, from_nearest degrees on from the point
    nearest the viewer, and points along that half, the way a growing angle of the ring runs.
    """
    angle = nearest_angle(view, ring) + from_nearest
    middle, center = view.project(ring.position(angle)), view.project(ring.center)
    # The ring's point a quarter turn on lies from the center where the ring runs at the head
    ahead = view.project(ring.position(angle + 90))
    length = math.hypot(ahead.x - center.x, ahead.y - center.y)
    along = Point((ahead.x - center.x) / length, (ahead.y - center.y) / length)
    half_length, half_width = head.length / 2, head.width / 2
    back = Point(middle.x - half_length * along.x, middle.y - half_length * along.y)
    return [Point(middle.x + half_length * along.x, middle.y + half_length * along.y),
            Point(back.x - half_width * along.y, back.y + half_width * along.x),
            Point(back.x + half_width * along.y, back.y - half_width * along.x)]


class NameOffset(NamedTuple):
    """Where a name stands from the point that it names, in px, and how it is aligned."""

    x: float
    y: float
    anchor: str  # start, middle or end


YAW_NAME_OFFSET = NameOffset(21, 4, 'start')
PITCH_NAME_OFFSET = NameOffset(11, 28, 'end')


def add_turn_arrow(figure: Figure, view: View, axis: Vector3, angle_name: str, label: str,
                   offset: NameOffset) -> None:
    """Add the curved arrow of a positive angle about its pivot line, and the angle's name."""
    ring = turn_arrow_ring(axis)
    figure.path(path_through(ring_half(view, ring, near=False)), f'{angle_name}-turn far-side')
    figure.path(path_through(ring_half(view, ring, near=True)), f'{angle_name}-turn')
    figure.path(f'{path_through(turn_arrow_head(view, ring))} z', f'{angle_name}-head')
    center = view.project(ring.center)
    figure.text(center.x + offset.x, center.y + offset.y, label,
                f'{angle_name}-name strong halo', offset.anchor)


class GimbalPanel(NamedTuple):
    """One panel of the gimbal figure: the body's orientation and where its texts stand."""

    angles: Angles
    center: Point  # of the rings, from the panel's upper left corner
    roll_name: NameOffset  # from the middle of the roll's curved arrow
    nose_name: NameOffset  # from the nose's dot
    notes: Tuple[str, str]  # the two lines under the drawing


# The two panels: the body level, and at a pitch of +90°, where the long-dashed line and its
# name need room on the right
GIMBAL_PANELS = (
    GimbalPanel(Angles(0, 0, 0), Point(150, 122), NameOffset(17, 15, 'start'),
                NameOffset(5, 15, 'start'),
                ('three pivot lines:', 'each angle turns the body another way')),
    GimbalPanel(Angles(0, 90, 0), Point(128, 122), NameOffset(21, 5, 'start'),
                NameOffset(8, 4, 'start'),
                ('two pivot lines on the vertical:',
                 'roll and yaw turn the body about the same line')),
)
LOST_NAME_LINES = ((Span('lost:', 'strong'), Span(' no angle')), (Span('turns the body'),),
                   (Span('about this line'),))
LOST_NAME_OFFSET = Point(7, 3)
LOST_NAME_LINE_HEIGHT = 14


def signed_degrees(degrees: float) -> str:
    """Return an angle in whole degrees with its sign, such as +90° or −90°, and 0° without."""
    if degrees == 0:
        return '0°'
    return f'{"+" if degrees > 0 else "−"}{abs(degrees):g}°'


def gimbal_panel_title(panel: GimbalPanel) -> str:
    """Return the title over a panel, which gives the panel's pitch."""
    return f'pitch θ = {signed_degrees(panel.angles.pitch)}'


def add_lost_name(figure: Figure, view: View, lost: Vector3) -> None:
    """Add the name of the lost direction beside the upper end of its long-dashed line."""
    end = view.project(offset_point(ORIGIN, lost, LOST_LINE_REACH))
    for line, spans in enumerate(LOST_NAME_LINES):
        figure.rich_text(end.x + LOST_NAME_OFFSET.x,
                         end.y + LOST_NAME_OFFSET.y + line * LOST_NAME_LINE_HEIGHT, spans,
                         'start', 'halo')


def add_gimbal_names(figure: Figure, view: View, panel: GimbalPanel) -> None:
    """Add the three curved arrows with the angles' names, and the name of the nose."""
    lines = pivot_lines(panel.angles)
    add_turn_arrow(figure, view, lines.yaw, 'yaw', 'yaw ψ', YAW_NAME_OFFSET)
    add_turn_arrow(figure, view, lines.pitch, 'pitch', 'pitch θ', PITCH_NAME_OFFSET)
    add_turn_arrow(figure, view, lines.roll, 'roll', 'roll φ', panel.roll_name)
    nose = view.project(offset_point(ORIGIN, panel.angles.orient(BODY_NOSE), BODY_LENGTH))
    figure.text(nose.x + panel.nose_name.x, nose.y + panel.nose_name.y, 'nose', 'note halo',
                panel.nose_name.anchor)


def gimbal_view(panel: GimbalPanel, corner: Point) -> View:
    """Return the view of a panel with its upper left corner at corner.

    The viewpoint is that of the page's other drawings of rotations, from behind and above.
    """
    return view_from_behind(GIMBAL_SCALE,
                            Point(corner.x + panel.center.x, corner.y + panel.center.y),
                            ROTATION_VIEW_AZIMUTH, ROTATION_VIEW_ELEVATION)


def add_gimbal_panel(figure: Figure, panel: GimbalPanel, corner: Point) -> None:
    """Add a panel with its upper left corner at corner: the body in its two rings.

    The order is from the back to the front: the rings' halves behind, the pivot lines, the
    body, the rings' halves in front, the pivots and the names.
    """
    view = gimbal_view(panel, corner)
    lines = pivot_lines(panel.angles)
    rings = gimbal_rings(lines)
    middle = corner.x + GIMBAL_PANEL_WIDTH / 2
    figure.text(middle, corner.y + 16, gimbal_panel_title(panel), 'strong', 'middle')
    add_ring_halves(figure, view, rings, near=False)
    add_pivot_lines(figure, view, lines)
    add_body(figure, view, panel.angles)
    add_ring_halves(figure, view, rings, near=True)
    add_pivots(figure, view, lines)
    add_gimbal_names(figure, view, panel)
    lost = lost_direction(lines)
    if lost is not None:
        add_lost_name(figure, view, lost)
    figure.text(middle, corner.y + GIMBAL_PANEL_HEIGHT - 21, panel.notes[0], '', 'middle')
    figure.text(middle, corner.y + GIMBAL_PANEL_HEIGHT - 6, panel.notes[1], 'note', 'middle')


class GimbalLayout(NamedTuple):
    """One of the two layouts of the gimbal figure."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    side_by_side: bool  # whether the two panels stand side by side, or one below the other
    legend_left: Sequence[float]  # the x of the legend's entries, one row per entry if equal

    def panel_corner(self, index: int) -> Point:
        """Return the upper left corner of the panel at an index from 0."""
        if self.side_by_side:
            return Point(index * GIMBAL_PANEL_WIDTH, 0)
        return Point(0, index * GIMBAL_PANEL_HEIGHT)

    def width(self) -> int:
        """Return the drawing's width."""
        return (len(GIMBAL_PANELS) if self.side_by_side else 1) * GIMBAL_PANEL_WIDTH

    def panels_bottom(self) -> int:
        """Return the y under the lowest panel."""
        return (1 if self.side_by_side else len(GIMBAL_PANELS)) * GIMBAL_PANEL_HEIGHT


GIMBAL_LAYOUTS = (
    GimbalLayout('quaternions-gimbal-lock', NARROW_LAYOUT, side_by_side=False,
                 legend_left=(42, 42)),
    GimbalLayout('quaternions-gimbal-lock-wide', WIDE_LAYOUT, side_by_side=True,
                 legend_left=(68, 322)),
)
GIMBAL_LEGEND = (('outer-ring', 'outer ring: turns with the yaw'),
                 ('middle-ring', 'middle ring: tips with the pitch'))


def add_gimbal_legend(figure: Figure, layout: GimbalLayout, top: float) -> float:
    """Add the names of the two rings under the panels, and return the y of the last row."""
    y = top
    for index, (left, (css_class, label)) in enumerate(zip(layout.legend_left, GIMBAL_LEGEND)):
        if index and left == layout.legend_left[index - 1]:
            y += GIMBAL_LEGEND_ROW_HEIGHT
        figure.path(f'M{left:.1f},{y - 4:.1f} h{GIMBAL_LEGEND_SWATCH}', css_class)
        figure.text(left + GIMBAL_LEGEND_SWATCH + 8, y, label)
    return y


def gimbal_title() -> str:
    """Return the accessible name of the gimbal figure, for both layouts."""
    level, locked = (signed_degrees(panel.angles.pitch) for panel in GIMBAL_PANELS)
    return (f'A body with a nose in two gimbal rings, at a pitch of {level} and of {locked}. At '
            f"{level} the roll's, the pitch's and the yaw's pivot lines stand at right angles. "
            f"At {locked} the nose points down, the roll's line lies on the yaw's vertical "
            'line, and a long-dashed level line marks the direction about which no angle '
            'turns the body')


def gimbal_lock_figure(layout: GimbalLayout) -> Figure:
    """Return a layout of the drawing of the gimbal lock: the two panels and the legend."""
    figure = Figure(layout.name, gimbal_title(), 0, layout.width(), layout.css_class)
    for index, panel in enumerate(GIMBAL_PANELS):
        add_gimbal_panel(figure, panel, layout.panel_corner(index))
    if layout.side_by_side:
        figure.path(f'M{GIMBAL_PANEL_WIDTH},30 V{GIMBAL_PANEL_HEIGHT - 44}', 'zero-line')
    last_row = add_gimbal_legend(figure, layout, layout.panels_bottom() + 22)
    figure.height = int(last_row) + 8
    return figure


def gimbal_lock_caption() -> str:
    """Return the caption of the gimbal figure."""
    level, locked = (signed_degrees(panel.angles.pitch) for panel in GIMBAL_PANELS)
    return ('A body with a nose in two gimbal rings, seen from behind and above. The body spins '
            'in the middle ring about its long axis (roll). The middle ring tips in the outer '
            'ring (pitch). The outer ring turns about the vertical line (yaw). At a pitch of '
            f'{level}, the three pivot lines differ. At a pitch of {locked}, the two rings lie '
            "in one plane, and the roll's pivots stand on the yaw's line. No small change of "
            'the three angles turns the body about the long-dashed line.')


def write_gimbal_lock() -> None:
    """Write the figure of the gimbal lock, in "Roll, pitch and yaw" on the Quaternions page."""
    write_layout_parts('includes/quaternions-gimbal-lock.html',
                       [gimbal_lock_figure(layout).svg() for layout in GIMBAL_LAYOUTS],
                       gimbal_lock_caption(), FIGURE_RULES + GIMBAL_RULES, FIGURE_CLASSES,
                       INCLUDE_COMMENT)


# The figure of the three turns about the fixed axes, in "Roll, pitch and yaw" on the Quaternions
# page, and the figure of the nose's shadow. The rules are those of these
# two figures alone. Each axis has its color and its name, the axis of a panel's turn is thicker
# and has a ring with an arrowhead, and the body's left half is a darker gray than its right half
FIXED_AXES_RULES = (
    ('.lv-math .lv-fig', f'--lv-x:{LIGHT_AXIS_COLORS["x"]};--lv-y:{LIGHT_AXIS_COLORS["y"]};'
                         f'--lv-z:{LIGHT_AXIS_COLORS["z"]};--lv-left-top:#8a8a8a;'
                         '--lv-right-top:#e2e2e2;--lv-left-side:#737373;'
                         '--lv-right-side:#c2c2c2;--lv-rear:#a9a9a9;--lv-under:#666'),
    ('[data-md-color-scheme=slate] .lv-math .lv-fig',
     f'--lv-x:{DARK_AXIS_COLORS["x"]};--lv-y:{DARK_AXIS_COLORS["y"]};'
     f'--lv-z:{DARK_AXIS_COLORS["z"]};--lv-left-top:#5b6168;--lv-right-top:#b4bbc3;'
     '--lv-left-side:#4a4f55;--lv-right-side:#8f969e;--lv-rear:#6f767d;--lv-under:#3f4449'),
    ('.lv-math .lv-fig .panel-frame', 'fill:none;stroke:var(--md-default-fg-color--lightest);'
                                      'stroke-width:1'),
    ('.lv-math .lv-fig .x-line', 'fill:none;stroke:var(--lv-x);stroke-width:1.8'),
    ('.lv-math .lv-fig .y-line', 'fill:none;stroke:var(--lv-y);stroke-width:1.8'),
    ('.lv-math .lv-fig .z-line', 'fill:none;stroke:var(--lv-z);stroke-width:1.8'),
    ('.lv-math .lv-fig .active-line', 'stroke-width:3.4'),
    ('.lv-math .lv-fig .x-turn', 'fill:none;stroke:var(--lv-x);stroke-width:2.1'),
    ('.lv-math .lv-fig .y-turn', 'fill:none;stroke:var(--lv-y);stroke-width:2.1'),
    ('.lv-math .lv-fig .z-turn', 'fill:none;stroke:var(--lv-z);stroke-width:2.1'),
    ('.lv-math .lv-fig .far-side', 'stroke-width:1.3;stroke-opacity:.5'),
    ('.lv-math .lv-fig .x-head,.lv-math .lv-fig .x-name', 'fill:var(--lv-x);stroke:none'),
    ('.lv-math .lv-fig .y-head,.lv-math .lv-fig .y-name', 'fill:var(--lv-y);stroke:none'),
    ('.lv-math .lv-fig .z-head,.lv-math .lv-fig .z-name', 'fill:var(--lv-z);stroke:none'),
    ('.lv-math .lv-fig .child-axis', 'fill:none;stroke:var(--lv-y);stroke-width:1.8;'
                                     'stroke-dasharray:6 4'),
    ('.lv-math .lv-fig .before-turn', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.1;'
                                      'stroke-dasharray:4 3'),
    ('.lv-math .lv-fig .left-top', f'fill:var(--lv-left-top);stroke:{FG};stroke-width:1;'
                                   'stroke-linejoin:round'),
    ('.lv-math .lv-fig .right-top', f'fill:var(--lv-right-top);stroke:{FG};stroke-width:1;'
                                    'stroke-linejoin:round'),
    ('.lv-math .lv-fig .left-side', f'fill:var(--lv-left-side);stroke:{FG};stroke-width:1;'
                                    'stroke-linejoin:round'),
    ('.lv-math .lv-fig .right-side', f'fill:var(--lv-right-side);stroke:{FG};'
                                     'stroke-width:1;stroke-linejoin:round'),
    ('.lv-math .lv-fig .rear', f'fill:var(--lv-rear);stroke:{FG};stroke-width:1;'
                               'stroke-linejoin:round'),
    ('.lv-math .lv-fig .under', f'fill:var(--lv-under);stroke:{FG};stroke-width:1;'
                                'stroke-linejoin:round'),
    ('.lv-math .lv-fig .seen-from-above', 'opacity:.5'),
    ('.lv-math .lv-fig .nose-dot', f'fill:{FG};stroke:{BG};stroke-width:1'),
    ('.lv-math .lv-fig .leader', f'fill:none;stroke:{FG};stroke-width:1'),
    ('.lv-math .lv-fig .shadow-line', f'fill:none;stroke:{FG};stroke-width:2.8'),
    ('.lv-math .lv-fig .shadow-head', f'fill:{FG};stroke:none'),
)
# The example's orientation: a roll of 40°, then a pitch of 30° and a yaw of 50° about the
# fixed axes
TURNS_EXAMPLE = Angles(40, 30, 50)
# The body in its own axes: a box with a pointed nose, x from the tail to the nose, y to the left
# and z up, in units of TURNS_BODY_SIZE. Each face has its shade: the left half is darker
BOX_BACK = -0.62
BOX_FRONT = 0.42
BOX_HALF_WIDTH = 0.36
BOX_HALF_HEIGHT = 0.13
BOX_NOSE = Vector3(1.0, 0.0, 0.0)
TURNS_BODY_SIZE = 0.9
TURNS_AXIS_REACH = 1.45  # how far the fixed axes reach, in the unit of the body's lengths
TURN_RING_DISTANCE = 0.84 * TURNS_AXIS_REACH  # where the ring of a panel's turn lies on its axis
TURN_RING_RADIUS = 0.21
# The head on the ring of a panel's turn. It is larger than the gimbal figure's, so that it
# shows at the page's width beside the axis's own arrowhead
TURN_RING_HEAD = HeadSize(length=13.0, width=10.5)
# Where the head sits on the ring of each axis's turn, in degrees on from the ring's point
# nearest the viewer. The pitch's head sits before that point, clear of the fixed y axis's own
# arrowhead, which lies just beyond the ring in the same color
TURN_RING_HEAD_ANGLES = {'x': TURN_HEAD_ANGLE, 'y': -70.0, 'z': TURN_HEAD_ANGLE}
CHILD_AXIS_REACH = 0.95 * TURNS_AXIS_REACH  # of the dashed ray in the pitch's panel
CHILD_AXIS_NAME_LINES = ('child y before', 'the pitch')
AXIS_NAME_DISTANCE_3D = 13  # px beyond an axis's arrowhead
# The view from the front right and from above, which keeps the nose and the top of the body in
# sight through all three turns
TURNS_VIEW_AZIMUTH = 140
TURNS_VIEW_ELEVATION = 38


def box_corner(x: float, side: int, level: int) -> Vector3:
    """Return a corner of the body's box: side is +1, 0 or −1 along y, level +1 or −1 along z."""
    return Vector3(x, side * BOX_HALF_WIDTH, level * BOX_HALF_HEIGHT)


class BodyFace(NamedTuple):
    """A face of the body in its own axes: its corners and its shade as a CSS class."""

    corners: Tuple[Vector3, ...]
    css_class: str


BOX_FACES = (
    BodyFace((box_corner(BOX_BACK, 0, 1), box_corner(BOX_FRONT, 0, 1),
              box_corner(BOX_FRONT, 1, 1), box_corner(BOX_BACK, 1, 1)), 'left-top'),
    BodyFace((box_corner(BOX_BACK, -1, 1), box_corner(BOX_FRONT, -1, 1),
              box_corner(BOX_FRONT, 0, 1), box_corner(BOX_BACK, 0, 1)), 'right-top'),
    BodyFace((box_corner(BOX_FRONT, 0, 1), box_corner(BOX_FRONT, 1, 1), BOX_NOSE), 'left-top'),
    BodyFace((box_corner(BOX_FRONT, -1, 1), box_corner(BOX_FRONT, 0, 1), BOX_NOSE),
             'right-top'),
    BodyFace((box_corner(BOX_BACK, 1, -1), box_corner(BOX_BACK, 1, 1),
              box_corner(BOX_FRONT, 1, 1), box_corner(BOX_FRONT, 1, -1)), 'left-side'),
    BodyFace((box_corner(BOX_FRONT, 1, -1), box_corner(BOX_FRONT, 1, 1), BOX_NOSE),
             'left-side'),
    BodyFace((box_corner(BOX_BACK, -1, -1), box_corner(BOX_BACK, -1, 1),
              box_corner(BOX_FRONT, -1, 1), box_corner(BOX_FRONT, -1, -1)), 'right-side'),
    BodyFace((box_corner(BOX_FRONT, -1, -1), box_corner(BOX_FRONT, -1, 1), BOX_NOSE),
             'right-side'),
    BodyFace((box_corner(BOX_BACK, -1, -1), box_corner(BOX_BACK, 1, -1),
              box_corner(BOX_BACK, 1, 1), box_corner(BOX_BACK, -1, 1)), 'rear'),
    BodyFace((box_corner(BOX_BACK, -1, -1), box_corner(BOX_BACK, 1, -1),
              box_corner(BOX_FRONT, 1, -1), box_corner(BOX_FRONT, -1, -1)), 'under'),
    BodyFace((box_corner(BOX_FRONT, -1, -1), box_corner(BOX_FRONT, 1, -1), BOX_NOSE), 'under'),
)


def box_corners() -> List[Vector3]:
    """Return the body's distinct corners, the nose's tip included."""
    return sorted({corner for face in BOX_FACES for corner in face.corners})


def box_center() -> Vector3:
    """Return the middle of the body's corners, which lies inside the body."""
    corners = box_corners()
    return Vector3(*(sum(corner[index] for corner in corners) / len(corners)
                     for index in range(3)))


def outward_normal(face: BodyFace) -> Vector3:
    """Return a vector at a right angle to a face that points out of the body."""
    first, second, third = face.corners[:3]
    normal = cross(offset_point(second, first, -1), offset_point(third, first, -1))
    middle = Vector3(*(sum(corner[index] for corner in face.corners) / len(face.corners)
                       for index in range(3)))
    outward = dot(normal, offset_point(middle, box_center(), -1)) > 0
    return normal if outward else Vector3(-normal.x, -normal.y, -normal.z)


def body_point(view: View, angles: Angles, corner: Vector3) -> Point:
    """Return where a point of the body lies on the drawing, at an orientation."""
    return view.project(offset_point(ORIGIN, angles.orient(corner), TURNS_BODY_SIZE))


def add_box_body(figure: Figure, view: View, angles: Angles) -> None:
    """Add the faces of the body that face the viewer, and a dot on the nose's tip.

    The body is convex, so the faces that face the viewer don't cover each other.
    """
    for face in BOX_FACES:
        if view.toward_viewer(angles.orient(outward_normal(face))) > 0:
            corners = [body_point(view, angles, corner) for corner in face.corners]
            figure.path(f'{path_through(corners)} z', face.css_class)
    nose = body_point(view, angles, BOX_NOSE)
    figure.circle(nose.x, nose.y, NOSE_DOT_RADIUS, 'nose-dot')


def add_body_before_turn(figure: Figure, view: View, angles: Angles) -> None:
    """Add the dashed outline of the body at its orientation before a panel's turn."""
    outline = convex_hull([body_point(view, angles, corner) for corner in box_corners()])
    figure.path(f'{path_through(outline)} z', 'before-turn')


class FixedAxis(Enum):
    """A fixed axis of the figure of the three turns: its value is its name, x, y or z."""

    X = 'x'
    Y = 'y'
    Z = 'z'


class TurnPanel(NamedTuple):
    """One panel of the figure of the three turns: its texts, the body and the turn's axis."""

    title: str
    note: str
    angles: Angles  # the body's orientation at the panel's end
    before: Optional[Angles]  # the orientation before the panel's turn, drawn dashed
    axis: Optional[FixedAxis]  # the fixed axis of the panel's turn, or None for the start


def turn_panels(example: Angles) -> List[TurnPanel]:
    """Return the start and the three turns of an example: the roll, the pitch and the yaw."""
    start, rolled = Angles(0, 0, 0), Angles(example.roll, 0, 0)
    pitched = Angles(example.roll, example.pitch, 0)
    return [TurnPanel('Start: the body lies along the axes', 'The body’s left is on your right.',
                      start, None, None),
            TurnPanel(f'1. Roll φ = {example.roll:g}° about x', 'the left side lifts', rolled,
                      start, FixedAxis.X),
            TurnPanel(f'2. Pitch θ = {example.pitch:g}° about the fixed y', 'the nose goes down',
                      pitched, rolled, FixedAxis.Y),
            TurnPanel(f'3. Yaw ψ = {example.yaw:g}° about the fixed z',
                      'the nose turns to the left, toward y', example, pitched, FixedAxis.Z)]


TURN_PANEL_WIDTH = DRAWING_WIDTH
TURN_PANEL_HEIGHT = 250
TURNS_SCALE = 80  # SVG units per unit of the body's and the axes' lengths
TURNS_ORIGIN = Point(124, 162)  # where the axes start, from a panel's upper left corner


class TurnsLayout(NamedTuple):
    """One of the two layouts of the figure of the three turns."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    columns: int  # of panels: one below the other, or two side by side

    def panel_corner(self, index: int) -> Point:
        """Return the upper left corner of the panel at an index from 0."""
        return Point(index % self.columns * TURN_PANEL_WIDTH,
                     index // self.columns * TURN_PANEL_HEIGHT)


TURNS_LAYOUTS = (TurnsLayout('quaternions-fixed-axes', NARROW_LAYOUT, 1),
                 TurnsLayout('quaternions-fixed-axes-wide', WIDE_LAYOUT, 2))


def add_arrow(figure: Figure, start: Point, end: Point, line_class: str, head_class: str,
              head: float) -> None:
    """Add a straight arrow between two points of the drawing, with a head of a size in px."""
    figure.path(path_through([start, point_beyond(start, end, -0.8 * head)]), line_class)
    figure.path(arrow_head(end.x, end.y, end.x - start.x, end.y - start.y, head), head_class)


def add_fixed_axis(figure: Figure, view: View, name: str, active: bool) -> None:
    """Add a fixed axis as an arrow from the origin, thicker for the axis of a panel's turn."""
    end = view.project(offset_point(ORIGIN, COORDINATE_AXES[name], TURNS_AXIS_REACH))
    size = 11 if active else ARROW_HEAD_SIZE
    line_class = f'{name}-line active-line' if active else f'{name}-line'
    add_arrow(figure, view.origin, end, line_class, f'{name}-head', size)


def add_axis_name(figure: Figure, view: View, name: str) -> None:
    """Add an axis's name a little beyond its arrowhead, along the axis on the drawing."""
    end = view.project(offset_point(ORIGIN, COORDINATE_AXES[name], TURNS_AXIS_REACH))
    beyond = point_beyond(view.origin, end, AXIS_NAME_DISTANCE_3D)
    figure.text(beyond.x, beyond.y + 4.5, name, f'{name}-name strong', 'middle')


def add_axis_turn(figure: Figure, view: View, name: str) -> None:
    """Add the ring about a panel's turning axis, with its arrowhead in the positive direction."""
    ring = turn_arrow_ring(COORDINATE_AXES[name], TURN_RING_DISTANCE, TURN_RING_RADIUS)
    figure.path(path_through(ring_half(view, ring, near=False)), f'{name}-turn far-side')
    figure.path(path_through(ring_half(view, ring, near=True)), f'{name}-turn')
    head = turn_arrow_head(view, ring, TURN_RING_HEAD, TURN_RING_HEAD_ANGLES[name])
    figure.path(f'{path_through(head)} z', f'{name}-head')


def add_child_axis(figure: Figure, view: View, rolled: Angles) -> None:
    """Add the child's y axis from the end of the roll as a dashed ray, with its name.

    The name stands on two lines right of the ray's end, clear of the z axis's name.
    """
    tip = view.project(offset_point(ORIGIN, rolled.orient(COORDINATE_AXES['y']),
                                    CHILD_AXIS_REACH))
    figure.path(path_through([view.origin, tip]), 'child-axis')
    for index, line in enumerate(CHILD_AXIS_NAME_LINES):
        figure.text(tip.x + 5, tip.y - 2 + index * 14, line, 'y-name')


def add_start_names(figure: Figure, view: View) -> None:
    """Add the names of the nose and of the darker left half, in the start's panel."""
    start = Angles(0, 0, 0)
    nose = body_point(view, start, BOX_NOSE)
    figure.text(nose.x - 26, nose.y + 18, 'nose', '', 'middle')
    on_left_half = body_point(view, start, Vector3(-0.1, BOX_HALF_WIDTH / 2, BOX_HALF_HEIGHT))
    label = Point(view.origin.x + 0.46 * view.scale, view.origin.y - 0.96 * view.scale)
    figure.path(path_through([on_left_half, Point(label.x + 4, label.y + 5)]), 'leader')
    figure.text(label.x, label.y, 'left half, darker')


def turns_view(corner: Point) -> View:
    """Return the view of a panel of the three turns with its upper left corner at corner."""
    return view_from_behind(TURNS_SCALE, Point(corner.x + TURNS_ORIGIN.x,
                                               corner.y + TURNS_ORIGIN.y),
                            TURNS_VIEW_AZIMUTH, TURNS_VIEW_ELEVATION)


def add_turn_panel(figure: Figure, panel: TurnPanel, corner: Point) -> None:
    """Add one panel: its texts, the fixed axes, the body before and after the turn, the ring.

    The order is from the back to the front: the axes, the farthest first, the dashed outline,
    the body, then the dashed ray, the names and the ring.
    """
    view = turns_view(corner)
    figure.rect(corner.x + 4, corner.y + 4, TURN_PANEL_WIDTH - 8, TURN_PANEL_HEIGHT - 8,
                'panel-frame', corner_radius=5)
    figure.text(corner.x + 14, corner.y + 24, panel.title, 'strong')
    figure.text(corner.x + 14, corner.y + 40, panel.note, 'note')
    turning = panel.axis.value if panel.axis is not None else ''
    for name in sorted(COORDINATE_AXES,
                       key=lambda axis: view.toward_viewer(COORDINATE_AXES[axis])):
        add_fixed_axis(figure, view, name, name == turning)
    if panel.before is not None:
        add_body_before_turn(figure, view, panel.before)
    add_box_body(figure, view, panel.angles)
    if panel.axis is FixedAxis.Y and panel.before is not None:
        add_child_axis(figure, view, panel.before)
    for name in COORDINATE_AXES:
        add_axis_name(figure, view, name)
    if panel.axis is not None:
        add_axis_turn(figure, view, panel.axis.value)
    else:
        add_start_names(figure, view)


def fixed_axes_title(example: Angles) -> str:
    """Return the accessible name of the figure of the three turns, for both layouts."""
    return ('A body with a nose and the fixed axes x, y and z, seen from the front right and '
            'from above, in four panels: at the start along the axes, after a roll of '
            f'{example.roll:g}° about x, after a pitch of {example.pitch:g}° about the fixed y, '
            f'and after a yaw of {example.yaw:g}° about the fixed z. In the pitch’s panel, a '
            'dashed ray is the child’s y axis from the end of the roll')


def fixed_axes_caption(example: Angles) -> str:
    """Return the caption of the figure of the three turns."""
    return ('Roll, pitch and yaw about the fixed axes of the parent frame, seen from the front '
            'right and from above. The body carries the child frame. Each ring shows the '
            'positive direction of its turn, and the dashed outline is the body before the '
            'turn. The dashed green ray in the panel “2. Pitch” is the child’s y axis before '
            f'the pitch. The angles {example.roll:g}°, {example.pitch:g}° and {example.yaw:g}° '
            'are example values.')


def fixed_axes_figure(layout: TurnsLayout) -> Figure:
    """Return a layout of the figure of the three turns about the fixed axes."""
    panels = turn_panels(TURNS_EXAMPLE)
    rows = math.ceil(len(panels) / layout.columns)
    figure = Figure(layout.name, fixed_axes_title(TURNS_EXAMPLE), rows * TURN_PANEL_HEIGHT,
                    layout.columns * TURN_PANEL_WIDTH, layout.css_class)
    for index, panel in enumerate(panels):
        add_turn_panel(figure, panel, layout.panel_corner(index))
    return figure


def write_fixed_axes() -> None:
    """Write the figure of the three turns, in "Roll, pitch and yaw" on the Quaternions page."""
    write_layout_parts('includes/quaternions-fixed-axes.html',
                       [fixed_axes_figure(layout).svg() for layout in TURNS_LAYOUTS],
                       fixed_axes_caption(TURNS_EXAMPLE), FIGURE_RULES + FIXED_AXES_RULES,
                       FIGURE_CLASSES, INCLUDE_COMMENT)


# The figure of the nose's shadow, in "Roll, pitch and yaw" on the Quaternions page: the body of
# the panel "3. Yaw" above a level floor, in light from straight above, in two panels. The first
# has the viewpoint of the figure of the three turns. Its azimuth of 140° stands at a right angle
# to the example's yaw of 50°, so the nose's shadow runs along the drawing and has its true
# length there. The second shows the floor from straight above: the fixed x axis points up on
# the drawing and y to the left
SHADOW_SCALE = 88  # SVG units per unit of length: the nose's length is 1
FLOOR_DEPTH = 1.3  # the floor lies this far below the body's middle
FLOOR_AXIS_REACH = 0.84  # how far the fixed x and y directions are drawn on the floor
FLOOR_AXIS_NAME_DISTANCE = 10  # px beyond the arrowhead of a direction on the floor
OBLIQUE_ORIGIN = Point(106, 124)  # the body's middle in the first panel, from its corner
OBLIQUE_HEIGHT = 300
OVERHEAD_ORIGIN = Point(184, 164)  # the point under the body's middle in the second panel
OVERHEAD_HEIGHT = 250
SHADOW_PANEL_WIDTH = DRAWING_WIDTH
PITCH_ARC_RADIUS = 0.52
RIGHT_ANGLE_SIZE = 7  # px, of the mark where the level line meets a light ray
YAW_ARC_RADIUS = 0.36
YAW_NAME_RADIUS = 0.62  # of the yaw's name in the first panel, halfway along the yaw's angle
LIGHT_STEPS = 3  # arrows of the light between the two rays through the nose's ends
LIGHT_ARROW_LENGTH = 20  # px
LIGHT_HEAD_SIZE = 6  # px
SHADOW_HEAD_SIZE = 11  # px, of the nose's and the shadow's arrowheads
MEASURE_GAP = 13  # px between a part's dashed line on its axis and its measuring line
MEASURE_TICK = 4  # px, half the length of a measuring line's end strokes
# The floor and the shadow are a little darker than the page, the body's shadow darker still.
# A patch in the page's color hides the floor under the faded body
SHADOW_RULES = (
    ('.lv-math .lv-fig', '--lv-floor:rgba(0,0,0,.055);--lv-floor-edge:rgba(0,0,0,.22);'
                         '--lv-shade:rgba(0,0,0,.2)'),
    ('[data-md-color-scheme=slate] .lv-math .lv-fig',
     '--lv-floor:rgba(255,255,255,.13);--lv-floor-edge:rgba(255,255,255,.3);'
     '--lv-shade:rgba(0,0,0,.5)'),
    ('.lv-math .lv-fig .floor', 'fill:var(--lv-floor);stroke:var(--lv-floor-edge);'
                                'stroke-width:1'),
    ('.lv-math .lv-fig .body-shadow', 'fill:var(--lv-shade);stroke:none'),
    ('.lv-math .lv-fig .body-mask', f'fill:{BG};stroke:none'),
    ('.lv-math .lv-fig .nose-line', f'fill:none;stroke:{FG};stroke-width:2.8'),
    ('.lv-math .lv-fig .nose-head', f'fill:{FG};stroke:none'),
    ('.lv-math .lv-fig .light-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.1'),
    ('.lv-math .lv-fig .light-head', f'fill:{FG_LIGHT};stroke:none'),
    ('.lv-math .lv-fig .light-ray', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.1;'
                                    'stroke-dasharray:3 3'),
    ('.lv-math .lv-fig .right-angle', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
)


class FloorPiece(NamedTuple):
    """The drawn piece of the level floor: its ends along the fixed x and y axes."""

    low_x: float
    high_x: float
    low_y: float
    high_y: float

    def corners(self) -> List[Vector3]:
        """Return the piece's corners on the floor, in order around it."""
        return [Vector3(self.low_x, self.low_y, -FLOOR_DEPTH),
                Vector3(self.high_x, self.low_y, -FLOOR_DEPTH),
                Vector3(self.high_x, self.high_y, -FLOOR_DEPTH),
                Vector3(self.low_x, self.high_y, -FLOOR_DEPTH)]


# The piece of the floor holds the whole body's shadow with room to spare in both panels
FLOOR = FloorPiece(low_x=-0.7, high_x=1.05, low_y=-0.8, high_y=1.05)


class ShadowLayout(NamedTuple):
    """One of the two layouts of the figure of the nose's shadow."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    columns: int  # of panels: one below the other, or two side by side


SHADOW_LAYOUTS = (ShadowLayout('quaternions-nose-heading', NARROW_LAYOUT, 1),
                  ShadowLayout('quaternions-nose-heading-wide', WIDE_LAYOUT, 2))


class NoseEnds(NamedTuple):
    """The unit nose of a body and the points that its light rays pass, in the parent frame."""

    tip: Vector3  # the nose's tip. Its start is the origin
    above_tip: Vector3  # level with the nose's start, straight above or below the tip
    under_start: Vector3  # on the floor, straight below the nose's start
    under_tip: Vector3  # on the floor, straight below the nose's tip


class ShadowParts(NamedTuple):
    """The horizontal shadow of a body's unit nose: its parts along x and y, and its length."""

    along_x: float
    along_y: float

    @property
    def length(self) -> float:
        """Return the shadow's length."""
        return math.hypot(self.along_x, self.along_y)


def nose_shadow(angles: Angles) -> ShadowParts:
    """Return the shadow on the floor of the unit nose of a body at an orientation."""
    nose = angles.orient(BOX_NOSE)
    return ShadowParts(nose.x, nose.y)


def shadow_heading(angles: Angles) -> float:
    """Return the shadow's angle from the fixed x axis in degrees, the yaw for |pitch| < 90°."""
    shadow = nose_shadow(angles)
    return math.degrees(math.atan2(shadow.along_y, shadow.along_x))


def on_floor(position: Vector3) -> Vector3:
    """Return the point of the floor straight below a position."""
    return Vector3(position.x, position.y, -FLOOR_DEPTH)


def nose_ends(angles: Angles) -> NoseEnds:
    """Return the unit nose of a body at an orientation, with the ends of its shadow."""
    tip = angles.orient(BOX_NOSE)
    return NoseEnds(tip, Vector3(tip.x, tip.y, 0.0), on_floor(ORIGIN), on_floor(tip))


def oblique_view(corner: Point) -> View:
    """Return the first panel's view, the one of the figure of the three turns."""
    return view_from_behind(SHADOW_SCALE, Point(corner.x + OBLIQUE_ORIGIN.x,
                                                corner.y + OBLIQUE_ORIGIN.y),
                            TURNS_VIEW_AZIMUTH, TURNS_VIEW_ELEVATION)


def overhead_view(corner: Point, height: float) -> View:
    """Return the second panel's view from straight above: x points up and y to the left.

    In a panel that is higher than OVERHEAD_HEIGHT, the drawing stands in the middle of the
    room under the panel's two lines of text.
    """
    return View(right=Vector3(0.0, -1.0, 0.0), up=Vector3(1.0, 0.0, 0.0), scale=SHADOW_SCALE,
                origin=Point(corner.x + OVERHEAD_ORIGIN.x,
                             corner.y + OVERHEAD_ORIGIN.y + (height - OVERHEAD_HEIGHT) / 2))


def body_view(view: View) -> View:
    """Return a view that draws the body at the size whose nose has the length 1."""
    return View(view.right, view.up, view.scale / TURNS_BODY_SIZE, view.origin)


def body_shadow_corners(angles: Angles) -> List[Vector3]:
    """Return the points of the floor straight below the corners of a body with a unit nose."""
    return [on_floor(angles.orient(corner)) for corner in box_corners()]


def body_shadow(view: View, angles: Angles) -> List[Point]:
    """Return the outline on the drawing of the whole body's shadow on the floor."""
    return convex_hull([view.project(corner) for corner in body_shadow_corners(angles)])


def add_floor_axes(figure: Figure, view: View) -> None:
    """Add the fixed x and y directions on the floor from below the body, with their names."""
    under_start = on_floor(ORIGIN)
    start = view.project(under_start)
    for name in ('x', 'y'):
        end = view.project(offset_point(under_start, COORDINATE_AXES[name], FLOOR_AXIS_REACH))
        add_arrow(figure, start, end, f'{name}-line', f'{name}-head', ARROW_HEAD_SIZE)
        beyond = point_beyond(start, end, FLOOR_AXIS_NAME_DISTANCE)
        figure.text(beyond.x, beyond.y + 4.5, name, f'{name}-name strong', 'middle')


def add_floor(figure: Figure, view: View, angles: Angles) -> None:
    """Add the floor, the body's shadow on it and the fixed x and y directions on the floor."""
    figure.path(f'{path_through([view.project(corner) for corner in FLOOR.corners()])} z',
                'floor')
    figure.path(f'{path_through(body_shadow(view, angles))} z', 'body-shadow')
    add_floor_axes(figure, view)


def add_yaw_arc(figure: Figure, view: View, heading: float) -> None:
    """Add the arc on the floor from the x direction to the shadow, with its arrowhead."""
    under_start = on_floor(ORIGIN)
    arc = [view.project(Vector3(under_start.x + YAW_ARC_RADIUS * math.cos(math.radians(angle)),
                                under_start.y + YAW_ARC_RADIUS * math.sin(math.radians(angle)),
                                under_start.z))
           for angle in (heading * step / 30 for step in range(31))]
    figure.path(path_through(arc[:-1]), 'z-turn')
    tip, before = arc[-1], arc[-3]
    figure.path(arrow_head(tip.x, tip.y, tip.x - before.x, tip.y - before.y, ANGLE_HEAD_SIZE),
                'z-head')


def add_faded_body(figure: Figure, view: View, angles: Angles) -> None:
    """Add the body in faint shades, over a patch in the page's color that hides the floor."""
    outline = convex_hull([body_point(view, angles, corner) for corner in box_corners()])
    figure.path(f'{path_through(outline)} z', 'body-mask')
    figure.elements.append('<g class="seen-from-above">')
    add_box_body(figure, view, angles)
    figure.elements.append('</g>')


def add_light(figure: Figure, view: View, ends: NoseEnds, corner: Point) -> None:
    """Add the light above the body: short arrows that point straight down, and its name.

    One arrow stands over each end of the nose, so the two dashed rays continue two arrows.
    """
    top = corner.y + 50
    for index in range(-2, LIGHT_STEPS + 3):
        x = view.project(offset_point(ORIGIN, ends.above_tip, index / LIGHT_STEPS)).x
        add_arrow(figure, Point(x, top), Point(x, top + LIGHT_ARROW_LENGTH), 'light-line',
                  'light-head', LIGHT_HEAD_SIZE)
    figure.text(corner.x + 14, corner.y + 40, 'light from straight above', 'note')


def add_pitch_triangle(figure: Figure, view: View, ends: NoseEnds, pitch: float) -> None:
    """Add the level line from the nose's start, its right angle with a light ray, the pitch.

    The level line, the light ray through the nose's tip and the nose form a right triangle.
    The mark of the right angle follows the two sides on the drawing.
    """
    start, corner, tip = view.origin, view.project(ends.above_tip), view.project(ends.tip)
    figure.path(path_through([start, corner]), 'reference')
    along_level = point_beyond(start, corner, -RIGHT_ANGLE_SIZE)
    along_ray = point_beyond(tip, corner, -RIGHT_ANGLE_SIZE)
    inner = Point(along_level.x + along_ray.x - corner.x, along_level.y + along_ray.y - corner.y)
    figure.path(path_through([along_level, inner, along_ray]), 'right-angle')
    level = normalized(ends.above_tip)
    arc = [view.project(Vector3(PITCH_ARC_RADIUS * math.cos(angle) * level.x,
                                PITCH_ARC_RADIUS * math.cos(angle) * level.y,
                                -PITCH_ARC_RADIUS * math.sin(angle)))
           for angle in (math.radians(pitch * step / 20) for step in range(21))]
    figure.path(path_through(arc), 'y-turn')


def add_oblique_names(figure: Figure, view: View, angles: Angles, ends: NoseEnds) -> None:
    """Add the first panel's names: the nose, the pitch, the shadow, the yaw and the floor."""
    tip = view.project(ends.tip)
    figure.text(tip.x + 9, tip.y + 6, 'the nose,', 'halo')
    figure.text(tip.x + 9, tip.y + 21, 'length 1', 'note halo')
    corner = view.project(ends.above_tip)
    figure.text(corner.x + 8, corner.y + 16, f'θ = {angles.pitch:g}°', 'y-name strong halo')
    shadow_tip = view.project(ends.under_tip)
    shadow = nose_shadow(angles)
    figure.text(shadow_tip.x + 9, shadow_tip.y + 1, 'its shadow,', 'halo')
    figure.text(shadow_tip.x + 9, shadow_tip.y + 16, f'cos θ ≈ {shadow.length:.2f}',
                'note halo')
    half_heading = math.radians(shadow_heading(angles) / 2)
    yaw_name = view.project(Vector3(ends.under_start.x + YAW_NAME_RADIUS * math.cos(half_heading),
                                    ends.under_start.y + YAW_NAME_RADIUS * math.sin(half_heading),
                                    ends.under_start.z))
    figure.text(yaw_name.x, yaw_name.y + 6, 'ψ', 'z-name strong halo', 'middle')
    below = view.project(ends.under_start)
    figure.text(below.x - 62, below.y + 46, 'floor', 'note', 'middle')


def add_oblique_panel(figure: Figure, angles: Angles, corner: Point) -> None:
    """Add the first panel: the body above the floor, the light, the nose and its shadow.

    From the back to the front: the floor with the shadows, the body, the two light rays, the
    pitch's triangle, the nose, the light's arrows and the names.
    """
    view, ends = oblique_view(corner), nose_ends(angles)
    figure.rect(corner.x + 4, corner.y + 4, SHADOW_PANEL_WIDTH - 8, OBLIQUE_HEIGHT - 8,
                'panel-frame', corner_radius=5)
    figure.text(corner.x + 14, corner.y + 24, 'The nose and its shadow on the floor', 'strong')
    add_floor(figure, view, angles)
    add_yaw_arc(figure, view, shadow_heading(angles))
    add_arrow(figure, view.project(ends.under_start), view.project(ends.under_tip),
              'shadow-line', 'shadow-head', SHADOW_HEAD_SIZE)
    add_faded_body(figure, body_view(view), angles)
    figure.path(path_through([view.origin, view.project(ends.under_start)]), 'light-ray')
    figure.path(path_through([view.project(ends.above_tip), view.project(ends.under_tip)]),
                'light-ray')
    add_pitch_triangle(figure, view, ends, angles.pitch)
    add_arrow(figure, view.origin, view.project(ends.tip), 'nose-line', 'nose-head',
              SHADOW_HEAD_SIZE)
    add_light(figure, view, ends, corner)
    add_oblique_names(figure, view, angles, ends)


def add_measure(figure: Figure, start: Point, end: Point, offset: Point) -> None:
    """Add a thin measuring line with end strokes beside a length, shifted by offset in px."""
    first = Point(start.x + offset.x, start.y + offset.y)
    second = Point(end.x + offset.x, end.y + offset.y)
    length = math.hypot(second.x - first.x, second.y - first.y)
    across = Point(-(second.y - first.y) / length * MEASURE_TICK,
                   (second.x - first.x) / length * MEASURE_TICK)
    figure.path(f'{path_through([first, second])} '
                f'M{first.x - across.x:.1f},{first.y - across.y:.1f} '
                f'l{2 * across.x:.1f},{2 * across.y:.1f} '
                f'M{second.x - across.x:.1f},{second.y - across.y:.1f} '
                f'l{2 * across.x:.1f},{2 * across.y:.1f}', 'dimension')


def add_shadow_parts(figure: Figure, view: View, shadow: ShadowParts) -> None:
    """Add the shadow's two parts: a dashed line to each axis, and each part measured beside it."""
    end = view.project(Vector3(shadow.along_x, shadow.along_y, 0.0))
    on_x = view.project(Vector3(shadow.along_x, 0.0, 0.0))
    on_y = view.project(Vector3(0.0, shadow.along_y, 0.0))
    figure.path(f'{path_through([end, on_x])} {path_through([end, on_y])}', 'reference')
    add_measure(figure, view.origin, on_x, Point(MEASURE_GAP, 0))
    middle_y = (view.origin.y + on_x.y) / 2
    figure.text(on_x.x + MEASURE_GAP + 9, middle_y - 2, 'cos ψ · cos θ', 'halo')
    figure.text(on_x.x + MEASURE_GAP + 9, middle_y + 13, f'≈ {shadow.along_x:.2f}', 'halo')
    add_measure(figure, view.origin, on_y, Point(0, MEASURE_GAP))
    figure.text((view.origin.x + on_y.x) / 2, on_y.y + MEASURE_GAP + 18,
                f'sin ψ · cos θ ≈ {shadow.along_y:.2f}', 'halo', 'middle')


def add_overhead_panel(figure: Figure, angles: Angles, corner: Point, height: float) -> None:
    """Add the second panel: the floor from straight above, with the shadow and its angle."""
    view = overhead_view(corner, height)
    shadow = nose_shadow(angles)
    figure.rect(corner.x + 4, corner.y + 4, SHADOW_PANEL_WIDTH - 8, height - 8, 'panel-frame',
                corner_radius=5)
    figure.text(corner.x + 14, corner.y + 24, 'The floor, seen from straight above', 'strong')
    figure.text(corner.x + 14, corner.y + 40, 'from where the light comes', 'note')
    add_floor(figure, view, angles)
    add_shadow_parts(figure, view, shadow)
    heading = shadow_heading(angles)
    add_yaw_arc(figure, view, heading)
    end = view.project(Vector3(shadow.along_x, shadow.along_y, 0.0))
    add_arrow(figure, view.origin, end, 'shadow-line', 'shadow-head', SHADOW_HEAD_SIZE)
    figure.text(view.origin.x - 31, end.y - 8, f'ψ = {heading:.0f}°', 'z-name strong halo',
                'middle')
    for index, line in enumerate(('the nose’s', 'shadow,')):
        figure.text(corner.x + 12, end.y - 12 + index * 15, line, 'halo')
    for index, line in enumerate(('length', f'cos θ ≈ {shadow.length:.2f}')):
        figure.text(corner.x + 12, end.y + 18 + index * 15, line, 'note halo')


def nose_heading_title(angles: Angles) -> str:
    """Return the accessible name of the figure of the nose's shadow, for both layouts."""
    shadow = nose_shadow(angles)
    return (f'Two panels. The first shows the body after the roll of {angles.roll:g}°, the pitch '
            f'of {angles.pitch:g}° and the yaw of {angles.yaw:g}° above a level floor, with '
            'light from straight above. The nose is an arrow of the length 1, tipped down by '
            f'{angles.pitch:g}° from a level line, and its shadow on the floor has the length '
            f'{shadow.length:.2f}. The second shows the floor from straight above: the shadow has '
            f'the parts {shadow.along_x:.2f} along x and {shadow.along_y:.2f} along y and lies at '
            f'{shadow_heading(angles):.0f}° from the x direction')


def nose_heading_caption() -> str:
    """Return the caption: what the body, the dashed rays and the darker area are."""
    return ('The body after the three example turns, above a level floor, in light from '
            'straight above. The two dashed vertical lines are the light rays through the two '
            'ends of the nose, and the darker area on the floor is the shadow of the whole '
            'body. The second panel shows the floor from straight above. Example values.')


def nose_heading_figure(layout: ShadowLayout, angles: Angles) -> Figure:
    """Return a layout of the figure of the nose's shadow, with its two panels.

    The panels stand one below the other, or side by side in the wide layout.
    """
    side_by_side = layout.columns == 2
    height = (max(OBLIQUE_HEIGHT, OVERHEAD_HEIGHT) if side_by_side
              else OBLIQUE_HEIGHT + OVERHEAD_HEIGHT)
    figure = Figure(layout.name, nose_heading_title(angles), height,
                    layout.columns * SHADOW_PANEL_WIDTH, layout.css_class)
    add_oblique_panel(figure, angles, Point(0, 0))
    if side_by_side:
        add_overhead_panel(figure, angles, Point(SHADOW_PANEL_WIDTH, 0), height)
    else:
        add_overhead_panel(figure, angles, Point(0, OBLIQUE_HEIGHT), OVERHEAD_HEIGHT)
    return figure


def write_nose_heading() -> None:
    """Write the figure of the nose's shadow, in "Roll, pitch and yaw" on the Quaternions page.

    Both layouts draw the example's orientation of the figure of the three turns.
    """
    angles = TURNS_EXAMPLE
    write_layout_parts('includes/quaternions-nose-heading.html',
                       [nose_heading_figure(layout, angles).svg() for layout in SHADOW_LAYOUTS],
                       nose_heading_caption(), FIGURE_RULES + FIXED_AXES_RULES + SHADOW_RULES,
                       FIGURE_CLASSES, INCLUDE_COMMENT)


class Quaternion(NamedTuple):
    """The four numbers of a rotation, in the order of ROS's geometry_msgs/Quaternion."""

    x: float
    y: float
    z: float
    w: float


def yaw_only_quaternion(yaw: float) -> Quaternion:
    """Return the quaternion of a rotation by yaw degrees about the z axis."""
    half_yaw = math.radians(yaw) / 2
    return Quaternion(0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))


class CirclePlot(NamedTuple):
    """A plot of the numbers w and z of a yaw's quaternion, with the same scale on both axes."""

    center: Point  # where w and z are 0
    pixels_per_unit: float
    axis_reach: float  # how far each axis runs from the center, in the numbers' unit

    def at(self, w: float, z: float) -> Point:
        """Return the drawing's position of the numbers w and z."""
        return Point(self.center.x + w * self.pixels_per_unit,
                     self.center.y - z * self.pixels_per_unit)

    def on_circle(self, degrees: float, radius: float) -> Point:
        """Return the point at an angle from the w axis, counterclockwise, radius px away."""
        return Point(self.center.x + radius * math.cos(math.radians(degrees)),
                     self.center.y - radius * math.sin(math.radians(degrees)))


# The plot of the quaternion's numbers, the radius of the half yaw's arc and where its name stands
QUATERNION_PLOT = CirclePlot(center=Point(150, 142), pixels_per_unit=88, axis_reach=1.32)
HALF_YAW_ARC_RADIUS = 28  # px
HALF_YAW_NAME_RADIUS = 48  # px
QUATERNION_DOT_RADIUS = 4.5  # px
# The rules of the circle figure alone: the way around the circle from its start (1, 0), an open
# dot, to the quaternion's point
CIRCLE_RULES = (
    ('.lv-math .lv-fig .start-dot', f'fill:{BG};stroke:{FG};stroke-width:1.6'),
    ('.lv-math .lv-fig .circle-path', f'fill:none;stroke:{FG};stroke-width:2.2'),
)
# The path along the circle from the start (1, 0) to the quaternion's point: it ends this many
# degrees before the point, where its arrowhead's tip touches the point's dot
CIRCLE_PATH_STOP = 3.5
CIRCLE_PATH_HEAD = 8  # px
# Where the line with the two angles has its baseline, under the plot
ANGLES_LINE_Y = 284
QUATERNION_DRAWING_HEIGHT = 296


def four_decimals(value: float) -> str:
    """Return a number with four decimals and a minus sign, such as "−0.7071"."""
    return f'{round(value, 4) + 0:.4f}'.replace('-', '−')


def degrees_text(degrees: float) -> str:
    """Return an angle in degrees with a minus sign, such as "−45°"."""
    return f'{minus_signed(degrees)}°'


def add_circle_axes(figure: Figure, plot: CirclePlot) -> None:
    """Add the plot's two axes through its center, with arrowheads, names and the marks at ±1."""
    left, bottom = plot.at(-plot.axis_reach, -plot.axis_reach)
    right, top = plot.at(plot.axis_reach, plot.axis_reach)
    center = plot.center
    figure.path(f'M{left:.1f},{center.y:.1f} H{right:.1f} '
                f'M{center.x:.1f},{bottom:.1f} V{top:.1f}', 'axis')
    figure.path(arrow_head(right, center.y, 1, 0), 'axis-head')
    figure.path(arrow_head(center.x, top, 0, -1), 'axis-head')
    figure.rich_text(right, center.y - 9, (Span('q', 'variable'), Span('w', 'subscript index')),
                     'end')
    figure.rich_text(center.x + 9, top + 6, (Span('q', 'variable'), Span('z', 'subscript index')))
    for unit in (-1, 1):
        on_w_axis = plot.at(unit, 0)
        figure.path(f'M{on_w_axis.x:.1f},{center.y - 4:.1f} v8', 'tick')
        # The circle's start (1, 0) is named as a point, the axis's other end by its number
        name = '(1, 0)' if unit > 0 else minus_signed(unit)
        figure.text(on_w_axis.x + unit * 5, center.y + 15, name, 'note',
                    'start' if unit > 0 else 'end')
        on_z_axis = plot.at(0, unit)
        figure.path(f'M{center.x - 4:.1f},{on_z_axis.y:.1f} h8', 'tick')
        # To the left of the axis: its name stands to the right of its upper end
        figure.text(center.x - 8, on_z_axis.y - unit * 13 + 4, minus_signed(unit), 'note', 'end')


def add_half_yaw_arc(figure: Figure, plot: CirclePlot, half_yaw: float) -> None:
    """Add the arc of half the yaw from the w axis, with an arrowhead and the name ψ/2."""
    start = plot.on_circle(0, HALF_YAW_ARC_RADIUS)
    end = plot.on_circle(half_yaw, HALF_YAW_ARC_RADIUS)
    # The drawing's y points down, so a negative angle turns clockwise on the screen
    sweep = 1 if half_yaw < 0 else 0
    figure.path(f'M{start.x:.1f},{start.y:.1f} A{HALF_YAW_ARC_RADIUS},{HALF_YAW_ARC_RADIUS} '
                f'0 0 {sweep} {end.x:.1f},{end.y:.1f}', 'angle-arc')
    turn = math.copysign(90, half_yaw)
    ahead = plot.on_circle(half_yaw + turn, 1)
    figure.path(arrow_head(end.x, end.y, ahead.x - plot.center.x, ahead.y - plot.center.y, 6),
                'angle-head')
    name = plot.on_circle(half_yaw / 2, HALF_YAW_NAME_RADIUS)
    figure.rich_text(name.x, name.y + BASELINE_SHIFT * VARIABLE_SIZE,
                     (Span('ψ', 'variable'), Span('/2')), 'middle')


def add_path_from_the_start(figure: Figure, plot: CirclePlot, half_yaw: float) -> None:
    """Add the circle's start (1, 0) as an open dot, and the arrow along the circle from it.

    The arrow runs by half_yaw degrees, clockwise for a negative angle, and its head ends at the
    quaternion's point.
    """
    radius = plot.pixels_per_unit
    start = plot.at(1, 0)
    figure.circle(start.x, start.y, QUATERNION_DOT_RADIUS, 'start-dot')
    stop = half_yaw - math.copysign(CIRCLE_PATH_STOP, half_yaw)
    steps = max(1, round(abs(stop) / ARC_STEP))
    points = [plot.on_circle(stop * step / steps, radius) for step in range(steps + 1)]
    figure.path(path_through(points[:-1]), 'circle-path')
    tip, before = points[-1], points[-2]
    figure.path(arrow_head(tip.x, tip.y, tip.x - before.x, tip.y - before.y, CIRCLE_PATH_HEAD),
                'angle-head')


def add_quaternion_point(figure: Figure, plot: CirclePlot, quaternion: Quaternion) -> None:
    """Add a yaw's quaternion: its point, its line from the center and its two numbers.

    A dashed line leads from the point to each axis, and the number stands at the axis.
    """
    point = plot.at(quaternion.w, quaternion.z)
    center = plot.center
    figure.path(f'M{point.x:.1f},{center.y:.1f} V{point.y:.1f} H{center.x:.1f}', 'reference')
    figure.text(point.x, center.y - 7, four_decimals(quaternion.w), 'note', 'middle')
    figure.text(center.x - 7, point.y + 4, four_decimals(quaternion.z), 'note', 'end')
    figure.path(f'M{center.x:.1f},{center.y:.1f} L{point.x:.1f},{point.y:.1f}',
                'quaternion-radius')
    figure.circle(point.x, point.y, QUATERNION_DOT_RADIUS, 'estimate-dot')
    figure.rich_text(point.x + 9, point.y + 16, (Span('q', 'vector'),))


def add_opposite_point(figure: Figure, plot: CirclePlot, quaternion: Quaternion) -> None:
    """Add the opposite quaternion, the same rotation: its point and a dashed line to it."""
    point = plot.at(-quaternion.w, -quaternion.z)
    figure.path(f'M{plot.center.x:.1f},{plot.center.y:.1f} L{point.x:.1f},{point.y:.1f}',
                'opposite-radius')
    figure.circle(point.x, point.y, QUATERNION_DOT_RADIUS, 'opposite-dot')
    figure.rich_text(point.x - 9, point.y - 8, (Span('−'), Span('q', 'vector')), 'end')


def quaternion_circle_figure() -> Figure:
    """Return the drawing of the quaternion of Remo's IMU as a point on the unit circle."""
    plot, yaw = QUATERNION_PLOT, math.degrees(IMU_YAW)
    quaternion = yaw_only_quaternion(yaw)
    title = (f'A yaw of {degrees_text(yaw)} as a quaternion: a point on the unit circle at '
             f'{degrees_text(yaw / 2)}, an arrow along the circle to it from (1, 0), and the '
             'opposite point')
    figure = Figure('math-quaternion-circle', title, QUATERNION_DRAWING_HEIGHT, DRAWING_WIDTH)
    figure.circle(plot.center.x, plot.center.y, plot.pixels_per_unit, 'unit-circle')
    add_circle_axes(figure, plot)
    add_opposite_point(figure, plot, quaternion)
    add_half_yaw_arc(figure, plot, yaw / 2)
    add_path_from_the_start(figure, plot, yaw / 2)
    add_quaternion_point(figure, plot, quaternion)
    figure.rich_text(DRAWING_WIDTH / 2, ANGLES_LINE_Y,
                     (Span('ψ', 'variable'), Span(f' = {degrees_text(yaw)}, half of it: '),
                      Span('ψ', 'variable'), Span(f'/2 = {degrees_text(yaw / 2)}')), 'middle')
    return figure


def clockwise_text(yaw: float) -> str:
    """Return which way a yaw turns on the drawing: clockwise when negative."""
    return 'clockwise' if yaw < 0 else 'counterclockwise'


def quaternion_circle_caption() -> str:
    """Return the caption of the quaternion figure, with the numbers of Remo's quaternion."""
    yaw = math.degrees(IMU_YAW)
    quaternion = yaw_only_quaternion(yaw)
    return ('For a rotation about the <em>z</em> axis alone, <em>q<sub>x</sub></em> = '
            '<em>q<sub>y</sub></em> = 0. The coordinates <em>q<sub>w</sub></em> = '
            'cos(<em>ψ</em>/2) and <em>q<sub>z</sub></em> = sin(<em>ψ</em>/2) give a point on the '
            f"unit circle at half the yaw. For the yaw of Remo's IMU, {degrees_text(yaw)}, the "
            f'point <strong>q</strong> lies at {degrees_text(yaw / 2)}: <em>q<sub>w</sub></em> ≈ '
            f'{four_decimals(quaternion.w)} and <em>q<sub>z</sub></em> ≈ '
            f'{four_decimals(quaternion.z)}. The arrow along the circle runs from (1, 0) to '
            f'<strong>q</strong>, {clockwise_text(yaw)}. The opposite point '
            '−<strong>q</strong> is the same rotation.')


def write_quaternion_circle() -> None:
    """Write the figure of a yaw's quaternion, in "Remo's IMU, turned by −90°"."""
    write_parts('includes/math-quaternion-circle.html', [quaternion_circle_figure().svg()],
                quaternion_circle_caption(), FIGURE_RULES + CIRCLE_RULES, FIGURE_CLASSES,
                INCLUDE_COMMENT)


def main() -> None:
    """Write the includes of the three pages, in the order of their sections."""
    write_normal_distribution()
    write_simulated_noise()
    write_covariance_signs()
    write_covariance_spread()
    write_correlation_range()
    write_covariance_scatter()
    write_covariance_shapes()
    write_covariance_path()
    write_covariance_distance()
    write_covariance_shares()
    write_covariance_axes()
    write_rotation_axis_angle()
    write_fixed_axes()
    write_quaternion_circle()
    write_nose_heading()
    write_gimbal_lock()


if __name__ == '__main__':
    main()

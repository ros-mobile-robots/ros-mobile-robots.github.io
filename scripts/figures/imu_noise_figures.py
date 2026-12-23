"""Generate the figures about the IMU's bias and noise as inline SVG.

The pages are docs/theory/preliminaries/noise-and-covariance.md, which explains the bias, the
noise and what a filter does with a variance, docs/packages/imu/noise-at-rest.md, the page of
the tool diffbot_bringup/scripts/imu_noise_at_rest.py in the diffbot repository,
docs/packages/imu/noise-at-rest-tests.md, the walkthrough of the tool's tests, and
docs/packages/imu/driver-bno055.md, the BNO055's page. The tool's page shows the figures of the
stamps and of the tilt. The tests page shows the three readings and the includes whose names
contain "test". The BNO055's page shows the path from the report to the EKF, the magnitudes
and the weight of a reading. The theory page shows the other figures. The script writes these
includes in the site's light and dark colors:

- includes/imu-noise-trace.html: yaw-rate readings at rest against time, with zero, the mean and
  the mean plus and minus one standard deviation, and a legend of the marks. The labels name the
  mean by its symbol, an ω with a tilde, a bar and the index z, as the page's formulas do. The
  readings are
  a synthetic example, made here from a seed: a gyroscope with a bias large enough to see, on the
  BNO055's output steps. The dots are the first second, the lines come from all 180 s. The figure
  has a narrow layout and a wide one for a text column with room for it.
- includes/imu-noise-turn.html: the model of a reading during a turn, an idealized synthetic
  example: the true yaw rate over time, the expected reading, which is the same curve shifted by
  the bias, the readings around it, and at one reading the bias and the noise as arrows. An
  enlarged box shows that reading on a scale of its own, with the values that add up to it. The
  box stands below the plot's legend in the narrow layout and beside the plot in the wide one.
- includes/imu-noise-bells.html: the turn's readings again, with the normal distribution of a
  reading at three moments as a bell. A set of two tabs: a flat drawing, in which each bell lies
  on its side in the turn's plot, and a drawing in space, in which the time runs into the drawing
  and each bell stands upright. Each drawing has a narrow and a wide layout.
- includes/imu-noise-histogram.html: the synthetic recording at rest as a histogram, with the
  number of readings on each output step, the normal distribution with the recording's sample
  mean and sample standard deviation, and two rulers that compare that standard deviation with
  one output step. Its wide layout is its narrow one with a longer axis of the readings.
- includes/imu-noise-three-readings.html: three readings one output step apart, their mean and
  their deviations from it. The worked example of the sample variance.
- includes/imu-noise-squares.html: the three readings twice, with a square for each squared
  deviation: from the sample mean, and from an example of an expected reading half a step
  below it. Each panel writes the sum of its squares. The panels stand side by side in the wide
  layout and one below the other in the narrow one.
- includes/imu-noise-bandwidth.html: equal strips of noise variance, one per hertz, and the
  standard deviation at the two gyroscope bandwidths in the BNO055 datasheet.
- includes/imu-noise-ekf-correction.html: one correction of the EKF with the page's example
  values, as three bells on the yaw rate's axis: the prediction's wide one, the IMU's narrow one
  and the corrected estimate's, with an arrow from the prediction's middle to the corrected
  estimate and an inset of the small gap that remains to the IMU's value.
- includes/imu-noise-next-reading.html: the example's yaw-rate variance from that correction
  to the prediction and correction at the next IMU reading's time stamp.
- includes/imu-noise-ekf-weight.html: how far one reading moves the predicted yaw rate with
  the configured variance and with the sample variance measured on Remo at rest.
- includes/imu-noise-stamps.html: what a header stamp holds, as a time line with example times.
  The microcontroller stamps each read with the ROS time when the read starts, and the robot's
  computer stores each message in the bag. A read that starts late makes a long interval between
  the stamps, and a message that arrives late keeps its stamp. Its narrow layout names the rows
  above and below them, its wide layout left of them.
- includes/imu-noise-tilt.html: which axes read the specific force of a sensor at rest, with
  example values. Two views along the sensor's x axis: level, the force lies on z. Tilted by 5°,
  its parts along z and y meet at a right angle and lead to the force's tip. The views stand one
  below the other in the narrow layout and side by side in the wide one.
- includes/imu-noise-test-variance.html: the four values 1, 2, 3 and 4 of the test of the sample
  variance, their mean and their deviations from it.
- includes/imu-noise-test-intervals.html: five header stamps with one interval of 35 ms.
- includes/imu-noise-test-stamps-back.html: five messages in the order of the recording, of
  which one repeats the stamp before and one has an earlier stamp.
  The two stamp figures' wide layouts are their narrow ones with a longer time axis.
- includes/imu-noise-test-measured.html: three messages of which the middle one marks its
  angular velocity as not measured.
- includes/imu-noise-test-gravity.html: the mean specific force (2, 3, 6) m/s² of a tilted IMU and
  its length 7 m/s².
- includes/imu-noise-test-flow.html: the tool's three steps from a bag file to the report, the
  test classes that call each step's functions, the exit with one line and status 1, and the
  command tests, which start the tool and check its output and exit status. Its wide layout
  puts the three steps side by side.
- includes/imu-noise-report-to-ekf.html: the yaw rate's standard deviation that Remo's report
  measured at rest and the standard deviation of the firmware's setting, as two intervals to
  scale above one axis. Around them the report's row z, the setting, the message's covariance
  with the index of each element, and the EKF, which reads index 8. Its wide layout puts the two
  values left of the intervals and the EKF right of the covariance. The measured row is read
  from scripts/figures/data/imu-noise-remo-yaw-rate-at-rest.json.
- includes/imu-noise-magnitudes.html: the spread in that row, two noise levels, the typical
  uncorrected offset magnitude and the configured standard deviation on one linear scale.

Every drawing is 300 units wide and carries short labels only, so that its text is readable on a
phone. The trace figure, the turn figure, both drawings of the bells figure, the histogram, the
figures of the three readings, of the squares, of the bandwidth, of the EKF's correction, of the
tilt and from the report to the EKF, the flow figure, the three stamp figures, the magnitudes
and the two figures of the next reading also have a wide layout of 540 units. LAYOUT_RULES in
localization_figures.py shows that layout where the text column has room for it.
Explanations are HTML text below a drawing.
Figure, the CSS rules and the functions that write an include come from localization_figures.py.
The geometry helpers, normal_values(), tab_set() and hatch_pattern() come from board_drawings.py.

The tests' values are copied here, each with the name of its constant in
diffbot_bringup/test/test_imu_noise_at_rest.py, because this repository can't import the tests.
So are the names of its test classes and their numbers of tests.

Run from the repository root after changing a figure:

    python3 scripts/figures/imu_noise_figures.py
"""

from collections import Counter
from enum import Enum
from fractions import Fraction
import json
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
from board_drawings import Drawing
from board_drawings import hatch_pattern
from board_drawings import hatch_pattern_id
from board_drawings import normal_values
from board_drawings import Point as BoardPoint
from board_drawings import point_beyond
from board_drawings import style_element
from board_drawings import Tab
from board_drawings import tab_set
from localization_figures import ANGULAR_VELOCITY_FUSED_VARIANCES
from localization_figures import ANGULAR_VELOCITY_VARIABLES
from localization_figures import arrow_head
from localization_figures import DRAWING_RULES
from localization_figures import Figure
from localization_figures import figure_element
from localization_figures import LARGE_RULES
from localization_figures import LAYOUT_RULES
from localization_figures import LAYOUT_SPACE
from localization_figures import NARROW_LAYOUT
from localization_figures import RULES
from localization_figures import Span
from localization_figures import symbol
from localization_figures import SYMBOL_RULES
from localization_figures import WIDE_LAYOUT
from localization_figures import WIDE_WIDTH
from localization_figures import write_layout_parts
from localization_figures import write_parts

FG = 'var(--md-default-fg-color)'
FG_LIGHT = 'var(--md-default-fg-color--light)'
BG = 'var(--md-default-bg-color)'

DRAWING_WIDTH = 300
CLASS_NAME_FONT_SIZE = 9.5  # px, of the test class names in the flow figure
EXPONENT_FONT_SIZE = 9.5  # px, of a raised exponent in the drawings' text of 12 px
EXPONENT_RISE = 4.5  # px, how far an exponent's baseline lies above its line's
NOISE_RULES = (
    ('.lv-noise .lv-fig .level', f'fill:none;stroke:{FG_LIGHT};stroke-width:.7;'
                                 'stroke-dasharray:1.5 3'),
    ('.lv-noise .lv-fig .zero-line', f'fill:none;stroke:{FG};stroke-width:1.4'),
    ('.lv-noise .lv-fig .spread-band', 'fill:var(--lv-imu);fill-opacity:.14;stroke:none'),
    ('.lv-noise .lv-fig .mean-line', 'fill:none;stroke:var(--lv-imu);stroke-width:2.4'),
    ('.lv-noise .lv-fig .spread-line', 'fill:none;stroke:var(--lv-imu);stroke-width:1.6;'
                                       'stroke-dasharray:5 3'),
    ('.lv-noise .lv-fig .reading', f'fill:{FG};fill-opacity:.85;stroke:none'),
    ('.lv-noise .lv-fig .mean-bar,.lv-noise .lv-fig .accent',
     f'fill:none;stroke:{FG};stroke-width:1.1'),
    ('.lv-noise .lv-fig .true-line', f'fill:none;stroke:{FG};stroke-width:1.8'),
    ('.lv-noise .lv-fig .shifted-line', 'fill:none;stroke:var(--lv-imu);stroke-width:1.6;'
                                        'stroke-dasharray:5 3'),
    # The marked reading has an outline, in the plot and in the enlarged box, so that its color
    # isn't all that tells it from the other readings
    ('.lv-noise .lv-fig .marked-reading', f'fill:var(--lv-imu);stroke:{FG};stroke-width:1.3'),
    ('.lv-noise .lv-fig .selection', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
    ('.lv-noise .lv-fig .detail-box', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
    ('.lv-noise .lv-fig .bias-line', f'fill:none;stroke:{FG};stroke-width:1.6'),
    ('.lv-noise .lv-fig .bias-head', f'fill:{FG};stroke:none'),
    ('.lv-noise .lv-fig .noise-line', 'fill:none;stroke:var(--lv-imu);stroke-width:1.6'),
    ('.lv-noise .lv-fig .noise-head', 'fill:var(--lv-imu);stroke:none'),
    # A label among the readings keeps a margin of the page's background around its glyphs
    ('.lv-noise .lv-fig .halo', f'paint-order:stroke;stroke:{BG};stroke-width:3px;'
                                'stroke-linejoin:round'),
    # A deviation is a dashed arrow in the color of the Localization pages' wheels, which these
    # figures don't show. Its dashes and its head tell it from the solid line of the mean
    ('.lv-noise .lv-fig .deviation-line', 'fill:none;stroke:var(--lv-wheels);stroke-width:1.8;'
                                          'stroke-dasharray:5 3'),
    ('.lv-noise .lv-fig .deviation-head', 'fill:var(--lv-wheels);stroke:none'),
    ('.lv-noise .lv-fig .connector', 'fill:none;stroke:var(--lv-wheels);stroke-width:1;'
                                     'stroke-dasharray:1.5 3'),
    ('.lv-noise .lv-fig .reading-dot', f'fill:{FG};stroke:{BG};stroke-width:1.5'),
    ('.lv-noise .lv-fig .step-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.5'),
    ('.lv-noise .lv-fig .step-bad', 'fill:none;stroke:var(--lv-bad);stroke-width:2;'
                                    'stroke-dasharray:4 2.5'),
    ('.lv-noise .lv-fig .long-interval', 'fill:none;stroke:var(--lv-bad);stroke-width:1.6'),
    ('.lv-noise .lv-fig .box-edge', f'fill:none;stroke:{FG_LIGHT};stroke-width:1;'
                                    'stroke-dasharray:3 3'),
    ('.lv-noise .lv-fig .gravity-line', 'fill:none;stroke:var(--lv-imu);stroke-width:2.4'),
    ('.lv-noise .lv-fig .gravity-head', 'fill:var(--lv-imu);stroke:none'),
    ('.lv-noise .lv-fig .class-name', 'font-family:var(--md-code-font-family,"Roboto Mono"),'
                                      f'monospace;font-size:{CLASS_NAME_FONT_SIZE}px'),
    ('.lv-noise .lv-fig .flow-line', f'fill:none;stroke:{FG};stroke-width:1.4'),
    ('.lv-noise .lv-fig .flow-head', f'fill:{FG};stroke:none'),
    ('.lv-noise .lv-fig .refused-line', 'fill:none;stroke:var(--lv-bad);stroke-width:1.6;'
                                        'stroke-dasharray:4 2.5'),
    ('.lv-noise .lv-fig .refused-head', 'fill:var(--lv-bad);stroke:none'),
    ('.lv-noise .lv-fig .command-span', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.3'),
)
FIGURE_RULES = RULES + LARGE_RULES + DRAWING_RULES + SYMBOL_RULES + NOISE_RULES
# The rules of a normal distribution's curve and of the area under it, for the bells figure and
# the histogram
BELL_CURVE_RULES = (
    ('.lv-noise .lv-fig .bell-area', 'fill:var(--lv-imu);fill-opacity:.13;stroke:none'),
    ('.lv-noise .lv-fig .bell-curve', 'fill:none;stroke:var(--lv-imu);stroke-width:1.8'),
)
# The rules of the bells figure, which the other includes don't need. The part of a bell within
# one standard deviation is hatched, so that its color isn't all that tells it from the rest
BELLS_RULES = BELL_CURVE_RULES + (
    ('.lv-noise .lv-fig .bell-edge', 'fill:none;stroke:var(--lv-imu);stroke-width:1.1'),
    ('.lv-noise .lv-fig .hatch-ground', 'fill:var(--lv-imu);fill-opacity:.2;stroke:none'),
    ('.lv-noise .lv-fig .hatch-stroke', 'fill:none;stroke:var(--lv-imu);stroke-width:1.3'),
    ('.lv-noise .lv-fig .hatch-swatch', 'stroke:var(--lv-imu);stroke-width:1'),
    ('.lv-noise .lv-fig .spread-bracket', f'fill:none;stroke:{FG};stroke-width:1.1'),
    ('.lv-noise .lv-fig .likely-line', f'fill:none;stroke:{FG};stroke-width:1.3'),
    ('.lv-noise .lv-fig .likely-head', f'fill:{FG};stroke:none'),
    ('.lv-noise .lv-fig .ground', f'fill:{FG};fill-opacity:.04;stroke:{FG_LIGHT};'
                                  'stroke-width:.8'),
    ('.lv-noise .lv-fig .ground-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:.6'),
    ('.md-typeset .lv-bells-tabs .lv-space', 'margin-top:.4em'),
)
# The rules of the stamps figure alone: a stamp's dot on its stem, the read of the sensor in the
# IMU's color, a message's arrow, dashed when it arrives late, and its box in the bag. The read
# that starts late has a dashed mark where it was due
STAMPS_RULES = (
    ('.lv-noise .lv-fig .lane', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.2'),
    ('.lv-noise .lv-fig .stamp-dot', f'fill:{FG};stroke:none'),
    ('.lv-noise .lv-fig .stamp-line', f'fill:none;stroke:{FG};stroke-width:1.4'),
    ('.lv-noise .lv-fig .sensor-read', 'fill:var(--lv-imu);fill-opacity:.25;'
                                       'stroke:var(--lv-imu);stroke-width:1.2'),
    ('.lv-noise .lv-fig .due-mark', 'fill:none;stroke:var(--lv-bad);stroke-width:1.6;'
                                    'stroke-dasharray:3 2'),
    ('.lv-noise .lv-fig .message-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.5'),
    ('.lv-noise .lv-fig .message-head', f'fill:{FG_LIGHT};stroke:none'),
    ('.lv-noise .lv-fig .late-message-line', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.5;'
                                             'stroke-dasharray:5 3'),
    ('.lv-noise .lv-fig .late-message-head', f'fill:{FG_LIGHT};stroke:none'),
    ('.lv-noise .lv-fig .bag-box', f'fill:{BG};stroke:{FG};stroke-width:1.6'),
)
# The rules of the tilt figure alone: the level line, the sensor's board, and the parts of the
# force as a wide translucent band under the force's arrow, with labels that name each part
TILT_RULES = (
    ('.lv-noise .lv-fig .horizon', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.1;'
                                   'stroke-dasharray:5 4'),
    ('.lv-noise .lv-fig .sensor-board', 'fill:var(--md-code-bg-color);'
                                        f'stroke:{FG_LIGHT};stroke-width:1.3'),
    ('.lv-noise .lv-fig .force-parts', 'fill:none;stroke:var(--lv-wheels);stroke-opacity:.4;'
                                       'stroke-width:8;stroke-linejoin:miter'),
    ('.lv-noise .lv-fig .tilt-angle', f'fill:none;stroke:{FG};stroke-width:1.2'),
    ('.lv-noise .lv-fig .right-angle', f'fill:none;stroke:{FG};stroke-width:1.4'),
    ('.lv-noise .lv-fig .toward-viewer', f'fill:{BG};stroke:{FG};stroke-width:1.4'),
    ('.lv-noise .lv-fig .toward-viewer-dot', f'fill:{FG};stroke:none'),
    ('.lv-noise .lv-fig .divider', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
)
FIGURE_CLASSES = 'lv-large lv-drawing lv-symbols lv-noise'
INCLUDE_COMMENT = '<!-- Written by scripts/figures/imu_noise_figures.py -->'

# The BNO055's output step of the angular velocity: 900 LSB per rad/s
GYROSCOPE_LSB_PER_RAD_S = 900
GYROSCOPE_STEP = 1 / GYROSCOPE_LSB_PER_RAD_S  # rad/s
GYROSCOPE_STEP_TEXT = f'1/{GYROSCOPE_LSB_PER_RAD_S} rad/s'
SAMPLE_RATE = 50  # Hz, the firmware's

# The synthetic recording of the trace figure: 180 s at rest. Its bias is about 30 times Remo's,
# so that the mean's line stands clear of the zero line
TRACE_SEED = 178
TRACE_DURATION = 180  # s
TRACE_BIAS = 0.0015  # rad/s
TRACE_NOISE = 0.0007  # rad/s, the standard deviation before the readings snap to output steps
TRACE_SHOWN_DURATION = 1  # s, the readings that the figure shows as dots
TRACE_LEVELS = (-1, 0, 1, 2, 3, 4)  # the output steps that the figure's y axis shows
TRACE_PLOT_LEFT = 52
TRACE_PLOT_TOP = 24
TRACE_PIXELS_PER_STEP = 26
TRACE_LEGEND_ROW_HEIGHT = 18
TRACE_LEGEND_SWATCH_WIDTH = 24
# The tilde over the ω of a reading, from the start of the symbol's text, and the bar over the
# tilde in the mean's symbol. KaTeX_Math's italic ω at 14 px is about 9 px wide, and its slant
# moves the glyph's top to the right
TILDE_START = 2.6
TILDE_WAVE = 3.1  # the width of each of the tilde's two half waves
TILDE_AMPLITUDE = 1.9
TILDE_HEIGHT = 8.6  # above the baseline
MEAN_BAR_START = 1.4
MEAN_BAR_END = 10.2
MEAN_BAR_HEIGHT = 12.2  # above the baseline
MEAN_SYMBOL_WIDTH = 15  # the ω and its index z, for a symbol centered on a point
# The figures of readings on an axis: a reading's dot, how far left of the dot's middle its
# label starts, and where a deviation's arrow starts beside the line of the mean, in px
READING_DOT_RADIUS = 5.5
READING_LABEL_REACH = 22
DEVIATION_GAP = 6
DEVIATION_START_RADIUS = 1.8
# The symbols in the captions, in the page's math, which the site's KaTeX script renders
MEAN_SYMBOL_HTML = '<span class="arithmatex">\\(\\overline{\\tilde\\omega}_z\\)</span>'
BIAS_SYMBOL_HTML = '<span class="arithmatex">\\(b\\)</span>'
SPREAD_SYMBOL_HTML = '<span class="arithmatex">\\(s\\)</span>'
NOISE_SYMBOL_HTML = '<span class="arithmatex">\\(n_i\\)</span>'
NOISE_SIGMA_HTML = '<span class="arithmatex">\\(\\sigma\\)</span>'
TIME_SYMBOL_HTML = '<span class="arithmatex">\\(t_i\\)</span>'
EXPECTED_READING_HTML = '<span class="arithmatex">\\(\\mu(t)\\)</span>'

# The histogram of the synthetic recording: its plot, its bars and the room around them. The
# rules are those of this figure alone. A bar is outlined, so that its fill isn't all that shows it
HISTOGRAM_RULES = BELL_CURVE_RULES + (
    ('.lv-noise .lv-fig .bar', f'fill:{FG};fill-opacity:.2;stroke:{FG};stroke-width:1'),
    ('.lv-noise .lv-fig .ruler', f'fill:none;stroke:{FG};stroke-width:1.4'),
)
HISTOGRAM_PLOT_LEFT = 42
HISTOGRAM_PLOT_TOP = 40
HISTOGRAM_PLOT_HEIGHT = 200
HISTOGRAM_PIXELS_PER_STEP = 38
HISTOGRAM_MARGIN_STEPS = 0.8  # the axis of the readings goes on this far beyond the outer bars
HISTOGRAM_BAR_WIDTH = 16
HISTOGRAM_COUNT_TICKS = (0, 1000, 2000, 3000, 4000, 5000)
HISTOGRAM_TOP_COUNT = 5600  # readings, at the plot's top edge
HISTOGRAM_CURVE_POINTS_PER_STEP = 20
# A digit of the drawings' text is at most this wide, and a bar's number keeps this distance
# from the line of the sample mean, both in px
DIGIT_WIDTH = 7
HISTOGRAM_LABEL_GAP = 3

# The turn figure: an idealized synthetic example of the model during a turn, without output
# steps. Its bias and noise are enlarged, so that both show
TURN_SEED = 11
TURN_PEAK = 0.5  # rad/s, the true yaw rate while the robot turns
TURN_BIAS = 0.1  # rad/s
TURN_NOISE = 0.03  # rad/s, the noise's standard deviation
TURN_MARKED_INDEX = 45  # the reading at 0.9 s, whose bias and noise the figure marks
TURN_MARKED_NOISE = -0.06  # rad/s, below the shifted line, so that the arrows point apart
TURN_RATE_RANGE = (-0.1, 0.7)  # rad/s, the plot's y axis
TURN_RATE_TICKS = (0.0, 0.25, 0.5)  # rad/s
TURN_PLOT_LEFT = 44
TURN_PLOT_TOP = 30
TURN_PLOT_HEIGHT = 220
TURN_ARROW_OFFSET = 7  # the bias's arrow left of the reading, the noise's right of it
TURN_READING_RADIUS = 1.3
TURN_MARKED_RADIUS = 3.2
# The frame around the marked reading in the plot: how far it reaches to each side of the
# reading, above the expected reading and below the true yaw rate
TURN_SELECTION_HALF_WIDTH = 30
TURN_SELECTION_ABOVE = 0.04  # rad/s
TURN_SELECTION_BELOW = 0.02  # rad/s
# The enlarged box of the marked reading. It has a scale of its own, on which the expected
# reading stands TURN_DETAIL_EXPECTED_Y below the box's top
TURN_DETAIL_WIDTH = 216
TURN_DETAIL_HEIGHT = 172
TURN_DETAIL_EXPECTED_Y = 64
TURN_DETAIL_PIXELS_PER_RATE = 900  # px per rad/s
TURN_DETAIL_SCALE_X = 40  # the scale's line, from the box's left edge
TURN_DETAIL_LINES_END = 160  # where the two yaw rates' lines end
TURN_DETAIL_BIAS_X = 56  # the bias's arrow
TURN_DETAIL_READING_X = 90  # the marked reading, with the noise's arrow above it
TURN_DETAIL_READING_RADIUS = 4.5
TURN_DETAIL_SPACING = 12  # between the enlarged box and the plot or the legend next to it

# test_imu_noise_at_rest.py's values
YAW_RATES_ONE_STEP_APART = (0, 1, 2)  # in output steps
# test_axis_statistics_gives_the_sample_variance
VARIANCE_TEST_VALUES = (1.0, 2.0, 3.0, 4.0)
STAMPS_WITH_ONE_LONG_INTERVAL = (0, 20, 40, 75, 95)  # ms after the first stamp
STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK = (0, 20, 20, 10, 80)  # ms after the first stamp
LONG_INTERVAL = 30  # ms
# The figure of what a header stamp holds, on the tool's page: example times in ms after the
# first read, with a ROS time that runs steadily. The reads start at the stamps of
# STAMPS_WITH_ONE_LONG_INTERVAL, every READ_PERIOD by the microcontroller's clock but one, which
# starts late. Each message reaches the robot's computer MESSAGE_DELAY after its stamp but one
READ_PERIOD = 1000 // SAMPLE_RATE  # ms, the firmware's period_ms
READ_DURATION = 3  # ms, about the time of one read of a whole sample
MESSAGE_DELAY = 6  # ms
LATE_MESSAGE_DELAY = 18  # ms
LATE_MESSAGE_INDEX = 1  # the message stamped 20 ms
# test_imu_statistics_takes_a_field_only_from_the_samples_that_measured_it: the yaw rates, None
# for the sample without the angular velocity
MEASURED_YAW_RATES = (0.2, None, 0.4)  # rad/s


class Point(NamedTuple):
    """A point or a vector in a frame with x, y and z."""

    x: float
    y: float
    z: float


class DrawingPoint(NamedTuple):
    """A position in a drawing, in SVG coordinates."""

    x: float
    y: float


class TraceLineKind(Enum):
    """The two line styles for the trace's statistics: the mean and the spread around it."""

    MEAN = 'mean-line'
    SPREAD = 'spread-line'


class TraceReferenceLine(NamedTuple):
    """A statistic drawn as a line across the trace, with its style and its label."""

    yaw_rate: float
    kind: TraceLineKind
    after_mean: Sequence[Span]  # the label's text after the mean's symbol


class AxisLabel(NamedTuple):
    """The end of a drawn axis, its name, and where the name stands next to the end."""

    end: Point
    name: str
    offset: DrawingPoint


class TraceLayout(NamedTuple):
    """One of the trace figure's two layouts: its width, its plot and its legend."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    plot_right: float  # the plot's right edge. Its left edge is TRACE_PLOT_LEFT
    tick_tenths: int  # tenths of a second between two ticks of the time axis
    legend_columns: int


class PlotLayout(NamedTuple):
    """One of two plot layouts, with more room along the horizontal axis in the wide one."""

    name_end: str  # added to the drawing's name, which is unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    stretch: float  # of the x positions: a longer time axis, with marks and text as they are


class StampsLayout(NamedTuple):
    """One of the two layouts of the figure of what a header stamp holds."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    zero_x: float  # the x position of 0 ms
    pixels_per_ms: float
    # Whether the names of the three rows stand left of them. Otherwise the names of the
    # intervals and of the microcontroller stand above their rows, the bag's below its row
    names_beside: bool
    legend_columns: int

    def x(self, milliseconds: float) -> float:
        """Return the x position of a time in ms after the first read."""
        return self.zero_x + milliseconds * self.pixels_per_ms


class StampsRows(NamedTuple):
    """Where the rows of a layout of the stamps figure stand: the y of each row's line."""

    intervals: float  # the brackets of the intervals between the stamps
    reads: float  # the microcontroller's line
    bag: float  # the robot's computer's line
    note: float  # the first line of the note about the late message, under the bag
    legend: float  # the first row of the legend


class TurnLayout(NamedTuple):
    """One of the turn figure's two layouts: its width, its plot, its legend and its box."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    plot_right: float  # the plot's right edge. Its left edge is TURN_PLOT_LEFT
    legend_columns: int
    # Whether the enlarged box of the marked reading stands right of the plot. Otherwise the box
    # stands below the legend
    box_beside_plot: bool


STAMPS_LAYOUTS = (
    StampsLayout(name='imu-noise-stamps', css_class=NARROW_LAYOUT, width=DRAWING_WIDTH,
                 zero_x=34, pixels_per_ms=2.5, names_beside=False, legend_columns=1),
    StampsLayout(name='imu-noise-stamps-wide', css_class=WIDE_LAYOUT, width=WIDE_WIDTH,
                 zero_x=176, pixels_per_ms=3.4, names_beside=True, legend_columns=2),
)
STAMPS_ROWS = {
    NARROW_LAYOUT: StampsRows(intervals=88, reads=174, bag=270, note=348, legend=388),
    WIDE_LAYOUT: StampsRows(intervals=70, reads=140, bag=250, note=302, legend=332),
}
STAMP_RADIUS = 5
BAG_BOX_SIZE = 12
LANE_OVERHANG = 4  # ms, how far a row's line reaches beyond its first and its last time


TURN_LAYOUTS = (
    TurnLayout(name='imu-noise-turn', css_class=NARROW_LAYOUT, width=DRAWING_WIDTH,
               plot_right=290, legend_columns=1, box_beside_plot=False),
    TurnLayout(name='imu-noise-turn-wide', css_class=WIDE_LAYOUT, width=WIDE_WIDTH,
               plot_right=WIDE_WIDTH - TURN_DETAIL_WIDTH - 2 * TURN_DETAIL_SPACING,
               legend_columns=2, box_beside_plot=True),
)
TURN_TICK_TENTHS = 5  # tenths of a second between two ticks of the turn's time axis


PLOT_LAYOUTS = (
    PlotLayout(name_end='', css_class=NARROW_LAYOUT, stretch=1),
    PlotLayout(name_end='-wide', css_class=WIDE_LAYOUT, stretch=WIDE_WIDTH / DRAWING_WIDTH),
)


TRACE_LAYOUTS = (
    TraceLayout(name='imu-noise-trace', css_class=NARROW_LAYOUT, width=DRAWING_WIDTH,
                plot_right=182, tick_tenths=5, legend_columns=1),
    TraceLayout(name='imu-noise-trace-wide', css_class=WIDE_LAYOUT, width=WIDE_WIDTH,
                plot_right=412, tick_tenths=2, legend_columns=2),
)


# test_imu_statistics_gives_gravity_as_the_length_of_the_mean_acceleration: the mean of
# (1, 3, 5) and (3, 3, 7)
TILTED_MEAN_ACCELERATION = Point(2.0, 3.0, 6.0)  # m/s^2
# The tilt figure of the tool's page: example values of a sensor without bias at rest, seen along
# its x axis, level and tilted about that axis
FORCE_AT_REST = 9.81  # m/s², the specific force, straight up
TILT = 5.0  # degrees about the sensor's x axis
TILT_PANEL_WIDTH = 270
TILT_PANEL_HEIGHT = 306
TILT_PANEL_TOP = 40  # below the figure's header
TILT_ORIGIN_Y = 214  # from a panel's top: where the sensor's axes start
TILT_PIXELS_PER_FORCE = 15  # px per m/s²
TILT_Y_AXIS_LENGTH = 105  # px
TILT_Z_AXIS_BEYOND = 28  # px, how far the z axis reaches beyond the force's tip
TILT_HEADER = ('Example values: a sensor without bias, seen along', 'its x axis, which points at '
               'the viewer')


class ClassOfTests(NamedTuple):
    """A test class of test_imu_noise_at_rest.py and its number of tests."""

    name: str
    test_count: int


class ToolStep(NamedTuple):
    """One of the tool's three steps, the function for it, and the test classes for it."""

    label: str  # the step's label in the list of the steps on the tests page
    function: str  # the function that main() calls for the step
    test_classes: Sequence[ClassOfTests]  # the classes that call the step's functions


# The steps in the order in which main() calls their functions. Each step's test classes are in
# the order of the list "The test classes" on the tests page
TOOL_STEPS = (
    ToolStep('Read and check', 'read_samples()', (
        ClassOfTests('TestMeasuredVector', 2), ClassOfTests('TestToSample', 2),
        ClassOfTests('TestTopicChecks', 8), ClassOfTests('TestSampleChecks', 10))),
    ToolStep('Calculate', 'imu_statistics()', (
        ClassOfTests('TestAxisStatistics', 8), ClassOfTests('TestVectorStatistics', 1),
        ClassOfTests('TestFieldStatistics', 2), ClassOfTests('TestStampStatistics', 10),
        ClassOfTests('TestImuStatistics', 5))),
    ToolStep('Print', 'format_report()', (
        ClassOfTests('TestFormatDuration', 3), ClassOfTests('TestFormatLongestInterval', 2),
        ClassOfTests('TestFormatTable', 1), ClassOfTests('TestFormatReport', 5))),
)
# The class whose tests run the script as a command, most of them on a bag that the test writes:
# the tests that compare a report, and the tests of an input that the tool refuses
COMMAND_TEST_CLASS = 'TestToolOnBags'
COMMAND_TESTS_WITH_A_REPORT = 7
COMMAND_TESTS_WITH_ONE_LINE = 16


def listed(values: Sequence[str]) -> str:
    """Return values as a list in words, such as "1, 2, 3 and 4"."""
    return ', '.join(values[:-1]) + ' and ' + values[-1] if len(values) > 1 else values[0]


NUMBER_WORDS = ('zero', 'one', 'two', 'three', 'four', 'five')
ORDINAL_WORDS = ('first', 'second', 'third', 'fourth', 'fifth')


def steps_in_words(steps: int) -> str:
    """Return a number of output steps in words, such as "two output steps", or "zero"."""
    if steps == 0:
        return NUMBER_WORDS[0]
    return f'{NUMBER_WORDS[steps]} output step' + ('' if steps == 1 else 's')


def signed_value(value: float) -> str:
    """Return a value with its sign, with a minus sign instead of a hyphen."""
    return f'{value:+g}'.replace('-', '−')


def write_figure(path: str, figure: Figure, caption: str) -> None:
    """Write an include with one drawing and its caption, in this script's style.

    The include starts with a comment that names this script.
    """
    write_parts(path, [figure.svg()], caption, FIGURE_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


def write_layout_figure(path: str, layouts: Sequence[Figure], caption: str,
                        rules: Sequence[Tuple[str, str]] = FIGURE_RULES) -> None:
    """Write an include with a drawing's narrow and wide layout and its caption.

    The include starts with a comment that names this script. write_layout_parts() puts the
    figure into the block whose width decides which layout shows. rules are the CSS rules of
    the drawing, for a figure with rules of its own.
    """
    write_layout_parts(path, [layout.svg() for layout in layouts], caption, rules,
                       FIGURE_CLASSES, INCLUDE_COMMENT)


class Trace(NamedTuple):
    """A recording of yaw-rate readings at rest and its statistics."""

    readings: Sequence[float]  # rad/s, one every 1 / SAMPLE_RATE seconds
    mean: float  # rad/s
    standard_deviation: float  # rad/s, the root of the sample variance
    distinct_value_count: int


def synthetic_trace() -> Trace:
    """Return the synthetic recording: a bias plus noise, on the gyroscope's output steps."""
    readings = [round((TRACE_BIAS + TRACE_NOISE * value) / GYROSCOPE_STEP) * GYROSCOPE_STEP
                for value in normal_values(TRACE_SEED, TRACE_DURATION * SAMPLE_RATE)]
    return Trace(readings, statistics.fmean(readings), statistics.stdev(readings),
                 len(set(readings)))


def signed_value_with_decimals(value: float, decimals: int) -> str:
    """Return a value with a fixed number of decimals, its sign and a typographic minus."""
    return f'{value:+.{decimals}f}'.replace('-', '−')


def signed_yaw_rate(value: float) -> str:
    """Return a value in rad/s with five decimals, its sign and a typographic minus."""
    return signed_value_with_decimals(value, 5)


def trace_y(yaw_rate: float) -> float:
    """Return the y position of a yaw rate in the trace figure."""
    top_rate = (TRACE_LEVELS[-1] + 0.5) * GYROSCOPE_STEP
    return TRACE_PLOT_TOP + (top_rate - yaw_rate) / GYROSCOPE_STEP * TRACE_PIXELS_PER_STEP


def trace_x(seconds: float, layout: TraceLayout) -> float:
    """Return the x position of a time in a layout of the trace figure."""
    return (TRACE_PLOT_LEFT
            + seconds / TRACE_SHOWN_DURATION * (layout.plot_right - TRACE_PLOT_LEFT))


class LegendEntry(NamedTuple):
    """An entry of a legend: the function that draws its mark, and its text."""

    # Gets the figure, the mark's left edge and the baseline of the entry's text
    draw_mark: Callable[[Figure, float, float], None]
    label: Sequence[Span]
    # Draws a symbol and the label after it: the figure, the text's left edge, its baseline and
    # the label. Without it, the label stands alone
    draw_symbol: Optional[Callable[[Figure, float, float, Sequence[Span]], None]] = None


def add_tilde(figure: Figure, x: float, y: float) -> None:
    """Add the tilde over an ω whose text starts at x, y."""
    half = figure.fixed(TILDE_WAVE)
    figure.path(f'M{x + figure.fixed(TILDE_START):.1f},{y - TILDE_HEIGHT:.1f} '
                f'q{half / 2:.2f},{-TILDE_AMPLITUDE} {half:.2f},0 '
                f't{half:.2f},0', 'accent')


def reading_symbol(figure: Figure, x: float, y: float, after: Sequence[Span] = (),
                   index: str = 'i') -> None:
    """Add a reading's symbol at x, y, an ω with a tilde and two indices, then after.

    The indices are z and the reading's index: the letter i for any reading, set as a variable,
    or a reading's number.
    """
    index_class = 'subscript index' if index.isalpha() else 'subscript'
    figure.rich_text(x, y, (Span('ω', 'variable'), Span('z', 'subscript index'),
                            Span(',', 'subscript'), Span(index, index_class)) + tuple(after))
    add_tilde(figure, x, y)


def mean_symbol(figure: Figure, x: float, y: float, after: Sequence[Span] = (),
                css_class: str = '') -> None:
    """Add the mean's symbol at x, y, an ω with a tilde, a bar and the index z, then after."""
    figure.rich_text(x, y, (Span('ω', 'variable'), Span('z', 'subscript index')) + tuple(after),
                     css_class=css_class)
    add_tilde(figure, x, y)
    figure.path(f'M{x + figure.fixed(MEAN_BAR_START):.1f},{y - MEAN_BAR_HEIGHT:.1f} '
                f'H{x + figure.fixed(MEAN_BAR_END):.1f}', 'mean-bar')


def reading_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of a reading: a dot, larger than the plot's dots so that it shows."""
    figure.circle(x + TRACE_LEGEND_SWATCH_WIDTH / 2, y - 4, 2, 'reading')


def mean_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of the mean: its solid line."""
    figure.path(f'M{x:.1f},{y - 4} H{x + TRACE_LEGEND_SWATCH_WIDTH:.1f}', 'mean-line')


def spread_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of the mean plus and minus s: the band between its dashed lines."""
    end_x = x + TRACE_LEGEND_SWATCH_WIDTH
    figure.rect(x, y - 9, TRACE_LEGEND_SWATCH_WIDTH, 10, 'spread-band')
    figure.path(f'M{x:.1f},{y - 9} H{end_x:.1f} M{x:.1f},{y + 1} H{end_x:.1f}', 'spread-line')


def level_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of the output steps: a dotted line."""
    figure.path(f'M{x:.1f},{y - 4} H{x + TRACE_LEGEND_SWATCH_WIDTH:.1f}', 'level')


TRACE_LEGEND = (
    LegendEntry(reading_mark, (Span(f'reading, one every {1000 // SAMPLE_RATE} ms'),)),
    LegendEntry(mean_mark, (Span(' estimates the bias '), Span('b', 'variable')), mean_symbol),
    LegendEntry(spread_mark, (Span(' ± '), Span('s', 'variable'),
                              Span(': one sample standard deviation')), mean_symbol),
    LegendEntry(level_mark, (Span(f'output steps, {GYROSCOPE_STEP_TEXT} apart'),)),
)


def draw_legend(figure: Figure, entries: Sequence[LegendEntry], top: float, width: float,
                columns: int) -> float:
    """Add a legend of a figure's marks from top, in columns that share the width.

    Return the y below the legend's last row.
    """
    column_width = (width - 8) / columns
    for index, entry in enumerate(entries):
        x = 4 + index % columns * column_width
        y = top + index // columns * TRACE_LEGEND_ROW_HEIGHT
        entry.draw_mark(figure, x, y)
        text_x = x + TRACE_LEGEND_SWATCH_WIDTH + 6
        if entry.draw_symbol is None:
            figure.rich_text(text_x, y, entry.label)
        else:
            entry.draw_symbol(figure, text_x, y, entry.label)
    rows = math.ceil(len(entries) / columns)
    return top + (rows - 1) * TRACE_LEGEND_ROW_HEIGHT + 6


def trace_figure(trace: Trace, layout: TraceLayout) -> Figure:
    """Return a layout of the drawing of the first second's readings and their statistics."""
    bottom = trace_y((TRACE_LEVELS[0] - 0.5) * GYROSCOPE_STEP)
    figure = Figure(layout.name, 'Yaw-rate readings of a gyroscope at rest against time. '
                    'The readings lie on output steps. Their mean lies above zero and estimates '
                    'the bias. A band of one sample standard deviation around the mean shows '
                    'their spread',
                    0, layout.width, layout.css_class)
    plot_right = layout.plot_right
    figure.text(4, 13, 'angular_velocity.z in rad/s', 'mono')
    for level in TRACE_LEVELS:
        y = trace_y(level * GYROSCOPE_STEP)
        figure.path(f'M{TRACE_PLOT_LEFT},{y:.1f} H{plot_right}', 'level')
        label = '0' if level == 0 else signed_value_with_decimals(level * GYROSCOPE_STEP, 4)
        figure.text(TRACE_PLOT_LEFT - 5, y + 4, label, 'note', 'end')
    upper, lower = (trace_y(trace.mean + sign * trace.standard_deviation) for sign in (1, -1))
    figure.rect(TRACE_PLOT_LEFT, upper, plot_right - TRACE_PLOT_LEFT, lower - upper,
                'spread-band')
    figure.path(f'M{TRACE_PLOT_LEFT},{trace_y(0):.1f} H{plot_right}', 'zero-line')
    lines = (
        TraceReferenceLine(trace.mean + trace.standard_deviation, TraceLineKind.SPREAD,
                           (Span(' + '), Span('s', 'variable'))),
        TraceReferenceLine(trace.mean, TraceLineKind.MEAN, ()),
        TraceReferenceLine(trace.mean - trace.standard_deviation, TraceLineKind.SPREAD,
                           (Span(' − '), Span('s', 'variable'))),
    )
    for line in lines:
        y = trace_y(line.yaw_rate)
        figure.path(f'M{TRACE_PLOT_LEFT},{y:.1f} H{plot_right}', line.kind.value)
        text_class = 'strong' if line.kind is TraceLineKind.MEAN else ''
        mean_symbol(figure, plot_right + 5, y + 4, line.after_mean, text_class)
        figure.text(layout.width - 2, y + 4, signed_value_with_decimals(line.yaw_rate, 4),
                    text_class, 'end')
    figure.text(plot_right + 5, trace_y(0) + 4, 'zero')
    figure.text(layout.width - 2, trace_y(0) + 4, '0', '', 'end')
    for index, reading in enumerate(trace.readings[:TRACE_SHOWN_DURATION * SAMPLE_RATE]):
        figure.circle(trace_x(index / SAMPLE_RATE, layout), trace_y(reading), 1.3, 'reading')
    figure.path(f'M{TRACE_PLOT_LEFT},{TRACE_PLOT_TOP} V{bottom:.1f} H{plot_right}', 'axis')
    for tenths in range(0, TRACE_SHOWN_DURATION * 10 + 1, layout.tick_tenths):
        x = trace_x(tenths / 10, layout)
        figure.path(f'M{x:.1f},{bottom:.1f} v4', 'tick')
        figure.text(x, bottom + 17, f'{tenths / 10:g}', 'note', 'middle')
    figure.text((TRACE_PLOT_LEFT + plot_right) / 2, bottom + 36,
                'seconds after the first header stamp', 'note', 'middle')
    legend_bottom = draw_legend(figure, TRACE_LEGEND, bottom + 62, layout.width,
                                layout.legend_columns)
    figure.height = int(legend_bottom) + 4
    return figure


def write_trace() -> None:
    """Write the trace figure in both layouts, with the recording's statistics in its caption."""
    trace = synthetic_trace()
    shown_count = TRACE_SHOWN_DURATION * SAMPLE_RATE
    shown_time = 'second' if TRACE_SHOWN_DURATION == 1 else f'{TRACE_SHOWN_DURATION} seconds'
    caption = (
        '<strong>A synthetic example, not a recording of a robot.</strong> A gyroscope at rest '
        f'that reads in steps of {GYROSCOPE_STEP_TEXT}, like the BNO055: it reports only whole '
        'steps, like a ruler that has only whole marks. '
        f'The dots are the {shown_count} readings of the first {shown_time}. '
        'The lines come from all '
        f'{len(trace.readings):,} readings of {TRACE_DURATION} s: '
        f'the mean {MEAN_SYMBOL_HTML} = {signed_yaw_rate(trace.mean)} rad/s estimates the bias '
        f'{BIAS_SYMBOL_HTML}, and the sample standard deviation {SPREAD_SYMBOL_HTML} = '
        f'{trace.standard_deviation:.5f} rad/s describes the spread of the noise. Because of the '
        f'steps, all {len(trace.readings):,} readings have only {trace.distinct_value_count} '
        'different values.')
    write_layout_figure('includes/imu-noise-trace.html',
                        [trace_figure(trace, layout) for layout in TRACE_LAYOUTS], caption)


def path_through(points: Sequence[DrawingPoint]) -> str:
    """Return the path commands of straight lines through the points."""
    return 'M' + ' L'.join(f'{point.x:.1f},{point.y:.1f}' for point in points)


def steps_label(steps: int) -> str:
    """Return a number of output steps as a multiple of Δ, such as −Δ, 0, Δ or 2Δ."""
    if steps == 0:
        return '0'
    sign = '−' if steps < 0 else ''
    return f'{sign}Δ' if abs(steps) == 1 else f'{sign}{abs(steps)}Δ'


def signed_steps_label(steps: int) -> str:
    """Return a number of output steps with its sign, such as −Δ, 0 or +Δ."""
    return f'+{steps_label(steps)}' if steps > 0 else steps_label(steps)


def step_counts(trace: Trace) -> Dict[int, int]:
    """Return how many of a recording's readings lie on each output step, from the lowest up.

    The keys are the steps' numbers: the readings in units of the output step.
    """
    counts = Counter(round(reading / GYROSCOPE_STEP) for reading in trace.readings)
    return dict(sorted(counts.items()))


def normal_readings_per_step(trace: Trace, steps: float) -> float:
    """Return the height of the recording's normal model at a reading, in readings per step.

    The model is the normal distribution with the recording's sample mean and sample standard
    deviation, scaled so that the area under it is the number of readings. steps is the reading
    in output steps.
    """
    mean = trace.mean / GYROSCOPE_STEP
    deviation = trace.standard_deviation / GYROSCOPE_STEP
    peak = len(trace.readings) / (deviation * math.sqrt(2 * math.pi))
    return peak * math.exp(-((steps - mean) / deviation) ** 2 / 2)


class HistogramPlot(NamedTuple):
    """The histogram's plot: the output steps along the bottom, the numbers of readings upward."""

    first_step: int
    last_step: int

    def x(self, steps: float) -> float:
        """Return the x position of a reading in output steps."""
        return HISTOGRAM_PLOT_LEFT + (steps - self.first_step
                                      + HISTOGRAM_MARGIN_STEPS) * HISTOGRAM_PIXELS_PER_STEP

    def y(self, readings: float) -> float:
        """Return the y position of a number of readings."""
        return (HISTOGRAM_PLOT_TOP
                + (1 - readings / HISTOGRAM_TOP_COUNT) * HISTOGRAM_PLOT_HEIGHT)

    def right(self) -> float:
        """Return the x position of the plot's right edge."""
        return self.x(self.last_step + HISTOGRAM_MARGIN_STEPS)


def normal_curve_points(trace: Trace, plot: HistogramPlot) -> List[DrawingPoint]:
    """Return the points of the normal model's curve across the histogram's plot."""
    first = plot.first_step - HISTOGRAM_MARGIN_STEPS
    count = round((plot.last_step + HISTOGRAM_MARGIN_STEPS - first)
                  * HISTOGRAM_CURVE_POINTS_PER_STEP)
    readings = [first + index / HISTOGRAM_CURVE_POINTS_PER_STEP for index in range(count + 1)]
    return [DrawingPoint(plot.x(steps), plot.y(normal_readings_per_step(trace, steps)))
            for steps in readings]


def add_ruler(figure: Figure, start_x: float, end_x: float, y: float,
              label: Sequence[Span]) -> None:
    """Add a ruler from start_x to end_x with an end stroke on each side and its label after it."""
    figure.path(f'M{start_x:.1f},{y - 4} V{y + 4} M{start_x:.1f},{y} H{end_x:.1f} '
                f'M{end_x:.1f},{y - 4} V{y + 4}', 'ruler')
    figure.rich_text(end_x + figure.fixed(7), y + 4, label)


def count_label_x(figure: Figure, bar_x: float, label: str, mean_x: float) -> float:
    """Return the x of the middle of a bar's number, which stays clear of the mean's line.

    The number stands over the middle of its bar, or as near to it as the line of the sample
    mean allows on the bar's side of the line.
    """
    clearance = figure.fixed(len(label) * DIGIT_WIDTH / 2 + HISTOGRAM_LABEL_GAP)
    if bar_x < mean_x:
        return min(bar_x, mean_x - clearance)
    return max(bar_x, mean_x + clearance)


def histogram_title(trace: Trace) -> str:
    """Return the accessible name of the histogram, the same for both of its layouts."""
    counts = step_counts(trace)
    bars = listed([f'{count} at {steps_label(steps)}' for steps, count in counts.items()])
    mean = trace.mean / GYROSCOPE_STEP
    deviation = trace.standard_deviation / GYROSCOPE_STEP
    return (f'A histogram of the {len(trace.readings)} readings of the synthetic recording at '
            f'rest, by their value in output steps Δ: {bars}. A normal curve with the same '
            f'sample mean, {mean:.2f} Δ, and the same sample standard deviation is highest '
            f'between {steps_label(math.floor(mean))} and {steps_label(math.ceil(mean))}. A '
            f'ruler of the sample standard deviation, {deviation:.2f} Δ, is shorter than a ruler '
            'of one step')


def add_histogram_axes(figure: Figure, plot: HistogramPlot) -> None:
    """Add the histogram's levels of readings, its axis of the output steps and their names."""
    figure.text(4, 13, 'number of readings', 'note')
    for count in HISTOGRAM_COUNT_TICKS:
        y = plot.y(count)
        figure.path(f'M{HISTOGRAM_PLOT_LEFT},{y:.1f} H{plot.right():.1f}', 'level')
        figure.text(HISTOGRAM_PLOT_LEFT - 5, y + 4, str(count), 'note', 'end')
    figure.path(f'M{HISTOGRAM_PLOT_LEFT},{plot.y(0):.1f} H{plot.right():.1f}', 'axis')
    for steps in range(plot.first_step, plot.last_step + 1):
        figure.text(plot.x(steps), plot.y(0) + 17, steps_label(steps), 'strong', 'middle')


def histogram_figure(trace: Trace, layout: PlotLayout) -> Figure:
    """Return a layout of the histogram of a recording at rest with its normal model.

    The bars count the readings on each output step. The curve is the normal distribution with
    the recording's sample mean and sample standard deviation. Under the axis, one ruler shows
    that standard deviation from the sample mean, and one the length of an output step.
    """
    counts = step_counts(trace)
    plot = HistogramPlot(min(counts), max(counts))
    mean = trace.mean / GYROSCOPE_STEP
    deviation = trace.standard_deviation / GYROSCOPE_STEP
    base = plot.y(0)
    figure = Figure(f'imu-noise-histogram{layout.name_end}', histogram_title(trace),
                    round(base) + 90, round(DRAWING_WIDTH * layout.stretch), layout.css_class,
                    layout.stretch)
    add_histogram_axes(figure, plot)
    curve = normal_curve_points(trace, plot)
    figure.path(path_through([DrawingPoint(curve[0].x, base)] + curve
                             + [DrawingPoint(curve[-1].x, base)]) + ' z', 'bell-area')
    for steps, count in counts.items():
        figure.rect(plot.x(steps) - figure.fixed(HISTOGRAM_BAR_WIDTH / 2), plot.y(count),
                    figure.fixed(HISTOGRAM_BAR_WIDTH), base - plot.y(count), 'bar')
    figure.path(path_through(curve), 'bell-curve')
    mean_x = plot.x(mean)
    for steps, count in counts.items():
        figure.text(count_label_x(figure, plot.x(steps), str(count), mean_x),
                    plot.y(count) - 5, str(count), 'halo', 'middle')
    figure.path(f'M{mean_x:.1f},{HISTOGRAM_PLOT_TOP - 14} V{base:.1f}', 'mean-line')
    figure.text(mean_x + figure.fixed(6), HISTOGRAM_PLOT_TOP - 4, f'sample mean {mean:.2f} Δ',
                'strong halo')
    add_ruler(figure, mean_x, plot.x(mean + deviation), base + 36,
              (Span('s', 'variable'), Span(f' = {deviation:.2f} Δ')))
    add_ruler(figure, plot.x(1), plot.x(2), base + 54, (Span('one step Δ'),))
    figure.text((HISTOGRAM_PLOT_LEFT + plot.right()) / 2, base + 80,
                f'reading in steps Δ = {GYROSCOPE_STEP_TEXT}', 'note', 'middle')
    return figure


def write_histogram() -> None:
    """Write the histogram of the synthetic recording at rest, in both layouts."""
    trace = synthetic_trace()
    caption = ("Bars count the synthetic recording's readings at each step. The smooth curve "
               'shows a normal distribution with the same sample mean and spread, scaled to '
               f'counts per step. The two rulers compare {SPREAD_SYMBOL_HTML} with one step.')
    write_layout_parts('includes/imu-noise-histogram.html',
                       [histogram_figure(trace, layout).svg() for layout in PLOT_LAYOUTS],
                       caption, FIGURE_RULES + HISTOGRAM_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


class TurnPhases(NamedTuple):
    """The durations of the turn's five phases, in s."""

    rest_before: float
    speeding_up: float
    turning: float
    slowing_down: float
    rest_after: float


TURN_PHASES = TurnPhases(rest_before=0.3, speeding_up=0.3, turning=0.6, slowing_down=0.3,
                         rest_after=0.3)


class TurnArrowKind(Enum):
    """The two arrows at the marked reading, by their CSS classes' start."""

    BIAS = 'bias'
    NOISE = 'noise'


class TurnSample(NamedTuple):
    """One reading of the turn figure and the parts that the model adds up."""

    seconds: float  # the sample time t_i
    true_rate: float  # rad/s, the true yaw rate at that time
    noise: float  # rad/s
    reading: float  # rad/s, the true yaw rate plus the bias plus the noise


def turn_true_rate(seconds: float) -> float:
    """Return the true yaw rate of the turn: rest, a smooth start, a steady turn, a smooth end."""
    phases = TURN_PHASES
    turning_from = phases.rest_before + phases.speeding_up
    slowing_from = turning_from + phases.turning
    if seconds < phases.rest_before:
        return 0.0
    if seconds < turning_from:
        share = (seconds - phases.rest_before) / phases.speeding_up
        return TURN_PEAK * (1 - math.cos(math.pi * share)) / 2
    if seconds < slowing_from:
        return TURN_PEAK
    if seconds < slowing_from + phases.slowing_down:
        share = (seconds - slowing_from) / phases.slowing_down
        return TURN_PEAK * (1 + math.cos(math.pi * share)) / 2
    return 0.0


def turn_samples() -> List[TurnSample]:
    """Return the turn's readings, one every 1 / SAMPLE_RATE seconds, with the marked noise."""
    count = round(sum(TURN_PHASES) * SAMPLE_RATE) + 1
    samples = []
    for index, value in enumerate(normal_values(TURN_SEED, count)):
        seconds = index / SAMPLE_RATE
        noise = TURN_MARKED_NOISE if index == TURN_MARKED_INDEX else TURN_NOISE * value
        true_rate = turn_true_rate(seconds)
        samples.append(TurnSample(seconds, true_rate, noise, true_rate + TURN_BIAS + noise))
    return samples


class RatePlot(NamedTuple):
    """A plot of yaw rates against the time of the turn: its four edges and its yaw rates."""

    left: float
    top: float
    right: float
    bottom: float
    lowest_rate: float  # rad/s, at the bottom edge
    highest_rate: float  # rad/s, at the top edge

    def x(self, seconds: float) -> float:
        """Return the x position of a time of the turn."""
        return self.left + seconds / sum(TURN_PHASES) * (self.right - self.left)

    def y(self, yaw_rate: float) -> float:
        """Return the y position of a yaw rate."""
        share = (self.highest_rate - yaw_rate) / (self.highest_rate - self.lowest_rate)
        return self.top + share * (self.bottom - self.top)


def turn_plot(layout: TurnLayout) -> RatePlot:
    """Return the plot of one of the turn figure's layouts."""
    lowest_rate, highest_rate = TURN_RATE_RANGE
    return RatePlot(TURN_PLOT_LEFT, TURN_PLOT_TOP, layout.plot_right,
                    TURN_PLOT_TOP + TURN_PLOT_HEIGHT, lowest_rate, highest_rate)


def turn_y(yaw_rate: float) -> float:
    """Return the y position of a yaw rate in the turn figure, the same in both layouts."""
    return turn_plot(TURN_LAYOUTS[0]).y(yaw_rate)


def turn_x(seconds: float, layout: TurnLayout) -> float:
    """Return the x position of a time in one of the turn figure's layouts."""
    return turn_plot(layout).x(seconds)


def readings_within(samples: Sequence[TurnSample], distance: float) -> int:
    """Return how many readings lie at most distance from their expected reading, in rad/s."""
    return sum(1 for sample in samples if abs(sample.noise) <= distance)


def true_rate_spans(after: Sequence[Span] = ()) -> Tuple[Span, ...]:
    """Return the spans of the true yaw rate's symbol, followed by after."""
    return (Span('ω', 'variable'), Span('z', 'subscript index'), Span('('), Span('t', 'variable'),
            Span(')')) + tuple(after)


def expected_reading_spans(after: Sequence[Span] = ()) -> Tuple[Span, ...]:
    """Return the spans of the expected reading's symbol, a μ of the time, followed by after."""
    return (Span('μ', 'variable'), Span('('), Span('t', 'variable'), Span(')')) + tuple(after)


def at_sample_time(symbol: Sequence[Span]) -> Tuple[Span, ...]:
    """Return the spans of a symbol at the sample time, such as μ(t) with the index i at its t."""
    return tuple(symbol) + (Span('('), Span('t', 'variable'), Span('i', 'subscript index'),
                            Span(')'))


NOISE_SPANS = (Span('n', 'variable'), Span('i', 'subscript index'))


def true_line_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of the true yaw rate: its solid line."""
    figure.path(f'M{x:.1f},{y - 4} H{x + TRACE_LEGEND_SWATCH_WIDTH:.1f}', 'true-line')


def shifted_line_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of the expected reading: its dashed line."""
    figure.path(f'M{x:.1f},{y - 4} H{x + TRACE_LEGEND_SWATCH_WIDTH:.1f}', 'shifted-line')


TURN_LEGEND = (
    LegendEntry(true_line_mark, true_rate_spans((Span(': the true yaw rate'),))),
    LegendEntry(shifted_line_mark, expected_reading_spans((Span(': the expected reading'),))),
    LegendEntry(reading_mark, (Span(': a reading'),), reading_symbol),
)


def rate_curve(plot: RatePlot, offset: float) -> str:
    """Return the path commands of the true yaw rate plus offset, drawn every 10 ms."""
    steps = round(sum(TURN_PHASES) * 100)
    points = [(plot.x(step / 100), plot.y(turn_true_rate(step / 100) + offset))
              for step in range(steps + 1)]
    return 'M' + ' L'.join(f'{x:.1f},{y:.1f}' for x, y in points)


def vertical_arrow(figure: Figure, x: float, start_y: float, end_y: float,
                   kind: TurnArrowKind) -> None:
    """Add a vertical arrow at x from start_y to its tip at end_y, of the kind bias or noise."""
    direction = 1 if end_y > start_y else -1
    figure.path(f'M{x:.1f},{start_y:.1f} V{end_y - direction * 5:.1f}', f'{kind.value}-line')
    figure.path(arrow_head(x, end_y, 0, direction), f'{kind.value}-head')


def turn_arrow(figure: Figure, x: float, start_rate: float, end_rate: float,
               kind: TurnArrowKind) -> None:
    """Add a vertical arrow at x from one yaw rate of the plot to another."""
    vertical_arrow(figure, x, turn_y(start_rate), turn_y(end_rate), kind)


def marked_time_label(marked: TurnSample) -> str:
    """Return the marked reading's sample time as the plot and the enlarged box write it."""
    return f'{marked.seconds:.2f} s'


def add_rate_plot(figure: Figure, plot: RatePlot, samples: Sequence[TurnSample]) -> None:
    """Add a plot of the turn: the two curves, the readings, the axes and their names."""
    figure.text(4, 13, 'yaw rate in rad/s', 'note')
    for rate in TURN_RATE_TICKS:
        y = plot.y(rate)
        figure.path(f'M{plot.left},{y:.1f} H{plot.right}', 'level')
        figure.text(plot.left - 5, y + 4, f'{rate:g}', 'note', 'end')
    figure.path(rate_curve(plot, 0), 'true-line')
    figure.path(rate_curve(plot, TURN_BIAS), 'shifted-line')
    for sample in samples:
        figure.circle(plot.x(sample.seconds), plot.y(sample.reading), TURN_READING_RADIUS,
                      'reading')
    figure.path(f'M{plot.left},{plot.top} V{plot.bottom:.1f} H{plot.right}', 'axis')
    for tenths in range(0, round(sum(TURN_PHASES) * 10) + 1, TURN_TICK_TENTHS):
        tick_x = plot.x(tenths / 10)
        figure.path(f'M{tick_x:.1f},{plot.bottom:.1f} v4', 'tick')
        figure.text(tick_x, plot.bottom + 17, f'{tenths / 10:g}', 'note', 'middle')
    figure.rich_text((plot.left + plot.right) / 2, plot.bottom + 36,
                     (Span('time '), Span('t', 'variable'), Span(' in s')), 'middle', 'note')


def add_marked_reading(figure: Figure, layout: TurnLayout, marked: TurnSample) -> None:
    """Add the marked reading to the plot: its dot, its two arrows and the frame around them.

    The frame carries the reading's sample time, as the enlarged box does.
    """
    x = turn_x(marked.seconds, layout)
    expected = marked.true_rate + TURN_BIAS
    top = turn_y(expected + TURN_SELECTION_ABOVE)
    frame_bottom = turn_y(marked.true_rate - TURN_SELECTION_BELOW)
    figure.rect(x - TURN_SELECTION_HALF_WIDTH, top, 2 * TURN_SELECTION_HALF_WIDTH,
                frame_bottom - top, 'selection', corner_radius=2)
    figure.text(x, frame_bottom + 14, marked_time_label(marked), 'halo', 'middle')
    figure.circle(x, turn_y(marked.reading), TURN_MARKED_RADIUS, 'marked-reading')
    turn_arrow(figure, x - TURN_ARROW_OFFSET, marked.true_rate, expected, TurnArrowKind.BIAS)
    turn_arrow(figure, x + TURN_ARROW_OFFSET, expected, marked.reading, TurnArrowKind.NOISE)
    bias_label_y = (turn_y(marked.true_rate) + turn_y(expected)) / 2 + 4
    noise_label_y = (turn_y(expected) + turn_y(marked.reading)) / 2 + 4
    figure.rich_text(x - TURN_ARROW_OFFSET - 5, bias_label_y, (Span('b', 'variable'),),
                     'end', 'halo')
    figure.rich_text(x + TURN_ARROW_OFFSET + 5, noise_label_y, NOISE_SPANS, css_class='halo')


def turn_detail_y(yaw_rate: float, marked: TurnSample) -> float:
    """Return the y of a yaw rate on the enlarged box's scale, from the box's top edge."""
    expected = marked.true_rate + TURN_BIAS
    return TURN_DETAIL_EXPECTED_Y + (expected - yaw_rate) * TURN_DETAIL_PIXELS_PER_RATE


def add_turn_detail(figure: Figure, origin: DrawingPoint, marked: TurnSample) -> None:
    """Add the enlarged box of the marked reading, with its top left corner at origin.

    On the box's own scale, the bias's arrow leads from the true yaw rate up to the expected
    reading, and the noise's arrow from there to the reading. Each arrow has its value with its
    sign, so that the three values on the scale read as a sum.
    """
    expected = marked.true_rate + TURN_BIAS
    true_y, expected_y, reading_y = (origin.y + turn_detail_y(rate, marked)
                                     for rate in (marked.true_rate, expected, marked.reading))
    scale_x = origin.x + TURN_DETAIL_SCALE_X
    lines_end = origin.x + TURN_DETAIL_LINES_END
    bias_x = origin.x + TURN_DETAIL_BIAS_X
    reading_x = origin.x + TURN_DETAIL_READING_X
    figure.rect(origin.x, origin.y, TURN_DETAIL_WIDTH, TURN_DETAIL_HEIGHT, 'detail-box',
                corner_radius=4)
    figure.text(origin.x + 10, origin.y + 18, 'enlarged: the marked reading', 'strong')
    figure.text(origin.x + 10, origin.y + 34, f'{marked_time_label(marked)}, values in rad/s',
                'note')
    figure.path(f'M{scale_x:.1f},{expected_y - 12:.1f} V{true_y + 10:.1f}', 'axis')
    for rate, y in ((marked.true_rate, true_y), (expected, expected_y),
                    (marked.reading, reading_y)):
        figure.path(f'M{scale_x:.1f},{y:.1f} h-4', 'tick')
        figure.text(scale_x - 7, y + 4, f'{rate:.2f}', 'note', 'end')
    figure.path(f'M{scale_x:.1f},{true_y:.1f} H{lines_end:.1f}', 'true-line')
    figure.path(f'M{scale_x:.1f},{expected_y:.1f} H{lines_end:.1f}', 'shifted-line')
    figure.rich_text(lines_end + 6, true_y + 4,
                     at_sample_time((Span('ω', 'variable'), Span('z', 'subscript index'))))
    figure.rich_text(lines_end + 6, expected_y + 4, at_sample_time((Span('μ', 'variable'),)))
    vertical_arrow(figure, bias_x, true_y, expected_y, TurnArrowKind.BIAS)
    figure.rich_text(bias_x + 7, (true_y + reading_y) / 2 + 4,
                     (Span('b', 'variable'),
                      Span(f' = {signed_value_with_decimals(TURN_BIAS, 2)}')))
    vertical_arrow(figure, reading_x, expected_y, reading_y - TURN_DETAIL_READING_RADIUS - 1,
                   TurnArrowKind.NOISE)
    figure.rich_text(reading_x + 8, (expected_y + reading_y) / 2 + 2,
                     NOISE_SPANS + (Span(f' = {signed_value_with_decimals(marked.noise, 2)}'),))
    figure.circle(reading_x, reading_y, TURN_DETAIL_READING_RADIUS, 'marked-reading')
    reading_symbol(figure, reading_x + 10, reading_y + 5,
                   (Span(' = '),) + at_sample_time((Span('μ', 'variable'),)) + (Span(' + '),)
                   + NOISE_SPANS)


def turn_title(marked: TurnSample) -> str:
    """Return the accessible name of the turn figure, the same for both of its layouts."""
    expected = marked.true_rate + TURN_BIAS
    return ('A turn of a robot against time: the true yaw rate, the expected reading, which is '
            'the same curve shifted up by the bias, and the readings scattered around the '
            f'expected reading. At the reading at {marked_time_label(marked)}, an arrow up marks '
            'the bias and an arrow down the noise. An enlarged box shows this reading on its own '
            f'scale: the bias leads from {marked.true_rate:.2f} up to {expected:.2f} rad/s, and '
            f'the noise from there down to the reading at {marked.reading:.2f} rad/s')


def turn_figure(layout: TurnLayout) -> Figure:
    """Return a layout of the drawing of the model's three parts during a turn."""
    samples = turn_samples()
    marked = samples[TURN_MARKED_INDEX]
    figure = Figure(layout.name, turn_title(marked), 0, layout.width, layout.css_class)
    plot = turn_plot(layout)
    add_rate_plot(figure, plot, samples)
    add_marked_reading(figure, layout, marked)
    legend_bottom = draw_legend(figure, TURN_LEGEND, plot.bottom + 62, layout.width,
                                layout.legend_columns)
    if layout.box_beside_plot:
        # At half the plot's height
        origin = DrawingPoint(layout.plot_right + TURN_DETAIL_SPACING,
                              TURN_PLOT_TOP + (TURN_PLOT_HEIGHT - TURN_DETAIL_HEIGHT) / 2)
        figure.height = int(legend_bottom) + 4
    else:
        origin = DrawingPoint((layout.width - TURN_DETAIL_WIDTH) / 2,
                              legend_bottom + TURN_DETAIL_SPACING)
        figure.height = int(origin.y + TURN_DETAIL_HEIGHT) + 4
    add_turn_detail(figure, origin, marked)
    return figure


def write_turn() -> None:
    """Write the turn figure in both layouts, with the example's values in its caption."""
    marked = turn_samples()[TURN_MARKED_INDEX]
    shifted = marked.true_rate + TURN_BIAS
    caption = (
        '<strong>An idealized synthetic example, not a recording of a robot.</strong> A turn at '
        f'{TURN_PEAK:g} rad/s that starts and ends at rest. The bias {BIAS_SYMBOL_HTML} = '
        f"{TURN_BIAS:g} rad/s and the noise model's standard deviation {NOISE_SIGMA_HTML} = "
        f'{TURN_NOISE:g} rad/s are enlarged so that both show, and the synthetic readings have no '
        'output steps. At the time '
        f'{TIME_SYMBOL_HTML} = {marked.seconds:.2f} s, the bias raises the true yaw rate from '
        f'{marked.true_rate:.2f} to {shifted:.2f} rad/s, and the chosen noise '
        f'{NOISE_SYMBOL_HTML} = {signed_value_with_decimals(marked.noise, 2)} rad/s puts the '
        f'marked reading at {marked.reading:.2f} rad/s.')
    write_layout_figure('includes/imu-noise-turn.html',
                        [turn_figure(layout) for layout in TURN_LAYOUTS], caption)


# The bells figure: the turn's readings with the normal distribution of a reading at three
# moments. A drawn bell ends BELL_REACH standard deviations to each side of its middle, and its
# curve has BELL_STEPS_PER_SIGMA points per standard deviation
BELL_REACH = 2.5
BELL_STEPS_PER_SIGMA = 10
BELL_HATCHED_REACH = 1  # the hatched part of a bell, in standard deviations to each side
# The two tabs' labels. With the theme's content.tabs.link, choosing a tab also chooses every
# tab with the same label on the site, so no other tab has these labels
FLAT_BELLS_TAB_LABEL = 'Flat drawing'
SOLID_BELLS_TAB_LABEL = 'Drawing in space'
# The flat drawing: how far a bell reaches to the right at its middle, in px
FLAT_BELL_WIDTH = 28
FLAT_PLOT_TOP = 40  # the key of "more likely" stands above the plot
FLAT_PLOT_HEIGHT = 300
FLAT_RATE_RANGE = (-0.1, 0.8)  # rad/s. Above the turn's bell stand its two lines of text
LIKELY_ARROW_LENGTH = 52  # px
LIKELY_TEXT_OVERHANG = 6  # px


class Bell(NamedTuple):
    """A bell of the bells figure: the time of the turn at which it stands, and its name."""

    seconds: float
    name: str


# The bell of the steady turn stands at the time of the turn figure's marked reading
STEADY_TURN_BELL = Bell(TURN_MARKED_INDEX / SAMPLE_RATE, 'steady turn')
FLAT_BELLS = (Bell(0.1, 'at rest'), STEADY_TURN_BELL, Bell(1.6, 'at rest'))
# The drawing in space shows no bell after the turn: the turn's own bell would hide it. Each
# bell stands 0.6 s before a line of the ground's time, which then runs right above the bell's
# name, or between the two lines of the turn's name
SOLID_BELLS = (Bell(0.15, 'at rest'), Bell(0.4, 'speeding up'), STEADY_TURN_BELL)
# Where a bell's name stands above the bell's top: its baseline, and the baseline of the line
# above it when the name has two lines
BELL_NAME_GAP = 7  # px
BELL_SECOND_LINE_GAP = 24  # px


class ObliquePlot(NamedTuple):
    """A plot seen from the front and from above: yaw rates to the right, time into the drawing.

    A bell stands upright on the plot's ground, at its time.
    """

    origin: DrawingPoint  # where the lowest yaw rate at the time 0 lies
    rate_length: float  # px, of the yaw rates' axis
    time_offset: DrawingPoint  # from the time 0 to the end of the turn, in px
    bell_height: float  # px, of a bell at its middle
    lowest_rate: float  # rad/s
    highest_rate: float  # rad/s

    def at(self, yaw_rate: float, seconds: float, height: float = 0.0) -> DrawingPoint:
        """Return where a yaw rate at a time lies, height bell heights above the ground."""
        rate_share = (yaw_rate - self.lowest_rate) / (self.highest_rate - self.lowest_rate)
        time_share = seconds / sum(TURN_PHASES)
        return DrawingPoint(
            self.origin.x + rate_share * self.rate_length + time_share * self.time_offset.x,
            self.origin.y + time_share * self.time_offset.y - height * self.bell_height)


class FlatBellsLayout(NamedTuple):
    """One of the two layouts of the bells figure's flat drawing."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    legend_columns: int

    def plot(self) -> RatePlot:
        """Return the layout's plot, which ends 10 px left of the drawing's right edge."""
        lowest_rate, highest_rate = FLAT_RATE_RANGE
        return RatePlot(TURN_PLOT_LEFT, FLAT_PLOT_TOP, self.width - 10,
                        FLAT_PLOT_TOP + FLAT_PLOT_HEIGHT, lowest_rate, highest_rate)


class SolidBellsLayout(NamedTuple):
    """One of the two layouts of the bells figure's drawing in space."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    legend_columns: int
    plot: ObliquePlot


FLAT_BELLS_LAYOUTS = (
    FlatBellsLayout('imu-noise-bells-flat', NARROW_LAYOUT, DRAWING_WIDTH, legend_columns=1),
    FlatBellsLayout('imu-noise-bells-flat-wide', WIDE_LAYOUT, WIDE_WIDTH, legend_columns=2),
)
SOLID_RATE_RANGE = (-0.05, 0.8)  # rad/s. The turn's label stands over the ground's right part
SOLID_BELLS_LAYOUTS = (
    SolidBellsLayout('imu-noise-bells-solid', NARROW_LAYOUT, DRAWING_WIDTH, legend_columns=1,
                     plot=ObliquePlot(DrawingPoint(34, 207), 200, DrawingPoint(56, -177), 40,
                                      *SOLID_RATE_RANGE)),
    SolidBellsLayout('imu-noise-bells-solid-wide', WIDE_LAYOUT, WIDE_WIDTH, legend_columns=2,
                     plot=ObliquePlot(DrawingPoint(70, 259), 340, DrawingPoint(104, -231), 58,
                                      *SOLID_RATE_RANGE)),
)


def expected_reading(seconds: float) -> float:
    """Return the turn's expected reading at a time: the true yaw rate plus the bias."""
    return turn_true_rate(seconds) + TURN_BIAS


def bell_density(deviations: float) -> float:
    """Return a normal density at this many standard deviations from its middle.

    The density is in units of its value at the middle, so it is 1 there.
    """
    return math.exp(-deviations ** 2 / 2)


def bell_deviations(reach: float) -> List[float]:
    """Return the standard deviations from −reach to reach at which a bell's curve has a point."""
    steps = round(reach * BELL_STEPS_PER_SIGMA)
    return [step / BELL_STEPS_PER_SIGMA for step in range(-steps, steps + 1)]


def marked_deviations(marked: TurnSample) -> float:
    """Return how many standard deviations the marked reading lies from its expected reading."""
    return marked.noise / TURN_NOISE


def hatch_id(figure: Figure) -> str:
    """Return the ID of a drawing's hatch pattern."""
    return hatch_pattern_id(figure.name)


def add_hatch_pattern(figure: Figure, css_prefix: str) -> None:
    """Add a drawing's hatch pattern, with the CSS classes prefix-ground and prefix-stroke."""
    figure.elements.append(hatch_pattern(figure.name, css_prefix))


def add_hatched_path(figure: Figure, commands: str) -> None:
    """Add a closed path that the drawing's hatch pattern fills."""
    figure.elements.append(f'<path d="{commands}" fill="url(#{hatch_id(figure)})"/>')


def marked_reading_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of the marked reading: its dot with the outline."""
    figure.circle(x + TRACE_LEGEND_SWATCH_WIDTH / 2, y - 4, TURN_MARKED_RADIUS, 'marked-reading')


def hatch_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of the hatched part of a bell: a hatched swatch."""
    figure.elements.append(
        f'<rect class="hatch-swatch" x="{x + 2:.1f}" y="{y - 10:.1f}" '
        f'width="{TRACE_LEGEND_SWATCH_WIDTH - 4:.1f}" height="11.0" rx="0" '
        f'fill="url(#{hatch_id(figure)})"/>')


def bells_legend(marked: TurnSample) -> Tuple[LegendEntry, ...]:
    """Return the legend of both drawings of the bells figure."""
    deviations = marked_deviations(marked)
    side = 'below' if deviations < 0 else 'above'
    sigma = Span('σ', 'variable')
    return TURN_LEGEND + (
        LegendEntry(marked_reading_mark,
                    (Span(f'the marked reading, {abs(deviations):g}'), sigma, Span(f' {side} '))
                    + expected_reading_spans()),
        LegendEntry(hatch_mark,
                    (Span('within ± '), sigma, Span(' of ')) + expected_reading_spans()),
    )


def spread_interval_spans(seconds: float) -> Tuple[Span, ...]:
    """Return the label of the hatched interval at a time, such as ± σ: 0.57–0.63 rad/s."""
    middle = expected_reading(seconds)
    reach = BELL_HATCHED_REACH * TURN_NOISE
    return (Span('± '), Span('σ', 'variable'),
            Span(f': {middle - reach:.2f}–{middle + reach:.2f} rad/s'))


def flat_bell_points(plot: RatePlot, bell: Bell, reach: float) -> List[DrawingPoint]:
    """Return the points of a flat bell's curve up to reach standard deviations.

    The bell lies on its side: its straight edge stands at its time, and its curve reaches to
    the right, the farthest at the expected reading. The points run from the lowest yaw rate up.
    """
    middle = expected_reading(bell.seconds)
    return [DrawingPoint(plot.x(bell.seconds) + FLAT_BELL_WIDTH * bell_density(deviations),
                         plot.y(middle + deviations * TURN_NOISE))
            for deviations in bell_deviations(reach)]


def flat_bell_area(plot: RatePlot, bell: Bell, reach: float) -> str:
    """Return the closed path between a flat bell's straight edge and its curve."""
    points = flat_bell_points(plot, bell, reach)
    edge_x = plot.x(bell.seconds)
    corners = [DrawingPoint(edge_x, points[0].y)] + points + [DrawingPoint(edge_x, points[-1].y)]
    return path_through(corners) + ' z'


def add_flat_bell(figure: Figure, plot: RatePlot, bell: Bell) -> None:
    """Add a bell of the flat drawing: its area, its hatched part, its curve and its edge."""
    figure.path(flat_bell_area(plot, bell, BELL_REACH), 'bell-area')
    add_hatched_path(figure, flat_bell_area(plot, bell, BELL_HATCHED_REACH))
    curve = flat_bell_points(plot, bell, BELL_REACH)
    figure.path(path_through(curve), 'bell-curve')
    figure.path(f'M{plot.x(bell.seconds):.1f},{curve[0].y:.1f} V{curve[-1].y:.1f}', 'bell-edge')


def add_bell_name(figure: Figure, bell: Bell, top: DrawingPoint) -> None:
    """Add a bell's name above the bell's top, and under the turn's name its hatched interval."""
    if bell is STEADY_TURN_BELL:
        figure.text(top.x, top.y - BELL_SECOND_LINE_GAP, bell.name, 'halo', 'middle')
        figure.rich_text(top.x, top.y - BELL_NAME_GAP, spread_interval_spans(bell.seconds),
                         'middle', 'halo')
    else:
        figure.text(top.x, top.y - BELL_NAME_GAP, bell.name, 'halo', 'middle')


def add_flat_bell_names(figure: Figure, plot: RatePlot) -> None:
    """Add each flat bell's name above the middle of the bell's reach."""
    for bell in FLAT_BELLS:
        top = plot.y(expected_reading(bell.seconds) + BELL_REACH * TURN_NOISE)
        add_bell_name(figure, bell, DrawingPoint(plot.x(bell.seconds) + FLAT_BELL_WIDTH / 2, top))


def add_spread_bracket(figure: Figure, plot: RatePlot, bell: Bell) -> None:
    """Add a bracket over one standard deviation to each side, right of a flat bell."""
    middle = expected_reading(bell.seconds)
    reach = BELL_HATCHED_REACH * TURN_NOISE
    x = plot.x(bell.seconds) + FLAT_BELL_WIDTH + 6
    top, bottom = plot.y(middle + reach), plot.y(middle - reach)
    figure.path(f'M{x - 3:.1f},{top:.1f} H{x:.1f} V{bottom:.1f} H{x - 3:.1f}', 'spread-bracket')
    figure.rich_text(x + 4, plot.y(middle) + 4, (Span('± '), Span('σ', 'variable')),
                     css_class='halo')


def add_likely_key(figure: Figure, tip: DrawingPoint, upward: bool) -> None:
    """Add the key of a bell's reach: an arrow that ends at tip, with "more likely" under it.

    The arrow points to the right, or up with upward. The text ends LIKELY_TEXT_OVERHANG px
    right of the arrow, where the drawing's right edge leaves room for it.
    """
    text_end = tip.x + LIKELY_TEXT_OVERHANG
    if upward:
        start_y = tip.y + LIKELY_ARROW_LENGTH
        figure.path(f'M{tip.x:.1f},{start_y:.1f} V{tip.y + 5:.1f}', 'likely-line')
        figure.path(arrow_head(tip.x, tip.y, 0, -1), 'likely-head')
        figure.text(text_end, start_y + 14, 'more likely', '', 'end')
    else:
        figure.path(f'M{tip.x - LIKELY_ARROW_LENGTH:.1f},{tip.y:.1f} H{tip.x - 5:.1f}',
                    'likely-line')
        figure.path(arrow_head(tip.x, tip.y, 1, 0), 'likely-head')
        figure.text(text_end, tip.y + 15, 'more likely', '', 'end')


def bells_title(drawing: str, bells: Sequence[Bell], marked: TurnSample) -> str:
    """Return the accessible name of a drawing of the bells figure."""
    names = listed([f'{bell.name} at {bell.seconds:g} s' for bell in bells])
    return (f'The readings of the turn {drawing}, with a bell around the expected reading at '
            f'three times: {names}. Each bell has the same width, the standard deviation '
            f'{TURN_NOISE:g} rad/s. The marked reading at {marked_time_label(marked)} lies '
            f'{abs(marked_deviations(marked)):g} standard deviations from the middle of its bell')


def flat_bells_figure(layout: FlatBellsLayout) -> Figure:
    """Return a layout of the flat drawing: each bell lies on its side in the turn's plot."""
    samples = turn_samples()
    marked = samples[TURN_MARKED_INDEX]
    plot = layout.plot()
    figure = Figure(layout.name, bells_title('against time', FLAT_BELLS, marked), 0,
                    layout.width, layout.css_class)
    add_hatch_pattern(figure, 'hatch')
    add_rate_plot(figure, plot, samples)
    for bell in FLAT_BELLS:
        add_flat_bell(figure, plot, bell)
    add_spread_bracket(figure, plot, STEADY_TURN_BELL)
    add_flat_bell_names(figure, plot)
    figure.circle(plot.x(marked.seconds), plot.y(marked.reading), TURN_MARKED_RADIUS,
                  'marked-reading')
    add_likely_key(figure, DrawingPoint(plot.right - LIKELY_TEXT_OVERHANG, 10), upward=False)
    legend_bottom = draw_legend(figure, bells_legend(marked), plot.bottom + 62, layout.width,
                                layout.legend_columns)
    figure.height = int(legend_bottom) + 4
    return figure


def solid_bell_points(plot: ObliquePlot, bell: Bell, reach: float) -> List[DrawingPoint]:
    """Return the points of an upright bell's curve up to reach standard deviations.

    The bell stands on the ground at its time and is highest over the expected reading. The
    points run from the lowest yaw rate up.
    """
    middle = expected_reading(bell.seconds)
    return [plot.at(middle + deviations * TURN_NOISE, bell.seconds, bell_density(deviations))
            for deviations in bell_deviations(reach)]


def solid_bell_foot(plot: ObliquePlot, bell: Bell, reach: float) -> List[DrawingPoint]:
    """Return the two ends of an upright bell's foot line, reach standard deviations out."""
    middle = expected_reading(bell.seconds)
    return [plot.at(middle + side * reach * TURN_NOISE, bell.seconds) for side in (-1, 1)]


def solid_bell_area(plot: ObliquePlot, bell: Bell, reach: float) -> str:
    """Return the closed path between an upright bell's foot line and its curve."""
    low, high = solid_bell_foot(plot, bell, reach)
    return path_through([low] + solid_bell_points(plot, bell, reach) + [high]) + ' z'


def add_solid_bell(figure: Figure, plot: ObliquePlot, bell: Bell) -> None:
    """Add an upright bell: its area, its hatched part, its curve, its foot line and its name."""
    figure.path(solid_bell_area(plot, bell, BELL_REACH), 'bell-area')
    add_hatched_path(figure, solid_bell_area(plot, bell, BELL_HATCHED_REACH))
    figure.path(path_through(solid_bell_points(plot, bell, BELL_REACH)), 'bell-curve')
    figure.path(path_through(solid_bell_foot(plot, bell, BELL_REACH)), 'bell-edge')
    add_bell_name(figure, bell, plot.at(expected_reading(bell.seconds), bell.seconds, 1))


def add_ground(figure: Figure, plot: ObliquePlot) -> None:
    """Add the ground of the drawing in space: its outline, its lines and the axes' names."""
    duration = sum(TURN_PHASES)
    low, high = plot.lowest_rate, plot.highest_rate
    corners = [plot.at(low, 0), plot.at(high, 0), plot.at(high, duration), plot.at(low, duration)]
    figure.path(path_through(corners) + ' z', 'ground')
    for rate in TURN_RATE_TICKS:
        front = plot.at(rate, 0)
        figure.path(path_through([front, plot.at(rate, duration)]), 'level')
        figure.text(front.x, front.y + 16, f'{rate:g}', 'note', 'middle')
    for tenths in range(0, round(duration * 10) + 1, TURN_TICK_TENTHS):
        left = plot.at(low, tenths / 10)
        figure.path(path_through([left, plot.at(high, tenths / 10)]), 'ground-line')
        figure.text(left.x - 5, left.y + 4, f'{tenths / 10:g}', 'note', 'end')
    front_middle = plot.at((low + high) / 2, 0)
    figure.text(front_middle.x, front_middle.y + 34, 'yaw rate in rad/s', 'note', 'middle')
    far_left = plot.at(low, duration)
    figure.rich_text(4, far_left.y + 10, (Span('time '), Span('t', 'variable'), Span(' in s')),
                     css_class='note')


def add_ground_readings(figure: Figure, plot: ObliquePlot,
                        samples: Sequence[TurnSample]) -> None:
    """Add the two curves and the readings on the ground of the drawing in space."""
    steps = round(sum(TURN_PHASES) * 100)
    for offset, css_class in ((0.0, 'true-line'), (TURN_BIAS, 'shifted-line')):
        figure.path(path_through([plot.at(turn_true_rate(step / 100) + offset, step / 100)
                                  for step in range(steps + 1)]), css_class)
    for sample in samples:
        point = plot.at(sample.reading, sample.seconds)
        figure.circle(point.x, point.y, TURN_READING_RADIUS, 'reading')


def solid_bells_figure(layout: SolidBellsLayout) -> Figure:
    """Return a layout of the drawing in space: each bell stands upright at its time."""
    samples = turn_samples()
    marked = samples[TURN_MARKED_INDEX]
    plot = layout.plot
    figure = Figure(layout.name, bells_title('on a ground of yaw rate and time', SOLID_BELLS,
                                             marked), 0, layout.width, layout.css_class)
    add_hatch_pattern(figure, 'hatch')
    add_ground(figure, plot)
    add_ground_readings(figure, plot, samples)
    # From the back to the front, so that a nearer bell covers a farther one
    for bell in sorted(SOLID_BELLS, key=lambda bell: -bell.seconds):
        add_solid_bell(figure, plot, bell)
    marked_point = plot.at(marked.reading, marked.seconds)
    figure.circle(marked_point.x, marked_point.y, TURN_MARKED_RADIUS, 'marked-reading')
    front_right = plot.at(plot.highest_rate, 0)
    add_likely_key(figure, DrawingPoint(layout.width - 4 - LIKELY_TEXT_OVERHANG,
                                        front_right.y - 12 - LIKELY_ARROW_LENGTH), upward=True)
    legend_bottom = draw_legend(figure, bells_legend(marked), front_right.y + 60, layout.width,
                                layout.legend_columns)
    figure.height = int(legend_bottom) + 4
    return figure


def layout_block(layouts: Sequence[Figure], caption: str) -> str:
    """Return the HTML of a figure with a narrow and a wide layout and its caption.

    The figure stands in the block whose width decides which layout shows, as the one that
    write_layout_parts() writes.
    """
    figure = figure_element([layout.svg() for layout in layouts], caption,
                            f'{FIGURE_CLASSES} lv-layouts')
    return f'<div class="{LAYOUT_SPACE}">\n{figure}\n</div>'


def flat_bells_caption(marked: TurnSample) -> str:
    """Return the caption of the flat drawing, with the example's values."""
    steady = expected_reading(STEADY_TURN_BELL.seconds)
    reach = BELL_HATCHED_REACH * TURN_NOISE
    return (
        "<strong>The turn figure's synthetic example, with a bell at three moments.</strong> "
        'A bell is the normal distribution that the example assumes for a reading at that '
        f'moment. Its middle lies on the expected reading {EXPECTED_READING_HTML}, and its '
        f'standard deviation is {NOISE_SIGMA_HTML} = {TURN_NOISE:g} rad/s at every moment, so '
        "all bells are equally wide. A bell's straight edge stands at its moment on the time "
        'axis. The farther the bell reaches to the right at a yaw rate, the more likely a '
        'reading near that yaw rate is. The hatched part spans one standard deviation to each '
        f'side of the middle, in the steady turn from {steady - reach:.2f} to '
        f'{steady + reach:.2f} rad/s. The marked reading of {marked.reading:.2f} rad/s lies '
        f'{abs(marked_deviations(marked)):g} standard deviations below the middle.')


def solid_bells_caption() -> str:
    """Return the caption of the drawing in space."""
    return (
        '<strong>The same synthetic example, with the time running into the drawing.</strong> '
        'The readings and the two lines lie on the ground. Each bell stands upright at its '
        'moment, like the bell of the simulated IMU above: the higher the bell over a yaw '
        'rate, the more likely a reading near that yaw rate is. The bell moves with the '
        f'expected reading {EXPECTED_READING_HTML} and keeps its width, the standard deviation '
        f'{NOISE_SIGMA_HTML} = {TURN_NOISE:g} rad/s. The hatched part spans one standard '
        'deviation to each side of the middle.')


def bells_tabs() -> List[Tab]:
    """Return the two tabs of the bells figure: the flat drawing, then the drawing in space."""
    marked = turn_samples()[TURN_MARKED_INDEX]
    return [
        Tab(FLAT_BELLS_TAB_LABEL,
            layout_block([flat_bells_figure(layout) for layout in FLAT_BELLS_LAYOUTS],
                         flat_bells_caption(marked))),
        Tab(SOLID_BELLS_TAB_LABEL,
            layout_block([solid_bells_figure(layout) for layout in SOLID_BELLS_LAYOUTS],
                         solid_bells_caption())),
    ]


def write_bells() -> None:
    """Write the bells figure: a set of two tabs, each with a drawing in both layouts."""
    rules = FIGURE_RULES + BELLS_RULES + LAYOUT_RULES
    with open('includes/imu-noise-bells.html', 'w', encoding='utf-8') as include:
        include.write(f'{INCLUDE_COMMENT}\n{style_element(rules)}\n'
                      f'{tab_set("bells", "lv-bells-tabs", bells_tabs())}\n')


def deviation_arrow(figure: Figure, center_x: float, x: float, y: float, label: str) -> None:
    """Add a dashed arrow from a center's line to a reading's x position, with its label above.

    The arrow starts with a small dot DEVIATION_GAP beside the line, so that two arrows to both
    sides of the line don't read as one arrow through it.
    """
    direction = 1 if x > center_x else -1
    start_x = center_x + direction * figure.fixed(DEVIATION_GAP)
    figure.circle(start_x, y, DEVIATION_START_RADIUS, 'deviation-head')
    figure.path(f'M{start_x:.1f},{y} H{x - direction * figure.fixed(6):.1f}', 'deviation-line')
    figure.path(arrow_head(x - direction * figure.fixed(1), y, direction, 0), 'deviation-head')
    figure.text((center_x + x) / 2, y - 6, label, 'strong', 'middle')


def reading_mean_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of one of the three readings: its dot."""
    figure.circle(x + TRACE_LEGEND_SWATCH_WIDTH / 2, y - 4, READING_DOT_RADIUS - 1, 'reading-dot')


def deviation_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of a deviation: a dashed arrow."""
    end_x = x + TRACE_LEGEND_SWATCH_WIDTH
    figure.path(f'M{x:.1f},{y - 4} H{end_x - 6:.1f}', 'deviation-line')
    figure.path(arrow_head(end_x, y - 4, 1, 0), 'deviation-head')


THREE_READINGS_LEGEND = (
    LegendEntry(reading_mean_mark, (Span('reading'),)),
    LegendEntry(mean_mark, (Span('sample mean'),)),
    LegendEntry(deviation_mark, (Span('deviation from the sample mean'),)),
)


class ReadingsLayout(NamedTuple):
    """One of the two layouts of the figure of the three readings."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    pixels_per_step: float
    # Whether the drawing has each reading in rad/s under it, and a legend. The narrow layout
    # leaves both to the caption
    has_details: bool


READINGS_LAYOUTS = (
    ReadingsLayout('imu-noise-three-readings', NARROW_LAYOUT, DRAWING_WIDTH, 100,
                   has_details=False),
    ReadingsLayout('imu-noise-three-readings-wide', WIDE_LAYOUT, WIDE_WIDTH, 170,
                   has_details=True),
)
READINGS_LEGEND_COLUMNS = 2  # in the wide layout. The longest entry needs half its width
READINGS_AXIS_Y = 118
READINGS_ARROW_Y = READINGS_AXIS_Y - 44


def rate_text(steps: int) -> str:
    """Return a reading of a number of output steps in rad/s, rounded unless it is zero."""
    return '0 rad/s' if steps == 0 else f'≈ {steps * GYROSCOPE_STEP:.5f} rad/s'


def add_reading(figure: Figure, x: float, number: int, steps: int) -> None:
    """Add one of the readings on the axis: its dot, and under it its symbol and its value."""
    figure.circle(x, READINGS_AXIS_Y, READING_DOT_RADIUS, 'reading-dot')
    reading_symbol(figure, x - READING_LABEL_REACH, READINGS_AXIS_Y + 24,
                   (Span(f' = {steps_label(steps)}'),), index=str(number))


def three_readings_title() -> str:
    """Return the accessible name of the figure of the three readings, for both layouts."""
    readings = listed([steps_in_words(steps) for steps in YAW_RATES_ONE_STEP_APART])
    mean_steps = round(statistics.fmean(YAW_RATES_ONE_STEP_APART))
    return (f'Three yaw-rate readings as dots on an axis: {readings}. A solid line marks their '
            f'sample mean, {NUMBER_WORDS[mean_steps]} step. A dashed arrow leads from the line '
            'to each outer reading, which deviates from the sample mean by one step. The middle '
            'reading lies on the line, with the deviation 0')


def three_readings_figure(layout: ReadingsLayout) -> Figure:
    """Return a layout of three readings one step apart, their sample mean and deviations."""
    mean_steps = statistics.fmean(YAW_RATES_ONE_STEP_APART)
    figure = Figure(layout.name, three_readings_title(), READINGS_AXIS_Y + 34, layout.width,
                    layout.css_class)
    mean_x = layout.width / 2
    positions = [mean_x + (steps - mean_steps) * layout.pixels_per_step
                 for steps in YAW_RATES_ONE_STEP_APART]
    figure.path(f'M{positions[0] - 40:.1f},{READINGS_AXIS_Y} H{positions[-1] + 40:.1f}', 'axis')
    figure.text(mean_x, 13, 'sample mean', '', 'middle')
    mean_symbol(figure, mean_x - MEAN_SYMBOL_WIDTH / 2, 36,
                (Span(f' = {steps_label(round(mean_steps))}'),), 'strong')
    figure.path(f'M{mean_x:.1f},44 V{READINGS_AXIS_Y + 8}', 'mean-line')
    for x, steps in zip(positions, YAW_RATES_ONE_STEP_APART):
        deviation = round(steps - mean_steps)
        if deviation == 0:
            figure.text(x + 9, READINGS_AXIS_Y - 14, 'deviation 0', 'strong')
            continue
        figure.path(f'M{x:.1f},{READINGS_ARROW_Y + 6} V{READINGS_AXIS_Y - READING_DOT_RADIUS - 3}',
                    'connector')
        sign = '−' if deviation < 0 else '+'
        deviation_arrow(figure, mean_x, x, READINGS_ARROW_Y,
                        f'deviation {sign}{steps_label(abs(deviation))}')
    for number, (x, steps) in enumerate(zip(positions, YAW_RATES_ONE_STEP_APART), start=1):
        add_reading(figure, x, number, steps)
        if layout.has_details:
            figure.text(x, READINGS_AXIS_Y + 42, rate_text(steps), 'note', 'middle')
    if layout.has_details:
        legend_bottom = draw_legend(figure, THREE_READINGS_LEGEND, READINGS_AXIS_Y + 70,
                                    layout.width, READINGS_LEGEND_COLUMNS)
        figure.height = int(legend_bottom) + 4
    return figure


def write_three_readings() -> None:
    """Write the figure of the worked example, in both layouts."""
    deviations = listed([signed_steps_label(round(steps - statistics.fmean(
        YAW_RATES_ONE_STEP_APART))) for steps in YAW_RATES_ONE_STEP_APART])
    write_layout_figure(
        'includes/imu-noise-three-readings.html',
        [three_readings_figure(layout) for layout in READINGS_LAYOUTS],
        f'Three readings, one output step Δ = {GYROSCOPE_STEP_TEXT} apart. Dots are readings and '
        'the solid line is their sample mean. Each '
        f"dashed arrow is a reading's deviation from the sample mean: {deviations}.")


# The figure of the squares: the three readings twice, with the squared deviations from two
# centers as squares. The rules are those of this figure alone. A square is hatched and
# outlined, and the line of the expected reading is dashed, so that neither needs its color
SQUARES_RULES = (
    ('.lv-noise .lv-fig .square-hatch-ground', 'fill:var(--lv-wheels);fill-opacity:.13;'
                                               'stroke:none'),
    ('.lv-noise .lv-fig .square-hatch-stroke', 'fill:none;stroke:var(--lv-wheels);'
                                               'stroke-width:1.1;stroke-opacity:.6'),
    ('.lv-noise .lv-fig .squared', 'stroke:var(--lv-wheels);stroke-width:1.6'),
    ('.lv-noise .lv-fig .expected-line', f'fill:none;stroke:{FG};stroke-width:2;'
                                         'stroke-dasharray:6 4'),
    ('.lv-noise .lv-fig .sum', 'font-weight:700;font-size:14px'),
)
SQUARES_PANEL_WIDTH = 270
SQUARES_PIXELS_PER_STEP = 84  # of the axis and of the squares' sides: one scale for both
SQUARES_AXIS_Y = 88  # from a panel's top
SQUARES_TOP = 126  # where a panel's largest square has its top edge
SQUARES_GAP = 24  # between two squares, for the plus sign
SQUARES_SUM_SPACE = 40  # under the squares, for the sum
ZERO_WIDTH = 14  # the room that a deviation of 0 takes in the row of squares, for its "0"
# A square at least this large has its area written inside it. A smaller one has it above
SQUARE_LABEL_INSIDE = 60
# The second center: an example of an expected reading that isn't the sample mean, in steps
EXPECTED_READING_EXAMPLE = 0.5


def half_steps_label(steps: float, signed: bool = False) -> str:
    """Return a whole or half number of output steps, such as Δ/2, −Δ/2, +3Δ/2 or Δ.

    With signed, a positive number has a plus sign.
    """
    halves = round(2 * steps)
    if halves % 2 == 0:
        return signed_steps_label(halves // 2) if signed else steps_label(halves // 2)
    sign = '−' if halves < 0 else '+' if signed else ''
    return f'{sign}{"" if abs(halves) == 1 else abs(halves)}Δ/2'


def squared_deviations(center: float) -> List[float]:
    """Return the three readings' squared deviations from a center, all in output steps."""
    return [(steps - center) ** 2 for steps in YAW_RATES_ONE_STEP_APART]


def area_label(squared_steps: float) -> str:
    """Return a squared deviation in squared output steps, such as 0, Δ² or 0.25 Δ²."""
    if squared_steps == 0:
        return '0'
    return 'Δ²' if squared_steps == 1 else f'{squared_steps:g} Δ²'


class SquaresPanel(NamedTuple):
    """One of the two panels of the figure of the squares: the center of its deviations."""

    center: float  # in output steps
    title: str
    line_class: str  # the CSS class of the center's line

    def squares_height(self) -> float:
        """Return the height of the panel's largest square, in px."""
        return math.sqrt(max(squared_deviations(self.center))) * SQUARES_PIXELS_PER_STEP

    def height(self) -> float:
        """Return the panel's height with its row of squares and their sum, in px."""
        return SQUARES_TOP + self.squares_height() + SQUARES_SUM_SPACE


SAMPLE_MEAN_STEPS = statistics.fmean(YAW_RATES_ONE_STEP_APART)
SQUARES_PANELS = (
    SquaresPanel(SAMPLE_MEAN_STEPS, f'from the sample mean {half_steps_label(SAMPLE_MEAN_STEPS)}',
                 'mean-line'),
    SquaresPanel(EXPECTED_READING_EXAMPLE,
                 f'from an expected reading of {half_steps_label(EXPECTED_READING_EXAMPLE)}',
                 'expected-line'),
)


class SquaresLayout(NamedTuple):
    """One of the two layouts of the figure of the squares."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    side_by_side: bool  # the two panels beside each other. Otherwise the second one below

    def panel_origins(self) -> List[DrawingPoint]:
        """Return where each panel has its top left corner."""
        if self.side_by_side:
            return [DrawingPoint(index * self.width / len(SQUARES_PANELS), 0)
                    for index in range(len(SQUARES_PANELS))]
        left = (self.width - SQUARES_PANEL_WIDTH) / 2
        tops = [sum(panel.height() for panel in SQUARES_PANELS[:index])
                for index in range(len(SQUARES_PANELS))]
        return [DrawingPoint(left, top) for top in tops]

    def squares_base(self, panel: SquaresPanel) -> float:
        """Return the y of the squares' lower edges in a panel, from the panel's top.

        Panels side by side have their squares on one line, so that their sums stand side by
        side too.
        """
        panels = SQUARES_PANELS if self.side_by_side else (panel,)
        return SQUARES_TOP + max(shown.squares_height() for shown in panels)

    def height(self) -> int:
        """Return the drawing's height."""
        if self.side_by_side:
            return round(max(panel.height() for panel in SQUARES_PANELS))
        return round(sum(panel.height() for panel in SQUARES_PANELS))


SQUARES_LAYOUTS = (
    SquaresLayout('imu-noise-squares', NARROW_LAYOUT, DRAWING_WIDTH, side_by_side=False),
    SquaresLayout('imu-noise-squares-wide', WIDE_LAYOUT, WIDE_WIDTH, side_by_side=True),
)


def squares_reading_x(origin: DrawingPoint, steps: float) -> float:
    """Return the x of a reading in output steps on a panel's axis."""
    middle = origin.x + SQUARES_PANEL_WIDTH / 2
    return middle + (steps - SAMPLE_MEAN_STEPS) * SQUARES_PIXELS_PER_STEP


def passes_another_reading(deviation: float, deviations: Sequence[float]) -> bool:
    """Return whether a deviation's arrow passes another reading on its way from the center.

    That is the case when another deviation has the same sign and is shorter.
    """
    return any(0 < other / deviation < 1 for other in deviations)


def add_squares_axis(figure: Figure, origin: DrawingPoint, panel: SquaresPanel) -> None:
    """Add a panel's upper part: its title, the readings, the center's line and the deviations.

    An arrow that passes another reading stands above the others, so that no arrow covers
    another one.
    """
    axis_y = origin.y + SQUARES_AXIS_Y
    center_x = squares_reading_x(origin, panel.center)
    first_x, last_x = (squares_reading_x(origin, steps)
                       for steps in (YAW_RATES_ONE_STEP_APART[0], YAW_RATES_ONE_STEP_APART[-1]))
    figure.text(origin.x + SQUARES_PANEL_WIDTH / 2, origin.y + 14, panel.title, 'strong',
                'middle')
    figure.path(f'M{first_x - 30:.1f},{axis_y:.1f} H{last_x + 30:.1f}', 'axis')
    figure.path(f'M{center_x:.1f},{origin.y + 24:.1f} V{axis_y + 8:.1f}', panel.line_class)
    deviations = [steps - panel.center for steps in YAW_RATES_ONE_STEP_APART]
    for steps, deviation in zip(YAW_RATES_ONE_STEP_APART, deviations):
        x = squares_reading_x(origin, steps)
        if deviation != 0:
            height = 44 if passes_another_reading(deviation, deviations) else 22
            deviation_arrow(figure, center_x, x, axis_y - height,
                            half_steps_label(deviation, signed=True))
        figure.circle(x, axis_y, READING_DOT_RADIUS, 'reading-dot')
        figure.text(x, axis_y + 22, steps_label(steps), '', 'middle')


def add_squares_row(figure: Figure, origin: DrawingPoint, panel: SquaresPanel,
                    base: float) -> None:
    """Add a panel's row of squares on the line at base, with plus signs and their sum.

    Each square's side is a deviation's length on the axis' scale. A deviation of 0 has no
    square: a "0" stands in its place.
    """
    areas = squared_deviations(panel.center)
    sides = [math.sqrt(area) * SQUARES_PIXELS_PER_STEP for area in areas]
    widths = [side if side else ZERO_WIDTH for side in sides]
    middle = origin.x + SQUARES_PANEL_WIDTH / 2
    left = middle - (sum(widths) + SQUARES_GAP * (len(widths) - 1)) / 2
    base_y = origin.y + base
    for index, (area, side, width) in enumerate(zip(areas, sides, widths)):
        label_x = left + width / 2
        if side == 0:
            figure.text(label_x, base_y - 6, area_label(area), 'strong', 'middle')
        else:
            figure.elements.append(
                f'<rect class="squared" x="{left:.1f}" y="{base_y - side:.1f}" '
                f'width="{side:.1f}" height="{side:.1f}" rx="0" '
                f'fill="url(#{hatch_id(figure)})"/>')
            label_y = base_y - side / 2 + 4 if side >= SQUARE_LABEL_INSIDE else base_y - side - 6
            figure.text(label_x, label_y, area_label(area), 'strong halo', 'middle')
        if index < len(widths) - 1:
            figure.text(left + width + SQUARES_GAP / 2, base_y - 6, '+', 'strong', 'middle')
        left += width + SQUARES_GAP
    figure.text(middle, base_y + 26, f'sum = {area_label(sum(areas))}', 'sum', 'middle')


def squares_title() -> str:
    """Return the accessible name of the figure of the squares, for both layouts."""
    parts = []
    for panel in SQUARES_PANELS:
        areas = squared_deviations(panel.center)
        squares = listed([area_label(area) for area in areas])
        parts.append(f'{panel.title[0].upper()}{panel.title[1:]}, the squares of the three '
                     f"readings' deviations are {squares}, with the sum "
                     f'{area_label(sum(areas))}')
    return 'The three readings twice, each time with a square for each deviation. ' + '. '.join(
        parts)


def squares_figure(layout: SquaresLayout) -> Figure:
    """Return a layout of the three readings' squared deviations from two centers as squares."""
    figure = Figure(layout.name, squares_title(), layout.height(), layout.width,
                    layout.css_class)
    add_hatch_pattern(figure, 'square-hatch')
    for panel, origin in zip(SQUARES_PANELS, layout.panel_origins()):
        add_squares_axis(figure, origin, panel)
        add_squares_row(figure, origin, panel, layout.squares_base(panel))
    return figure


def write_squares() -> None:
    """Write the figure of the squares, in both layouts."""
    caption = ("Each square's side is a reading's distance to the marked center, its area the "
               'squared deviation. First from the sample mean, then from an expected reading of '
               f'{half_steps_label(EXPECTED_READING_EXAMPLE)}.')
    write_layout_parts('includes/imu-noise-squares.html',
                       [squares_figure(layout).svg() for layout in SQUARES_LAYOUTS], caption,
                       FIGURE_RULES + SQUARES_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


# The figure of one correction of the EKF, in "What the EKF does with a variance". The rules
# are those of this figure alone. The bell of the corrected estimate is dashed, the names of
# the bells stand at them, and the wide bell is low and the narrow one high, so that no bell
# is told from another by its color alone
CORRECTION_RULES = (
    ('.lv-noise .lv-fig .prediction-area', 'fill:var(--lv-wheels);fill-opacity:.13;stroke:none'),
    ('.lv-noise .lv-fig .prediction-bell', 'fill:none;stroke:var(--lv-wheels);stroke-width:1.8'),
    ('.lv-noise .lv-fig .measurement-area', 'fill:var(--lv-imu);fill-opacity:.16;stroke:none'),
    ('.lv-noise .lv-fig .measurement-bell', 'fill:none;stroke:var(--lv-imu);stroke-width:1.8'),
    ('.lv-noise .lv-fig .corrected-bell', 'fill:none;stroke:var(--lv-estimate);'
                                          'stroke-width:2.2;stroke-dasharray:6 4'),
    ('.lv-noise .lv-fig .wheels-center', 'fill:none;stroke:var(--lv-wheels);stroke-width:1.4'),
    ('.lv-noise .lv-fig .imu-center', 'fill:none;stroke:var(--lv-imu);stroke-width:2.2'),
    ('.lv-noise .lv-fig .corrected-center', 'fill:none;stroke:var(--lv-estimate);'
                                            'stroke-width:1.8;stroke-dasharray:6 4'),
    ('.lv-noise .lv-fig .move-line', f'fill:none;stroke:{FG};stroke-width:1.6'),
    ('.lv-noise .lv-fig .move-head,.lv-noise .lv-fig .move-start', f'fill:{FG};stroke:none'),
    ('.lv-noise .lv-fig .inset-box', f'fill:{BG};stroke:{FG_LIGHT};stroke-width:1'),
    # An exponent is raised and smaller than its base, but large enough for its minus sign
    ('.lv-noise .lv-fig .exponent', f'font-size:{EXPONENT_FONT_SIZE}px'),
)
CORRECTION_PLOT_TOP = 30
CORRECTION_PLOT_BASE = 270
CORRECTION_MARGIN = 14  # px from the drawing's left and right edge to the ends of the axis
CORRECTION_MOVE_HEIGHT = 62  # px above the axis, where the arrow of the correction runs
CORRECTION_LEGEND_ENTRY_HEIGHT = 42
CORRECTION_LEGEND_LINE_HEIGHT = 19  # from an entry's first line to its line with an exponent
INSET_LINE_MARGIN = 16  # px from the inset's left and right edge to its two lines
BELL_REACH_IN_SIGMAS = 4  # a drawn bell ends this many standard deviations from its middle
BELL_CURVE_STEPS = 240


class Estimate(NamedTuple):
    """A value of the filter's example with its variance, in rad/s and (rad/s)²."""

    value: Fraction
    variance: Fraction

    def density(self, rate: float) -> float:
        """Return the height of the estimate's normal bell at a yaw rate."""
        variance = float(self.variance)
        return (math.exp(-(rate - float(self.value)) ** 2 / (2 * variance))
                / math.sqrt(2 * math.pi * variance))


# The firmware's angular_velocity_variance, in (rad/s)^2:
# diffbot_firmware/lib/config/diffbot_base_config.h, line 75, at the commit that mkdocs.yml pins
# as imu_noise_src_url
FIRMWARE_ANGULAR_VELOCITY_VARIANCE = Fraction(4, 10000)
# The example of the page's section: the wheel odometry's yaw rate plays the prediction, and
# the IMU's is the measurement. The two yaw rates are example values. The two variances are
# settings: the last value of the drive controller's twist_covariance_diagonal, and the
# firmware's angular_velocity_variance
CORRECTION_PREDICTION = Estimate(Fraction(50, 100), Fraction(3, 100))
CORRECTION_MEASUREMENT = Estimate(Fraction(46, 100), FIRMWARE_ANGULAR_VELOCITY_VARIANCE)


def kalman_gain(prediction: Estimate, measurement: Estimate) -> Fraction:
    """Return the share of the way to the measurement that a correction moves the estimate."""
    return prediction.variance / (prediction.variance + measurement.variance)


def corrected_estimate(prediction: Estimate, measurement: Estimate) -> Estimate:
    """Return the estimate after the correction of a prediction with a measurement."""
    gain = kalman_gain(prediction, measurement)
    return Estimate(prediction.value + gain * (measurement.value - prediction.value),
                    (1 - gain) * prediction.variance)


def fraction_text(fraction: Fraction) -> str:
    """Return a fraction as its numerator over its denominator, such as 75/76."""
    return f'{fraction.numerator}/{fraction.denominator}'


class CorrectionLayout(NamedTuple):
    """One of the two layouts of the figure of the correction."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    first_rate: float  # rad/s, at the axis' left end
    last_rate: float  # rad/s, at the axis' right end
    inset: Box  # the enlarged part, in the corner over the prediction's low bell
    inset_title: Sequence[str]  # the lines of the inset's title
    legend_columns: int

    def x(self, rate: float) -> float:
        """Return the x position of a yaw rate on the axis."""
        left, right = CORRECTION_MARGIN, self.width - CORRECTION_MARGIN
        return left + (rate - self.first_rate) / (self.last_rate - self.first_rate) * (
            right - left)


CORRECTION_LAYOUTS = (
    CorrectionLayout('imu-noise-ekf-correction', NARROW_LAYOUT, DRAWING_WIDTH, 0.2, 0.8,
                     Box(170, 26, 126, 112), ('inset: the gap to', "the IMU's value"),
                     legend_columns=1),
    CorrectionLayout('imu-noise-ekf-correction-wide', WIDE_LAYOUT, WIDE_WIDTH, 0.1, 0.9,
                     Box(344, 26, 190, 98), ("inset: the gap to the IMU's value",),
                     legend_columns=2),
)


def correction_y(density: float, peak: float) -> float:
    """Return the y position of a bell's height, for the height of the highest bell's peak."""
    return CORRECTION_PLOT_BASE - density / peak * (CORRECTION_PLOT_BASE - CORRECTION_PLOT_TOP)


def estimate_bell_points(layout: CorrectionLayout, estimate: Estimate,
                         peak: float) -> List[DrawingPoint]:
    """Return the points of an estimate's bell, from its left end on the axis to its right end.

    The bell ends BELL_REACH_IN_SIGMAS standard deviations from its middle, or at the ends of
    the axis.
    """
    reach = BELL_REACH_IN_SIGMAS * math.sqrt(estimate.variance)
    start = max(layout.first_rate, float(estimate.value) - reach)
    stop = min(layout.last_rate, float(estimate.value) + reach)
    rates = [start + (stop - start) * step / BELL_CURVE_STEPS
             for step in range(BELL_CURVE_STEPS + 1)]
    return [DrawingPoint(layout.x(rate), correction_y(estimate.density(rate), peak))
            for rate in rates]


def add_estimate_bell(figure: Figure, layout: CorrectionLayout, estimate: Estimate,
                      peak: float, curve_class: str, area_class: str = '') -> None:
    """Add an estimate's bell: its curve, and with area_class the area between it and the axis."""
    points = estimate_bell_points(layout, estimate, peak)
    if area_class:
        figure.path(path_through([DrawingPoint(points[0].x, CORRECTION_PLOT_BASE)] + points
                                 + [DrawingPoint(points[-1].x, CORRECTION_PLOT_BASE)]) + ' z',
                    area_class)
    figure.path(path_through(points), curve_class)


def variance_markup(variance: Fraction) -> str:
    """Return a variance in (rad/s)² as SVG markup, with a power of ten for a small one.

    A variance below 0.01 is written such as 3.95 · 10⁻⁴: the exponent is raised text of the
    class exponent, with a minus sign instead of a hyphen, and the unit goes on at the
    baseline.
    """
    value = float(variance)
    if value >= 0.01:
        return f'{value:g} (rad/s)²'
    exponent = math.floor(math.log10(value))
    mantissa = f'{value / 10 ** exponent:.3g}'
    raised = f'<tspan class="exponent" dy="-{EXPONENT_RISE}">−{abs(exponent)}</tspan>'
    return f'{mantissa} · 10{raised}<tspan dy="{EXPONENT_RISE}"> (rad/s)²</tspan>'


class CorrectionEntry(NamedTuple):
    """An entry of the correction's legend: a bell's class, its name and its estimate."""

    css_class: str
    name: str
    estimate: Estimate
    decimals: int  # of the estimate's value in rad/s


def add_correction_legend(figure: Figure, layout: CorrectionLayout,
                          entries: Sequence[CorrectionEntry], top: float) -> float:
    """Add the legend of the three bells: each bell's line, its value and its variance.

    Return the y below the legend's last row.
    """
    column_width = (layout.width - 8) / layout.legend_columns
    for index, entry in enumerate(entries):
        x = 4 + index % layout.legend_columns * column_width
        y = top + index // layout.legend_columns * CORRECTION_LEGEND_ENTRY_HEIGHT
        figure.path(f'M{x:.1f},{y - 4:.1f} H{x + TRACE_LEGEND_SWATCH_WIDTH:.1f}', entry.css_class)
        text_x = x + TRACE_LEGEND_SWATCH_WIDTH + 6
        value = f'{float(entry.estimate.value):.{entry.decimals}f}'
        figure.text(text_x, y, f'{entry.name}: {value} rad/s,')
        figure.elements.append(
            f'<text x="{text_x:.1f}" y="{y + CORRECTION_LEGEND_LINE_HEIGHT:.1f}" '
            f'text-anchor="start">variance {variance_markup(entry.estimate.variance)}</text>')
    rows = math.ceil(len(entries) / layout.legend_columns)
    return (top + (rows - 1) * CORRECTION_LEGEND_ENTRY_HEIGHT
            + CORRECTION_LEGEND_LINE_HEIGHT)


def add_correction_axis(figure: Figure, layout: CorrectionLayout) -> None:
    """Add the axis of the yaw rate with a tick and a value every 0.1 rad/s, and its name."""
    base = CORRECTION_PLOT_BASE
    figure.path(f'M{CORRECTION_MARGIN},{base} H{layout.width - CORRECTION_MARGIN}', 'axis')
    for tenths in range(round(layout.first_rate * 10), round(layout.last_rate * 10) + 1):
        x = layout.x(tenths / 10)
        figure.path(f'M{x:.1f},{base} v4', 'tick')
        figure.text(x, base + 17, f'{tenths / 10:.1f}', 'note', 'middle')
    figure.text(layout.width / 2, base + 34, 'yaw rate in rad/s', 'note', 'middle')


def add_correction_move(figure: Figure, layout: CorrectionLayout, prediction: Estimate,
                        corrected: Estimate, gain: Fraction) -> None:
    """Add the arrow from a dot on the prediction's middle to the corrected estimate's line.

    The dashed line of the corrected estimate runs from the axis to the bells' top, and the
    arrow's tip lies on it.
    """
    start_x, end_x = layout.x(float(prediction.value)), layout.x(float(corrected.value))
    y = CORRECTION_PLOT_BASE - CORRECTION_MOVE_HEIGHT
    figure.path(f'M{start_x:.1f},{CORRECTION_PLOT_BASE} V{y}', 'wheels-center')
    figure.path(f'M{end_x:.2f},{CORRECTION_PLOT_BASE} V{CORRECTION_PLOT_TOP - 6}',
                'corrected-center')
    direction = 1 if end_x > start_x else -1
    figure.path(f'M{start_x:.1f},{y} H{end_x - direction * 5:.1f}', 'move-line')
    figure.path(arrow_head(end_x, y, direction, 0), 'move-head')
    figure.circle(start_x, y, 3, 'move-start')
    figure.text(max(start_x, end_x) + 8, y + 4, f'{fraction_text(gain)} of the way', 'halo')


def add_correction_inset(figure: Figure, layout: CorrectionLayout, measurement: Estimate,
                         corrected: Estimate, gain: Fraction) -> None:
    """Add the inset: the measurement's line and the corrected estimate's, far enough apart.

    A double arrow between the two lines has the gap in rad/s and as a share of the way.
    """
    box = layout.inset
    figure.rect(box.x, box.y, box.width, box.height, 'inset-box', corner_radius=3)
    for line, title in enumerate(layout.inset_title):
        figure.text(box.x + 7, box.y + 15 + line * 14, title, 'note')
    axis_y = box.y + box.height - 24
    lines_top = box.y + 12 + len(layout.inset_title) * 14
    measurement_x = box.x + INSET_LINE_MARGIN
    corrected_x = box.x + box.width - INSET_LINE_MARGIN
    figure.path(f'M{box.x + 8:.1f},{axis_y:.1f} H{box.x + box.width - 8:.1f}', 'axis')
    figure.path(f'M{measurement_x:.1f},{axis_y:.1f} V{lines_top:.1f}', 'imu-center')
    figure.path(f'M{corrected_x:.1f},{axis_y:.1f} V{lines_top:.1f}', 'corrected-center')
    figure.text(box.x + 6, axis_y + 15, f'{float(measurement.value):.4f}', 'strong')
    figure.text(box.x + box.width - 6, axis_y + 15, f'{float(corrected.value):.4f}', 'strong',
                'end')
    gap_y = (lines_top + axis_y) / 2 + 2
    figure.path(f'M{measurement_x + 8:.1f},{gap_y:.1f} H{corrected_x - 8:.1f}', 'move-line')
    figure.path(arrow_head(measurement_x + 3, gap_y, -1, 0, 6), 'move-head')
    figure.path(arrow_head(corrected_x - 3, gap_y, 1, 0, 6), 'move-head')
    middle = (measurement_x + corrected_x) / 2
    gap = float(corrected.value - measurement.value)
    figure.text(middle, gap_y - 7, f'{gap:.4f} rad/s', '', 'middle')
    figure.text(middle, gap_y + 15, f'{fraction_text(1 - gain)} of the way', 'note', 'middle')


def correction_title(prediction: Estimate, measurement: Estimate) -> str:
    """Return the accessible name of the figure of the correction, for both layouts."""
    corrected = corrected_estimate(prediction, measurement)
    gain = kalman_gain(prediction, measurement)
    return ('One correction of the yaw rate as three bell curves on an axis in rad/s: the wide, '
            f'low bell of the prediction around {float(prediction.value):.2f}, the narrow, high '
            f'bell of the IMU around {float(measurement.value):.2f}, and the dashed bell of the '
            f'corrected estimate around {float(corrected.value):.4f}, which nearly covers the '
            f"IMU's. An arrow leads from the prediction's middle {fraction_text(gain)} of the "
            "way to the IMU's value, to the dashed line of the corrected estimate")


def ekf_correction_figure(layout: CorrectionLayout) -> Figure:
    """Return a layout of the drawing of one correction: three bells, the move and the inset."""
    prediction, measurement = CORRECTION_PREDICTION, CORRECTION_MEASUREMENT
    corrected = corrected_estimate(prediction, measurement)
    gain = kalman_gain(prediction, measurement)
    peak = corrected.density(float(corrected.value))
    figure = Figure(layout.name, correction_title(prediction, measurement), 0, layout.width,
                    layout.css_class)
    add_estimate_bell(figure, layout, prediction, peak, 'prediction-bell', 'prediction-area')
    add_estimate_bell(figure, layout, measurement, peak, 'measurement-bell', 'measurement-area')
    add_estimate_bell(figure, layout, corrected, peak, 'corrected-bell')
    add_correction_axis(figure, layout)
    add_correction_move(figure, layout, prediction, corrected, gain)
    spike = BELL_REACH_IN_SIGMAS * math.sqrt(measurement.variance) * 0.8
    figure.text(CORRECTION_MARGIN + 2, CORRECTION_PLOT_BASE - 38, 'prediction', 'strong halo')
    figure.text(layout.x(float(measurement.value) - spike), CORRECTION_PLOT_TOP + 50, 'IMU',
                'strong halo', 'end')
    figure.text(layout.x(float(corrected.value) + spike), layout.inset.y + layout.inset.height
                + 22, 'corrected estimate', 'strong halo')
    figure.path(f'M{layout.x(float(corrected.value)) + 4:.1f},{CORRECTION_PLOT_TOP + 6} '
                f'L{layout.inset.x:.1f},{layout.inset.y + 30:.1f}', 'reference')
    add_correction_inset(figure, layout, measurement, corrected, gain)
    entries = (CorrectionEntry('prediction-bell', 'prediction', prediction, 2),
               CorrectionEntry('measurement-bell', 'IMU', measurement, 2),
               CorrectionEntry('corrected-bell', 'corrected estimate', corrected, 4))
    legend_bottom = add_correction_legend(figure, layout, entries, CORRECTION_PLOT_BASE + 62)
    figure.height = int(legend_bottom) + 8
    return figure


def ekf_correction_caption() -> str:
    """Return the caption of the figure of the correction, with the example's values."""
    corrected = corrected_estimate(CORRECTION_PREDICTION, CORRECTION_MEASUREMENT)
    gain = kalman_gain(CORRECTION_PREDICTION, CORRECTION_MEASUREMENT)
    gap = float(corrected.value - CORRECTION_MEASUREMENT.value)
    return ("One correction of the yaw rate. The prediction, the IMU's measurement and the "
            'corrected estimate are drawn as normal bells, and a narrow bell stands for a small '
            f'variance. The corrected estimate moves {fraction_text(gain)} of the way from the '
            "prediction to the IMU's value, to the dashed centerline, and stops "
            f"{gap:.4f} rad/s before the IMU's value, as the inset shows. The two yaw rates are "
            "example values. The two variances are the drive controller's and the firmware's "
            'settings.')


def write_ekf_correction() -> None:
    """Write the figure of one correction of the EKF, in both layouts."""
    write_layout_parts('includes/imu-noise-ekf-correction.html',
                       [ekf_correction_figure(layout).svg() for layout in CORRECTION_LAYOUTS],
                       ekf_correction_caption(), FIGURE_RULES + CORRECTION_RULES, FIGURE_CLASSES,
                       INCLUDE_COMMENT)


def variance_test_figure() -> Figure:
    """Return the drawing of the four values of the sample variance's test."""
    values = VARIANCE_TEST_VALUES
    mean = statistics.fmean(values)
    deviations = listed([signed_value(value - mean) for value in values])
    value_list = listed([f'{value:g}' for value in values])
    figure = Figure('imu-noise-test-variance', f'The {NUMBER_WORDS[len(values)]} values '
                    f'{value_list} on an axis. Their mean is {mean:g}. Their deviations from the '
                    f'mean are {deviations}', 164, DRAWING_WIDTH)
    axis_y, first_x, pixels_per_unit = 96, 48, 68

    def axis_x(value: float) -> float:
        """Return the x position of a value on the axis."""
        return first_x + (value - values[0]) * pixels_per_unit

    figure.path(f'M{first_x - 30},{axis_y} H{axis_x(values[-1]) + 30}', 'axis')
    figure.path(f'M{axis_x(mean):.1f},{axis_y - 66} V{axis_y + 8}', 'mean-line')
    figure.text(axis_x(mean), axis_y - 72, f'mean {mean:g}', 'strong', 'middle')
    for value in values:
        deviation = value - mean
        # The two outer values' arrows above the two inner ones'
        arrow_y = axis_y - (48 if abs(deviation) > 1 else 22)
        deviation_arrow(figure, axis_x(mean), axis_x(value), arrow_y, signed_value(deviation))
        figure.circle(axis_x(value), axis_y, READING_DOT_RADIUS, 'reading-dot')
        figure.text(axis_x(value), axis_y + 22, f'{value:g}', 'strong', 'middle')
        figure.text(axis_x(value), axis_y + 38, f'{deviation ** 2:g}', 'note', 'middle')
    figure.text(axis_x(mean), axis_y + 56, 'the deviations, squared', 'note', 'middle')
    return figure


def write_variance_test() -> None:
    """Write the figure of the sample variance's test."""
    values = VARIANCE_TEST_VALUES
    mean = statistics.fmean(values)
    sum_squared_deviations = sum((value - mean) ** 2 for value in values)
    write_figure(
        'includes/imu-noise-test-variance.html', variance_test_figure(),
        f'The squared deviations add up to {sum_squared_deviations:g}. The sample variance is '
        f'{sum_squared_deviations:g} / ({len(values)} − 1) = {statistics.variance(values):.4f}. '
        f'Dividing by {len(values)} would give {sum_squared_deviations / len(values):g}.')


def interval_x(milliseconds: float, pixels_per_ms: float) -> float:
    """Return the x position of a header stamp on a time axis that starts at 26."""
    return 26 + milliseconds * pixels_per_ms


def numbered_mark(figure: Figure, x: float, y: float, number: int, css_class: str) -> None:
    """Add a stamp's or a step's number in the shared numbered disc around x, y."""
    disc = Drawing()
    disc.number_disc(x, y, number, css_class, 'letter')
    figure.elements.extend(disc.elements)


def add_interval_bracket(figure: Figure, start_x: float, end_x: float, y: float,
                         milliseconds: int) -> None:
    """Add the bracket of an interval between two header stamps, with its length above it.

    An interval longer than LONG_INTERVAL has a bracket of its own color and a bold length.
    """
    is_long = milliseconds > LONG_INTERVAL
    figure.path(f'M{start_x:.1f},{y} H{end_x:.1f} M{start_x:.1f},{y - 3} v6 '
                f'M{end_x:.1f},{y - 3} v6', 'long-interval' if is_long else 'dimension')
    figure.text((start_x + end_x) / 2, y - 6, f'{milliseconds} ms', 'strong' if is_long else '',
                'middle')


def intervals_figure(layout: PlotLayout) -> Figure:
    """Return a layout of the five header stamps on a time axis, with the intervals between."""
    stamps = STAMPS_WITH_ONE_LONG_INTERVAL
    pairs = list(zip(stamps, stamps[1:]))
    regular_lengths = {later - earlier for earlier, later in pairs
                       if later - earlier <= LONG_INTERVAL}
    long_pairs = [(earlier, later) for earlier, later in pairs if later - earlier > LONG_INTERVAL]
    if len(regular_lengths) != 1 or len(long_pairs) != 1:
        raise ValueError('the figure explains equal regular intervals and one long interval')
    regular_count = len(pairs) - 1
    (long_start, long_end), = long_pairs
    figure = Figure(f'imu-noise-test-intervals{layout.name_end}',
                    f'{NUMBER_WORDS[len(stamps)].capitalize()} header '
                    f'stamps on a time axis, at {listed([str(stamp) for stamp in stamps])} ms. '
                    f'{NUMBER_WORDS[regular_count].capitalize()} intervals are '
                    f'{regular_lengths.pop()} ms long. The interval from {long_start} to '
                    f'{long_end} ms is '
                    f'{long_end - long_start} ms long, more than {LONG_INTERVAL} ms', 104,
                    round(DRAWING_WIDTH * layout.stretch), layout.css_class, layout.stretch)
    axis_y, pixels_per_ms = 60, 2.5
    figure.path(f'M12,{axis_y} H{interval_x(stamps[-1], pixels_per_ms) + 14:.1f}', 'axis')
    for earlier, later in zip(stamps, stamps[1:]):
        start, end = (interval_x(stamp, pixels_per_ms) for stamp in (earlier, later))
        add_interval_bracket(figure, start, end, axis_y - 24, later - earlier)
    for number, stamp in enumerate(stamps, start=1):
        x = interval_x(stamp, pixels_per_ms)
        numbered_mark(figure, x, axis_y, number, 'pass-mark')
        figure.text(x, axis_y + 26, str(stamp), 'note', 'middle')
    figure.text(interval_x(stamps[-1], pixels_per_ms) + 14, axis_y + 26, 'ms', 'note')
    return figure


def write_intervals() -> None:
    """Write the figure of the stamps with one long interval."""
    stamps = STAMPS_WITH_ONE_LONG_INTERVAL
    duration = stamps[-1] - stamps[0]
    interval_count = len(stamps) - 1
    write_layout_figure(
        'includes/imu-noise-test-intervals.html',
        [intervals_figure(layout) for layout in PLOT_LAYOUTS],
        f'<code>STAMPS_WITH_ONE_LONG_INTERVAL</code>: {len(stamps)} header stamps, '
        f'{interval_count} intervals in {duration} ms. The rate is {interval_count} / '
        f'{duration / 1000:g} s = {interval_count / (duration / 1000):.1f} Hz. One interval is '
        f'longer than <code>LONG_INTERVAL</code>, {LONG_INTERVAL} ms.')


def stamps_back_title(stamps: Sequence[int]) -> str:
    """Return the accessible name of the stamps figure: each stamp that doesn't advance."""
    sentences = [f'{NUMBER_WORDS[len(stamps)].capitalize()} messages in the order of the '
                 'recording, each at its header stamp']
    for index in range(1, len(stamps)):
        this, before = ORDINAL_WORDS[index], ORDINAL_WORDS[index - 1]
        if stamps[index] == stamps[index - 1]:
            sentences.append(f'The {this} message repeats the stamp of the {before}, '
                             f'{stamps[index]} ms')
        elif stamps[index] < stamps[index - 1]:
            sentences.append(f'The {this} is stamped {stamps[index]} ms, earlier than the '
                             f'{before}')
        elif index == len(stamps) - 1:
            sentences.append(f'The {this} is stamped {stamps[index]} ms')
    return '. '.join(sentences)


def stamps_back_figure(layout: PlotLayout) -> Figure:
    """Return a layout of five messages in recording order against their header stamps."""
    stamps = STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK
    row_height, first_row_y, pixels_per_ms = 26, 34, 2.6
    axis_y = first_row_y + len(stamps) * row_height
    figure = Figure(f'imu-noise-test-stamps-back{layout.name_end}', stamps_back_title(stamps),
                    axis_y + 40, round(DRAWING_WIDTH * layout.stretch), layout.css_class,
                    layout.stretch)
    figure.text(4, 13, 'message, in the order of the recording', 'note')
    points = [DrawingPoint(interval_x(stamp, pixels_per_ms), first_row_y + index * row_height)
              for index, stamp in enumerate(stamps)]
    for start, end, earlier, later in zip(points, points[1:], stamps, stamps[1:]):
        advances = later > earlier
        figure.path(f'M{start.x:.1f},{start.y} L{end.x:.1f},{end.y}',
                    'step-line' if advances else 'step-bad')
        if not advances:
            label = 'repeated' if later == earlier else f'{earlier - later} ms earlier'
            # The label keeps its distance from the line in the stretched layout too
            figure.text(max(start.x, end.x) + figure.fixed(14), (start.y + end.y) / 2 + 4,
                        label, 'strong')
    for number, point in enumerate(points, start=1):
        numbered_mark(figure, point.x, point.y, number, 'pass-mark')
    figure.path(f'M12,{axis_y} H{interval_x(stamps[-1], pixels_per_ms) + 14:.1f}', 'axis')
    for stamp in sorted(set(stamps)):
        x = interval_x(stamp, pixels_per_ms)
        figure.path(f'M{x:.1f},{axis_y} v4', 'tick')
        figure.text(x, axis_y + 17, str(stamp), 'note', 'middle')
    figure.text(interval_x(stamps[-1], pixels_per_ms) + 14, axis_y + 17, 'ms', 'note')
    figure.text(interval_x(stamps[-1] / 2, pixels_per_ms), axis_y + 34, 'header stamp', 'note',
                'middle')
    return figure


def write_stamps_back() -> None:
    """Write the figure of the stamps that don't advance."""
    stamps = STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK
    interval_count = len(stamps) - 1
    duration = stamps[-1] - stamps[0]
    write_layout_figure(
        'includes/imu-noise-test-stamps-back.html',
        [stamps_back_figure(layout) for layout in PLOT_LAYOUTS],
        '<code>STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK</code>: the last stamp is '
        f'{duration} ms after the first, and {interval_count} intervals in {duration} ms '
        f'would be {interval_count / (duration / 1000):.0f} Hz. The dashed red lines mark '
        "stamps that don't advance, so the tool gives no rate.")


class LateRead(NamedTuple):
    """The read of the stamps figure that starts late: when it was due and when it started."""

    due: int  # ms, one READ_PERIOD after the stamp before it
    started: int  # ms, its stamp


class RowName(NamedTuple):
    """The name of a row of the stamps figure: its bold lines, then its plain lines."""

    bold: Sequence[str]
    plain: Sequence[str]


STAMPS_HEADER = ('Example times in ms relative to the first read,', 'assuming steady ROS time')
INTERVALS_NAME = RowName(('Intervals between', 'the header stamps'), ())
READS_NAME = RowName(('Microcontroller:',),
                     (f'reads due every {READ_PERIOD} ms', 'by its own clock'))
BAG_NAME = RowName(("Robot's computer:",), ('stores each message', 'in the bag'))
STAMPS_LINE_HEIGHT = 15
LATE_LABEL_SHIFT = 8  # px, the late read's label right of its due mark, between two messages


def late_read() -> LateRead:
    """Return the one read of the stamps figure that starts later than it was due."""
    stamps = STAMPS_WITH_ONE_LONG_INTERVAL
    late = [LateRead(earlier + READ_PERIOD, later) for earlier, later in zip(stamps, stamps[1:])
            if later != earlier + READ_PERIOD]
    if len(late) != 1 or late[0].started < late[0].due:
        raise ValueError('the figure explains one read that starts late')
    return late[0]


def message_arrivals() -> List[int]:
    """Return when each message of the stamps figure reaches the robot's computer, in ms."""
    return [stamp + (LATE_MESSAGE_DELAY if index == LATE_MESSAGE_INDEX else MESSAGE_DELAY)
            for index, stamp in enumerate(STAMPS_WITH_ONE_LONG_INTERVAL)]


def stamp_label(index: int, stamp: int) -> str:
    """Return a stamp's label: the first one with the word stamp, the others as their time."""
    return f'stamp {stamp}' if index == 0 else str(stamp)


def row_name_lines(name: RowName, names_beside: bool) -> List[Tuple[Span, ...]]:
    """Return the lines of a row's name: beside its row as given, or on fewer, longer lines.

    On the longer lines, the bold lines form the start of the first line, and its first plain
    line follows them.
    """
    lines: List[Tuple[Span, ...]]
    if names_beside:
        lines = [(Span(line, 'strong'),) for line in name.bold]
        return lines + [(Span(line),) for line in name.plain]
    first: Tuple[Span, ...] = (Span(' '.join(name.bold), 'strong'),)
    if name.plain:
        first += (Span(f' {name.plain[0]}'),)
    lines = [first]
    return lines + [(Span(line),) for line in name.plain[1:]]


def add_lines(figure: Figure, x: float, first_baseline: float,
              lines: Sequence[Tuple[Span, ...]], anchor: str = 'start') -> None:
    """Add lines of spans one under the other, STAMPS_LINE_HEIGHT apart."""
    for index, spans in enumerate(lines):
        figure.rich_text(x, first_baseline + index * STAMPS_LINE_HEIGHT, spans, anchor)


def add_stamps_row_names(figure: Figure, layout: StampsLayout, rows: StampsRows) -> None:
    """Add the names of the intervals, the microcontroller's row and the bag's row.

    Beside the rows, each name starts at the drawing's left edge. Otherwise the names of the
    intervals and of the microcontroller stand above their rows, and the bag's below its row,
    under the stamps' labels: the messages' arrows run above it.
    """
    beside = layout.names_beside
    places = ((INTERVALS_NAME, rows.intervals + 4 if beside else rows.intervals - 38),
              (READS_NAME, rows.reads - 4 if beside else rows.reads - 62),
              (BAG_NAME, rows.bag - 4 if beside else rows.bag + 42))
    for name, first_baseline in places:
        add_lines(figure, 4, first_baseline, row_name_lines(name, beside))


def add_stamps_intervals(figure: Figure, layout: StampsLayout, rows: StampsRows) -> None:
    """Add the brackets of the intervals between the stamps, and the note at the long one."""
    stamps = STAMPS_WITH_ONE_LONG_INTERVAL
    for earlier, later in zip(stamps, stamps[1:]):
        add_interval_bracket(figure, layout.x(earlier), layout.x(later), rows.intervals,
                             later - earlier)
        if later - earlier > LONG_INTERVAL:
            figure.text((layout.x(earlier) + layout.x(later)) / 2, rows.intervals - 23,
                        f'longer than {LONG_INTERVAL} ms: counted', '', 'middle')


def add_late_read(figure: Figure, layout: StampsLayout, rows: StampsRows) -> None:
    """Add the dashed mark where the late read was due, and when it was due and started."""
    late = late_read()
    due_x = layout.x(late.due)
    figure.circle(due_x, rows.reads - 16, STAMP_RADIUS + 1, 'due-mark')
    lines: List[Tuple[Span, ...]]
    if layout.names_beside:
        lines = [(Span(f'due at {late.due},'),),
                 (Span(f'taken late at {late.started}', 'strong'),)]
    else:
        lines = [(Span(f'due at {late.due},'),), (Span('taken late', 'strong'),),
                 (Span(f'at {late.started}', 'strong'),)]
    add_lines(figure, due_x + LATE_LABEL_SHIFT, rows.reads + 30, lines, 'middle')


def add_read(figure: Figure, layout: StampsLayout, rows: StampsRows, index: int,
             stamp: int) -> None:
    """Add a read on the microcontroller's row: its stamp's dot with its label, and the read."""
    x = layout.x(stamp)
    figure.path(f'M{x:.1f},{rows.reads - 10} V{rows.reads + 8}', 'stamp-line')
    figure.circle(x, rows.reads - 16, STAMP_RADIUS, 'stamp-dot')
    figure.text(x, rows.reads - 28, stamp_label(index, stamp), 'strong', 'middle')
    figure.rect(x, rows.reads - 7, READ_DURATION * layout.pixels_per_ms, 14, 'sensor-read')


def message_series(index: int) -> str:
    """Return the classes' start of a message's arrow: a late message's arrow is dashed."""
    return 'late-message' if index == LATE_MESSAGE_INDEX else 'message'


def add_message(figure: Figure, layout: StampsLayout, rows: StampsRows, index: int,
                stamp: int, arrival: int) -> None:
    """Add a message's arrow from the end of its read to the bag, its box and its label."""
    start = DrawingPoint(layout.x(stamp + READ_DURATION), rows.reads + 9)
    end = DrawingPoint(layout.x(arrival), rows.bag - BAG_BOX_SIZE / 2 - 3)
    figure.arrow(start.x, start.y, end.x, end.y, message_series(index))
    figure.rect(end.x - BAG_BOX_SIZE / 2, rows.bag - BAG_BOX_SIZE / 2, BAG_BOX_SIZE,
                BAG_BOX_SIZE, 'bag-box')
    figure.text(end.x, rows.bag + 22, stamp_label(index, stamp), 'strong', 'middle')
    if index == LATE_MESSAGE_INDEX:
        # The two lines stand left of the arrow's middle, right-aligned along it
        middle_y = (start.y + end.y) / 2
        for line, baseline in (('arrives', middle_y - 6), ('late', middle_y + 9)):
            share = (baseline - start.y) / (end.y - start.y)
            figure.text(start.x + share * (end.x - start.x) - 8, baseline, line, 'strong', 'end')


def late_message_note(names_beside: bool) -> List[Tuple[Span, ...]]:
    """Return the lines of the note under the late message: its stamp and the intervals stay."""
    stamp = STAMPS_WITH_ONE_LONG_INTERVAL[LATE_MESSAGE_INDEX]
    if names_beside:
        return [(Span(f'its stamp stays {stamp}: the header-stamp intervals stay the same'),)]
    return [(Span(f'its stamp stays {stamp}: the header-stamp'),),
            (Span('intervals stay the same'),)]


def stamp_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of a stamp: its dot."""
    figure.circle(x + TRACE_LEGEND_SWATCH_WIDTH / 2, y - 4, STAMP_RADIUS, 'stamp-dot')


def read_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of a read: its rectangle."""
    figure.rect(x + TRACE_LEGEND_SWATCH_WIDTH / 2 - 4, y - 11, 8, 14, 'sensor-read')


def message_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of a message: its arrow."""
    figure.arrow(x, y - 4, x + TRACE_LEGEND_SWATCH_WIDTH, y - 4, 'message')


def bag_mark(figure: Figure, x: float, y: float) -> None:
    """Add the legend's mark of a message stored in the bag: its box."""
    figure.rect(x + (TRACE_LEGEND_SWATCH_WIDTH - BAG_BOX_SIZE) / 2, y - 10, BAG_BOX_SIZE,
                BAG_BOX_SIZE, 'bag-box')


STAMPS_LEGEND = (
    LegendEntry(stamp_mark, (Span('stamp: ROS time when the read starts'),)),
    LegendEntry(read_mark, (Span('read of the sensor'),)),
    LegendEntry(message_mark, (Span('message'),)),
    LegendEntry(bag_mark, (Span('stored in the bag'),)),
)


def stamps_title() -> str:
    """Return the accessible name of the stamps figure, for both layouts."""
    stamps = STAMPS_WITH_ONE_LONG_INTERVAL
    late = late_read()
    before = stamps[stamps.index(late.started) - 1]
    late_stamp = stamps[LATE_MESSAGE_INDEX]
    return (f'A time line of {NUMBER_WORDS[len(stamps)]} IMU samples. The microcontroller '
            f'stamps each read with the ROS time when the read starts, at '
            f'{listed([str(stamp) for stamp in stamps])} ms. The read due at {late.due} ms '
            f'starts at {late.started} ms, so the interval from {before} to {late.started} ms '
            f'is {late.started - before} ms, longer than {LONG_INTERVAL} ms. The message '
            f"stamped {late_stamp} ms arrives late at the robot's computer and keeps its stamp")


def stamps_caption() -> str:
    """Return the stamps figure's caption, for both layouts."""
    stamps = STAMPS_WITH_ONE_LONG_INTERVAL
    late = late_read()
    before = stamps[stamps.index(late.started) - 1]
    return (f'Example times, not a measurement. The read due at {late.due} ms starts at '
            f'{late.started} ms. The report counts the {late.started - before} ms between the '
            f'stamps {before} ms and {late.started} ms, because that is longer than '
            f'{LONG_INTERVAL} ms. The message stamped {stamps[LATE_MESSAGE_INDEX]} ms arrives '
            'late but keeps its stamp, so the intervals between the stamps stay the same.')


def stamps_figure(layout: StampsLayout) -> Figure:
    """Return a layout of the time line of what a header stamp holds and what it shows."""
    rows = STAMPS_ROWS[layout.css_class]
    figure = Figure(layout.name, stamps_title(), 0, layout.width, layout.css_class)
    header = [' '.join(STAMPS_HEADER)] if layout.names_beside else list(STAMPS_HEADER)
    add_lines(figure, 4, 14, [(Span(line),) for line in header])
    add_stamps_row_names(figure, layout, rows)
    add_stamps_intervals(figure, layout, rows)
    stamps, arrivals = STAMPS_WITH_ONE_LONG_INTERVAL, message_arrivals()
    for lane_y, times in ((rows.reads, stamps), (rows.bag, arrivals)):
        figure.path(f'M{layout.x(times[0] - LANE_OVERHANG):.1f},{lane_y} '
                    f'H{layout.x(times[-1] + LANE_OVERHANG):.1f}', 'lane')
    add_late_read(figure, layout, rows)
    for index, (stamp, arrival) in enumerate(zip(stamps, arrivals)):
        add_read(figure, layout, rows, index, stamp)
        add_message(figure, layout, rows, index, stamp, arrival)
    add_lines(figure, layout.x(arrivals[LATE_MESSAGE_INDEX]), rows.note,
              late_message_note(layout.names_beside), 'middle')
    legend_bottom = draw_legend(figure, STAMPS_LEGEND, rows.legend, layout.width,
                                layout.legend_columns)
    figure.height = int(legend_bottom) + 4
    return figure


def write_stamps() -> None:
    """Write the figure of what a header stamp holds, on the tool's page, in both layouts."""
    write_layout_parts('includes/imu-noise-stamps.html',
                       [stamps_figure(layout).svg() for layout in STAMPS_LAYOUTS],
                       stamps_caption(), FIGURE_RULES + STAMPS_RULES, FIGURE_CLASSES,
                       INCLUDE_COMMENT)


def measured_figure() -> Figure:
    """Return the drawing of three messages, of which one has no angular velocity."""
    row_height, top, covariance_x = 52, 22, 86
    with_reading = [(index, yaw_rate) for index, yaw_rate in enumerate(MEASURED_YAW_RATES)
                    if yaw_rate is not None]
    without_reading = [index for index, yaw_rate in enumerate(MEASURED_YAW_RATES)
                       if yaw_rate is None]
    if len(without_reading) != 1:
        raise ValueError('the figure explains one message without the angular velocity')
    messages = listed([f'the {ORDINAL_WORDS[index]}' for index, _ in with_reading])
    yaw_rates = listed([f'{yaw_rate:g}' for _, yaw_rate in with_reading])
    figure = Figure('imu-noise-test-measured',
                    f'{NUMBER_WORDS[len(MEASURED_YAW_RATES)].capitalize()} messages. '
                    f'{messages.capitalize()} have a covariance that starts with 0 and yaw rates '
                    f'of {yaw_rates} rad/s: {NUMBER_WORDS[len(with_reading)]} readings. The '
                    f'{ORDINAL_WORDS[without_reading[0]]} has a covariance that starts with −1: '
                    'no reading', top + len(MEASURED_YAW_RATES) * row_height, DRAWING_WIDTH)
    figure.text(covariance_x, 14, 'angular_velocity_covariance[0]', 'mono quiet')
    for index, yaw_rate in enumerate(MEASURED_YAW_RATES):
        y = top + index * row_height
        measured = yaw_rate is not None
        figure.rect(4, y, DRAWING_WIDTH - 8, row_height - 8,
                    'card-pass' if measured else 'card-drop', corner_radius=5)
        figure.text(12, y + 26, f'message {index + 1}', 'note')
        figure.text(covariance_x, y + 17, '0.0' if measured else '−1.0', 'mono strong')
        figure.text(DRAWING_WIDTH - 12, y + 17, 'angular_velocity.z', 'mono quiet', 'end')
        if measured:
            figure.text(covariance_x, y + 36, '✓ a reading', 'strong')
            figure.text(DRAWING_WIDTH - 12, y + 36, f'{yaw_rate} rad/s', 'strong', 'end')
        else:
            figure.text(covariance_x, y + 36, '✕ not measured', 'strong')
            figure.text(DRAWING_WIDTH - 12, y + 36, 'not used', 'note', 'end')
    return figure


def write_measured() -> None:
    """Write the figure of the field that one message didn't measure."""
    readings = [yaw_rate for yaw_rate in MEASURED_YAW_RATES if yaw_rate is not None]
    write_figure(
        'includes/imu-noise-test-measured.html', measured_figure(),
        f'{len(readings)} readings with the mean {statistics.fmean(readings):g} rad/s. '
        'Counting the unmeasured message as a reading of zero would give '
        f'{len(MEASURED_YAW_RATES)} readings with the mean '
        f'{sum(readings) / len(MEASURED_YAW_RATES):g} rad/s.')


def isometric(point: Point, origin: DrawingPoint, pixels_per_unit: float) -> DrawingPoint:
    """Return where a point with x, y and z lies in a drawing with z up and x and y receding."""
    return DrawingPoint(
        origin.x + (point.y - point.x) * math.cos(math.radians(30)) * pixels_per_unit,
        origin.y + (point.x + point.y) * math.sin(math.radians(30)) * pixels_per_unit
        - point.z * pixels_per_unit)


def gravity_figure() -> Figure:
    """Return the drawing of the mean specific force of a tilted IMU as a vector in a box."""
    mean_x, mean_y, mean_z = TILTED_MEAN_ACCELERATION
    length = math.hypot(mean_x, mean_y, mean_z)
    origin, pixels_per_unit = DrawingPoint(86.0, 150.0), 19.0
    figure = Figure('imu-noise-test-gravity', 'The mean specific force of a tilted IMU as an '
                    f'arrow from the origin to the point x = {mean_x:g}, y = {mean_y:g}, '
                    f'z = {mean_z:g} m/s². The arrow is {length:g} m/s² long', 206,
                    DRAWING_WIDTH)

    def svg_point(x: float, y: float, z: float) -> str:
        """Return a point's position as SVG coordinates."""
        drawing = isometric(Point(x, y, z), origin, pixels_per_unit)
        return f'{drawing.x:.1f},{drawing.y:.1f}'

    figure.path(f'M{svg_point(mean_x, 0, 0)} L{svg_point(mean_x, mean_y, 0)} '
                f'L{svg_point(0, mean_y, 0)} '
                f'M{svg_point(mean_x, mean_y, 0)} L{svg_point(mean_x, mean_y, mean_z)} '
                f'M{svg_point(0, 0, mean_z)} L{svg_point(mean_x, 0, mean_z)} '
                f'L{svg_point(mean_x, mean_y, mean_z)} L{svg_point(0, mean_y, mean_z)} z '
                f'M{svg_point(mean_x, 0, 0)} L{svg_point(mean_x, 0, mean_z)} '
                f'M{svg_point(0, mean_y, 0)} L{svg_point(0, mean_y, mean_z)}', 'box-edge')
    axis_labels = (AxisLabel(Point(mean_x + 1.4, 0, 0), 'x', DrawingPoint(-10, 6)),
                   AxisLabel(Point(0, mean_y + 1.2, 0), 'y', DrawingPoint(9, 6)),
                   AxisLabel(Point(0, 0, mean_z + 1.0), 'z', DrawingPoint(-4, -6)))
    for axis_label in axis_labels:
        end = isometric(axis_label.end, origin, pixels_per_unit)
        figure.path(f'M{origin.x},{origin.y} L{end.x:.1f},{end.y:.1f}', 'axis')
        figure.text(end.x + axis_label.offset.x, end.y + axis_label.offset.y, axis_label.name,
                    'variable', 'middle')
    tip_x, tip_y = isometric(TILTED_MEAN_ACCELERATION, origin, pixels_per_unit)
    figure.arrow(origin.x, origin.y, tip_x, tip_y, 'gravity')
    # To the right of the box, whose right edge is at y = mean_y
    label_x = isometric(Point(0, mean_y, 0), origin, pixels_per_unit).x + 14
    figure.text(label_x, tip_y + 2, 'mean specific force', 'strong')
    figure.text(label_x, tip_y + 18, f'({mean_x:g}, {mean_y:g}, {mean_z:g}) m/s²')
    figure.text(label_x, tip_y + 40, f'length {length:g} m/s²', 'strong')
    figure.text(label_x, tip_y + 56, f'√({mean_x:g}² + {mean_y:g}² + {mean_z:g}²)')
    return figure


class ForceParts(NamedTuple):
    """The parts of the specific force at rest along a sensor's y and z axes, in m/s²."""

    along_y: float
    along_z: float


class TiltView(NamedTuple):
    """One view of the tilt figure: the sensor's tilt about its x axis, and the view's title."""

    tilt: float  # degrees
    title: str


TILT_VIEWS = (TiltView(0.0, 'Level'), TiltView(TILT, f'Tilted by {TILT:g}° about the x axis'))


class SensorFrame(NamedTuple):
    """Where a view draws the sensor: the origin of its axes and its tilt about x, in degrees."""

    origin: DrawingPoint
    tilt: float

    def point(self, along_y: float, along_z: float) -> DrawingPoint:
        """Return the drawing's point at distances in px along the sensor's y and z axes.

        The sensor's x axis points at the viewer, its y axis to the right and its z axis up. A
        positive tilt about x lifts the y axis.
        """
        angle = math.radians(self.tilt)
        return DrawingPoint(
            self.origin.x + along_y * math.cos(angle) - along_z * math.sin(angle),
            self.origin.y - along_y * math.sin(angle) - along_z * math.cos(angle))


class TiltLayout(NamedTuple):
    """One of the two layouts of the tilt figure: the views stacked or side by side."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    side_by_side: bool


TILT_LAYOUTS = (
    TiltLayout('imu-noise-tilt', NARROW_LAYOUT, DRAWING_WIDTH, side_by_side=False),
    TiltLayout('imu-noise-tilt-wide', WIDE_LAYOUT, WIDE_WIDTH, side_by_side=True),
)


def parts_of_the_force(tilt: float) -> ForceParts:
    """Return the parts of the upward force along the y and z axes of a sensor tilted about x.

    The force is the long side of a right triangle with the tilt at the sensor: z lies next to
    the angle and gets the cosine, y lies opposite and gets the sine.
    """
    angle = math.radians(tilt)
    return ForceParts(FORCE_AT_REST * math.sin(angle), FORCE_AT_REST * math.cos(angle))


def force_length(parts: ForceParts) -> float:
    """Return the length of the mean specific force when x reads 0, in m/s²."""
    return math.hypot(0.0, parts.along_y, parts.along_z)


def means_text(view: TiltView, parts: ForceParts) -> str:
    """Return the three means of a view: the level ones as given, the tilted ones rounded."""
    if view.tilt == 0:
        return f'0, {parts.along_y:g} and {parts.along_z:.2f} m/s²'
    return f'0, {parts.along_y:.3f} and {parts.along_z:.3f} m/s²'


def add_sensor_board(figure: Figure, frame: SensorFrame) -> None:
    """Add the level line through the sensor and the sensor's board, tilted with it."""
    figure.path(f'M{frame.origin.x - 120:.1f},{frame.origin.y:.1f} '
                f'H{frame.origin.x + 120:.1f}', 'horizon')
    corners = [frame.point(along_y, along_z)
               for along_y, along_z in ((-55, -7), (55, -7), (55, 7), (-55, 7))]
    figure.path('M' + ' L'.join(f'{corner.x:.1f},{corner.y:.1f}' for corner in corners) + ' z',
                'sensor-board')
    label = frame.point(-80, -22)
    figure.text(label.x, label.y + 4, 'sensor', 'quiet', 'middle')


def add_sensor_axes(figure: Figure, frame: SensorFrame, force_pixels: float) -> None:
    """Add the sensor's y and z axes as arrows, and x as a dot in a circle toward the viewer."""
    for end, label, name in (
            (frame.point(TILT_Y_AXIS_LENGTH, 0), frame.point(TILT_Y_AXIS_LENGTH + 11, 0), 'y'),
            (frame.point(0, force_pixels + TILT_Z_AXIS_BEYOND),
             frame.point(0, force_pixels + TILT_Z_AXIS_BEYOND + 10), 'z')):
        figure.arrow(frame.origin.x, frame.origin.y, end.x, end.y, 'frame-axis')
        figure.text(label.x, label.y + 5, name, 'variable', 'middle')
    figure.circle(frame.origin.x, frame.origin.y, 5.5, 'toward-viewer')
    figure.circle(frame.origin.x, frame.origin.y, 1.8, 'toward-viewer-dot')
    figure.text(frame.origin.x + 3, frame.origin.y + 22, 'x', 'variable', 'middle')


def add_force(figure: Figure, frame: SensorFrame, force_pixels: float) -> None:
    """Add the specific force as an arrow straight up from the sensor, with its label."""
    tip_y = frame.origin.y - force_pixels
    figure.arrow(frame.origin.x, frame.origin.y - 6, frame.origin.x, tip_y, 'gravity')
    label_x = frame.origin.x + 18
    for index, (line, css_class) in enumerate((('specific force:', 'strong'),
                                               (f'{FORCE_AT_REST:.2f} m/s²,', 'strong'),
                                               ('straight up', 'strong'))):
        figure.text(label_x, frame.origin.y - 0.53 * force_pixels + index * 15, line, css_class)


def add_level_parts(figure: Figure, frame: SensorFrame, force_pixels: float) -> None:
    """Add the labels of a level sensor's parts: all of the force along z, nothing along y."""
    for index, line in enumerate(('along z:', 'all of it')):
        figure.text(frame.origin.x - 12, frame.origin.y - 0.8 * force_pixels + index * 15, line,
                    'strong', 'end')
    figure.text(frame.origin.x + 62, frame.origin.y - 10, 'along y: nothing', 'strong', 'middle')


def add_tilted_parts(figure: Figure, frame: SensorFrame, parts: ForceParts,
                     force_pixels: float) -> None:
    """Add a tilted sensor's parts: the right angle between them and their labels."""
    along_z_pixels = parts.along_z * TILT_PIXELS_PER_FORCE
    corner = frame.point(0, along_z_pixels)
    size = 8
    right_angle = [frame.point(0, along_z_pixels - size), frame.point(size, along_z_pixels - size),
                   frame.point(size, along_z_pixels)]
    figure.path('M' + ' L'.join(f'{point.x:.1f},{point.y:.1f}' for point in right_angle),
                'right-angle')
    for index, line in enumerate(('along z:', f'{parts.along_z:.3f} m/s²')):
        figure.text(corner.x - 12, frame.origin.y - 0.8 * force_pixels + index * 15, line,
                    'strong', 'end')
    tip = DrawingPoint(frame.origin.x, frame.origin.y - force_pixels)
    figure.path(f'M{tip.x - 6:.1f},{tip.y - 6:.1f} L{tip.x + 16:.1f},{tip.y - 18:.1f}',
                'tilt-angle')
    for index, line in enumerate(('then along y:', f'{parts.along_y:.3f} m/s²')):
        figure.text(tip.x + 20, tip.y - 26 + index * 15, line, 'strong')


def add_tilt_angles(figure: Figure, frame: SensorFrame, force_pixels: float) -> None:
    """Add the tilt twice: from the level line to y, and from the force to z, each with its arc."""
    angle = math.radians(frame.tilt)
    for radius, start in ((TILT_Y_AXIS_LENGTH - 17, 0.0), (0.49 * force_pixels, math.pi / 2)):
        first = DrawingPoint(frame.origin.x + radius * math.cos(start),
                             frame.origin.y - radius * math.sin(start))
        second = DrawingPoint(frame.origin.x + radius * math.cos(start + angle),
                              frame.origin.y - radius * math.sin(start + angle))
        figure.path(f'M{first.x:.1f},{first.y:.1f} A{radius:.1f},{radius:.1f} 0 0 0 '
                    f'{second.x:.1f},{second.y:.1f}', 'tilt-angle')
    label = f'{frame.tilt:g}°'
    figure.text(frame.origin.x + TILT_Y_AXIS_LENGTH - 13, frame.origin.y + 16, label)
    arc_y = frame.origin.y - 0.49 * force_pixels
    figure.path(f'M{frame.origin.x - 19:.1f},{arc_y:.1f} H{frame.origin.x - 3:.1f}', 'tilt-angle')
    figure.text(frame.origin.x - 22, arc_y + 4, label, '', 'end')


def add_tilt_view(figure: Figure, view: TiltView, left: float, top: float) -> None:
    """Add one view of the sensor at rest, in a panel whose upper left corner is left, top."""
    frame = SensorFrame(DrawingPoint(left + TILT_PANEL_WIDTH / 2, top + TILT_ORIGIN_Y), view.tilt)
    parts = parts_of_the_force(view.tilt)
    force_pixels = FORCE_AT_REST * TILT_PIXELS_PER_FORCE
    figure.text(frame.origin.x, top + 16, view.title, 'strong', 'middle')
    add_sensor_board(figure, frame)
    band = [frame.origin, frame.point(0, parts.along_z * TILT_PIXELS_PER_FORCE),
            DrawingPoint(frame.origin.x, frame.origin.y - force_pixels)]
    figure.path('M' + ' L'.join(f'{point.x:.1f},{point.y:.1f}' for point in band),
                'force-parts')
    add_sensor_axes(figure, frame, force_pixels)
    add_force(figure, frame, force_pixels)
    if view.tilt == 0:
        add_level_parts(figure, frame, force_pixels)
    else:
        add_tilt_angles(figure, frame, force_pixels)
        add_tilted_parts(figure, frame, parts, force_pixels)
    figure.text(frame.origin.x, frame.origin.y + 50, f'means x, y, z: {means_text(view, parts)}',
                'strong', 'middle')
    figure.text(frame.origin.x, frame.origin.y + 67,
                f'their length: {force_length(parts):.3f} m/s²', '', 'middle')


def tilt_title() -> str:
    """Return the accessible name of the tilt figure, for both layouts."""
    tilted = parts_of_the_force(TILT)
    return (f'An accelerometer at rest, level and tilted by {TILT:g}° about its x axis, seen '
            'along that axis. Level, the upward specific force of '
            f'{FORCE_AT_REST:.2f} m/s² lies on the z axis. Tilted, {tilted.along_z:.3f} m/s² of '
            f'the force is along z and {tilted.along_y:.3f} m/s² along y')


def tilt_caption() -> str:
    """Return the tilt figure's caption, for both layouts."""
    tilted = parts_of_the_force(TILT)
    return ('When the sensor tilts, the parts along z and y meet at a right angle. Added '
            'together, they give the upward arrow of the specific force again, with its length '
            f'of {force_length(tilted):.3f} m/s². The x axis reads 0 in both views.')


def tilt_figure(layout: TiltLayout) -> Figure:
    """Return a layout of the sensor at rest, level and tilted: two views, stacked or side by side.

    The panels stand side by side in the wide layout, with a line between them, and one below
    the other in the narrow one.
    """
    if layout.side_by_side:
        header = [' '.join(TILT_HEADER)]
        panels = [DrawingPoint(index * TILT_PANEL_WIDTH, TILT_PANEL_TOP - 14)
                  for index in range(len(TILT_VIEWS))]
        height = TILT_PANEL_TOP - 14 + TILT_PANEL_HEIGHT
    else:
        header = list(TILT_HEADER)
        left = (layout.width - TILT_PANEL_WIDTH) / 2
        panels = [DrawingPoint(left, TILT_PANEL_TOP + index * TILT_PANEL_HEIGHT)
                  for index in range(len(TILT_VIEWS))]
        height = TILT_PANEL_TOP + len(TILT_VIEWS) * TILT_PANEL_HEIGHT
    figure = Figure(layout.name, tilt_title(), height, layout.width, layout.css_class)
    for index, line in enumerate(header):
        figure.text(4, 14 + index * 14, line, 'note')
    for view, corner in zip(TILT_VIEWS, panels):
        add_tilt_view(figure, view, corner.x, corner.y)
    if layout.side_by_side:
        figure.path(f'M{TILT_PANEL_WIDTH},{panels[0].y + 4} V{height - 8}', 'divider')
    else:
        figure.path(f'M4,{panels[1].y - 6} H{layout.width - 4}', 'divider')
    return figure


def write_tilt() -> None:
    """Write the figure of a level and a tilted sensor at rest, in both layouts."""
    write_layout_parts('includes/imu-noise-tilt.html',
                       [tilt_figure(layout).svg() for layout in TILT_LAYOUTS], tilt_caption(),
                       FIGURE_RULES + TILT_RULES, FIGURE_CLASSES, INCLUDE_COMMENT)


def write_gravity() -> None:
    """Write the figure of gravity as the length of the mean specific force."""
    write_figure(
        'includes/imu-noise-test-gravity.html', gravity_figure(),
        'In this example at rest, the tilt changes how the ideal specific force is shared among '
        "the three axes. Turning the axes keeps the vector's length.")


# The flow figure: the cards of the steps right of the command tests' bracket, and the two
# columns of test class names in each card
FLOW_TOP = 4  # of the bag file's card and of the bracket
FLOW_CARD_LEFT = 14
FLOW_CARD_RIGHT = DRAWING_WIDTH - 4
FLOW_PATH_X = 104  # the arrows from the bag file to the report
FLOW_EXIT_X = 223  # the arrow from the first step to the one line of a refused input
FLOW_BRACKET_X = 6
FLOW_BRACKET_END = 4  # the length of the bracket's two end strokes
# A character of the code font, Roboto Mono, is 0.6 times its font size wide
CLASS_NAME_WIDTH = 0.6 * CLASS_NAME_FONT_SIZE
CLASS_ROW_HEIGHT = 14
CARD_HEADER_HEIGHT = 26
CARD_BOTTOM_PADDING = 4  # below the last row of class names, for letters such as p
CARD_LABEL_LEFT = 28  # from a step card's left edge to its label, right of its number
# The texts that both layouts of the flow figure show
FLOW_INPUT = ['a bag file']
FLOW_ARROW_LABELS = ('samples', 'statistics')  # what the first two steps hand on
FLOW_EXIT_REASON = 'a check fails'
FLOW_EXIT = ['✕ one line on stderr', 'status 1']
FLOW_REPORT = ['✓ the report on stdout', 'status 0']
FLOW_COMMAND_LABEL = 'runs the tool as a command'


def class_columns(steps: Sequence[ToolStep]) -> Sequence[float]:
    """Return the x positions of the two columns of test class names in the steps' cards.

    Raise a ValueError when a name in the second column would leave its card.
    """
    first = FLOW_CARD_LEFT + 14
    first_width = max(len(test_class.name) for step in steps
                      for test_class in step.test_classes[::2]) * CLASS_NAME_WIDTH
    second = first + first_width + 10
    second_width = max(len(test_class.name) for step in steps
                       for test_class in step.test_classes[1::2]) * CLASS_NAME_WIDTH
    if second + second_width > FLOW_CARD_RIGHT - 6:
        raise ValueError('the second column of test class names is wider than the cards')
    return (first, second)


def step_card(figure: Figure, top: float, number: int, step: ToolStep,
              columns: Sequence[float]) -> float:
    """Add a step's card: its number, label and function, then its test classes in columns.

    Return the y of the card's bottom edge.
    """
    rows = math.ceil(len(step.test_classes) / len(columns))
    bottom = top + CARD_HEADER_HEIGHT + rows * CLASS_ROW_HEIGHT + CARD_BOTTOM_PADDING
    figure.rect(FLOW_CARD_LEFT, top, FLOW_CARD_RIGHT - FLOW_CARD_LEFT, bottom - top, 'item',
                corner_radius=5)
    numbered_mark(figure, FLOW_CARD_LEFT + 14, top + 15, number, 'item')
    figure.text(FLOW_CARD_LEFT + CARD_LABEL_LEFT, top + 19, step.label, 'strong')
    figure.text(FLOW_CARD_RIGHT - 8, top + 19, step.function, 'mono', 'end')
    for index, test_class in enumerate(step.test_classes):
        figure.text(columns[index % len(columns)],
                    top + CARD_HEADER_HEIGHT + 11 + index // len(columns) * CLASS_ROW_HEIGHT,
                    test_class.name, 'class-name')
    return bottom


def end_card(figure: Figure, center_x: float, top: float, width: float, lines: Sequence[str],
             css_class: str) -> float:
    """Add a card with centered lines, the first one bold. Return the y of its bottom edge."""
    bottom = top + 12 + len(lines) * 14
    figure.rect(center_x - width / 2, top, width, bottom - top, css_class, corner_radius=5)
    for index, line in enumerate(lines):
        figure.text(center_x, top + 20 + index * 14, line, 'strong' if index == 0 else 'note',
                    'middle')
    return bottom


def flow_title(steps: Sequence[ToolStep]) -> str:
    """Return the accessible name of the flow figure: the steps, the exit, the command tests."""
    step_names = listed([f'{step.label} with {step.function}' for step in steps])
    return (f"The tool's {NUMBER_WORDS[len(steps)]} steps from a bag file to the report, each "
            f'with its test classes: {step_names}. A failed check leaves the first step to one '
            f'line on stderr and status 1. {COMMAND_TEST_CLASS} {FLOW_COMMAND_LABEL}')


def flow_caption(steps: Sequence[ToolStep]) -> str:
    """Return the flow figure's caption, with the number of tests at each step."""
    at_steps = listed([f'{sum(test_class.test_count for test_class in step.test_classes)} tests '
                       f'at {step.label}' for step in steps])
    return (f"The test classes in a step's card call that step's functions: {at_steps}. "
            f'<code>{COMMAND_TEST_CLASS}</code> {FLOW_COMMAND_LABEL}, most of its tests '
            f'on a small bag that the test writes. {COMMAND_TESTS_WITH_A_REPORT} of its tests '
            f'check the report and status 0, and {COMMAND_TESTS_WITH_ONE_LINE} check the one '
            'line and status 1.')


def flow_figure() -> Figure:
    """Return the narrow layout of the flow figure: the steps from top to bottom."""
    figure = Figure('imu-noise-test-flow', flow_title(TOOL_STEPS), 0, DRAWING_WIDTH, NARROW_LAYOUT)
    columns = class_columns(TOOL_STEPS)
    bag_bottom = end_card(figure, FLOW_PATH_X, FLOW_TOP, 124, FLOW_INPUT, 'item')
    top = bag_bottom + 18
    figure.arrow(FLOW_PATH_X, bag_bottom, FLOW_PATH_X, top, 'flow')
    for number, step in enumerate(TOOL_STEPS, start=1):
        bottom = step_card(figure, top, number, step, columns)
        if number == 1:
            exit_top = bottom + 16
            figure.arrow(FLOW_EXIT_X, bottom, FLOW_EXIT_X, exit_top, 'refused')
            figure.text(FLOW_EXIT_X - 6, bottom + 13, FLOW_EXIT_REASON, 'note', 'end')
            exit_bottom = end_card(figure, FLOW_EXIT_X, exit_top, 146, FLOW_EXIT, 'card-drop')
            top = exit_bottom + 8
        else:
            top = bottom + 20
        figure.arrow(FLOW_PATH_X, bottom, FLOW_PATH_X, top, 'flow')
        if number <= len(FLOW_ARROW_LABELS):
            figure.text(FLOW_PATH_X - 6, top - 6, FLOW_ARROW_LABELS[number - 1], 'note', 'end')
    report_bottom = end_card(figure, FLOW_PATH_X, top, 170, FLOW_REPORT, 'card-pass')
    label_y = report_bottom + 18
    # A bracket with two equal end strokes, from the bag file down to its label
    figure.path(f'M{FLOW_BRACKET_X + FLOW_BRACKET_END},{FLOW_TOP} H{FLOW_BRACKET_X} '
                f'V{label_y - 4} H{FLOW_BRACKET_X + FLOW_BRACKET_END}', 'command-span')
    figure.text(FLOW_BRACKET_X + 6, label_y, COMMAND_TEST_CLASS, 'class-name')
    figure.text(FLOW_BRACKET_X + 6 + len(COMMAND_TEST_CLASS) * CLASS_NAME_WIDTH + 6, label_y,
                FLOW_COMMAND_LABEL, 'note')
    figure.height = int(label_y) + 8
    return figure


# The flow figure's wide layout: the bag file above the first step, the three steps side by side,
# the one line of a refused input below the first step and the report below the last one
WIDE_FLOW_MARGIN = 4
WIDE_FLOW_MIN_GAP = 32  # between two step cards, for the arrow
WIDE_CARD_PADDING = 14  # left of a card's text, and at least as much right of it
WIDE_CARD_HEADER_HEIGHT = 42  # the number and label, then the function below them
WIDE_CARD_NUMBER_Y = 15  # from a card's top to the middle of its number
# A generous width of a character of the labels, bold text of 12 px. In Roboto, the widest of
# the three labels has 6.2 units per character
BOLD_CHARACTER_WIDTH = 7.4
FUNCTION_CHARACTER_WIDTH = 0.6 * 11.5  # the code font of the drawings' mono style


class WideCard(NamedTuple):
    """Where a step's card stands in the flow figure's wide layout."""

    left: float
    width: float

    def middle(self) -> float:
        """Return the card's horizontal middle."""
        return self.left + self.width / 2


def wide_cards(steps: Sequence[ToolStep]) -> Sequence[WideCard]:
    """Return the step cards of the wide layout, each as wide as its text, spread over the width.

    Raise a ValueError when the cards leave less than WIDE_FLOW_MIN_GAP between two of them.
    """
    widths = [2 * WIDE_CARD_PADDING + max(
        CARD_LABEL_LEFT + len(step.label) * BOLD_CHARACTER_WIDTH - WIDE_CARD_PADDING,
        len(step.function) * FUNCTION_CHARACTER_WIDTH,
        max(len(test_class.name) for test_class in step.test_classes) * CLASS_NAME_WIDTH)
        for step in steps]
    gap = (WIDE_WIDTH - 2 * WIDE_FLOW_MARGIN - sum(widths)) / (len(steps) - 1)
    if gap < WIDE_FLOW_MIN_GAP:
        raise ValueError('the step cards leave too little room for the arrows between them')
    cards = []
    left: float = WIDE_FLOW_MARGIN
    for width in widths:
        cards.append(WideCard(left, width))
        left += width + gap
    return cards


def middle_inside_margins(center: float, width: float) -> float:
    """Return a card's horizontal middle, moved so that the card stays inside the margins."""
    half_width = width / 2
    return min(max(center, WIDE_FLOW_MARGIN + half_width),
               WIDE_WIDTH - WIDE_FLOW_MARGIN - half_width)


def wide_step_card(figure: Figure, top: float, height: float, number: int, step: ToolStep,
                   card: WideCard) -> None:
    """Add a step's card in the wide layout: number and label, function, one class per row."""
    figure.rect(card.left, top, card.width, height, 'item', corner_radius=5)
    numbered_mark(figure, card.left + 14, top + WIDE_CARD_NUMBER_Y, number, 'item')
    figure.text(card.left + CARD_LABEL_LEFT, top + 19, step.label, 'strong')
    figure.text(card.left + WIDE_CARD_PADDING, top + 35, step.function, 'mono')
    for index, test_class in enumerate(step.test_classes):
        figure.text(card.left + WIDE_CARD_PADDING,
                    top + WIDE_CARD_HEADER_HEIGHT + 11 + index * CLASS_ROW_HEIGHT,
                    test_class.name, 'class-name')


def wide_flow_figure() -> Figure:
    """Return the wide layout of the flow figure: the steps from left to right."""
    figure = Figure('imu-noise-test-flow-wide', flow_title(TOOL_STEPS), 0, WIDE_WIDTH, WIDE_LAYOUT)
    cards = wide_cards(TOOL_STEPS)
    first, last = cards[0], cards[-1]
    bag_bottom = end_card(figure, first.middle(), FLOW_TOP, 124, FLOW_INPUT, 'item')
    top = bag_bottom + 18
    figure.arrow(first.middle(), bag_bottom, first.middle(), top, 'flow')
    rows = max(len(step.test_classes) for step in TOOL_STEPS)
    height = WIDE_CARD_HEADER_HEIGHT + rows * CLASS_ROW_HEIGHT + CARD_BOTTOM_PADDING
    for number, (step, card) in enumerate(zip(TOOL_STEPS, cards), start=1):
        wide_step_card(figure, top, height, number, step, card)
        if number < len(cards):
            following = cards[number]
            # At the height of the steps' numbers, so that the arrow's label, which is wider
            # than the gap, stands right above the arrow and above the cards
            arrow_y = top + WIDE_CARD_NUMBER_Y
            figure.arrow(card.left + card.width, arrow_y, following.left, arrow_y, 'flow')
            figure.text((card.left + card.width + following.left) / 2, top - 6,
                        FLOW_ARROW_LABELS[number - 1], 'note', 'middle')
    bottom = top + height
    exit_top = bottom + 22
    figure.arrow(first.middle(), bottom, first.middle(), exit_top, 'refused')
    figure.text(first.middle() + 6, bottom + 14, FLOW_EXIT_REASON, 'note')
    exit_width, report_width = 150, 170
    exit_bottom = end_card(figure, middle_inside_margins(first.middle(), exit_width), exit_top,
                           exit_width, FLOW_EXIT, 'card-drop')
    figure.arrow(last.middle(), bottom, last.middle(), exit_top, 'flow')
    end_card(figure, middle_inside_margins(last.middle(), report_width), exit_top, report_width,
             FLOW_REPORT, 'card-pass')
    # A bracket under the whole path, with two equal end strokes, and its label below
    bracket_y = exit_bottom + 14
    figure.path(f'M{WIDE_FLOW_MARGIN},{bracket_y - FLOW_BRACKET_END} V{bracket_y} '
                f'H{WIDE_WIDTH - WIDE_FLOW_MARGIN} V{bracket_y - FLOW_BRACKET_END}',
                'command-span')
    figure.rich_text(WIDE_WIDTH / 2, bracket_y + 16,
                     (Span(COMMAND_TEST_CLASS, 'class-name'),
                      Span(f' {FLOW_COMMAND_LABEL}', 'note')), 'middle')
    figure.height = int(bracket_y) + 24
    return figure


def write_flow() -> None:
    """Write the flow figure in its two layouts, with the number of tests at each step."""
    write_layout_figure('includes/imu-noise-test-flow.html', [flow_figure(), wide_flow_figure()],
                        flow_caption(TOOL_STEPS))


# The figure from the report to the EKF. Its CSS rules stand in its own include only. The two
# intervals differ by their fill and by the dashed edge of the setting's, the two kinds of arrows
# by a solid and a dashed line
REPORT_TO_EKF_RULES = (
    ('.lv-noise .lv-fig .measured-interval', 'fill:var(--lv-imu);stroke:var(--lv-imu);'
                                             'stroke-width:1'),
    ('.lv-noise .lv-fig .setting-interval', f'fill:{FG_LIGHT};fill-opacity:.85;stroke:{FG};'
                                            'stroke-width:.8;stroke-dasharray:3 2'),
    ('.lv-noise .lv-fig .zero-guide', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
    ('.lv-noise .lv-fig .compared-line', f'fill:none;stroke:{FG};stroke-width:1.4;'
                                         'stroke-dasharray:4 3'),
    ('.lv-noise .lv-fig .compared-head', f'fill:{FG};stroke:none'),
    ('.lv-noise .lv-fig .cell-index', f'font-size:9.5px;fill:{FG_LIGHT}'),
    ('.lv-noise .lv-fig .cell-index.strong', f'fill:{FG}'),
)


class ReportRow(NamedTuple):
    """One axis of the report's table of the angular velocity, with the run it comes from."""

    robot: str
    board: str
    axis: str
    mean: float  # rad/s, the estimate of the bias
    standard_deviation: float  # rad/s
    variance: float  # (rad/s)^2


# Remo's row z at rest with its Teensy 4.0: one record with the run, the board and the units
REMO_YAW_RATE_FILE = 'scripts/figures/data/imu-noise-remo-yaw-rate-at-rest.json'
REPORT_VARIANCE_DECIMALS = 3  # before the power of ten, as the report prints a variance
FIRMWARE_STANDARD_DEVIATION = math.sqrt(FIRMWARE_ANGULAR_VELOCITY_VARIANCE)  # rad/s
# diffbot_firmware/lib/imu/imu_publisher.h, lines 220-224 at the same commit, writes the setting
# to the diagonal of the message's angular_velocity_covariance, a matrix stored row by row
COVARIANCE_SIZE = len(ANGULAR_VELOCITY_VARIABLES)
COVARIANCE_FIELD = 'angular_velocity_covariance'
VARIANCE_INDICES = tuple(range(0, COVARIANCE_SIZE ** 2, COVARIANCE_SIZE + 1))
# The EKF fuses the yaw rate only, so of the nine elements it reads this one
YAW_RATE_VARIANCE_INDEX, = ANGULAR_VELOCITY_FUSED_VARIANCES
REPORT_TO_EKF_NAME = 'Yaw-rate spread and the variance used by the EKF'

VALUE_CARD_ROW_HEIGHT = 16
VALUE_CARD_ROWS = 3  # below a card's title, in the report's card and in the setting's
VALUE_CARD_HEIGHT = 30 + VALUE_CARD_ROWS * VALUE_CARD_ROW_HEIGHT
ARROW_LENGTH = 28  # of an arrow with one line of text beside it
TWO_LINE_ARROW_LENGTH = 40
ARROW_LABEL_LINE_HEIGHT = 13
# The comparison panel, from its top: a note, one row for each interval with its label above it,
# the axis with its ticks and their labels, and the name of the scale
INTERVAL_THICKNESS = 4
INTERVAL_ROW_HEIGHT = 28
PANEL_FIRST_LABEL_BASELINE = 36
INTERVAL_BELOW_LABEL = 6  # from a label's baseline to the top of its interval
ZERO_GUIDE_REACH = 3  # of the zero guide above an interval, and below one that isn't the last
# From the comparison panel's left and right edge to the ends of the setting's interval, for the
# labels of the axis's outer ticks
PANEL_AXIS_MARGIN = 24
AXIS_TICK_LABEL_BELOW = 15
AXIS_NAME_BELOW = 30
PANEL_BOTTOM_PADDING = 10  # below the baseline of the axis's name
AXIS_NAME = 'deviation in yaw rate (rad/s)'
COVARIANCE_CELL_WIDTH = 62
COVARIANCE_CELL_HEIGHT = 36
COVARIANCE_HEADER_HEIGHT = 52  # the field's name, a note and the column symbols above the cells
COVARIANCE_ROW_SYMBOL_WIDTH = 24  # left of the cells
COVARIANCE_WIDTH = COVARIANCE_SIZE * COVARIANCE_CELL_WIDTH
COVARIANCE_HEIGHT = COVARIANCE_HEADER_HEIGHT + COVARIANCE_SIZE * COVARIANCE_CELL_HEIGHT
FILTER_BOX_HEIGHT = 44
SUPERSCRIPT_DIGITS = str.maketrans('-0123456789', '⁻⁰¹²³⁴⁵⁶⁷⁸⁹')


class SpreadInterval(NamedTuple):
    """An interval of the comparison: one standard deviation to both sides of zero."""

    name: str  # the start of the label above the interval
    symbol: str  # the standard deviation's symbol, in italics after the name
    standard_deviation: float  # rad/s
    css_class: str


class ArrowKind(Enum):
    """What an arrow of the figure from the report to the EKF means, as its line's style."""

    MESSAGE_VALUE = 'flow'  # solid: a value in the message, which code writes or reads
    COMPARED = 'compared'  # dashed: a value that a person compares by hand


# What the caption says about each kind of arrow
ARROW_MEANINGS = {
    ArrowKind.COMPARED: 'A dashed arrow is a comparison by hand.',
    ArrowKind.MESSAGE_VALUE: 'A solid arrow is a value in the message, which the firmware '
                             'writes and the EKF reads.',
}


class Connection(NamedTuple):
    """A straight line from the edge of one box to the facing edge of another."""

    start: DrawingPoint
    end: DrawingPoint


class CardRow(NamedTuple):
    """A row of a card of values: what the value is, and the value at the card's right edge."""

    label: str
    value: str = ''
    label_class: str = ''
    symbol: Tuple[Span, ...] = ()  # the value's symbol, after the label


class ReportToEkfLayout(NamedTuple):
    """One of the two layouts of the figure from the report to the EKF: where its parts stand."""

    name: str  # the drawing's name, unique on the page
    css_class: str  # NARROW_LAYOUT or WIDE_LAYOUT, by which the CSS shows one layout
    width: int
    report_card: Box
    comparison_panel: Box
    setting_card: Box
    covariance: Box  # the field's name, the symbols of the columns and the nine cells
    filter_box: Box

    @property
    def height(self) -> int:
        """Return the drawing's height: a margin below its lowest part."""
        return int(max(self.covariance.bottom, self.filter_box.bottom)) + 4


def remo_yaw_rate_at_rest() -> ReportRow:
    """Return Remo's measured row z at rest, read from the record in the data folder."""
    with open(REMO_YAW_RATE_FILE, encoding='utf-8') as record_file:
        record = json.load(record_file)
    return ReportRow(robot=record['robot'], board=record['board'], axis=record['axis'],
                     mean=record['mean_rad_per_s'],
                     standard_deviation=record['standard_deviation_rad_per_s'],
                     variance=record['variance_rad2_per_s2'])


def spread_intervals(measured: ReportRow) -> Sequence[SpreadInterval]:
    """Return the two intervals of the comparison, the measured one first."""
    return (SpreadInterval('Measured at rest', 's', measured.standard_deviation,
                           'measured-interval'),
            SpreadInterval('Firmware setting', 'σ', FIRMWARE_STANDARD_DEVIATION,
                           'setting-interval'))


def width_ratio(measured: ReportRow) -> float:
    """Return how many times as wide the setting's interval is as the measured one."""
    return FIRMWARE_STANDARD_DEVIATION / measured.standard_deviation


def comparison_panel_height(interval_count: int) -> float:
    """Return the height of a comparison panel with this number of intervals."""
    return (PANEL_FIRST_LABEL_BASELINE + interval_count * INTERVAL_ROW_HEIGHT
            + AXIS_NAME_BELOW + PANEL_BOTTOM_PADDING)


def covariance_cell(covariance: Box, element: int) -> Box:
    """Return the cell of an element of the covariance's array, which holds it row by row."""
    row, column = divmod(element, COVARIANCE_SIZE)
    return Box(covariance.x + column * COVARIANCE_CELL_WIDTH,
               covariance.y + COVARIANCE_HEADER_HEIGHT + row * COVARIANCE_CELL_HEIGHT,
               COVARIANCE_CELL_WIDTH, COVARIANCE_CELL_HEIGHT)


def narrow_report_to_ekf_layout(panel_height: float) -> ReportToEkfLayout:
    """Return the narrow layout: the parts from top to bottom, the setting below the panel."""
    left, width = 4, DRAWING_WIDTH - 8
    report_card = Box(left, 4, width, VALUE_CARD_HEIGHT)
    comparison_panel = Box(left, report_card.bottom + ARROW_LENGTH, width, panel_height)
    setting_card = Box(left, comparison_panel.bottom + ARROW_LENGTH, width, VALUE_CARD_HEIGHT)
    covariance = Box((DRAWING_WIDTH - COVARIANCE_WIDTH) / 2,
                     setting_card.bottom + TWO_LINE_ARROW_LENGTH, COVARIANCE_WIDTH,
                     COVARIANCE_HEIGHT)
    filter_box = Box(left, covariance.bottom + ARROW_LENGTH, width, FILTER_BOX_HEIGHT)
    return ReportToEkfLayout('imu-noise-report-to-ekf', NARROW_LAYOUT, DRAWING_WIDTH,
                             report_card, comparison_panel, setting_card, covariance, filter_box)


def wide_report_to_ekf_layout(panel_height: float) -> ReportToEkfLayout:
    """Return the wide layout: the two cards left of the panel, the EKF right of the covariance."""
    left, card_width, right = 4, 196, WIDE_WIDTH - 4
    report_card = Box(left, 4, card_width, VALUE_CARD_HEIGHT)
    setting_card = Box(left, report_card.bottom + 18, card_width, VALUE_CARD_HEIGHT)
    panel_left = report_card.right + 44
    # Beside the two cards, in the middle of their height
    comparison_panel = Box(panel_left, (report_card.y + setting_card.bottom - panel_height) / 2,
                           right - panel_left, panel_height)
    covariance = Box(left + COVARIANCE_ROW_SYMBOL_WIDTH,
                     setting_card.bottom + TWO_LINE_ARROW_LENGTH, COVARIANCE_WIDTH,
                     COVARIANCE_HEIGHT)
    filter_width = 176
    # Beside the cell that the EKF reads
    filter_box = Box(right - filter_width,
                     covariance_cell(covariance, YAW_RATE_VARIANCE_INDEX).middle_y
                     - FILTER_BOX_HEIGHT / 2, filter_width, FILTER_BOX_HEIGHT)
    return ReportToEkfLayout('imu-noise-report-to-ekf-wide', WIDE_LAYOUT, WIDE_WIDTH,
                             report_card, comparison_panel, setting_card, covariance, filter_box)


def power_of_ten_text(value: float, mantissa_decimals: int) -> str:
    """Return a positive value as a number times a power of ten, such as "4 · 10⁻⁴"."""
    exponent = math.floor(math.log10(value))
    mantissa = value / 10 ** exponent
    return f'{mantissa:.{mantissa_decimals}f} · 10{str(exponent).translate(SUPERSCRIPT_DIGITS)}'


def variance_text(variance: float, mantissa_decimals: int) -> str:
    """Return a variance of an angular velocity with its unit, such as "4 · 10⁻⁴ (rad/s)²"."""
    return f'{power_of_ten_text(variance, mantissa_decimals)} (rad/s)²'


def spread_text(standard_deviation: float) -> str:
    """Return an interval's reach to both sides of zero, such as "±0.02 rad/s"."""
    return f'±{standard_deviation:g} rad/s'


def report_rows(measured: ReportRow) -> Sequence[CardRow]:
    """Return three statistics of the measured row, as the report prints them."""
    return (CardRow('mean', f'{signed_yaw_rate(measured.mean)} rad/s'),
            CardRow('std dev', f'{measured.standard_deviation:g} rad/s'),
            CardRow('variance', variance_text(measured.variance, REPORT_VARIANCE_DECIMALS)))


def setting_rows() -> Sequence[CardRow]:
    """Return the setting's name, its variance, and the standard deviation whose square it is."""
    return (CardRow('angular_velocity_variance', label_class='mono'),
            CardRow('variance', variance_text(float(FIRMWARE_ANGULAR_VELOCITY_VARIANCE), 0),
                    symbol=(Span('σ', 'variable'), Span('²'))),
            CardRow('', f'= ({FIRMWARE_STANDARD_DEVIATION:g} rad/s)²'))


def value_card(figure: Figure, card: Box, title: str, rows: Sequence[CardRow]) -> None:
    """Add a card with a bold title and its rows, each a label and its value at the right."""
    figure.rect(card.x, card.y, card.width, card.height, 'item', corner_radius=5)
    figure.text(card.x + 8, card.y + 18, title, 'strong')
    for index, row in enumerate(rows):
        baseline = card.y + 36 + index * VALUE_CARD_ROW_HEIGHT
        if row.symbol:
            figure.rich_text(card.x + 8, baseline,
                             (Span(f'{row.label} ', row.label_class),) + row.symbol)
        elif row.label:
            figure.text(card.x + 8, baseline, row.label, row.label_class)
        if row.value:
            figure.text(card.right - 8, baseline, row.value, '', 'end')


def svg_units_per_rad_s(panel: Box, widest_standard_deviation: float) -> float:
    """Return the scale of a comparison panel: its widest interval fills the panel's width."""
    return (panel.width / 2 - PANEL_AXIS_MARGIN) / widest_standard_deviation


def interval_bottom(label_baseline: float) -> float:
    """Return the lower edge of the interval whose label has this baseline."""
    return label_baseline + INTERVAL_BELOW_LABEL + INTERVAL_THICKNESS


def interval_row(figure: Figure, zero_x: float, label_baseline: float, scale: float,
                 interval: SpreadInterval, guide_bottom: float) -> None:
    """Add an interval around zero_x, to scale, with its name and its reach above it.

    The zero guide crosses the interval, from a little above it down to guide_bottom.
    """
    reach = interval.standard_deviation * scale
    top = label_baseline + INTERVAL_BELOW_LABEL
    figure.rich_text(zero_x, label_baseline,
                     (Span(f'{interval.name} ('), Span(interval.symbol, 'variable'), Span(') '),
                      Span(spread_text(interval.standard_deviation), 'strong')), 'middle')
    figure.path(f'M{zero_x:.1f},{top - ZERO_GUIDE_REACH:.1f} V{guide_bottom:.1f}',
                'zero-guide')
    figure.rect(zero_x - reach, top, 2 * reach, INTERVAL_THICKNESS, interval.css_class)


def deviation_axis(figure: Figure, zero_x: float, axis_y: float, scale: float,
                   outer_tick: float) -> None:
    """Add the axis of the comparison: ticks at zero and at plus and minus outer_tick, in rad/s.

    The axis's name stands below the labels of the ticks.
    """
    reach = outer_tick * scale
    figure.path(f'M{zero_x - reach - 10:.1f},{axis_y:.1f} H{zero_x + reach + 10:.1f}', 'axis')
    for yaw_rate in (-outer_tick, 0, outer_tick):
        tick_x = zero_x + yaw_rate * scale
        figure.path(f'M{tick_x:.1f},{axis_y - 4:.1f} v8', 'tick')
        figure.text(tick_x, axis_y + AXIS_TICK_LABEL_BELOW,
                    '0' if yaw_rate == 0 else signed_value(yaw_rate), 'note', 'middle')
    figure.text(zero_x, axis_y + AXIS_NAME_BELOW, AXIS_NAME, 'note', 'middle')


def comparison_panel(figure: Figure, panel: Box, intervals: Sequence[SpreadInterval],
                     ratio: float) -> None:
    """Add the framed comparison: the intervals to scale, one in each row, above one axis.

    The intervals have the same thickness and share zero, in the panel's middle. The zero
    guide crosses each interval and runs from the last one down to the axis, clear of the
    labels. The note at the panel's top says how many times as wide the widest interval is as
    the narrowest.
    """
    widest = max(interval.standard_deviation for interval in intervals)
    scale = svg_units_per_rad_s(panel, widest)
    figure.rect(panel.x, panel.y, panel.width, panel.height, 'item', corner_radius=5)
    figure.text(panel.middle_x, panel.y + 16,
                f'drawn to scale: about {ratio:.0f} times as wide', 'note', 'middle')
    axis_y = panel.y + PANEL_FIRST_LABEL_BASELINE + len(intervals) * INTERVAL_ROW_HEIGHT
    for row, interval in enumerate(intervals):
        label_baseline = panel.y + PANEL_FIRST_LABEL_BASELINE + row * INTERVAL_ROW_HEIGHT
        is_last = row == len(intervals) - 1
        interval_row(figure, panel.middle_x, label_baseline, scale, interval,
                     axis_y if is_last else interval_bottom(label_baseline) + ZERO_GUIDE_REACH)
    deviation_axis(figure, panel.middle_x, axis_y, scale, widest)


def covariance_grid(figure: Figure, covariance: Box) -> None:
    """Add the message's covariance: each cell with its index in the array and its value.

    The diagonal holds the firmware's setting, the other cells hold zero. The cell that the EKF
    reads has a thick edge and a check mark before its index, as on the EKF's Configuration page.
    """
    figure.text(covariance.middle_x, covariance.y + 11, COVARIANCE_FIELD, 'mono', 'middle')
    figure.text(covariance.middle_x, covariance.y + 26,
                f'{COVARIANCE_SIZE} × {COVARIANCE_SIZE}, in (rad/s)², index in the corner',
                'note', 'middle')
    for position, (letter, index) in enumerate(ANGULAR_VELOCITY_VARIABLES):
        column_cell = covariance_cell(covariance, position)
        row_cell = covariance_cell(covariance, position * COVARIANCE_SIZE)
        symbol(figure, column_cell.middle_x - 2, column_cell.y - 7, letter, index, True)
        symbol(figure, row_cell.x - COVARIANCE_ROW_SYMBOL_WIDTH / 2, row_cell.middle_y + 4,
               letter, index, True)
    for element in range(COVARIANCE_SIZE ** 2):
        cell = covariance_cell(covariance, element)
        is_read = element == YAW_RATE_VARIANCE_INDEX
        figure.rect(cell.x, cell.y, cell.width, cell.height, 'cell-fused' if is_read else 'cell')
        figure.text(cell.x + 5, cell.y + 12, f'✓{element}' if is_read else str(element),
                    'cell-index strong' if is_read else 'cell-index')
        if element in VARIANCE_INDICES:
            figure.text(cell.middle_x, cell.y + 28,
                        power_of_ten_text(float(FIRMWARE_ANGULAR_VELOCITY_VARIANCE), 0),
                        'strong' if is_read else '', 'middle')
        else:
            figure.text(cell.middle_x, cell.y + 28, '0', 'note', 'middle')


def connection(start: Box, end: Box) -> Connection:
    """Return the straight line from a box to the facing edge of another box.

    The two boxes don't overlap, and they share a range of x positions or a range of y
    positions. The line is vertical, in the middle of the x positions that both boxes cover.
    Where they cover none, the line is horizontal, in the middle of the y positions that both
    cover.
    """
    shared_left, shared_right = max(start.x, end.x), min(start.right, end.right)
    if shared_left < shared_right:
        x = (shared_left + shared_right) / 2
        if start.y < end.y:
            return Connection(DrawingPoint(x, start.bottom), DrawingPoint(x, end.y))
        return Connection(DrawingPoint(x, start.y), DrawingPoint(x, end.bottom))
    y = (max(start.y, end.y) + min(start.bottom, end.bottom)) / 2
    if start.x < end.x:
        return Connection(DrawingPoint(start.right, y), DrawingPoint(end.x, y))
    return Connection(DrawingPoint(start.x, y), DrawingPoint(end.right, y))


def labelled_arrow(figure: Figure, start: Box, end: Box, kind: ArrowKind,
                   label_lines: Sequence[str]) -> None:
    """Add an arrow from a box to another box, with the lines of its label.

    The label stands beside a vertical arrow, on the side of the drawing's middle, and above a
    horizontal arrow.
    """
    line = connection(start, end)
    figure.arrow(line.start.x, line.start.y, line.end.x, line.end.y, kind.value)
    last_line_offset = (len(label_lines) - 1) * ARROW_LABEL_LINE_HEIGHT
    if line.start.x == line.end.x:
        beside_left = line.start.x > figure.width / 2
        x = line.start.x + (-7 if beside_left else 7)
        anchor = 'end' if beside_left else 'start'
        first_baseline = (line.start.y + line.end.y) / 2 + 4 - last_line_offset / 2
    else:
        x, anchor = (line.start.x + line.end.x) / 2, 'middle'
        first_baseline = line.start.y - 6 - last_line_offset
    for index, text in enumerate(label_lines):
        figure.text(x, first_baseline + index * ARROW_LABEL_LINE_HEIGHT, text, 'note', anchor)


def report_to_ekf_figure(layout: ReportToEkfLayout, measured: ReportRow) -> Figure:
    """Return a layout of the drawing from the measured row of the report to the EKF."""
    figure = Figure(layout.name, REPORT_TO_EKF_NAME, layout.height, layout.width,
                    layout.css_class)
    value_card(figure, layout.report_card,
               f"The report's row {measured.axis}, {measured.robot} at rest",
               report_rows(measured))
    value_card(figure, layout.setting_card, "The firmware's setting", setting_rows())
    comparison_panel(figure, layout.comparison_panel, spread_intervals(measured),
                     width_ratio(measured))
    covariance_grid(figure, layout.covariance)
    figure.box(layout.filter_box.x, layout.filter_box.y, layout.filter_box.width,
               layout.filter_box.height,
               (('EKF', 'strong'), ("fuses only the IMU's yaw rate", 'note')))
    for card in (layout.report_card, layout.setting_card):
        labelled_arrow(figure, card, layout.comparison_panel, ArrowKind.COMPARED, ['std dev'])
    labelled_arrow(figure, layout.setting_card, layout.covariance, ArrowKind.MESSAGE_VALUE,
                   ['into every message,',
                    f'at indices {listed([str(index) for index in VARIANCE_INDICES])}'])
    labelled_arrow(figure, covariance_cell(layout.covariance, YAW_RATE_VARIANCE_INDEX),
                   layout.filter_box, ArrowKind.MESSAGE_VALUE, ['yaw-rate variance'])
    return figure


def report_to_ekf_caption(measured: ReportRow) -> str:
    """Return the caption: what an interval is, the ratio of the widths, the arrows' meanings."""
    return ('Each interval reaches one standard deviation to both sides of zero. Both are drawn '
            "to scale: the firmware setting's is about "
            f'{width_ratio(measured):.0f} times as wide as the measured one. '
            f'{ARROW_MEANINGS[ArrowKind.COMPARED]} {ARROW_MEANINGS[ArrowKind.MESSAGE_VALUE]} '
            f"The measured values are {measured.robot}'s at rest, with its {measured.board}.")


def write_report_to_ekf() -> None:
    """Write the figure from the report to the EKF in its two layouts."""
    measured = remo_yaw_rate_at_rest()
    panel_height = comparison_panel_height(len(spread_intervals(measured)))
    layouts = (narrow_report_to_ekf_layout(panel_height), wide_report_to_ekf_layout(panel_height))
    write_layout_figure(
        'includes/imu-noise-report-to-ekf.html',
        [report_to_ekf_figure(layout, measured) for layout in layouts],
        report_to_ekf_caption(measured), FIGURE_RULES + REPORT_TO_EKF_RULES)


# BNO055 datasheet, revision 1.8, table 0-2. The offset is specified with correction off.
TYPICAL_OFFSET = math.radians(1)  # magnitude in rad/s
TYPICAL_RMS_NOISE = math.radians(0.1)  # rad/s at the specified bandwidth
NOISE_BANDWIDTH = 47  # Hz
GYROSCOPE_NOISE_DENSITY = math.radians(0.014)  # rad/s per √Hz
# Table 3-7 gives the gyroscope bandwidth in fusion modes, including IMU mode.
IMU_BANDWIDTH = 32  # Hz
STRIP_LABEL_SPACE = 26  # extra height above the first band for the 1 Hz label
BANDWIDTH_RULES = (
    ('.lv-noise .lv-fig .band-limit', f'fill:none;stroke:{FG};stroke-width:1.8'),
    ('.lv-noise .lv-fig .strip-outline', f'fill:none;stroke:{FG};stroke-width:1.8'),
    ('.lv-noise .lv-fig .noise-strip', 'fill:var(--lv-imu);fill-opacity:.22;'
                                       'stroke:var(--lv-imu);stroke-width:.8'),
)


def noise_variance(bandwidth_hz: int) -> float:
    """Return the variance in (rad/s)² for flat noise density up to the given frequency."""
    return GYROSCOPE_NOISE_DENSITY ** 2 * bandwidth_hz


def mark_noise_strip(figure: Figure, strip: Box) -> None:
    """Outline one strip and connect its width and variance to its top edge."""
    variance_per_hz = math.degrees(GYROSCOPE_NOISE_DENSITY) ** 2
    figure.rect(strip.x, strip.y, strip.width, strip.height, 'strip-outline')
    figure.path(f'M{strip.middle_x:.1f},{strip.y - 12} V{strip.y}', 'strip-outline')
    figure.text(strip.middle_x, strip.y - 17, f'1 Hz wide · adds {variance_per_hz:.6f} (°/s)²',
                anchor='middle')


def add_bandwidth_row(figure: Figure, band: Box, bandwidth_hz: int, name: str) -> None:
    """Show the source of the bandwidth, the strips it passes and their total noise."""
    title_y = band.y - 14
    if bandwidth_hz == IMU_BANDWIDTH:
        title_y -= STRIP_LABEL_SPACE
    figure.text(band.x, title_y, f'{name} ({bandwidth_hz} Hz)', 'strong')
    strip_width = band.width / bandwidth_hz
    for index in range(bandwidth_hz):
        figure.rect(band.x + index * strip_width, band.y, strip_width, band.height,
                    'noise-strip')

    boundary = band.x + IMU_BANDWIDTH * strip_width
    label_y = band.bottom + 18
    figure.text(band.x, label_y, '0 Hz', anchor='middle')
    figure.text((band.x + boundary) / 2, label_y, 'Frequency →', anchor='middle')
    figure.text(band.right, label_y, f'{bandwidth_hz} Hz', 'strong', 'middle')
    if bandwidth_hz == IMU_BANDWIDTH:
        strip_left = band.x + (bandwidth_hz // 2) * strip_width
        mark_noise_strip(figure, Box(strip_left, band.y, strip_width, band.height))
    else:
        figure.path(f'M{boundary:.1f},{band.y - 3} V{band.bottom + 3}', 'band-limit')
        figure.text(boundary, label_y, f'{IMU_BANDWIDTH} Hz', anchor='middle')

    deviation = math.degrees(math.sqrt(noise_variance(bandwidth_hz)))
    wide = figure.css_class == WIDE_LAYOUT
    totals_left = figure.width - 214 if wide else band.x
    top = band.y if wide else label_y + 22
    figure.text(totals_left, top, f'Variance = {deviation ** 2:.6f} (°/s)²')
    figure.text(totals_left, top + 21, f'Standard deviation ≈ {deviation:.4f} °/s', 'strong')


def bandwidth_figure(layout: PlotLayout) -> Figure:
    """Compare two bandwidths on one frequency scale, with totals below or beside each band."""
    wide = layout.css_class == WIDE_LAYOUT
    width = round(DRAWING_WIDTH * layout.stretch)
    row_height = 88 if wide else 132
    figure = Figure(f'imu-noise-bandwidth{layout.name_end}',
                    'Gyroscope noise variance and standard deviation at two bandwidths',
                    2 * row_height + STRIP_LABEL_SPACE, width, layout.css_class)
    strip_width = 6 if wide else 5.5
    top = 30 + STRIP_LABEL_SPACE
    imu = Box(20, top, IMU_BANDWIDTH * strip_width, 24)
    reference = Box(imu.x, top + row_height, NOISE_BANDWIDTH * strip_width, imu.height)
    add_bandwidth_row(figure, imu, IMU_BANDWIDTH, "Estimate for Remo's IMU mode")
    add_bandwidth_row(figure, reference, NOISE_BANDWIDTH, 'Estimate at datasheet bandwidth')
    return figure


def bandwidth_caption() -> str:
    """Compare the growth in variance with the growth in standard deviation."""
    ratio = NOISE_BANDWIDTH / IMU_BANDWIDTH
    fraction = f'{NOISE_BANDWIDTH}/{IMU_BANDWIDTH}'
    return (
        'Each strip adds the same variance as the outlined strip. '
        f'The lower row has {NOISE_BANDWIDTH - IMU_BANDWIDTH} more strips, '
        f'so the variance grows by a factor of {fraction} ≈ {ratio:.2f}. '
        'The standard deviation grows by the square root of that factor, '
        f'√({fraction}) ≈ {math.sqrt(ratio):.2f}.')


def write_bandwidth() -> None:
    """Write the two layouts of the noise estimate for a flat density."""
    write_layout_figure(
        'includes/imu-noise-bandwidth.html',
        [bandwidth_figure(layout) for layout in PLOT_LAYOUTS],
        bandwidth_caption(), FIGURE_RULES + BANDWIDTH_RULES)


MAGNITUDE_NAME_BELOW = 35  # room below the tick labels for the axis title
MAGNITUDE_TICK_INTERVALS = 4  # between zero and the configured standard deviation


class Magnitude(NamedTuple):
    """One labelled dot on the shared scale in rad/s."""

    label: str
    value: float
    approximate: bool


def yaw_rate_magnitudes(measured: ReportRow) -> Sequence[Magnitude]:
    """Return the five rows, estimating the noise for equal noise variance per hertz."""
    estimated_noise = math.sqrt(noise_variance(IMU_BANDWIDTH))
    return (
        Magnitude(f'{measured.robot} at rest, measured s', measured.standard_deviation, False),
        Magnitude(f'Estimated noise at {IMU_BANDWIDTH} Hz', estimated_noise, True),
        Magnitude(f'Typical RMS noise at {NOISE_BANDWIDTH} Hz', TYPICAL_RMS_NOISE, True),
        Magnitude('Typical uncorrected offset', TYPICAL_OFFSET, True),
        Magnitude('Configured σ', FIRMWARE_STANDARD_DEVIATION, False),
    )


def add_magnitude_axis(figure: Figure, plot: Box) -> None:
    """Draw the shared scale with the last tick at the configured standard deviation."""
    figure.path(f'M{plot.x},{plot.bottom} H{plot.right + 10}', 'axis')
    for index in range(MAGNITUDE_TICK_INTERVALS + 1):
        share = index / MAGNITUDE_TICK_INTERVALS
        tick_x = plot.x + share * plot.width
        figure.path(f'M{tick_x:.1f},{plot.bottom - 4} v8', 'tick')
        figure.text(tick_x, plot.bottom + AXIS_TICK_LABEL_BELOW,
                    f'{share * FIRMWARE_STANDARD_DEVIATION:g}', 'note', 'middle')
    figure.text(plot.middle_x, plot.bottom + MAGNITUDE_NAME_BELOW, 'Magnitude (rad/s)',
                anchor='middle')


def magnitudes_figure(layout: PlotLayout, rows: Sequence[Magnitude]) -> Figure:
    """Place the labels above each row on a phone and beside the row in a wide column."""
    wide = layout.css_class == WIDE_LAYOUT
    width = round(DRAWING_WIDTH * layout.stretch)
    row_height = 32 if wide else 42
    left, right = (186, width - 84) if wide else (10, width - 20)
    plot = Box(left, 18 if wide else 30, right - left, (len(rows) - 1) * row_height + 18)
    figure = Figure(f'imu-noise-magnitudes{layout.name_end}',
                    'Yaw-rate noise and uncorrected offset compared with σ',
                    int(plot.bottom) + MAGNITUDE_NAME_BELOW + PANEL_BOTTOM_PADDING,
                    width, layout.css_class)
    for index, row in enumerate(rows):
        dot_y = plot.y + index * row_height
        label_y = dot_y + 4 if wide else dot_y - 12
        value = f'≈ {row.value:.5f}' if row.approximate else f'{row.value:g}'
        figure.text(6, label_y, row.label)
        figure.text(width - 6, label_y, value, 'strong', 'end')
        figure.path(f'M{plot.x},{dot_y} H{plot.right + 10}', 'level')
        dot_x = plot.x + plot.width * row.value / FIRMWARE_STANDARD_DEVIATION
        figure.circle(dot_x, dot_y, 5, 'imu-dot')
    add_magnitude_axis(figure, plot)
    return figure


def write_magnitudes() -> None:
    """Write the comparison of yaw-rate magnitudes in its two layouts."""
    rows = yaw_rate_magnitudes(remo_yaw_rate_at_rest())
    write_layout_figure(
        'includes/imu-noise-magnitudes.html',
        [magnitudes_figure(layout, rows) for layout in PLOT_LAYOUTS],
        'The typical uncorrected offset is much closer to σ than any of the noise values.')


# robot_localization ef5ad3c, src/filter_base.cpp:128 and src/ekf.cpp:383.
# Prediction adds the default yaw-rate process noise times the elapsed time in seconds.
YAW_RATE_PROCESS_NOISE = Fraction(2, 100)  # (rad/s)² per second
VARIANCE_EXPONENT = -4
VARIANCE_SCALE = Fraction(1, 10 ** -VARIANCE_EXPONENT)  # (rad/s)² per unit on the vertical axis
VARIANCE_TICKS = range(0, 9, 2)
VARIANCE_DOT_RADIUS = 5
VARIANCE_LABEL_SPACING = 20  # leave room for both superscripts and subscripts


class ReadingVariances(NamedTuple):
    """The estimate's variances at two time stamps and the IMU input, in (rad/s)²."""

    previous: Fraction
    prediction: Fraction
    corrected: Fraction
    measurement: Fraction


def next_reading_variances() -> ReadingVariances:
    """Carry the worked correction forward one IMU period, keeping the fractions exact."""
    previous = corrected_estimate(CORRECTION_PREDICTION, CORRECTION_MEASUREMENT)
    prediction = Estimate(previous.value, previous.variance + YAW_RATE_PROCESS_NOISE / SAMPLE_RATE)
    # Only the measurement variance enters the gain. No second yaw rate is needed.
    gain = kalman_gain(prediction, CORRECTION_MEASUREMENT)
    return ReadingVariances(previous.variance, prediction.variance,
                            (1 - gain) * prediction.variance, CORRECTION_MEASUREMENT.variance)


def variance_y(plot: Box, variance: Fraction) -> float:
    """Return the height of a variance on the linear scale, with zero at the bottom."""
    return plot.bottom - plot.height * float(variance / VARIANCE_SCALE / VARIANCE_TICKS[-1])


def add_variance_axes(figure: Figure, plot: Box) -> None:
    """Label the variance scale and mark the two time stamps under the estimates."""
    axis_x = 24
    scale = '10' + str(VARIANCE_EXPONENT).translate(SUPERSCRIPT_DIGITS)
    figure.text(6, 16, f'Yaw-rate variance in {scale} (rad/s)²', 'strong')
    figure.path(f'M{axis_x},{plot.y - 12} V{plot.bottom} H{figure.width - 8}', 'axis')
    for tick in VARIANCE_TICKS:
        tick_y = variance_y(plot, tick * VARIANCE_SCALE)
        figure.path(f'M{axis_x - 4},{tick_y:.1f} h4', 'tick')
        figure.text(axis_x - 8, tick_y + 4, str(tick), 'note', 'end')
    for stamp_x, index in ((plot.x, 'k−1'), (plot.right, 'k')):
        figure.path(f'M{stamp_x},{plot.bottom} v5', 'tick')
        symbol(figure, stamp_x, plot.bottom + 20, 't', index, True)
    figure.text(figure.width - 8, plot.bottom + 20, 'Time', anchor='end')


def add_variance_mark(figure: Figure, point: BoardPoint, variance: Fraction,
                      index: str, prediction: bool = False) -> None:
    """Label a variance above the prediction or below a correction."""
    figure.circle(point.x, point.y, VARIANCE_DOT_RADIUS, 'estimate-dot')
    label_y = point.y - 15 - VARIANCE_LABEL_SPACING if prediction else point.y + 21
    label = 'Prediction' if prediction else 'Correction'
    figure.text(point.x, label_y, label, 'strong', 'middle')
    value = float(variance / VARIANCE_SCALE)
    superscript = '⁻' if prediction else ''
    figure.rich_text(point.x, label_y + VARIANCE_LABEL_SPACING,
                     (Span('P', 'variable'), Span(index, 'subscript index'),
                      Span(f'{superscript} ≈ {value:.3f}')), 'middle')


def add_measurement_input(figure: Figure, plot: Box, variance: Fraction) -> None:
    """Show the IMU variance as an input beside the correction at the second time stamp."""
    input_y = variance_y(plot, variance)
    box = Box(plot.right + 24, input_y - 24, 76, 48)
    figure.rect(box.x, box.y, box.width, box.height, 'item', corner_radius=5)
    label_y = input_y - 6
    figure.text(box.middle_x, label_y, 'IMU input', 'strong', 'middle')
    figure.rich_text(box.middle_x, label_y + VARIANCE_LABEL_SPACING,
                     (Span('R', 'variable'), Span('k', 'subscript index'),
                      Span(f' = {float(variance / VARIANCE_SCALE):g}')), 'middle')
    figure.arrow(box.x, input_y, plot.right + 2, input_y, 'imu')


def next_reading_figure(layout: PlotLayout, variances: ReadingVariances) -> Figure:
    """Connect the corrections through a prediction at the second time stamp."""
    width = round(DRAWING_WIDTH * layout.stretch)
    figure = Figure(f'imu-noise-next-reading{layout.name_end}',
                    'Yaw-rate variance at two successive IMU readings',
                    306, width, layout.css_class)
    # The left and right edges are the two time stamps. Leave room for the IMU input.
    plot = Box(78, 76, width - 78 - 108, 200)
    add_variance_axes(figure, plot)
    previous = BoardPoint(plot.x, variance_y(plot, variances.previous))
    prediction = BoardPoint(plot.right, variance_y(plot, variances.prediction))
    corrected = BoardPoint(plot.right, variance_y(plot, variances.corrected))
    tip = point_beyond(previous, prediction, -VARIANCE_DOT_RADIUS)
    figure.arrow(previous.x, previous.y, tip.x, tip.y, 'estimate')
    figure.rich_text(plot.middle_x - 20, (previous.y + prediction.y) / 2 - 26,
                     (Span('Δt', 'variable'), Span('k', 'subscript index'),
                      Span(f' = {READ_PERIOD} ms')), 'middle')
    figure.arrow(prediction.x, prediction.y, corrected.x, corrected.y - VARIANCE_DOT_RADIUS,
                 'estimate')
    add_variance_mark(figure, previous, variances.previous, 'k−1')
    add_variance_mark(figure, prediction, variances.prediction, 'k', prediction=True)
    add_variance_mark(figure, corrected, variances.corrected, 'k')
    add_measurement_input(figure, plot, variances.measurement)
    return figure


def write_next_reading() -> None:
    """Write the variance at two successive IMU readings in both layouts."""
    variances = next_reading_variances()
    write_layout_figure(
        'includes/imu-noise-next-reading.html',
        [next_reading_figure(layout, variances) for layout in PLOT_LAYOUTS],
        'The sloping arrow shows the variance added during prediction. The vertical arrow '
        'shows the correction at the same time stamp as the prediction.')


EXAMPLE_NEXT_YAW_RATE = Fraction(49, 100)  # rad/s, the same IMU reading in both rows


class WeightRow(NamedTuple):
    """One choice of measurement variance and the precision of its displayed gain."""

    label: str
    symbol: str
    variance: Fraction  # (rad/s)²
    gain_decimals: int


def add_weight_axis(figure: Figure, plot: Box, predicted_rate: Fraction) -> None:
    """Mark the common prediction and reading above one linear yaw-rate axis."""
    for guide_x, label in ((plot.x, 'Prediction'), (plot.right, 'Example reading')):
        figure.text(guide_x, plot.y - 8, label, 'strong', 'middle')
        figure.path(f'M{guide_x},{plot.y} L{guide_x},{plot.bottom}', 'reference')
    figure.path(f'M{plot.x},{plot.bottom} H{plot.right}', 'axis')
    for rate in (predicted_rate, Fraction(47, 100), Fraction(48, 100), EXAMPLE_NEXT_YAW_RATE):
        share = (rate - predicted_rate) / (EXAMPLE_NEXT_YAW_RATE - predicted_rate)
        tick_x = plot.x + float(share) * plot.width
        figure.path(f'M{tick_x:.1f},{plot.bottom} v5', 'tick')
        figure.text(tick_x, plot.bottom + AXIS_TICK_LABEL_BELOW, f'{float(rate):.4g}',
                    'note', 'middle')
    figure.text(plot.middle_x, plot.bottom + 35, 'Yaw rate (rad/s)', anchor='middle')


def add_weight_row(figure: Figure, plot: Box, arrow_y: float, prediction: Estimate,
                   row: WeightRow) -> None:
    """End the arrow at the gain's share of the gap from the prediction to the reading."""
    gain = kalman_gain(prediction, Estimate(EXAMPLE_NEXT_YAW_RATE, row.variance))
    label_y = arrow_y - 14
    figure.rich_text(plot.x + 12, label_y,
                     (Span(row.label + ' '), Span(row.symbol, 'variable'), Span('²')))
    figure.rich_text(plot.right - 12, label_y,
                     (Span('K', 'variable'), Span('k', 'subscript index'),
                      Span(f' ≈ {float(gain):.{row.gain_decimals}f}')), 'end')
    figure.path(f'M{plot.x},{arrow_y} H{plot.right}', 'level')
    figure.arrow(plot.x, arrow_y, plot.x + float(gain) * plot.width, arrow_y, 'estimate')


def ekf_weight_figure(layout: PlotLayout, measured: ReportRow) -> Figure:
    """Compare two corrections of the same prediction at the next IMU time stamp."""
    previous = corrected_estimate(CORRECTION_PREDICTION, CORRECTION_MEASUREMENT)
    prediction = Estimate(previous.value, next_reading_variances().prediction)
    rows = (WeightRow('Configured', 'σ', FIRMWARE_ANGULAR_VELOCITY_VARIANCE, 2),
            WeightRow(f"{measured.robot}'s", 's', Fraction(str(measured.variance)), 3))
    width = round(DRAWING_WIDTH * layout.stretch)
    # Leave room for the two labels centered on the guides.
    left, right = 42, width - 56
    plot = Box(left, 24, right - left, 96)
    figure = Figure(f'imu-noise-ekf-weight{layout.name_end}',
                    'How two variances change the weight of one yaw-rate reading',
                    int(plot.bottom) + 44, width, layout.css_class)
    add_weight_axis(figure, plot, prediction.value)
    for index, row in enumerate(rows):
        add_weight_row(figure, plot, plot.y + 34 + index * 42, prediction, row)
    return figure


def write_ekf_weight() -> None:
    """Write the two corrections on a shared scale in both layouts."""
    measured = remo_yaw_rate_at_rest()
    write_layout_figure(
        'includes/imu-noise-ekf-weight.html',
        [ekf_weight_figure(layout, measured) for layout in PLOT_LAYOUTS],
        'Each arrow ends at the corrected estimate. The estimate moves about two thirds '
        'of the way to the reading with the configured variance and would move almost '
        f"all the way with {measured.robot}'s sample variance.")


if __name__ == '__main__':
    write_turn()
    write_bells()
    write_trace()
    write_three_readings()
    write_squares()
    write_bandwidth()
    write_histogram()
    write_ekf_correction()
    write_next_reading()
    write_ekf_weight()
    write_variance_test()
    write_intervals()
    write_stamps_back()
    write_stamps()
    write_tilt()
    write_measured()
    write_gravity()
    write_flow()
    write_report_to_ekf()
    write_magnitudes()

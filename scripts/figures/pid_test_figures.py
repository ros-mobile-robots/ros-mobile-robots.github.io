"""Generate the pictures of the wheel PID's and the motor driver's tests on pid-tests.md.

The page is docs/packages/diffbot_base/pid-tests.md. The tests are those of diffbot's
diffbot_firmware/test/googletest/test_pid/test_pid.cpp and
test_adafruit_motor_controller/test_adafruit_motor_controller.cpp, at the commit that mkdocs.yml
pins as pid_src_url. There is one picture per test. The script writes includes/pid-tests-style.html
with the pictures' style, and one include with pictures per section of the page, in the order in
which GoogleTest runs the tests: INCLUDES lists them.

WheelPid repeats PID::compute() of lib/pid/pid.cpp, so the numbers in the pictures are calculated
and not typed. The constants are the test files' values. Change them together with the tests and
the pin.

Run from the repository root after changing the pictures:

    python3 scripts/figures/pid_test_figures.py
"""

from enum import Enum
from math import copysign
from typing import Callable
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import Union

from board_drawings import breakable_name
from board_drawings import Drawing
from board_drawings import NUMBER_DISC_RADIUS
from board_drawings import style_element
from board_drawings import svg_element


class Gains(NamedTuple):
    """The three gains of a PID."""

    proportional: float
    integral: float
    derivative: float


class RunCommand(Enum):
    """The commands to a motor's run(), with the values of the stand-in Adafruit_MotorShield.h."""

    FORWARD = 1
    BACKWARD = 2
    RELEASE = 4


# test_pid.cpp, lines 12-34
TEST_GAINS = Gains(0.6, 0.3, 0.5)
OUTPUT_LIMIT = 255.0           # PWM units
TARGET = 10.0                  # rad/s
HELD_BACK = 0.2                # rad/s
STEPS_TO_OUTPUT_LIMIT = 100
SPEED_BEYOND_LIMIT = 1000.0    # rad/s
SPEED_CHANGE = 1.0             # rad/s
TOLERANCE = 0.0001
# test_pid.cpp, line 54: the target of the first step
FIRST_TARGET = 1.0             # rad/s
# test_pid.cpp, lines 60-69: the two steps with a small limit
SMALL_LIMIT = 10.0
UNIT_GAINS = Gains(1.0, 1.0, 1.0)
SMALL_TARGET = 4.0             # rad/s
# test_pid.cpp, line 143: the I gain is doubled
I_GAIN_FACTOR = 2.0
# test_pid.cpp, lines 195-197: the wheel speeds at a target of zero, in both directions
SPEEDS_AT_ZERO_TARGET = (SPEED_BEYOND_LIMIT, -SPEED_BEYOND_LIMIT, HELD_BACK, -HELD_BACK)
# test_adafruit_motor_controller.cpp, lines 19-20
DRIVING_PWM = 120
NEXT_PWM = 5


class Step(NamedTuple):
    """One control step of a PID: its inputs, the three parts, and what it returns and keeps."""

    target: float
    measured: float
    proportional_part: float
    integral_part: float
    derivative_part: float
    raw_output: float
    output: float
    error_sum: float  # after the step


class State(NamedTuple):
    """The four values that a PID stores between two control steps."""

    error: float
    error_sum: float
    error_change: float
    previous_error: float


CLEARED_STATE = State(0.0, 0.0, 0.0, 0.0)


class WheelPid:
    """Calculate control steps as diffbot::PID does (lib/pid/pid.cpp, lines 16-75)."""

    def __init__(self, gains: Gains = TEST_GAINS, limit: float = OUTPUT_LIMIT) -> None:
        """Keep the gains and the limit of the output in both directions, with a cleared state."""
        self.gains = gains
        self.limit = limit
        self.state = CLEARED_STATE

    def reset(self) -> None:
        """Clear the stored state, as the firmware does after a command timeout."""
        self.state = CLEARED_STATE

    def update_gains(self, gains: Gains) -> None:
        """Change the gains, as PID::updateConstants() does."""
        self.gains = gains
        if gains.integral == 0:
            self.state = self.state._replace(error_sum=0.0)

    def compute(self, target: float, measured: float) -> Step:
        """Run one control step with the calculation of the firmware."""
        error = target - measured
        uses_integral = target != 0 and self.gains.integral != 0
        previous_sum = self.state.error_sum if uses_integral else 0.0
        sum_change = error if uses_integral else 0.0
        tried_sum = previous_sum + sum_change
        error_change = error - self.state.previous_error

        proportional_part = self.gains.proportional * error
        integral_part = self.gains.integral * tried_sum
        derivative_part = self.gains.derivative * error_change
        raw_output = proportional_part + integral_part + derivative_part

        output_change = self.gains.integral * sum_change
        pushes_beyond_limit = ((raw_output > self.limit and output_change > 0)
                               or (raw_output < -self.limit and output_change < 0))
        error_sum = previous_sum if pushes_beyond_limit else tried_sum
        self.state = State(error, error_sum, error_change, previous_error=error)
        output = min(max(raw_output, -self.limit), self.limit)
        return Step(target, measured, proportional_part, integral_part, derivative_part,
                    raw_output, output, error_sum)

    def run_held_back_steps(self) -> List[Step]:
        """Run the control steps of the test's reachOutputLimit(), with the held back wheel."""
        return [self.compute(TARGET, HELD_BACK) for _ in range(STEPS_TO_OUTPUT_LIMIT)]


class Check(NamedTuple):
    """One check of a test: the number in its disc, and what the check compares."""

    badge: int
    text: str


class BarStep(NamedTuple):
    """One control step in a picture with bars."""

    label: str
    step: Step


class Bars(NamedTuple):
    """The parts of the output in one or two control steps, as bars, with the output's limit."""

    steps: Tuple[BarStep, ...]
    limit: float


class CheckedSteps(NamedTuple):
    """The control steps whose values a check compares, counted from 1. first can equal last."""

    badge: int
    first: int
    last: int


class Chart(NamedTuple):
    """One quantity after each control step, with its checks and the steps with a printed value."""

    title: str
    values: Tuple[float, ...]
    checked_steps: Tuple[CheckedSteps, ...]
    labelled_steps: Tuple[int, ...] = ()
    limit: Optional[float] = None


class Curves(NamedTuple):
    """Charts of the same control steps, one below the other."""

    charts: Tuple[Chart, ...]


class Row(NamedTuple):
    """One quantity in a table of states: its name, a value per column, and the checked ones."""

    label: str
    values: Tuple[float, ...]
    badges: Dict[int, int]  # the check's number by the column's index


class Table(NamedTuple):
    """The PID's state at several moments, one column per moment."""

    columns: Tuple[str, ...]
    rows: Tuple[Row, ...]


class Command(NamedTuple):
    """One call of the adapter's setSpeed(), and the calls to the library that it causes."""

    value: int
    library_calls: Tuple[str, ...]
    badge: Optional[int]  # None for a call that only prepares the checked one


class Calls(NamedTuple):
    """The adapter's calls in the order of the test."""

    commands: Tuple[Command, ...]


class TestFigure(NamedTuple):
    """The picture of one test, before it is drawn."""

    name: str
    content: Union[Bars, Curves, Table, Calls]
    checks: Tuple[Check, ...]
    caption: str


WIDTH = 340
LEFT_X = 8
RIGHT_X = 332
CHECK_X = 30
CHECK_HEIGHT = 18
# A chart of a curve or of bars. A curve ends before the right edge, so that the disc of a check
# fits around its last step
CHART_X = 44
CURVE_END_X = RIGHT_X - NUMBER_DISC_RADIUS - 2
CHART_HEIGHT = 78
# The height of a chart whose values are all zero
FLAT_CHART_HEIGHT = 14
BAR_WIDTH = 26
BAR_GAP = 6
# Half the height of the end marks of a checked interval
INTERVAL_MARK_HEIGHT = 5
# A table's column of names, and its rows
NAME_WIDTH = 106
ROW_HEIGHT = 22
# A call to the library, and the frame around the calls of a checked command
CALL_HEIGHT = 18
CALLS_FRAME_WIDTH = 180

FG = 'var(--md-default-fg-color)'
FG_LIGHT = 'var(--md-default-fg-color--light)'
RULES = (
    ('.pidt-grid', 'display:flex;flex-wrap:wrap;justify-content:center;align-items:flex-start;'
                   'gap:1.2em 1em;margin:1em 0'),
    ('.md-typeset figure.pidt-picture', 'margin:0;width:16.6rem;max-width:100%'),
    ('.md-typeset figure.pidt-picture figcaption', 'margin:.3em 0 0;max-width:none'),
    ('.md-typeset figure.pidt-picture figcaption code', 'overflow-wrap:anywhere'),
    ('.pidt', 'width:100%;height:auto;--pidt-check:#1e63c4;--pidt-check-fill:rgba(30,99,196,.12);'
              'font-family:var(--md-text-font-family,Roboto),sans-serif'),
    ('[data-md-color-scheme=slate] .pidt',
     '--pidt-check:#82b1ff;--pidt-check-fill:rgba(130,177,255,.16)'),
    ('.pidt text', f'fill:{FG};font-size:12px'),
    ('.pidt .note', f'font-size:11px;fill:{FG_LIGHT}'),
    ('.pidt .head', 'font-weight:700;font-size:11px'),
    ('.pidt .mono', 'font-family:var(--md-code-font-family,"Roboto Mono"),monospace;'
                    'font-size:11px'),
    ('.pidt .before', f'fill:{FG_LIGHT}'),
    ('.pidt .axis', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
    ('.pidt .limit', f'fill:none;stroke:{FG};stroke-width:1.2;stroke-dasharray:5 3'),
    ('.pidt .curve', f'fill:none;stroke:{FG};stroke-width:2'),
    ('.pidt .bar', f'fill:{FG_LIGHT}'),
    ('.pidt .output-bar', f'fill:{FG}'),
    ('.pidt .on-bar', 'fill:var(--md-default-bg-color);font-size:11px;font-weight:700'),
    ('.pidt .cut', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.2;stroke-dasharray:2 2'),
    ('.pidt .checked', 'fill:var(--pidt-check-fill);stroke:var(--pidt-check);stroke-width:1.2'),
    ('.pidt .interval', 'fill:none;stroke:var(--pidt-check);stroke-width:3'),
    ('.pidt .rule', 'fill:none;stroke:var(--md-default-fg-color--lightest);stroke-width:1'),
    ('.pidt .badge', 'fill:var(--pidt-check)'),
    ('.pidt .badge-number', 'fill:var(--md-default-bg-color);font-size:11px;font-weight:700'),
)


def number_text(value: float) -> str:
    """Return a value with at most two decimals and a real minus sign."""
    text = f'{value:.2f}'.rstrip('0').rstrip('.')
    return '0' if text in ('-0', '') else text.replace('-', '−')


class TestDrawing(Drawing):
    """Collect the SVG elements of one test's picture from top to bottom."""

    def __init__(self, name: str) -> None:
        """Start an empty picture. name starts the IDs of its SVG element."""
        super().__init__()
        self.name = name
        self.cursor_y = 0.0  # the lower edge of what is drawn so far

    def badge(self, x: float, y: float, number: int) -> None:
        """Add a check's number in a filled disc around (x, y)."""
        self.number_disc(x, y, number, 'badge', 'badge-number')

    def svg(self, title: str) -> str:
        """Return the picture as an SVG element, as high as its lines."""
        return svg_element(self.name, 'pidt', (WIDTH, round(self.cursor_y + 8)), title,
                           self.elements, markers=())


class Scale(NamedTuple):
    """The vertical scale of a chart: the y of zero and the height of one unit."""

    zero_y: float
    unit_height: float

    def y_for_value(self, value: float) -> float:
        """Return the y at which a value is drawn."""
        return self.zero_y - value * self.unit_height


def chart_scale(top: float, values: Sequence[float]) -> Scale:
    """Return the scale on which zero and all values fit into the chart's height."""
    highest, lowest = max(0.0, *values), min(0.0, *values)
    unit_height = CHART_HEIGHT / ((highest - lowest) or 1.0)
    return Scale(top + highest * unit_height, unit_height)


def draw_limit(drawing: TestDrawing, scale: Scale, limit: float) -> None:
    """Add the dashed line of the output's limit with its value."""
    limit_y = scale.y_for_value(limit)
    drawing.line(f'M{CHART_X},{limit_y:g} H{RIGHT_X}', 'limit')
    drawing.text(CHART_X - 4, limit_y + 4, number_text(limit), 'note', 'end')


def draw_bar(drawing: TestDrawing, x: float, scale: Scale, value: float, css_class: str) -> None:
    """Add one bar from zero to its value."""
    top = min(scale.y_for_value(0), scale.y_for_value(value))
    drawing.rect(x, top, BAR_WIDTH, abs(value) * scale.unit_height, css_class)


def draw_bar_value(drawing: TestDrawing, x: float, scale: Scale, value: float,
                   text: str) -> None:
    """Add a text at the end of a bar that reaches the value: above it, or below a negative one."""
    end_y = scale.y_for_value(value)
    drawing.text(x + BAR_WIDTH / 2, end_y - 4 if value >= 0 else end_y + 12, text, 'note',
                 'middle')


def draw_output_bar(drawing: TestDrawing, x: float, scale: Scale, step: Step) -> None:
    """Add the returned output. A dashed box shows what the limit cuts off the raw output."""
    raw_y, output_y = scale.y_for_value(step.raw_output), scale.y_for_value(step.output)
    draw_bar(drawing, x, scale, step.output, 'output-bar')
    # The value stands on the bar, clear of the line of the limit
    drawing.text(x + BAR_WIDTH / 2, output_y + 11 if step.output >= 0 else output_y - 4,
                 number_text(step.output), 'on-bar', 'middle')
    if step.raw_output != step.output:
        drawing.rect(x, min(raw_y, output_y), BAR_WIDTH, abs(raw_y - output_y), 'cut')
        draw_bar_value(drawing, x, scale, step.raw_output, f'raw {number_text(step.raw_output)}')


def draw_step_bars(drawing: TestDrawing, x: float, scale: Scale, step: Step, badge: int) -> None:
    """Add the four bars of one control step with their names, and the number of its check."""
    parts = (('P', step.proportional_part), ('I', step.integral_part), ('D', step.derivative_part))
    for name, value in parts:
        draw_bar(drawing, x, scale, value, 'bar')
        draw_bar_value(drawing, x, scale, value, number_text(value))
        drawing.text(x + BAR_WIDTH / 2, drawing.cursor_y + 14, name, 'head', 'middle')
        x += BAR_WIDTH + BAR_GAP
    draw_output_bar(drawing, x, scale, step)
    drawing.text(x + BAR_WIDTH / 2, drawing.cursor_y + 14, 'output', 'head', 'middle')
    drawing.badge(x + BAR_WIDTH + NUMBER_DISC_RADIUS + 3, scale.y_for_value(step.output / 2),
                  badge)


def draw_bars(drawing: TestDrawing, bars: Bars) -> None:
    """Add a group of four bars per step: the parts P, I and D, and the returned output."""
    values = [value for _, step in bars.steps
              for value in (step.proportional_part, step.integral_part, step.derivative_part,
                            step.raw_output)]
    drawing.text(LEFT_X, drawing.cursor_y + 14, 'Parts and output (PWM units)', 'head')
    top = drawing.cursor_y + 50
    scale = chart_scale(top, values)
    drawing.cursor_y = top + CHART_HEIGHT + 14
    group_width = (RIGHT_X - CHART_X) / len(bars.steps)
    for index, (label, step) in enumerate(bars.steps):
        x = CHART_X + index * group_width + 4
        drawing.text(x, top - 19, label, 'note')
        draw_step_bars(drawing, x, scale, step, index + 1)
    drawing.line(f'M{CHART_X},{scale.y_for_value(0):g} H{RIGHT_X}', 'axis')
    if any(step.raw_output != step.output for _, step in bars.steps):
        draw_limit(drawing, scale, bars.limit)
    drawing.cursor_y += 18


def x_for_step(step: int, step_count: int) -> float:
    """Return the x of a control step in a chart with step_count steps, counted from 1."""
    return CHART_X + step * (CURVE_END_X - CHART_X) / step_count


def draw_checked_steps(drawing: TestDrawing, chart: Chart, scale: Scale,
                       checked: CheckedSteps) -> None:
    """Add a check's number at its step, or on the marked interval of its steps."""
    step_count = len(chart.values)
    middle = (checked.first + checked.last) // 2
    middle_y = scale.y_for_value(chart.values[middle - 1])
    if checked.first != checked.last:
        first_x = x_for_step(checked.first, step_count)
        last_x = x_for_step(checked.last, step_count)
        mark = f'm0,{-INTERVAL_MARK_HEIGHT} v{2 * INTERVAL_MARK_HEIGHT}'
        drawing.line(f'M{first_x:g},{middle_y:g} {mark} M{first_x:g},{middle_y:g} H{last_x:g} '
                     f'{mark}', 'interval')
    drawing.badge(x_for_step(middle, step_count), middle_y, checked.badge)


def draw_step_value(drawing: TestDrawing, chart: Chart, scale: Scale, step: int) -> None:
    """Add the value of a control step: beside the first step, above every other one."""
    value = chart.values[step - 1]
    x, y = x_for_step(step, len(chart.values)), scale.y_for_value(value)
    if step == 1:
        drawing.text(x + 6, y + 4, number_text(value), 'note')
    else:
        drawing.text(x, y - 6, number_text(value), 'note', 'middle')


def draw_chart(drawing: TestDrawing, chart: Chart) -> None:
    """Add one chart over the control steps, with its limit, its values and its checks."""
    top = drawing.cursor_y + 38
    scale = chart_scale(top, (*chart.values, chart.limit or 0.0))
    drawing.text(LEFT_X, top - 13, chart.title, 'head')
    drawing.line(f'M{CHART_X},{scale.zero_y:g} H{RIGHT_X}', 'axis')
    drawing.text(CHART_X - 4, scale.zero_y + 4, '0', 'note', 'end')
    if chart.limit is not None:
        draw_limit(drawing, scale, chart.limit)
    points = ' '.join(
        f'{x_for_step(step, len(chart.values)):.1f},{scale.y_for_value(value):.1f}'
        for step, value in enumerate(chart.values, start=1))
    drawing.line(f'M{points}', 'curve')
    for step in chart.labelled_steps:
        draw_step_value(drawing, chart, scale, step)
    for checked in chart.checked_steps:
        draw_checked_steps(drawing, chart, scale, checked)
    drawing.cursor_y = top + (CHART_HEIGHT if any(chart.values) else FLAT_CHART_HEIGHT)


def draw_curves(drawing: TestDrawing, curves: Curves) -> None:
    """Add the charts, and the numbers of some control steps under the last one."""
    for chart in curves.charts:
        draw_chart(drawing, chart)
    step_count = len(curves.charts[0].values)
    axis_y = drawing.cursor_y
    drawing.cursor_y += 16
    drawing.text(CHART_X, drawing.cursor_y, 'step 1', 'note')
    for step in range(STEPS_TO_OUTPUT_LIMIT, step_count + 1, STEPS_TO_OUTPUT_LIMIT):
        x = x_for_step(step, step_count)
        drawing.line(f'M{x:g},{axis_y:g} v4', 'axis')
        is_last = step == step_count
        drawing.text(RIGHT_X if is_last else x, drawing.cursor_y, f'step {step}', 'note',
                     'end' if is_last else 'middle')


def draw_table(drawing: TestDrawing, table: Table) -> None:
    """Add the states: one column per moment, one row per quantity, the checked values framed."""
    column_width = (RIGHT_X - LEFT_X - NAME_WIDTH) / len(table.columns)
    drawing.cursor_y += 16
    for index, column in enumerate(table.columns):
        middle = LEFT_X + NAME_WIDTH + (index + 0.5) * column_width
        drawing.text(middle, drawing.cursor_y, column, 'head', 'middle')
    drawing.cursor_y += 6
    for row in table.rows:
        draw_row(drawing, row, column_width)
    drawing.cursor_y += 4


def draw_row(drawing: TestDrawing, row: Row, column_width: float) -> None:
    """Add one row of a table: its name, its values, and a frame around each checked value."""
    drawing.line(f'M{LEFT_X},{drawing.cursor_y:g} H{RIGHT_X}', 'rule')
    drawing.text(LEFT_X, drawing.cursor_y + 15, row.label, 'note')
    for index, value in enumerate(row.values):
        x = LEFT_X + NAME_WIDTH + index * column_width
        middle = x + column_width / 2
        if index in row.badges:
            middle += NUMBER_DISC_RADIUS / 2  # clear of the disc
            drawing.rect(x + 2, drawing.cursor_y + 2, column_width - 4, ROW_HEIGHT - 4, 'checked',
                         3)
            drawing.badge(x + NUMBER_DISC_RADIUS + 1, drawing.cursor_y + ROW_HEIGHT / 2,
                          row.badges[index])
        drawing.text(middle, drawing.cursor_y + 15, number_text(value), '', 'middle')
    drawing.cursor_y += ROW_HEIGHT


def draw_library_calls(drawing: TestDrawing, library_calls: Sequence[str], badge: int) -> None:
    """Add the library's calls in a frame, the first one on top, with the check's number."""
    height = len(library_calls) * CALL_HEIGHT + 6
    drawing.rect(CHECK_X, drawing.cursor_y + 6, CALLS_FRAME_WIDTH, height, 'checked', 4)
    drawing.badge(CHECK_X + CALLS_FRAME_WIDTH, drawing.cursor_y + 6, badge)
    for call in library_calls:
        drawing.cursor_y += CALL_HEIGHT
        drawing.text(CHECK_X + 10, drawing.cursor_y + 2, call, 'mono')
    drawing.cursor_y += 14


def draw_calls(drawing: TestDrawing, calls: Calls) -> None:
    """Add each command of the test, and the library's calls of those that the test checks."""
    for command in calls.commands:
        drawing.cursor_y += CALL_HEIGHT
        text = f'setSpeed({command.value})'
        if command.badge is None:
            drawing.text(LEFT_X, drawing.cursor_y, text, 'mono before')
            drawing.text(RIGHT_X, drawing.cursor_y, 'before the check', 'note', 'end')
        else:
            drawing.text(LEFT_X, drawing.cursor_y, text, 'mono')
            drawing.text(RIGHT_X, drawing.cursor_y, 'calls the library:', 'note', 'end')
            draw_library_calls(drawing, command.library_calls, command.badge)


def draw_checks(drawing: TestDrawing, checks: Sequence[Check]) -> None:
    """Add the list of the test's checks, each with its number."""
    drawing.cursor_y += 6
    for check in checks:
        drawing.cursor_y += CHECK_HEIGHT
        drawing.badge(LEFT_X + NUMBER_DISC_RADIUS, drawing.cursor_y - 4, check.badge)
        drawing.text(CHECK_X, drawing.cursor_y, check.text)


def draw_content(drawing: TestDrawing, content: Union[Bars, Curves, Table, Calls]) -> None:
    """Add a picture's bars, curves, table or calls."""
    if isinstance(content, Bars):
        draw_bars(drawing, content)
    elif isinstance(content, Curves):
        draw_curves(drawing, content)
    elif isinstance(content, Table):
        draw_table(drawing, content)
    else:
        draw_calls(drawing, content)


WITHIN_TOLERANCE = f'within {TOLERANCE:.4f}'
# The badge of the only check of a test, in the columns of a table
FIRST_CHECK = 1
SECOND_CHECK = 2
THIRD_CHECK = 3


def speed_text(speed: float) -> str:
    """Return a wheel speed with its unit."""
    return f'{number_text(speed)} rad/s'


def step_label(step: int) -> str:
    """Return the name of a control step, counted from 1."""
    return f'step {step}'


def state_table(columns: Tuple[str, ...], states: Sequence[State], checked_column: int) -> Table:
    """Return the table of the stored values, with one check for all values of a column."""
    badges = {checked_column: FIRST_CHECK}
    return Table(columns, (
        Row('error (rad/s)', tuple(state.error for state in states), badges),
        Row('sum (rad/s)', tuple(state.error_sum for state in states), badges),
        Row('change (rad/s)', tuple(state.error_change for state in states), badges),
        Row('previous (rad/s)', tuple(state.previous_error for state in states), badges)))


def steps_table(columns: Tuple[str, ...], steps: Sequence[Step], output_badges: Dict[int, int],
                sum_badges: Dict[int, int]) -> Table:
    """Return the table of control steps: the two speeds, the output and the sum."""
    return Table(columns, (
        Row('target (rad/s)', tuple(step.target for step in steps), {}),
        Row('wheel (rad/s)', tuple(step.measured for step in steps), {}),
        Row('output (PWM units)', tuple(step.output for step in steps), output_badges),
        Row('sum (rad/s)', tuple(step.error_sum for step in steps), sum_badges)))


def output_chart(steps: Sequence[Step], checked_steps: Tuple[CheckedSteps, ...],
                 labelled_steps: Tuple[int, ...] = (), limit: Optional[float] = None) -> Chart:
    """Return the chart of the returned output after each control step."""
    return Chart('Output (PWM units)', tuple(step.output for step in steps), checked_steps,
                 labelled_steps, limit)


def sum_chart(steps: Sequence[Step], checked_steps: Tuple[CheckedSteps, ...],
              labelled_steps: Tuple[int, ...] = ()) -> Chart:
    """Return the chart of the sum of the errors after each control step."""
    return Chart('Sum of the errors (rad/s)', tuple(step.error_sum for step in steps),
                 checked_steps, labelled_steps)


def constructed_state_figure() -> TestFigure:
    """Return the picture of the values that a new PID stores."""
    return TestFigure('StateIsZeroWhenConstructed',
                      state_table(('new PID',), (WheelPid().state,), checked_column=0),
                      (Check(FIRST_CHECK, 'all four stored values are exactly 0'),),
                      'no control step has run.')


def first_output_figure() -> TestFigure:
    """Return the picture of the three parts of the first output."""
    first = WheelPid().compute(FIRST_TARGET, 0.0)
    return TestFigure('FirstOutputIsTheSumOfTheThreeGainsForAnErrorOfOne',
                      Bars((BarStep(f'target {speed_text(FIRST_TARGET)}, wheel at rest', first),),
                           OUTPUT_LIMIT),
                      (Check(FIRST_CHECK,
                             f'the output is {number_text(first.output)}, {WITHIN_TOLERANCE}'),),
                      f'the error is {speed_text(FIRST_TARGET)}, so each of the three part bars '
                      'is as high as its gain.')


def small_limit_figure() -> TestFigure:
    """Return the picture of two steps with a limit that only the first one exceeds."""
    pid = WheelPid(UNIT_GAINS, SMALL_LIMIT)
    steps = (pid.compute(SMALL_TARGET, 0.0), pid.compute(SMALL_TARGET, 0.0))
    checks = tuple(
        Check(badge, f'output {number_text(step.output)}, sum {speed_text(step.error_sum)}, '
                     f'{WITHIN_TOLERANCE}')
        for badge, step in enumerate(steps, start=FIRST_CHECK))
    return TestFigure('IntegralWaitsWhileTheDerivativePushesTheOutputBeyondItsLimit',
                      Bars(tuple(BarStep(step_label(number), step)
                                 for number, step in enumerate(steps, start=1)), SMALL_LIMIT),
                      checks,
                      f'the error is {speed_text(SMALL_TARGET)} in both steps. The bar I is '
                      "calculated with this error, also in step 1, which doesn't keep it.")


def reset_clears_state_figure() -> TestFigure:
    """Return the picture of the stored values before and after reset()."""
    pid = WheelPid()
    measured_speeds = (HELD_BACK, HELD_BACK + SPEED_CHANGE)
    for measured in measured_speeds:
        pid.compute(TARGET, measured)
    before = pid.state
    pid.reset()
    return TestFigure('ResetClearsTheStoredState',
                      state_table((f'after {len(measured_speeds)} steps', 'after reset()'),
                                  (before, pid.state), checked_column=1),
                      (Check(FIRST_CHECK, 'all four stored values are exactly 0'),),
                      'the errors of the two steps differ, so each value differs from 0 before.')


def output_limit_figure() -> TestFigure:
    """Return the picture of a raw output far beyond the limit."""
    step = WheelPid().compute(SPEED_BEYOND_LIMIT, 0.0)
    return TestFigure('OutputStopsAtItsLimit',
                      Bars((BarStep(f'target {speed_text(SPEED_BEYOND_LIMIT)}, wheel at rest',
                                    step),), OUTPUT_LIMIT),
                      (Check(FIRST_CHECK, f'the output is exactly {number_text(step.output)}'),),
                      'the dashed box is the part of the raw output that the limit cuts off.')


def held_back_figure(name: str, gains: Gains, caption: str) -> TestFigure:
    """Return the picture of a held back wheel over twice the steps that reach the limit."""
    pid = WheelPid(gains)
    steps = (*pid.run_held_back_steps(), *pid.run_held_back_steps())
    noted, first_checked, last = STEPS_TO_OUTPUT_LIMIT, STEPS_TO_OUTPUT_LIMIT + 1, len(steps)
    # The error is positive, so the output goes to the limit that has the I gain's sign
    limit = copysign(OUTPUT_LIMIT, gains.integral)
    return TestFigure(
        name,
        Curves((output_chart(steps, (CheckedSteps(FIRST_CHECK, first_checked, last),),
                             limit=limit),
                sum_chart(steps, (CheckedSteps(SECOND_CHECK, noted, noted),
                                  CheckedSteps(SECOND_CHECK, last, last)),
                          labelled_steps=((noted + last) // 2,)))),
        (Check(FIRST_CHECK,
               f'exactly {number_text(limit)} in each of steps {first_checked} to {last}'),
         Check(SECOND_CHECK, f'the same sum after steps {noted} and {last}, exactly')),
        caption)


def too_slow_figure() -> TestFigure:
    """Return the picture of the held back wheel with the test's gains."""
    return held_back_figure('IntegralStaysConstantAtTheOutputLimitWhileTheWheelIsTooSlow',
                            TEST_GAINS, f'the wheel is held back at {speed_text(HELD_BACK)}.')


def negative_gain_figure() -> TestFigure:
    """Return the picture of the held back wheel with a negative I gain."""
    gains = TEST_GAINS._replace(integral=-TEST_GAINS.integral)
    return held_back_figure('IntegralStaysConstantAtTheOtherLimitWithANegativeIGain', gains,
                            f'the same wheel, with an I gain of {number_text(gains.integral)}.')


def too_fast_figure() -> TestFigure:
    """Return the picture of a wheel that is too fast while the output is at its limit."""
    pid = WheelPid()
    before = pid.run_held_back_steps()[-1]
    doubled = TEST_GAINS._replace(integral=I_GAIN_FACTOR * TEST_GAINS.integral)
    pid.update_gains(doubled)
    after = pid.compute(TARGET, TARGET + SPEED_CHANGE)
    last, next_step = STEPS_TO_OUTPUT_LIMIT, STEPS_TO_OUTPUT_LIMIT + 1
    return TestFigure('IntegralShrinksAtTheOutputLimitWhenTheWheelIsTooFast',
                      steps_table((step_label(last), step_label(next_step)), (before, after),
                                  output_badges={1: FIRST_CHECK}, sum_badges={1: SECOND_CHECK}),
                      (Check(FIRST_CHECK, f'the output is exactly {number_text(after.output)}'),
                       Check(SECOND_CHECK, f'the sum is {speed_text(SPEED_CHANGE)} smaller, '
                                           f'{WITHIN_TOLERANCE}')),
                      f'before step {next_step}, the I gain is raised from '
                      f'{number_text(TEST_GAINS.integral)} to {number_text(doubled.integral)}.')


def zero_gain_figure() -> TestFigure:
    """Return the picture of the held back wheel with an I gain of zero."""
    steps = WheelPid(TEST_GAINS._replace(integral=0.0)).run_held_back_steps()
    last = len(steps)
    return TestFigure('IntegralStaysZeroWhileTheIGainIsZero',
                      Curves((output_chart(steps, (), labelled_steps=(1, last)),
                              sum_chart(steps, (CheckedSteps(FIRST_CHECK, 1, last),)))),
                      (Check(FIRST_CHECK,
                             f'the sum is exactly 0 after each of the {last} steps'),),
                      "the wheel is held back, and only P and D act. The output isn't checked.")


def cleared_between_steps_figure() -> TestFigure:
    """Return the picture of two updates of the gains between two control steps."""
    pid = WheelPid()
    pid.run_held_back_steps()
    gains = (TEST_GAINS, TEST_GAINS._replace(integral=0.0), TEST_GAINS)
    sums = [pid.state.error_sum]
    for updated in gains[1:]:
        pid.update_gains(updated)
        sums.append(pid.state.error_sum)
    return TestFigure('IntegralIsClearedWhenTheIGainIsZeroBetweenTwoSteps',
                      Table((step_label(STEPS_TO_OUTPUT_LIMIT), 'update 1', 'update 2'), (
                          Row('I gain', tuple(gain.integral for gain in gains), {}),
                          Row('sum (rad/s)', tuple(sums), {1: FIRST_CHECK, 2: SECOND_CHECK}))),
                      (Check(FIRST_CHECK, 'the sum is exactly 0 after the first update'),
                       Check(SECOND_CHECK, 'the sum is still exactly 0 after the second')),
                      'no control step runs between the two updates of the gains.')


def target_becomes_zero_figure() -> TestFigure:
    """Return the picture of a wheel at its target speed whose target becomes zero."""
    pid = WheelPid()
    pid.run_held_back_steps()
    pid.compute(TARGET, TARGET)
    stop = pid.compute(0.0, TARGET)
    return TestFigure('OutputHasOnlyPAndDWhenTheTargetBecomesZero',
                      Bars((BarStep(f'target {speed_text(stop.target)}, '
                                    f'wheel at {speed_text(stop.measured)}', stop),),
                           OUTPUT_LIMIT),
                      (Check(FIRST_CHECK,
                             f'the output is {number_text(stop.output)}, {WITHIN_TOLERANCE}'),),
                      'the bar I is zero, and the output is directed against the rotation.')


def zero_target_figure() -> TestFigure:
    """Return the picture of four wheel speeds at a target of zero."""
    pid = WheelPid()
    before = pid.run_held_back_steps()[-1]
    steps = (before, *(pid.compute(0.0, speed) for speed in SPEEDS_AT_ZERO_TARGET))
    columns = tuple(str(STEPS_TO_OUTPUT_LIMIT + index) for index in range(len(steps)))
    checked = {column: FIRST_CHECK for column in range(1, len(steps))}
    return TestFigure('IntegralStaysZeroWhileTheTargetIsZero',
                      steps_table(columns, steps, output_badges={}, sum_badges=checked),
                      (Check(FIRST_CHECK, 'the sum is exactly 0 after each of the '
                                          f'{len(checked)} steps'),),
                      f'the columns are control steps. Step {columns[0]} is the last one with a '
                      "nonzero target. The outputs aren't checked.")


def sign_change_figure() -> TestFigure:
    """Return the picture of a target that changes its sign without a zero in between."""
    pid = WheelPid()
    steps = (pid.run_held_back_steps()[-1], pid.compute(-TARGET, 0.0), pid.compute(-TARGET, 0.0))
    columns = tuple(step_label(STEPS_TO_OUTPUT_LIMIT + index) for index in range(len(steps)))
    return TestFigure('IntegralShrinksStepByStepWhenTheTargetChangesItsSign',
                      steps_table(columns, steps, output_badges={1: SECOND_CHECK},
                                  sum_badges={1: FIRST_CHECK, 2: THIRD_CHECK}),
                      (Check(FIRST_CHECK,
                             f'the sum is {speed_text(TARGET)} smaller, {WITHIN_TOLERANCE}'),
                       Check(SECOND_CHECK, 'the output is above 0'),
                       Check(THIRD_CHECK,
                             f'the sum is {speed_text(2 * TARGET)} smaller, {WITHIN_TOLERANCE}')),
                      f'the target goes from {number_text(TARGET)} to {speed_text(-TARGET)}, and '
                      'the wheel stands still.')


def output_after_reset_figure() -> TestFigure:
    """Return the picture of the first step after a reset, next to that of a new PID."""
    reset_pid = WheelPid()
    reset_pid.run_held_back_steps()
    reset_pid.reset()
    steps = [pid.compute(TARGET, HELD_BACK) for pid in (reset_pid, WheelPid())]
    return TestFigure('OutputAfterAResetIsThatOfANewPid',
                      Table(('after reset()', 'new PID'), (
                          Row('target (rad/s)', tuple(step.target for step in steps), {}),
                          Row('wheel (rad/s)', tuple(step.measured for step in steps), {}),
                          Row('output (PWM units)', tuple(step.output for step in steps),
                              {0: FIRST_CHECK, 1: FIRST_CHECK}))),
                      (Check(FIRST_CHECK, 'the two outputs are exactly equal'),),
                      'both PIDs run the same step.')


def run_command_for(value: int) -> RunCommand:
    """Return the command to the motor's run() that belongs to the sign of a motor command."""
    if value == 0:
        return RunCommand.RELEASE
    return RunCommand.FORWARD if value > 0 else RunCommand.BACKWARD


def library_calls_for(value: int, last_command: RunCommand) -> Tuple[str, ...]:
    """Return the calls that AdafruitMotorController::setSpeed() makes for a motor command."""
    command = run_command_for(value)
    run_call = f'run({command.name})'
    if command is RunCommand.RELEASE:
        return ('fullOff()', run_call)
    first_calls = ('fullOff()',) if command is not last_command else ()
    return (*first_calls, run_call, f'setSpeed({abs(value)})')


def calls_of_commands(values: Sequence[int], checked: Sequence[int]) -> Calls:
    """Return the test's motor commands with their calls. checked holds the checked indices."""
    commands = []
    last_command = RunCommand.RELEASE  # as last_run_command_ after the start
    for index, value in enumerate(values):
        badge = checked.index(index) + 1 if index in checked else None
        commands.append(Command(value, library_calls_for(value, last_command), badge))
        last_command = run_command_for(value)
    return Calls(tuple(commands))


def calls_figure(name: str, values: Sequence[int], checked: Sequence[int],
                 caption: str) -> TestFigure:
    """Return the picture of a test of the motor driver's calls."""
    checks = tuple(Check(badge, 'exactly these calls, in this order')
                   for badge in range(1, len(checked) + 1))
    return TestFigure(name, calls_of_commands(values, checked), checks, caption)


def first_command_figures() -> Tuple[TestFigure, ...]:
    """Return the pictures of the three tests of the first command after the start."""
    return (
        calls_figure('RequestsFullOffFirstWhenTheFirstCommandIsForward', (NEXT_PWM,), (0,),
                     'the first command drives forward.'),
        calls_figure('RequestsFullOffFirstWhenTheFirstCommandIsBackward', (-NEXT_PWM,), (0,),
                     'the first command drives backward.'),
        calls_figure('RequestsFullOffAndReleaseWhenTheFirstCommandIsZero', (0,), (0,),
                     'the first command is zero.'),
    )


def direction_figures() -> Tuple[TestFigure, ...]:
    """Return the pictures of a command in the same and in the other direction."""
    return (
        calls_figure('ChangesOnlyTheDutyWhileTheDirectionStays',
                     (DRIVING_PWM, NEXT_PWM, -DRIVING_PWM, -NEXT_PWM), (1, 3),
                     'the direction stays, so there is no full off.'),
        calls_figure('RequestsFullOffBeforeChangingDirection',
                     (DRIVING_PWM, -NEXT_PWM, -DRIVING_PWM, NEXT_PWM), (1, 3),
                     'the full off comes before the new direction.'),
    )


def stop_figures() -> Tuple[TestFigure, ...]:
    """Return the pictures of a zero command after a drive and after another zero."""
    return (
        calls_figure('RequestsFullOffAndReleaseForZero', (DRIVING_PWM, 0, -DRIVING_PWM, 0), (1, 3),
                     'a zero after each direction.'),
        calls_figure('RequestsReleaseAgainOnRepeatedZero', (0, 0), (1,),
                     'the second zero causes both calls again.'),
    )


def restart_figures() -> Tuple[TestFigure, ...]:
    """Return the picture of a drive command after a zero command."""
    return (
        calls_figure('RequestsFullOffFirstAndTheDutyLastWhenAReleasedMotorStarts',
                     (DRIVING_PWM, 0, NEXT_PWM), (2,),
                     'the third command requests forward drive again.'),
    )


def figure_html(figure: TestFigure) -> str:
    """Return the HTML of one picture: its SVG and its caption."""
    drawing = TestDrawing(f'pidt-{figure.name}')
    draw_content(drawing, figure.content)
    draw_checks(drawing, figure.checks)
    return (f'<figure class="pidt-picture">\n{drawing.svg(f"The test {figure.name}")}\n'
            f'<figcaption>{breakable_name(figure.name)}: {figure.caption}</figcaption>\n'
            '</figure>')


class Include(NamedTuple):
    """One include of the page: the end of its file name, and its pictures in their order."""

    name: str
    figures: Callable[[], Tuple[TestFigure, ...]]


# In the order of the page, which is the order in which the tests run
INCLUDES = (
    Include('new-pid', lambda: (constructed_state_figure(), first_output_figure())),
    Include('small-limit', lambda: (small_limit_figure(),)),
    Include('reset', lambda: (reset_clears_state_figure(),)),
    Include('limit', lambda: (output_limit_figure(), too_slow_figure(), negative_gain_figure())),
    Include('too-fast', lambda: (too_fast_figure(),)),
    Include('zero-gain', lambda: (zero_gain_figure(), cleared_between_steps_figure())),
    Include('zero-target', lambda: (target_becomes_zero_figure(), zero_target_figure())),
    Include('sign-change', lambda: (sign_change_figure(),)),
    Include('reset-and-new', lambda: (output_after_reset_figure(),)),
    Include('first-command', first_command_figures),
    Include('direction', direction_figures),
    Include('stop', stop_figures),
    Include('restart', restart_figures),
)
WRITTEN_BY = '<!-- Written by scripts/figures/pid_test_figures.py -->'


def write_include(name: str, content: str) -> None:
    """Write one include of the page, with the comment that names this script."""
    with open(f'includes/pid-tests-{name}.html', 'w', encoding='utf-8') as include:
        include.write(f'{WRITTEN_BY}\n{content}\n')


def main() -> None:
    """Write the style and the pictures of each section."""
    write_include('style', style_element(RULES))
    for name, figures in INCLUDES:
        pictures = '\n'.join(figure_html(figure) for figure in figures())
        write_include(name, f'<div class="pidt-grid">\n{pictures}\n</div>')


if __name__ == '__main__':
    main()

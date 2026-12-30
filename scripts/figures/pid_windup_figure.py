"""Generate the figure of the blocked wheel on docs/packages/diffbot_base/pid.md.

It writes includes/pid-windup.html: the sum of the errors and the motor command of one wheel that
is blocked and then free again, with and without rule 2 of the page, as inline SVG that follows
the site's light and dark colors. Rule 2 is lines 38 to 42 of diffbot's lib/pid/pid.cpp.

All values are calculated, none is measured. The PID is WheelPid of pid_test_figures.py, which
repeats PID::compute() of that file, with the firmware's gains of pid_figures.py. The gains and
the measured speeds are rounded to the firmware's type float, because a raw output close to a
whole number gives another motor command with the exact values. The sum is a double in both.
Without a limit, WheelPid never finds a raw output beyond one, so it keeps every error: this is
the PID without rule 2. motor_command() limits the raw output of both. Once the wheel is
free, the calculation assumes that its speed is in proportion to the motor command of the step
before. The ratio takes two numbers of the logged control step of pid_figures.py as a scale. The
speed was measured before that step's command was set, so the log doesn't show the wheel's answer
to the command. The page's text repeats some of the numbers, and tests/test_pid_windup_figure.py
compares them.

Run from the repository root after changing the figure:

    python3 scripts/figures/pid_windup_figure.py
"""

from enum import Enum
from itertools import takewhile
import math
import struct
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Sequence
from typing import Tuple

from board_drawings import Box
from board_drawings import Drawing
from board_drawings import Point
from board_drawings import svg_element
from board_drawings import write_include
from pid_figures import CONTROL_RATE
from pid_figures import K_D
from pid_figures import K_I
from pid_figures import K_P
from pid_figures import LOGGED_STEP
from pid_figures import motor_command
from pid_figures import PWM_MAX
from pid_test_figures import Gains
from pid_test_figures import WheelPid


def as_float(value: float) -> float:
    """Return the value that the firmware's 32-bit type float stores for a number."""
    return struct.unpack('<f', struct.pack('<f', value))[0]


GAINS = Gains(as_float(K_P), as_float(K_I), as_float(K_D))
# rad/s per unit of the motor command, for a wheel that turns freely
SPEED_PER_COMMAND = LOGGED_STEP.measured_speed / LOGGED_STEP.motor_command


class Example(NamedTuple):
    """A wheel that is blocked from step 1 on and free after last_blocked_step."""

    target: float  # rad/s
    last_blocked_step: int
    last_step: int


EXAMPLE = Example(target=6.0, last_blocked_step=339, last_step=600)


class ControlStep(NamedTuple):
    """What one control step stores and commands."""

    number: int
    error_sum: float  # rad/s, stored for the next step
    motor_command: int


class Variant(Enum):
    """The two PIDs of the figure. The value is the CSS class of the PID's lines."""

    WITH_RULE_2 = 'with-rule'
    WITHOUT_RULE_2 = 'without-rule'

    def new_pid(self) -> WheelPid:
        """Return a PID with a cleared sum that follows this variant's rules."""
        limit = PWM_MAX if self is Variant.WITH_RULE_2 else math.inf
        return WheelPid(GAINS, limit)


def control_steps(example: Example, variant: Variant) -> List[ControlStep]:
    """Return the control steps of the example with one of the two PIDs."""
    pid = variant.new_pid()
    steps: List[ControlStep] = []
    for number in range(1, example.last_step + 1):
        free = number > example.last_blocked_step
        speed = SPEED_PER_COMMAND * steps[-1].motor_command if free else 0.0
        result = pid.compute(example.target, as_float(speed))
        steps.append(ControlStep(number, result.error_sum, motor_command(result.raw_output)))
    return steps


def steps_at_limit_after_release(example: Example, variant: Variant) -> int:
    """Return for how many steps in a row the free wheel's command is still the largest one."""
    free_steps = control_steps(example, variant)[example.last_blocked_step:]
    return len(list(takewhile(lambda step: step.motor_command == PWM_MAX, free_steps)))


def check_example(example: Example) -> None:
    """Stop when the example doesn't show what rule 2 changes.

    The motor command has to be at its limit when the wheel comes free. With rule 2, it has to
    leave the limit in the next step. Without rule 2, it has to stay there for some steps and to
    leave the limit before the example ends.
    """
    for variant in Variant:
        steps = control_steps(example, variant)
        if steps[example.last_blocked_step - 1].motor_command != PWM_MAX:
            raise ValueError(f'the motor command is below {PWM_MAX} in step '
                             f'{example.last_blocked_step}, before the wheel comes free')
    first_free_step = example.last_blocked_step + 1
    if steps_at_limit_after_release(example, Variant.WITH_RULE_2) > 0:
        raise ValueError(f'with rule 2, the motor command is still {PWM_MAX} in step '
                         f'{first_free_step}, the first one with a free wheel')
    steps_at_limit = steps_at_limit_after_release(example, Variant.WITHOUT_RULE_2)
    if steps_at_limit == 0:
        raise ValueError(f'without rule 2, the motor command is already below {PWM_MAX} in step '
                         f'{first_free_step}')
    if example.last_blocked_step + steps_at_limit == example.last_step:
        raise ValueError(f'the motor command is still {PWM_MAX} in the last step, '
                         f'{example.last_step}')


WIDTH = 360
HEIGHT = 370
STEP_TICKS = range(0, EXAMPLE.last_step + 1, 100)
LEGEND_LINE_LENGTH = 24.0


class Chart(NamedTuple):
    """One of the two charts: where it lies, its title, its largest value and its labels."""

    area: Box
    title: str  # SVG markup
    highest: float
    ticks: Tuple[int, ...]

    def x_for(self, step: int) -> float:
        """Return the x at which a control step is drawn."""
        return self.area.x + step / EXAMPLE.last_step * self.area.width

    def y_for(self, value: float) -> float:
        """Return the y at which a value is drawn."""
        return self.area.bottom - value / self.highest * self.area.height


def symbol(name: str) -> str:
    """Return the SVG markup of a quantity's symbol, in italics."""
    return f'<tspan class="symbol">{name}</tspan>'


SUM_CHART = Chart(Box(38, 76, 312, 104), 'Stored sum (rad/s)', 2200.0, (0, 1000, 2000))
COMMAND_CHART = Chart(Box(38, 210, 312, 104), f'Motor command {symbol("u")}', 290.0,
                      (0, 100, 200, PWM_MAX))
VARIANT_NAMES: Dict[Variant, str] = {
    Variant.WITH_RULE_2: 'with rule 2, as in the firmware',
    Variant.WITHOUT_RULE_2: 'without rule 2',
}

TITLE = ('The sum of the errors and the motor command of a wheel that is blocked and then free, '
         'with and without rule 2')

FG = 'var(--md-default-fg-color)'
FG_LIGHT = 'var(--md-default-fg-color--light)'
RULES = (
    ('.md-typeset figure.pid-windup-figure', 'margin:1em auto;width:100%;max-width:480px'),
    ('.pid-windup', 'width:100%;height:auto;--pid-with:#1e63c4;--pid-without:#b3541e;'
                    'font-family:var(--md-text-font-family,Roboto),sans-serif'),
    ('[data-md-color-scheme=slate] .pid-windup', '--pid-with:#82b1ff;--pid-without:#ffab73'),
    ('.pid-windup text', f'fill:{FG};font-size:12px'),
    ('.pid-windup .note', f'font-size:11px;fill:{FG_LIGHT}'),
    ('.pid-windup .value', 'font-weight:700'),
    ('.pid-windup .symbol', 'font-style:italic'),
    ('.pid-windup .axis', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
    ('.pid-windup .limit', f'fill:none;stroke:{FG_LIGHT};stroke-width:1;stroke-dasharray:2 3'),
    ('.pid-windup .blocked', 'fill:var(--md-default-fg-color--lightest)'),
    ('.pid-windup .with-rule', 'fill:none;stroke:var(--pid-with);stroke-width:2'),
    ('.pid-windup .without-rule', 'fill:none;stroke:var(--pid-without);stroke-width:2;'
                                  'stroke-dasharray:6 3'),
    ('.pid-windup .span', f'fill:none;stroke:{FG};stroke-width:1.2'),
)


def draw_legend(drawing: Drawing) -> None:
    """Add the names of the two lines above the charts."""
    for index, (variant, name) in enumerate(VARIANT_NAMES.items()):
        y = 14 + index * 18
        drawing.line(f'M{SUM_CHART.area.x:g},{y} h{LEGEND_LINE_LENGTH:g}', variant.value)
        drawing.text(SUM_CHART.area.x + LEGEND_LINE_LENGTH + 6, y + 4, name)


def draw_blocked_time(drawing: Drawing, chart: Chart) -> None:
    """Add the shaded control steps in which the wheel is blocked."""
    drawing.rect(chart.area.x, chart.area.y,
                 chart.x_for(EXAMPLE.last_blocked_step) - chart.area.x, chart.area.height,
                 'blocked')


def draw_axes(drawing: Drawing, chart: Chart) -> None:
    """Add a chart's axes with the labels of its values, and its title."""
    area = chart.area
    drawing.line(f'M{area.x:g},{area.y:g} V{area.bottom:g} H{area.right:g}', 'axis')
    for value in chart.ticks:
        drawing.line(f'M{area.x - 4:g},{chart.y_for(value):.1f} h4', 'axis')
        drawing.text(area.x - 7, round(chart.y_for(value) + 4, 1), str(value), 'note', 'end')
    for step in STEP_TICKS:
        drawing.line(f'M{chart.x_for(step):g},{area.bottom:g} v4', 'axis')
    drawing.text_markup(4, area.y - 8, chart.title, 'note')


def draw_step_labels(drawing: Drawing) -> None:
    """Add the control steps and their nominal times below the lower chart."""
    area = COMMAND_CHART.area
    for step in STEP_TICKS:
        x = COMMAND_CHART.x_for(step)
        drawing.text(x, area.bottom + 16, str(step), 'note', 'middle')
        drawing.text(x, area.bottom + 30, f'{step / CONTROL_RATE:g} s', 'note', 'middle')
    drawing.text(area.right, area.bottom + 46, 'Control step, and its time at the nominal rate',
                 'note', 'end')


def bends(points: Sequence[Point]) -> List[Point]:
    """Return the points at which a line changes its direction, with its two ends."""
    inner = [middle for before, middle, after in zip(points, points[1:], points[2:])
             if not math.isclose(middle.y - before.y, after.y - middle.y, abs_tol=1e-6)]
    return [points[0], *inner, points[-1]]


def draw_line(drawing: Drawing, chart: Chart, values: Sequence[float], variant: Variant) -> None:
    """Add the line of a value per control step."""
    points = [Point(chart.x_for(index + 1), chart.y_for(value))
              for index, value in enumerate(values)]
    drawing.line('M' + ' L'.join(f'{point.x:.1f},{point.y:.1f}' for point in bends(points)),
                 variant.value)


def draw_sums_at_release(drawing: Drawing) -> None:
    """Add each PID's stored sum at the last blocked step, next to its line."""
    x = SUM_CHART.x_for(EXAMPLE.last_blocked_step) - 6
    for variant in Variant:
        error_sum = control_steps(EXAMPLE, variant)[EXAMPLE.last_blocked_step - 1].error_sum
        # The rising line leaves its room to the left, the level one above it
        shift = 4 if variant is Variant.WITHOUT_RULE_2 else -7
        label_x = x - 14 if variant is Variant.WITHOUT_RULE_2 else x
        drawing.text(label_x, round(SUM_CHART.y_for(error_sum) + shift, 1), f'{error_sum:.0f}',
                     'value', 'end')


def draw_extra_time(drawing: Drawing) -> None:
    """Add the steps for which the command stays at its limit only without rule 2."""
    extra_steps = steps_at_limit_after_release(EXAMPLE, Variant.WITHOUT_RULE_2)
    start = COMMAND_CHART.x_for(EXAMPLE.last_blocked_step)
    end = COMMAND_CHART.x_for(EXAMPLE.last_blocked_step + extra_steps)
    y = COMMAND_CHART.y_for(PWM_MAX) - 7
    drawing.line(f'M{start:.1f},{y - 4:.1f} v8 M{start:.1f},{y:.1f} H{end:.1f} M{end:.1f},'
                 f'{y - 4:.1f} v8', 'span')
    drawing.text(round(end + 6, 1), round(y + 4, 1), f'{extra_steps / CONTROL_RATE:.1f} s longer',
                 'value')


def windup_figure() -> str:
    """Return the two charts as an SVG element."""
    drawing = Drawing()
    draw_legend(drawing)
    for chart in (SUM_CHART, COMMAND_CHART):
        draw_blocked_time(drawing, chart)
        draw_axes(drawing, chart)
    draw_step_labels(drawing)
    limit_y = COMMAND_CHART.y_for(PWM_MAX)
    drawing.line(f'M{COMMAND_CHART.area.x:g},{limit_y:.1f} H{COMMAND_CHART.area.right:g}', 'limit')
    for variant in reversed(Variant):
        steps = control_steps(EXAMPLE, variant)
        draw_line(drawing, SUM_CHART, [step.error_sum for step in steps], variant)
        draw_line(drawing, COMMAND_CHART, [step.motor_command for step in steps], variant)
    draw_sums_at_release(drawing)
    draw_extra_time(drawing)
    release_x = SUM_CHART.x_for(EXAMPLE.last_blocked_step)
    drawing.text((SUM_CHART.area.x + release_x) / 2 + 20, SUM_CHART.area.bottom - 8,
                 'wheel blocked', '', 'middle')
    # Both lines fall to the right, which leaves the upper right corner free
    drawing.text(SUM_CHART.area.right, SUM_CHART.area.y + 12, 'wheel free', '', 'end')
    return svg_element('pid-windup', 'pid-windup', (WIDTH, HEIGHT), TITLE, drawing.elements,
                       markers=())


def windup_caption(example: Example) -> str:
    """Return the caption, with the assumption behind the calculation."""
    speed, command = f'{LOGGED_STEP.measured_speed:g}', f'{LOGGED_STEP.motor_command}'
    return (
        "Calculated with Remo's gains and a target of "
        f'{example.target:g}&nbsp;rad/s, not measured. Both motor commands follow the same line '
        f'while the wheel is blocked, through step {example.last_blocked_step}. From step '
        f'{example.last_blocked_step + 1} on, the calculation assumes a speed of '
        f'{speed}&nbsp;/&nbsp;{command}&nbsp;rad/s for each unit of the motor command of the step '
        f'before. This scale takes two numbers of the logged step above. The speed of '
        f'{speed}&nbsp;rad/s was measured before the command of {command} was set, so the log '
        "doesn't show which speed this command gives. A real wheel takes time to change its "
        'speed.')


def main() -> None:
    """Write the include with the figure and its caption."""
    check_example(EXAMPLE)
    write_include('pid-windup.html', 'pid_windup_figure.py', RULES,
                  f'<figure class="pid-windup-figure">\n{windup_figure()}\n'
                  f'<figcaption>{windup_caption(EXAMPLE)}</figcaption>\n</figure>')


if __name__ == '__main__':
    main()

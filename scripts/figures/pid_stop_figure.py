"""Generate the figure of a measured stop on docs/packages/diffbot_base/pid.md.

It writes includes/pid-stop.html: the speeds of Remo's wheels around the stop request of a test
run, as inline SVG that follows the site's light and dark colors.

data/pid-stop-remo-run-2.csv holds the measurements. The run sent zero targets for 1 s, a target of
6 rad/s for both wheels for 4 s, then zero targets again, with the wheels off the ground. The stop
request is the first pair of zero targets after the 4 s. time_s counts from sending it to receiving
the measurement on the Raspberry Pi. The speeds are the ones that the firmware publishes on
measured_joint_states. It is run 2 in the table on the page and in
https://github.com/ros-mobile-robots/diffbot/pull/230.

Run from the repository root after changing the figure:

    python3 scripts/figures/pid_stop_figure.py
"""

import csv
from enum import Enum
from pathlib import Path
from typing import List
from typing import NamedTuple

from board_drawings import Drawing
from board_drawings import Point
from board_drawings import svg_element
from board_drawings import write_include

DATA_FILE = Path(__file__).resolve().parent / 'data' / 'pid-stop-remo-run-2.csv'
TARGET_SPEED = 6.0  # rad/s, of both wheels before the stop request

WIDTH = 360
HEIGHT = 262
# The chart's corners, and the times and speeds that they stand for
LEFT_X, RIGHT_X = 34.0, 350.0
TOP_Y, BOTTOM_Y = 50.0, 218.0
FIRST_TIME, LAST_TIME = -0.25, 0.4      # s
LOWEST_SPEED, HIGHEST_SPEED = -1.0, 7.0  # rad/s
TIME_TICKS = (-0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4)  # s
SPEED_TICKS = (0, 2, 4, 6)                         # rad/s
MARK_RADIUS = 3.2
LEGEND_Y = 14.0
LEGEND_LINE_LENGTH = 22.0
TARGET_LEGEND_X = 6.0

TITLE = "Measured speeds of Remo's wheels around the stop request of a run"

FG = 'var(--md-default-fg-color)'
FG_LIGHT = 'var(--md-default-fg-color--light)'
RULES = (
    ('.md-typeset figure.pid-stop-figure', 'margin:1em auto;width:100%;max-width:480px'),
    ('.pid-stop', 'width:100%;height:auto;--pid-left:#1e63c4;--pid-right:#b3541e;'
                  'font-family:var(--md-text-font-family,Roboto),sans-serif'),
    ('[data-md-color-scheme=slate] .pid-stop', '--pid-left:#82b1ff;--pid-right:#ffab73'),
    ('.pid-stop text', f'fill:{FG};font-size:12px'),
    ('.pid-stop .note', f'font-size:11px;fill:{FG_LIGHT}'),
    ('.pid-stop .axis', f'fill:none;stroke:{FG_LIGHT};stroke-width:1'),
    ('.pid-stop .target', f'fill:none;stroke:{FG};stroke-width:1.4;stroke-dasharray:5 3'),
    ('.pid-stop .left', 'fill:none;stroke:var(--pid-left);stroke-width:1.4'),
    ('.pid-stop .right', 'fill:none;stroke:var(--pid-right);stroke-width:1.4'),
    ('.pid-stop .left-mark', 'fill:var(--pid-left)'),
    ('.pid-stop .right-mark', 'fill:var(--md-default-bg-color);stroke:var(--pid-right);'
                              'stroke-width:1.4'),
)


class Measurement(NamedTuple):
    """The speeds of both wheels in one message."""

    time: float   # s, relative to sending the stop request
    left: float   # rad/s
    right: float  # rad/s


class Wheel(Enum):
    """One of the two driven wheels. The value names the wheel in the drawing and its styles."""

    LEFT = 'left'
    RIGHT = 'right'

    def speed_in(self, measurement: Measurement) -> float:
        """Return this wheel's speed in a measurement."""
        return measurement.left if self is Wheel.LEFT else measurement.right


WHEEL_LEGEND_X = {Wheel.LEFT: 98.0, Wheel.RIGHT: 200.0}


def read_measurements() -> List[Measurement]:
    """Return the run's measurements in the order of their times."""
    with open(DATA_FILE, encoding='utf-8', newline='') as data_file:
        return [Measurement(float(row['time_s']), float(row['left_rad_s']),
                            float(row['right_rad_s'])) for row in csv.DictReader(data_file)]


def rest_time(measurements: List[Measurement], wheel: Wheel) -> float:
    """Return the time of the first measurement from which on the wheel's speed stays zero."""
    first_at_rest = 0
    for index, measurement in enumerate(measurements):
        if wheel.speed_in(measurement) != 0:
            first_at_rest = index + 1
    return measurements[first_at_rest].time


def x_for_time(time: float) -> float:
    """Return the x at which a time is drawn."""
    return LEFT_X + (time - FIRST_TIME) / (LAST_TIME - FIRST_TIME) * (RIGHT_X - LEFT_X)


def y_for_speed(speed: float) -> float:
    """Return the y at which a speed is drawn."""
    share = (speed - LOWEST_SPEED) / (HIGHEST_SPEED - LOWEST_SPEED)
    return BOTTOM_Y - share * (BOTTOM_Y - TOP_Y)


def draw_axes(drawing: Drawing) -> None:
    """Add the time axis at the bottom, the speed axis on the left and the line of zero speed."""
    drawing.line(f'M{LEFT_X:g},{TOP_Y:g} V{BOTTOM_Y:g} H{RIGHT_X:g}', 'axis')
    drawing.line(f'M{LEFT_X:g},{y_for_speed(0):g} H{RIGHT_X:g}', 'axis')
    for speed in SPEED_TICKS:
        tick_y = y_for_speed(speed)
        drawing.line(f'M{LEFT_X - 4:g},{tick_y:g} h4', 'axis')
        drawing.text(LEFT_X - 7, tick_y + 4, str(speed), 'note', 'end')
    for time in TIME_TICKS:
        tick_x = x_for_time(time)
        drawing.line(f'M{tick_x:g},{BOTTOM_Y:g} v4', 'axis')
        label = '0' if time == 0 else f'{time:g}'.replace('-', '\N{MINUS SIGN}')
        drawing.text(tick_x, BOTTOM_Y + 17, label, 'note', 'middle')
    drawing.text(6, TOP_Y - 8, 'Wheel speed (rad/s)', 'note')
    drawing.text(RIGHT_X, BOTTOM_Y + 35, 'Time from stop request (s)', 'note', 'end')


def draw_target(drawing: Drawing) -> None:
    """Add the target of both wheels, which drops to zero at the stop request."""
    drawing.line(f'M{LEFT_X:g},{y_for_speed(TARGET_SPEED):g} H{x_for_time(0):g} '
                 f'V{y_for_speed(0):g} H{RIGHT_X:g}', 'target')


def draw_wheel(drawing: Drawing, measurements: List[Measurement], wheel: Wheel) -> None:
    """Add one wheel's measurements as marks with a line through them."""
    points = [Point(x_for_time(measurement.time), y_for_speed(wheel.speed_in(measurement)))
              for measurement in measurements]
    drawing.line('M' + ' '.join(f'{point.x:.1f},{point.y:.1f}' for point in points), wheel.value)
    for point in points:
        drawing.circle(round(point.x, 1), round(point.y, 1), MARK_RADIUS, f'{wheel.value}-mark')


def draw_legend(drawing: Drawing) -> None:
    """Add the names of the three lines above the chart."""
    drawing.line(f'M{TARGET_LEGEND_X:g},{LEGEND_Y:g} h{LEGEND_LINE_LENGTH:g}', 'target')
    drawing.text(TARGET_LEGEND_X + LEGEND_LINE_LENGTH + 5, LEGEND_Y + 4, 'target')
    for wheel, legend_x in WHEEL_LEGEND_X.items():
        drawing.line(f'M{legend_x:g},{LEGEND_Y:g} h{LEGEND_LINE_LENGTH:g}', wheel.value)
        drawing.circle(legend_x + LEGEND_LINE_LENGTH / 2, LEGEND_Y, MARK_RADIUS,
                       f'{wheel.value}-mark')
        drawing.text(legend_x + LEGEND_LINE_LENGTH + 5, LEGEND_Y + 4, f'{wheel.value} wheel')


def stop_figure(measurements: List[Measurement]) -> str:
    """Return the chart as an SVG element."""
    drawing = Drawing()
    draw_legend(drawing)
    draw_axes(drawing)
    draw_target(drawing)
    draw_wheel(drawing, measurements, Wheel.RIGHT)
    draw_wheel(drawing, measurements, Wheel.LEFT)
    return svg_element('pid-stop', 'pid-stop', (WIDTH, HEIGHT), TITLE, drawing.elements,
                       markers=())


def stop_caption(measurements: List[Measurement]) -> str:
    """Return the caption, with the target and the times of rest of the drawn measurements."""
    left_rest = rest_time(measurements, Wheel.LEFT)
    right_rest = rest_time(measurements, Wheel.RIGHT)
    return (
        'The end of the drive in run 2, measured on Remo with the wheels off the ground. Each '
        "mark is one measurement of a wheel's speed, about every 0.05&nbsp;s. The dashed line is "
        f'the target of both wheels. It drops from {TARGET_SPEED:g}&nbsp;rad/s to zero at the '
        f'stop request. The left wheel stands from {left_rest:.2f}&nbsp;s on, and the right wheel '
        f'from {right_rest:.2f}&nbsp;s on. From {max(left_rest, right_rest):.2f}&nbsp;s on, the '
        "left wheel's marks cover the right wheel's.")


def main() -> None:
    """Write the include with the figure and its caption."""
    measurements = read_measurements()
    write_include('pid-stop.html', 'pid_stop_figure.py', RULES,
                  f'<figure class="pid-stop-figure">\n{stop_figure(measurements)}\n'
                  f'<figcaption>{stop_caption(measurements)}</figcaption>\n</figure>')


if __name__ == '__main__':
    main()

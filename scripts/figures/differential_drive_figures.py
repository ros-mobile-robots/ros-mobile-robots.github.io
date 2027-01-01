"""Generate the top view for Modeling a Differential Drive Robot.

Run python3 scripts/figures/differential_drive_figures.py from the repository root.
The wheel rates are the page's example. Motion Lab's DiffBot dimensions match wheel_radius
and wheel_separation in diffbot_control/config/diffbot/geometry.yaml and the tire width
(length) in diffbot_description/config/diffbot/front_wheel.yaml at the site's diffbot pin.
"""

import math
from typing import NamedTuple

from board_drawings import arrowhead_marker
from board_drawings import Drawing
from board_drawings import figure_element
from board_drawings import PanelWidths
from board_drawings import Point
from board_drawings import style_element
from board_drawings import svg_element
from board_drawings import svg_subscript
from board_drawings import Velocity
from board_drawings import velocity_from_wheel_speeds
from board_drawings import WheelSpeeds
from motion_lab_figures import ROBOTS

SCRIPT = 'scripts/figures/differential_drive_figures.py'
INCLUDE = 'includes/differential-drive-turn.html'
GEOMETRY = ROBOTS['diffbot'].wheels
TURN = WheelSpeeds(left=1.0, right=3.0)  # rad/s

# SVG units per meter for lengths and per m/s for both velocity arrows.
LENGTH_SCALE = 1350
VELOCITY_SCALE = 1860
HALF_AXLE = GEOMETRY.separation / 2 * LENGTH_SCALE
WHEEL_RADIUS = GEOMETRY.radius * LENGTH_SCALE
WHEEL_WIDTH = GEOMETRY.width * LENGTH_SCALE
MIDPOINT = Point(192, 198)
HEADING = 60  # degrees counterclockwise from the world x axis
DIMENSION_OFFSET = WHEEL_RADIUS + 16
HEADING_RADIUS = 42


class Wheel(NamedTuple):
    """A wheel's label, signed velocity in m/s and position on the drawing."""

    name: str
    subscript: str
    velocity: float
    offset: float  # from A, positive to the robot's right in the unrotated drawing
    label_x: float


WHEELS = (
    Wheel('Left wheel', 'l,t', GEOMETRY.radius * TURN.left, -HALF_AXLE, 100),
    Wheel('Right wheel', 'r,t', GEOMETRY.radius * TURN.right, HALF_AXLE, 300),
)
FG = 'var(--md-default-fg-color)'
FG_LIGHT = 'var(--md-default-fg-color--light)'
RULES = (
    ('.md-typeset figure.ddt-figure', 'margin:1em auto;width:100%;max-width:var(--ddt-max)'),
    ('.ddt', 'display:block;width:100%;height:auto;--ddt-speed:#1e63c4;--ddt-turn:#b45309;'
             'font-family:var(--md-text-font-family,Roboto),sans-serif'),
    ('[data-md-color-scheme=slate] .ddt', '--ddt-speed:#82b1ff;--ddt-turn:#ffb74d'),
    ('.ddt text', f'fill:{FG};font-size:16px'),
    ('.ddt .label', 'font-weight:700'),
    ('.ddt .sub', 'font-size:12px'),
    ('.ddt .wheel', f'fill:var(--md-default-fg-color--lightest);stroke:{FG_LIGHT};'
                    'stroke-width:1.6'),
    ('.ddt .axis', f'fill:none;stroke:{FG};stroke-width:1.8;marker-end:url(#ddt-head)'),
    ('.ddt .axis.world', 'stroke-dasharray:6 4'),
    ('.ddt .guide', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.4;stroke-dasharray:6 4'),
    ('.ddt .dimension', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.4'),
    ('.ddt .point,.ddt .arrow-head', f'fill:{FG}'),
    ('.ddt .velocity', 'stroke:var(--ddt-speed);stroke-width:3;marker-end:url(#ddt-speed)'),
    ('.ddt .speed', 'fill:var(--ddt-speed);font-weight:700'),
    ('.ddt .yaw', 'fill:none;stroke:var(--ddt-turn);stroke-width:3;marker-end:url(#ddt-turn)'),
    ('.ddt .turn', 'fill:var(--ddt-turn);font-weight:700'),
)


def body_point(forward: float, left: float) -> Point:
    """Place a point given in body axes on the page, where the vertical coordinate grows down."""
    angle = math.radians(HEADING)
    return Point(MIDPOINT.x + forward * math.cos(angle) - left * math.sin(angle),
                 MIDPOINT.y - forward * math.sin(angle) - left * math.cos(angle))


def draw_wheel(body: Drawing, wheel: Wheel) -> None:
    """Draw a wheel and its signed velocity from the hub along the body's forward axis."""
    body.rect(-WHEEL_RADIUS, wheel.offset - WHEEL_WIDTH / 2, 2 * WHEEL_RADIUS, WHEEL_WIDTH,
              'wheel', 6)
    length = wheel.velocity * VELOCITY_SCALE
    body.line(f'M0,{wheel.offset:g} H{length:g}', 'velocity')
    body.circle(0, wheel.offset, 4, 'speed')


def draw_body(drawing: Drawing) -> None:
    """Rotate the wheels, axle and body axes together about the midpoint A."""
    body = Drawing()
    # Before rotation the robot faces right, so the left wheel is above the axle midpoint.
    body.line(f'M0,{HALF_AXLE:g} V-154', 'axis')
    body.line('M0,0 H138', 'axis')
    for wheel in WHEELS:
        draw_wheel(body, wheel)
    body.line(f'M{-DIMENSION_OFFSET:g},{-HALF_AXLE:g} V{HALF_AXLE:g}', 'dimension')
    for offset in (-HALF_AXLE, 0, HALF_AXLE):
        body.line(f'M{-DIMENSION_OFFSET - 6:g},{offset:g} H{-DIMENSION_OFFSET + 6:g}',
                  'dimension')
    drawing.elements.append(f'<g transform="translate({MIDPOINT.x} {MIDPOINT.y}) '
                            f'rotate({-HEADING})">')
    drawing.elements.extend(body.elements)
    drawing.elements.append('</g>')
    for wheel in WHEELS:
        label = body_point(-DIMENSION_OFFSET - 17, -wheel.offset / 2)
        drawing.text(label.x, label.y + 5, 'L', 'label', 'middle')
    drawing.circle(MIDPOINT.x, MIDPOINT.y, 5, 'point')
    drawing.text(MIDPOINT.x - 6, MIDPOINT.y + 23, 'A', 'label', 'middle')
    drawing.text(269, 84, 'xʳ', 'label')
    drawing.text(46, 120, 'yʳ', 'label', 'end')
    drawing.text(191, 81, 'Body frame', 'label', 'middle')


def draw_world_frame(drawing: Drawing) -> None:
    """Show the fixed axes and the heading from the world x direction to the body x axis."""
    drawing.line('M36,300 H106', 'axis world')
    drawing.line('M36,300 V230', 'axis world')
    drawing.text(112, 305, 'xʷ', 'label')
    drawing.text(36, 220, 'yʷ', 'label', 'middle')
    drawing.text(16, 329, 'World frame', 'label')
    drawing.line(f'M{MIDPOINT.x},{MIDPOINT.y} h64', 'guide')
    drawing.text(261, MIDPOINT.y - 2, 'xʷ')
    end = body_point(HEADING_RADIUS, 0)
    drawing.line(f'M{MIDPOINT.x + HEADING_RADIUS},{MIDPOINT.y} '
                 f'A{HEADING_RADIUS},{HEADING_RADIUS} 0 0 0 {end.x:g},{end.y:g}', 'dimension')
    drawing.text_markup(244, 173, svg_subscript('θ', 't'), 'label')


def draw_wheel_labels_and_yaw_arrow(drawing: Drawing) -> None:
    """Label the wheel velocities and draw the arrow for positive yaw."""
    for wheel in WHEELS:
        drawing.text(wheel.label_x, 24, wheel.name, 'label', 'middle')
        symbol = svg_subscript('v', wheel.subscript, restore_baseline=True)
        drawing.text_markup(wheel.label_x, 46, f'{symbol} = {wheel.velocity:+.4f} m/s',
                            'speed', 'middle')
    drawing.line(f'M{MIDPOINT.x + 11},{MIDPOINT.y - 54} a55,55 0 0 0 -55,21', 'yaw')
    drawing.text_markup(165, 133, svg_subscript('ω', 't'), 'turn', 'middle')


def turn_figure() -> str:
    """Return the top view and the yaw rate for the page's example turn."""
    drawing = Drawing()
    draw_world_frame(drawing)
    draw_body(drawing)
    draw_wheel_labels_and_yaw_arrow(drawing)
    markers = (arrowhead_marker('ddt-head'), arrowhead_marker('ddt-speed', 'speed'),
               arrowhead_marker('ddt-turn', 'turn'))
    svg = svg_element('ddt', 'ddt', (400, 346), 'DiffBot turning counterclockwise from above',
                      drawing.elements, markers=markers,
                      description='Both wheels roll forward. The longer right arrow shows why '
                      'the heading increases. The dashed axes are fixed to the ground.')
    velocity: Velocity = velocity_from_wheel_speeds(TURN, GEOMETRY.radius, GEOMETRY.separation)
    caption = (f'With $R = {GEOMETRY.radius:g}$ m and $L = {GEOMETRY.separation / 2:g}$ m, '
               rf'the yaw rate is $\omega_t \approx {velocity.angular:+.3f}$ rad/s.')
    return figure_element('ddt', svg, caption, PanelWidths(basis=340, widest=440))


def main() -> None:
    """Write the generated figure and its light and dark styles to the page's include."""
    with open(INCLUDE, 'w', encoding='utf-8') as include:
        include.write(f'<!-- Written by {SCRIPT} -->\n{style_element(RULES)}\n{turn_figure()}\n')


if __name__ == '__main__':
    main()

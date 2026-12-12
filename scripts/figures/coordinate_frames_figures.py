"""Generate the figures of the page "Coordinate Frames and Rotation Matrices" as inline SVG.

The page is docs/theory/preliminaries/coordinate-frames-and-rotation-matrices.md. The script
writes its three includes, which follow the site's light and dark colors:

- includes/frames-one-arrow.html, in "One arrow, two sets of numbers": Remo from above with
  chassis_link, imu_link and one arrow of the length 1 in front of the robot, with the arrow's
  components in each frame.
- includes/frames-yaw.html, in "Which way the joint's yaw turns": a parent frame with solid axes
  and a child frame with dashed axes at one origin, from above, in two panels. The first has an
  example yaw of +30 degrees, with the child's axes in the parent's components and dotted lines
  from the tip of the child's x axis to each parent axis. The second has the -90 degrees of
  Remo's imu_joint. In both, an inner curved arrow turns the parent's x axis onto the child's,
  and an outer one the parent's y axis onto the child's. The panels stand side by side on a wide
  screen and one below the other on a narrow one.
- includes/frames-point.html, in "A point needs the offset": Remo from above with an example
  point P and three arrows, the offset t from the origin of chassis_link to the origin of
  imu_link and one arrow from each origin to P, with the numbers of each under the drawing.

Remo, its two frames and the drawings' look are those of the IMU Simulation pages: the script
draws with imu_sim_robot_figures.py, which holds the position and the yaw of imu_joint from
remo_description 2.5.0. Every number on a drawing is computed from these two values and from the
page's example values below. The page's text repeats the numbers, so change them together.
tests/test_coordinate_frames_figures.py compares them.

Each caption is Markdown.

Run from the repository root after changing a figure:

    python3 scripts/figures/coordinate_frames_figures.py
"""

import math
from typing import List
from typing import NamedTuple
from typing import Sequence
from typing import Tuple

from board_drawings import escape
from board_drawings import figure_element
from board_drawings import offset_point
from board_drawings import PanelWidths
from board_drawings import Point
from board_drawings import style_element
from board_drawings import svg_subscript
from board_drawings import Vector3
from board_drawings import View
from imu_sim_robot_figures import Axis
from imu_sim_robot_figures import AXIS_NAMES
from imu_sim_robot_figures import CHASSIS_AXES
from imu_sim_robot_figures import CHASSIS_ORIGIN
from imu_sim_robot_figures import draw_axis_ring
from imu_sim_robot_figures import draw_frame
from imu_sim_robot_figures import draw_remo_from_above
from imu_sim_robot_figures import FG
from imu_sim_robot_figures import Figure
from imu_sim_robot_figures import FORWARD
from imu_sim_robot_figures import FrameAxes
from imu_sim_robot_figures import IMU_AXES
from imu_sim_robot_figures import IMU_POSITION
from imu_sim_robot_figures import IMU_YAW
from imu_sim_robot_figures import LEFT
from imu_sim_robot_figures import Panel
from imu_sim_robot_figures import panels_html
from imu_sim_robot_figures import RULES
from imu_sim_robot_figures import UP
from imu_sim_robot_figures import view_from_above
from imu_sim_robot_figures import yawed_axes

# The first line of each include: the script that writes it
INCLUDE_COMMENT = '<!-- Written by scripts/figures/coordinate_frames_figures.py -->'

# The page's example values.
# The arrow v of the first figure in imu_link's components: along the y axis, with the length 1
ARROW_IN_IMU = Vector3(0.0, 1.0, 0.0)
# The yaw of the example panel of the figure of the yaw, in rad
EXAMPLE_YAW = math.radians(30.0)
# The point P of the third figure in imu_link's components, in m
POINT_IN_IMU = Vector3(0.05, 0.02, 0.0)

CENTIMETERS_PER_METER = 100.0
MINUS = '−'
# Two numbers that differ by less than this are the same number: far below the two decimals
# that a drawing shows
SAME_NUMBER = 1e-9


class TurnSize(NamedTuple):
    """The size of a curved arrow about an origin, in SVG units."""

    radius: float
    head: float  # the length of its arrowhead


class Turn(NamedTuple):
    """A curved arrow about an origin, seen from above.

    start is the angle at which the arrow starts and yaw the angle by which it turns, both in
    rad. The angles count from the parent's x axis toward its y axis, counterclockwise from
    above.
    """

    start: float
    yaw: float
    size: TurnSize


# The first figure. Its drawn length of the length 1, in SVG units: both frames' axes and the
# arrow v, which starts in front of the robot
UNIT_LENGTH = 42.0
ARROW_TAIL = Point(170, 104)
# The figure of the yaw. The drawn length of an axis, and the two curved arrows: the turn of the
# y axes lies farther out than the turn of the x axes, so that its arc and its head are long
# enough to see, clear of the inner turn and of the labels
YAW_AXIS_LENGTH = 100.0
X_TURN_SIZE = TurnSize(radius=38.0, head=7.0)
Y_TURN_SIZE = TurnSize(radius=80.0, head=9.0)
QUARTER_TURN = math.pi / 2  # from the parent's x axis to its y axis
TURN_STEPS = 24  # the straight pieces that draw a curved arrow's shaft
# Remo's IMU y axis lies on the chassis's x axis. The drawing shifts it this far to the side, so
# that both stay visible
BESIDE_THE_PARENT_AXIS = 8.0
# The third figure: the drawn length of both frames' axes, which stand back behind the arrows
POINT_AXIS_LENGTH = 34.0

Rules = Tuple[Tuple[str, str], ...]


class FloorDirection(NamedTuple):
    """A direction along the floor in chassis_link's components, and the words that name it."""

    direction: Vector3
    of_an_axis: str  # where an axis points, as in "its y axis forward"
    of_an_arrow: str  # where an arrow points, as in "points straight ahead"


FLOOR_DIRECTIONS = (
    FloorDirection(FORWARD, 'forward', 'straight ahead'),
    FloorDirection(LEFT, 'to the left', 'to the left'),
    FloorDirection(Vector3(-1.0, 0.0, 0.0), 'backward', 'straight back'),
    FloorDirection(Vector3(0.0, -1.0, 0.0), 'to the right', 'to the right'))


def arrow_rules(css_class: str, color: str) -> Rules:
    """Return the CSS rules that give an arrow of a class and its label one color.

    The shaft takes the color as its stroke and the head as its fill, so a curved shaft stays
    unfilled.
    """
    return ((f'.imu-fig .shaft.{css_class}', f'stroke:{color}'),
            (f'.imu-fig .head.{css_class}', f'fill:{color}'),
            (f'.imu-fig text.{css_class}', f'fill:{color};font-weight:700'))


# The rules of the robot's drawings and those of this page's arrows. Each arrow also has its own
# label, so its color is not the only thing that names it
FRAMES_RULES: Rules = (
    tuple(RULES)
    + arrow_rules('vector', 'var(--imu-acceleration)')
    + arrow_rules('from-imu', 'var(--imu-reading)')
    + arrow_rules('offset', FG)
    + arrow_rules('yaw', FG)
    + (('.imu-fig .shaft.wide', 'stroke-width:3'),))


def format_component(value: float) -> str:
    """Return a number with at most two decimals and a minus sign below zero.

    A number that rounds to zero has no sign.
    """
    rounded = round(value, 2) + 0.0  # the sum turns a negative zero into zero
    return f'{rounded:.2f}'.rstrip('0').rstrip('.').replace('-', MINUS)


def components_text(vector: Vector3, scale: float = 1.0) -> str:
    """Return a vector's components as the page writes them in a row, such as (0, −1, 0).

    scale multiplies each component, for example by CENTIMETERS_PER_METER.
    """
    return '(' + ', '.join(format_component(scale * component) for component in vector) + ')'


def relation_sign(values: Sequence[float]) -> str:
    """Return = when two decimals write every value exactly, and ≈ when they round one."""
    exact = all(abs(value - round(value, 2)) < SAME_NUMBER for value in values)
    return '=' if exact else '≈'


def format_signed_degrees(angle: float) -> str:
    """Return an angle in rad as whole degrees with its sign, such as +30°, 0° or −90°."""
    degrees = round(math.degrees(angle))
    sign = '+' if degrees > 0 else MINUS if degrees < 0 else ''
    return f'{sign}{abs(degrees)}°'


def trigonometric_text(function: str, angle: float, value: float) -> str:
    """Return a sine or a cosine of an angle in rad with its value, such as cos 30° ≈ 0.87.

    function is sin or cos, and value is the function's value at the angle. The angle stands in
    whole degrees with its sign. A negative angle stands in parentheses, as in
    sin(−45°) ≈ −0.71, and another one after a space.
    """
    degrees = round(math.degrees(angle))
    argument = f'({MINUS}{abs(degrees)}°)' if degrees < 0 else f' {degrees}°'
    return f'{function}{argument} {relation_sign([value])} {format_component(value)}'


def in_parent(child_axes: FrameAxes, components: Vector3) -> Vector3:
    """Return a vector's components in the parent frame, from its components in the child frame.

    child_axes are the child's x, y and z axes in the parent's components: the columns of the
    page's rotation matrix R. The function weights each axis with its component and adds the
    three, as the page's product of R and a column does.
    """
    in_parent_frame = Vector3(0.0, 0.0, 0.0)
    for axis, component in zip(child_axes, components):
        in_parent_frame = offset_point(in_parent_frame, axis, component)
    return in_parent_frame


def axis_along(components: Vector3) -> str:
    """Return the letter of the positive unit axis that a vector is: x, y or z.

    A positive unit axis has the length 1 and points in its axis's positive direction. A
    ValueError says that the vector is none of the three, for example because it points
    against an axis.
    """
    for index, name in enumerate(AXIS_NAMES):
        along_this_axis = all(abs(component - (1.0 if position == index else 0.0)) < SAME_NUMBER
                              for position, component in enumerate(components))
        if along_this_axis:
            return name
    raise ValueError(f'{components_text(components)} is none of the positive unit axes x, y '
                     'and z')


def floor_direction(direction: Vector3) -> FloorDirection:
    """Return the direction along the floor in which a vector of the length 1 points.

    The vector is in chassis_link's components. A ValueError says that it points neither
    forward, to the left, backward nor to the right.
    """
    for known in FLOOR_DIRECTIONS:
        if all(abs(component - expected) < SAME_NUMBER
               for component, expected in zip(direction, known.direction)):
            return known
    raise ValueError(f'{components_text(direction)} points neither forward, to the left, '
                     'backward nor to the right')


def axes_in_words(axes: FrameAxes) -> str:
    """Return where a frame's x and y axes point, as a drawing's description says it."""
    x_axis, y_axis, _ = axes
    return (f'with its x axis {floor_direction(x_axis).of_an_axis} and its y axis '
            f'{floor_direction(y_axis).of_an_axis}')


def point_in_chassis() -> Vector3:
    """Return the point P in chassis_link's components, in m: R times its components plus t."""
    turned = in_parent(IMU_AXES, POINT_IN_IMU)
    return offset_point(turned, IMU_POSITION)


def mono(text: str) -> str:
    """Return SVG markup for a name of the code, in the code font."""
    return f'<tspan class="mono">{escape(text)}</tspan>'


def tip_of(view: View, start: Point, direction: Vector3, length: float) -> Point:
    """Return where an arrow of length SVG units from start along a direction ends."""
    offset = view.on_drawing(direction, length)
    return Point(start.x + offset.x, start.y + offset.y)


def turn_direction(angle: float) -> Vector3:
    """Return the unit direction at an angle in rad from the parent's x axis toward its y axis."""
    return Vector3(math.cos(angle), math.sin(angle), 0.0)


def turn_points(view: View, origin: Point, turn: Turn) -> List[Point]:
    """Return the points of a turn's curved arrow: the shaft's points, then the head's tip.

    The shaft stops short of the turn's end by the part of the arc that the head covers.
    """
    covered_by_the_head = 0.8 * turn.size.head / turn.size.radius  # rad
    shaft_yaw = turn.yaw - math.copysign(covered_by_the_head, turn.yaw)
    angles = [turn.start + shaft_yaw * step / TURN_STEPS for step in range(TURN_STEPS + 1)]
    angles.append(turn.start + turn.yaw)
    return [tip_of(view, origin, turn_direction(angle), turn.size.radius) for angle in angles]


def draw_both_turns(figure: Figure, view: View, origin: Point, yaw: float) -> None:
    """Add the inner turn of the x axes and, farther out, the turn of the y axes, by a yaw."""
    x_turn = Turn(0.0, yaw, X_TURN_SIZE)
    y_turn = Turn(QUARTER_TURN, yaw, Y_TURN_SIZE)
    figure.curved_arrow(turn_points(view, origin, x_turn), 'turn yaw x-turn', x_turn.size.head)
    figure.curved_arrow(turn_points(view, origin, y_turn), 'turn motion y-turn',
                        y_turn.size.head)


def one_arrow_figure() -> Figure:
    """Return Remo from above with both frames and the arrow v, with its numbers in each frame."""
    arrow_in_chassis = in_parent(IMU_AXES, ARROW_IN_IMU)
    in_imu, in_chassis = components_text(ARROW_IN_IMU), components_text(arrow_in_chassis)
    figure = Figure(
        'frames-one-arrow', 340, 384, 'One arrow, measured against the axes of two frames',
        'Remo from above, with its front at the top. chassis_link is at the center of the base '
        f'plate, {axes_in_words(CHASSIS_AXES)}. imu_link is at the IMU board on the breadboard, '
        f'{axes_in_words(IMU_AXES)}. Both z axes point up, out of the drawing. In front of the '
        f'robot, one arrow of length 1 points {floor_direction(arrow_in_chassis).of_an_arrow}. '
        f'Its numbers are {in_imu} in imu_link and {in_chassis} in chassis_link.')
    view = view_from_above(1500, Point(170, 226))
    figure.text(Point(10, 18), 'One arrow, measured in two frames', 'title')
    figure.text(Point(170, 44), 'front', 'note', 'middle')
    draw_remo_from_above(figure, view)
    draw_frame(figure, view, CHASSIS_ORIGIN, CHASSIS_AXES, UNIT_LENGTH,
               {'y': Point(0, -8), 'z': Point(11, -7)})
    draw_frame(figure, view, IMU_POSITION, IMU_AXES, UNIT_LENGTH,
               {'y': Point(-11, 12), 'z': Point(0, 28)})
    figure.text(Point(184, 238), 'chassis_link', 'mono halo')
    figure.text(Point(98, 290), 'imu_link', 'mono halo', 'end')
    figure.text(Point(226, 322), 'breadboard', 'note', 'end')
    figure.arrow(ARROW_TAIL, tip_of(view, ARROW_TAIL, arrow_in_chassis, UNIT_LENGTH),
                 'vector wide', 10)
    figure.text(Point(158, 86), 'v', 'vector', 'end')
    figure.text_markup(Point(184, 78), f'{escape(in_imu)} in {mono("imu_link")}')
    figure.text_markup(Point(184, 96), f'{escape(in_chassis)} in {mono("chassis_link")}')
    figure.text_markup(
        Point(170, 356),
        f'v runs along the {axis_along(ARROW_IN_IMU)} axis of {mono("imu_link")}', 'note',
        'middle')
    figure.text_markup(
        Point(170, 372),
        f'and along the {axis_along(arrow_in_chassis)} axis of {mono("chassis_link")}', 'note',
        'middle')
    return figure


class YawLabels(NamedTuple):
    """The words of one panel of the figure of the yaw, and where the parent's y label goes.

    parent_y_offset is the place of the parent's y label, measured from the y axis's tip, and
    parent_y_anchor its text anchor: start, middle or end.
    """

    title: str
    parent: str
    child: str
    parent_y_offset: Point
    parent_y_anchor: str


def turn_note(yaw: float) -> str:
    """Return the line under a panel: which way its yaw turns, seen from above, and its sign."""
    return ('counterclockwise from above: a positive yaw' if yaw > 0
            else 'clockwise from above: a negative yaw')


def child_axis_text(axis: Vector3) -> str:
    """Return a child axis's components in the parent frame with = or, when rounded, with ≈."""
    return f'{relation_sign(axis)} {components_text(axis)}'


def draw_parent_axes(figure: Figure, view: View, origin: Point, labels: YawLabels) -> None:
    """Add the parent's x and y axes as solid arrows with their names."""
    x_tip = tip_of(view, origin, FORWARD, YAW_AXIS_LENGTH)
    y_tip = tip_of(view, origin, LEFT, YAW_AXIS_LENGTH)
    figure.arrow(origin, x_tip, 'x parent')
    figure.arrow(origin, y_tip, 'y parent')
    figure.text(Point(x_tip.x, x_tip.y - 8), f'{labels.parent} x', 'x halo', 'middle')
    figure.text(Point(y_tip.x + labels.parent_y_offset.x, y_tip.y + labels.parent_y_offset.y),
                f'{labels.parent} y', 'y halo', labels.parent_y_anchor)


def draw_z_ring(figure: Figure, view: View) -> None:
    """Add the z axis of both frames at the view's origin: up, out of the drawing."""
    draw_axis_ring(figure, view, Axis('z', CHASSIS_ORIGIN, UP), None)


def example_yaw_figure() -> Figure:
    """Return a parent and a child frame with the example yaw, and the child x axis's parts."""
    yaw, degrees = EXAMPLE_YAW, format_signed_degrees(EXAMPLE_YAW)
    whole_degrees = f'{abs(round(math.degrees(yaw)))}°'
    labels = YawLabels(f'An example: a yaw of {degrees}', 'parent', 'child', Point(-6, 4), 'end')
    child_x, child_y, _ = yawed_axes(yaw)
    figure = Figure(
        'frames-yaw-example', 300, 290, f'A child frame with a yaw of {degrees}',
        'A parent frame from above, with its x axis up the page and its y axis to the left. '
        f'A curved arrow turns {turn_note(yaw).split(":")[0]} by {whole_degrees} from the '
        'parent x axis to the dashed child x axis, and a second one from the parent y axis to '
        'the dashed child y axis. In the parent frame, the child x axis has the numbers '
        f'{child_axis_text(child_x)} and the child y axis {child_axis_text(child_y)}.')
    origin = Point(196, 168)
    view = view_from_above(1.0, origin)
    figure.text(Point(10, 18), labels.title, 'title')
    x_tip = tip_of(view, origin, child_x, YAW_AXIS_LENGTH)
    y_tip = tip_of(view, origin, child_y, YAW_AXIS_LENGTH)
    # How far the child's x axis reaches along each parent axis
    figure.polyline([x_tip, Point(origin.x, x_tip.y)], 'guide')
    figure.polyline([x_tip, Point(x_tip.x, origin.y)], 'guide')
    draw_parent_axes(figure, view, origin, labels)
    figure.arrow(origin, x_tip, 'x dashed child')
    figure.arrow(origin, y_tip, 'y dashed child')
    draw_both_turns(figure, view, origin, yaw)
    draw_z_ring(figure, view)
    # Between the two x axes, above the inner turn, where the gap is wide enough for it
    figure.text(Point(origin.x - 17, origin.y - 58), degrees, 'yaw halo', 'middle')
    figure.text(Point(origin.x + 8, x_tip.y + 4), trigonometric_text('cos', yaw, child_x.x),
                'note')
    # Above the parent's y axis and its name, at the foot of the dotted line, clear of the
    # outer turn below
    figure.text(Point(x_tip.x - 4, origin.y - 12), trigonometric_text('sin', yaw, child_x.y),
                'note halo', 'end')
    figure.text(Point(x_tip.x - 2, x_tip.y - 22), f'{labels.child} x', 'x halo', 'end')
    figure.text(Point(x_tip.x - 2, x_tip.y - 8), child_axis_text(child_x), 'note halo', 'end')
    figure.text(Point(y_tip.x + 30, y_tip.y + 16), f'{labels.child} y', 'y halo', 'middle')
    figure.text(Point(y_tip.x + 30, y_tip.y + 30), child_axis_text(child_y), 'note halo',
                'middle')
    figure.text(Point(150, 280), turn_note(yaw), 'note', 'middle')
    return figure


def remo_yaw_figure() -> Figure:
    """Return chassis_link's and imu_link's axes at one origin, with the yaw of imu_joint."""
    yaw, degrees = IMU_YAW, format_signed_degrees(IMU_YAW)
    labels = YawLabels(f'Remo’s imu_joint: a yaw of {degrees}', 'chassis', 'IMU', Point(4, 18),
                       'middle')
    child_x, child_y, _ = IMU_AXES
    figure = Figure(
        'frames-yaw-remo', 300, 290, f'imu_link on chassis_link, with a yaw of {degrees}',
        'The axes of chassis_link from above, x up the page and y to the left, and the dashed '
        'axes of imu_link at the same origin. A curved arrow turns '
        f'{turn_note(yaw).split(":")[0]} by {abs(round(math.degrees(yaw)))}° from the chassis x '
        'axis to the IMU x axis, which points to the right, and a second one from the chassis y '
        'axis to the IMU y axis, which points up the page, beside the chassis x axis. In '
        f'chassis_link, the IMU x axis has the numbers {child_axis_text(child_x)} and the IMU '
        f'y axis {child_axis_text(child_y)}.')
    origin = Point(134, 168)
    view = view_from_above(1.0, origin)
    figure.text(Point(10, 18), labels.title, 'title')
    draw_parent_axes(figure, view, origin, labels)
    x_tip = tip_of(view, origin, child_x, YAW_AXIS_LENGTH)
    figure.arrow(origin, x_tip, 'x dashed child')
    # The IMU's y axis lies on the chassis's x axis: drawn beside it, so that both stay visible
    beside = Point(origin.x + BESIDE_THE_PARENT_AXIS, origin.y)
    y_tip = tip_of(view, beside, child_y, YAW_AXIS_LENGTH)
    figure.arrow(beside, y_tip, 'y dashed child')
    draw_both_turns(figure, view, origin, yaw)
    draw_z_ring(figure, view)
    figure.text(Point(origin.x + 48, origin.y - 32), degrees, 'yaw halo', 'middle')
    figure.text(Point(x_tip.x + 2, x_tip.y + 20), f'{labels.child} x', 'x halo', 'end')
    figure.text(Point(x_tip.x + 2, x_tip.y + 34), child_axis_text(child_x), 'note halo', 'end')
    figure.text(Point(y_tip.x + 12, y_tip.y + 18), f'{labels.child} y', 'y halo')
    figure.text(Point(y_tip.x + 12, y_tip.y + 32), child_axis_text(child_y), 'note halo')
    figure.text(Point(150, 280), turn_note(yaw), 'note', 'middle')
    return figure


def draw_point_notes(figure: Figure, center_x: float, first_baseline: float) -> None:
    """Add the four lines under the drawing of the point: t, P in each frame and the sum."""
    in_centimeters = CENTIMETERS_PER_METER
    offset = escape(components_text(IMU_POSITION, in_centimeters))
    in_imu = escape(components_text(POINT_IN_IMU, in_centimeters))
    turned = escape(components_text(in_parent(IMU_AXES, POINT_IN_IMU), in_centimeters))
    in_chassis = escape(components_text(point_in_chassis(), in_centimeters))
    p_imu = svg_subscript('p', 'imu', restore_baseline=True)
    p_chassis = svg_subscript('p', 'chassis', restore_baseline=True)
    lines = (f't = {offset} cm, in {mono("chassis_link")}',
             f'{p_imu} = {in_imu} cm, in {mono("imu_link")}',
             f'R {p_imu} = {turned} cm: the same arrow, in {mono("chassis_link")}',
             f'{p_chassis} = R {p_imu} + t = {in_chassis} cm')
    for index, line in enumerate(lines):
        figure.text_markup(Point(center_x, first_baseline + 18 * index), line, 'note', 'middle')


def point_figure() -> Figure:
    """Return Remo from above with the point P, the offset t and the arrows from each origin."""
    in_centimeters = CENTIMETERS_PER_METER
    figure = Figure(
        'frames-point', 340, 420, 'A point P, measured from the origins of two frames',
        'Remo from above, with its front at the top, with chassis_link at the center of the base '
        'plate and imu_link at the IMU board. A point P lies just above the breadboard, to the '
        'right of the IMU board. Three arrows form a triangle: t from the origin of chassis_link '
        'to the origin of imu_link, one arrow from the origin of imu_link to P, and one arrow '
        'from the origin of chassis_link to P. In chassis_link, t is '
        f'{components_text(IMU_POSITION, in_centimeters)} cm. P is '
        f'{components_text(POINT_IN_IMU, in_centimeters)} cm in imu_link and '
        f'{components_text(point_in_chassis(), in_centimeters)} cm in chassis_link.')
    view = view_from_above(1800, Point(170, 190))
    figure.text(Point(10, 18), 'One point, measured from two origins', 'title')
    figure.text(Point(170, 52), 'front', 'note', 'middle')
    draw_remo_from_above(figure, view)
    figure.elements.append('<g class="context">')
    draw_frame(figure, view, CHASSIS_ORIGIN, CHASSIS_AXES, POINT_AXIS_LENGTH,
               {'y': Point(0, -8), 'z': Point(11, -7)})
    draw_frame(figure, view, IMU_POSITION, IMU_AXES, POINT_AXIS_LENGTH,
               {'x': Point(4, 15), 'y': Point(-10, 6), 'z': Point(-12, 16)})
    figure.elements.append('</g>')
    chassis, imu = view.project(CHASSIS_ORIGIN), view.project(IMU_POSITION)
    target = view.project(point_in_chassis())
    figure.arrow(chassis, imu, 'offset')
    figure.arrow(imu, target, 'from-imu')
    figure.arrow(chassis, target, 'vector')
    figure.circle(target, 3.6, 'dot')
    figure.text(Point(target.x + 9, target.y + 5), 'P', 'strong halo')
    figure.text(Point((chassis.x + imu.x) / 2 - 6, (chassis.y + imu.y) / 2 - 8), 't',
                'offset halo', 'end')
    # Above the purple arrow, away from the red x axis of imu_link below it
    figure.text_markup(Point((imu.x + target.x) / 2 - 4, (imu.y + target.y) / 2 - 10),
                       svg_subscript('p', 'imu'), 'from-imu halo', 'middle')
    figure.text_markup(Point((chassis.x + target.x) / 2 + 8, (chassis.y + target.y) / 2 - 6),
                       svg_subscript('p', 'chassis'), 'vector halo')
    figure.text(Point(chassis.x + 16, chassis.y - 22), 'chassis_link', 'mono halo')
    figure.text(Point(imu.x - 26, imu.y - 12), 'imu_link', 'mono halo', 'end')
    draw_point_notes(figure, 170, 352)
    return figure


def write_include(path: str, panels: Sequence[Panel], caption: str) -> None:
    """Write an include: the comment that names this script, the style, the panels, the caption."""
    figure = figure_element('imu', panels_html(panels), caption,
                            PanelWidths(basis=300, widest=400))
    with open(path, 'w', encoding='utf-8') as include:
        include.write(f'{INCLUDE_COMMENT}\n{style_element(FRAMES_RULES)}\n{figure}\n')


def one_arrow_caption() -> str:
    """Return the first figure's caption, which says where the arrow v points."""
    arrow_in_chassis = in_parent(IMU_AXES, ARROW_IN_IMU)
    return ('Remo from above, to scale, with the two frames of the figure of the mounting. '
            'The orange arrow $\\mathbf v$ has the length 1 and points '
            f'{floor_direction(arrow_in_chassis).of_an_arrow}. The drawn axes have the length 1 '
            'too. Both z axes point up, out of the drawing.')


def write_one_arrow() -> None:
    """Write the include with one arrow and its numbers in two frames."""
    write_include('includes/frames-one-arrow.html', [Panel(one_arrow_figure())],
                  one_arrow_caption())


def write_yaw() -> None:
    """Write the include with the example yaw and the yaw of Remo's imu_joint, in two panels."""
    example, remo = format_signed_degrees(EXAMPLE_YAW), format_signed_degrees(IMU_YAW)
    caption = ('A parent frame with solid axes and a child frame with dashed axes, from above, '
               'with the parent’s x axis up the page. The curved arrows show the yaw: the inner '
               'one turns the parent’s x axis onto the child’s x axis, the outer one the '
               f'parent’s y axis onto the child’s y axis. The yaw of {example} is an example '
               f'value, and its rounded components carry ≈. In the {example} panel, the dotted '
               'lines show how far the child’s x axis reaches along each parent axis. In the '
               f'{remo} panel, the y axis of the IMU lies on the x axis of the chassis and is '
               'drawn beside it.')
    write_include('includes/frames-yaw.html',
                  [Panel(example_yaw_figure()), Panel(remo_yaw_figure())], caption)


def write_point() -> None:
    """Write the include with the point P, the offset and the arrows from the two origins."""
    caption = ('Remo from above, to scale. P is an example point at the IMU’s height, just '
               'above the breadboard. The arrow $\\mathbf t$ leads from the origin of '
               '`chassis_link` to the origin of `imu_link`, and the other two arrows lead from '
               'each origin to P. The third number of each column is a height, out of the '
               'drawing.')
    write_include('includes/frames-point.html', [Panel(point_figure())], caption)


def main() -> None:
    """Write the three includes."""
    write_one_arrow()
    write_yaw()
    write_point()


if __name__ == '__main__':
    main()

"""Generate the figure of the drift in the odom frame and of amcl's correction on the map.

The page is docs/packages/imu/robot_localization/pose-estimation.md. The script writes
includes/localization-drift.html, which follows the site's light and dark colors: two drawings of
the same moment from above, before and after a correction. The two stand side by side on a wide
screen and one below the other on a phone.

The drawings are computed from one example drive. The robot and the odometry's estimate each
drive an arc from the origin of the map along its x axis, and the estimate's arc is longer and
turns less. The laser points are where beams from the robot's true pose meet the walls. A drawing
shows them as the robot sees them: placed from the estimated pose. After the correction, the
transform map → odom is the one that puts the estimated pose onto the true pose. The drift is
exaggerated so that it shows, and the correction is ideal: amcl's own estimate keeps an error.

Run from the repository root after changing the figure:

    python3 scripts/figures/localization_drift_figure.py
"""

import math
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence

from board_drawings import Point
from board_drawings import write_include
from localization_figures import BG
from localization_figures import DRAWING_RULES
from localization_figures import FG
from localization_figures import FG_LIGHT
from localization_figures import Figure
from localization_figures import figure_element
from localization_figures import LARGE_RULES
from localization_figures import ODOM_RULES
from localization_figures import RULES
from localization_figures import small_robot

WIDTH = 330
HEIGHT = 262
FLOOR_MARGIN = 6
# Where the origin of the map frame is in the drawing
MAP_X = 62
MAP_Y = 204
AXIS_LENGTH = 44
STEPS = 24  # of a path's arc
BEAM_COUNT = 36
# The wall of the map near the robot, from corner to corner, in px from the origin of the map
# frame, x to the right and y up. Its upper part has a corner that sticks out
WALL = (Point(20, 150), Point(92, 150), Point(92, 128), Point(130, 128), Point(130, 150),
        Point(212, 150), Point(212, -30))
CAPTION = ('The same moment and the same laser scan in both drawings. The curve is the path that '
           'the odometry estimated. The drift is exaggerated, and the correction is ideal.')


class PlanePose(NamedTuple):
    """A pose on the floor: the position in px and the heading in radians, in some frame."""

    x: float
    y: float
    heading: float


class Drive(NamedTuple):
    """An arc that a robot drives from the origin: its length in px and its turn in radians."""

    length: float
    turn: float


TRUE_DRIVE = Drive(length=150, turn=math.radians(50))
ESTIMATED_DRIVE = Drive(length=172, turn=math.radians(38))
ORIGIN = PlanePose(0, 0, 0)

# The laser points have a color of their own: orange is the IMU's in the page's other figures
DRIFT_RULES = (
    ('.lv-drift', '--lv-laser:#8a4fd8'),
    ('[data-md-color-scheme=slate] .lv-drift', '--lv-laser:#b09af0'),
    ('.md-typeset figure.lv-figure.lv-drawing.lv-drift', 'max-width:34rem'),
    ('.lv-drift .lv-pair', 'display:flex;flex-wrap:wrap;justify-content:center;gap:.4em 1em'),
    ('.lv-drift .lv-pair .lv-fig', 'width:16.4rem;max-width:100%'),
    ('.lv-drift .lv-fig .wall', f'fill:none;stroke:{FG_LIGHT};stroke-width:5;'
                                'stroke-linejoin:miter'),
    ('.lv-drift .lv-fig .estimated-path', 'fill:none;stroke:var(--lv-estimate);stroke-width:2.2'),
    ('.lv-drift .lv-fig .laser-point', f'fill:var(--lv-laser);stroke:{BG};stroke-width:.8'),
    ('.lv-drift .lv-fig .laser-label', 'fill:var(--lv-laser);font-weight:700'),
    ('.lv-drift .lv-fig .correction-line', f'fill:none;stroke:{FG};stroke-width:1.8;'
                                           'stroke-dasharray:4 3'),
    ('.lv-drift .lv-fig .correction-head', f'fill:{FG};stroke:none'),
)


def composed(outer: PlanePose, inner: PlanePose) -> PlanePose:
    """Return a pose, given in a frame that has the pose outer, in the frame of outer."""
    cos, sin = math.cos(outer.heading), math.sin(outer.heading)
    return PlanePose(outer.x + cos * inner.x - sin * inner.y,
                     outer.y + sin * inner.x + cos * inner.y, outer.heading + inner.heading)


def inverse(pose: PlanePose) -> PlanePose:
    """Return the pose of the outer frame's origin, seen from the frame that has the pose."""
    cos, sin = math.cos(pose.heading), math.sin(pose.heading)
    return PlanePose(-cos * pose.x - sin * pose.y, sin * pose.x - cos * pose.y, -pose.heading)


def pose_after(drive: Drive, share: float = 1) -> PlanePose:
    """Return the pose after a share of a drive, in the frame in which the drive starts."""
    turn = drive.turn * share
    radius = drive.length / drive.turn
    return PlanePose(radius * math.sin(turn), radius * (1 - math.cos(turn)), turn)


def placed(frame: PlanePose, position: Point) -> Point:
    """Return a position, given in a frame that has a pose on the map, on the map."""
    pose = composed(frame, PlanePose(position.x, position.y, 0))
    return Point(pose.x, pose.y)


def distance_to_wall(pose: PlanePose, direction: float) -> Optional[float]:
    """Return how far a beam from a pose in a direction gets to the wall, or None if it misses."""
    beam_x, beam_y = math.cos(direction), math.sin(direction)
    distances = []
    for start, end in zip(WALL, WALL[1:]):
        wall_x, wall_y = end.x - start.x, end.y - start.y
        across = beam_x * wall_y - beam_y * wall_x
        if abs(across) < 1e-9:
            continue  # the beam runs along this part of the wall
        to_x, to_y = start.x - pose.x, start.y - pose.y
        distance = (to_x * wall_y - to_y * wall_x) / across
        along = (to_x * beam_y - to_y * beam_x) / across
        if distance > 0 and 0 <= along <= 1:
            distances.append(distance)
    return min(distances, default=None)


def laser_points() -> List[Point]:
    """Return where the beams from the true pose meet the wall, in the frame base_footprint."""
    robot = pose_after(TRUE_DRIVE)
    points = []
    for beam in range(BEAM_COUNT):
        direction = beam * math.tau / BEAM_COUNT
        distance = distance_to_wall(robot, robot.heading + direction)
        if distance is not None:
            points.append(Point(distance * math.cos(direction), distance * math.sin(direction)))
    return points


def map_to_odom_after_correction() -> PlanePose:
    """Return the pose of odom on the map that puts the estimated pose onto the true one."""
    return composed(pose_after(TRUE_DRIVE), inverse(pose_after(ESTIMATED_DRIVE)))


def drawn(position: Point) -> Point:
    """Return where a position on the map is in the drawing, whose y axis points down."""
    return Point(MAP_X + position.x, MAP_Y - position.y)


def line_through(positions: Sequence[Point]) -> str:
    """Return the path commands of a line through positions on the map."""
    return 'M' + ' L'.join(f'{point.x:.1f},{point.y:.1f}' for point in map(drawn, positions))


def add_text(figure: Figure, position: Point, content: str, css_class: str = '',
             anchor: str = 'start') -> None:
    """Add a line of text whose place is a position on the map."""
    figure.text(*drawn(position), content, css_class, anchor)


def add_estimated_robot(figure: Figure, pose: PlanePose) -> None:
    """Add the robot at a pose on the map with solid lines."""
    small_robot(figure, *drawn(Point(pose.x, pose.y)), math.degrees(pose.heading))


def add_true_robot(figure: Figure, pose: PlanePose) -> None:
    """Add the robot at a pose on the map with dashed lines."""
    small_robot(figure, *drawn(Point(pose.x, pose.y)), math.degrees(pose.heading),
                body_class='start-robot', wheel_class='start-robot')


def add_axes(figure: Figure, frame: PlanePose) -> None:
    """Add the x axis and then the y axis of a frame that has a pose on the map."""
    start = drawn(Point(frame.x, frame.y))
    for tip in (Point(AXIS_LENGTH, 0), Point(0, AXIS_LENGTH)):
        figure.arrow(*start, *drawn(placed(frame, tip)), 'frame-axis')


def add_estimate(figure: Figure, odom: PlanePose) -> None:
    """Add what the robot knows, placed with the pose of odom on the map: path, pose and scan."""
    path = [pose_after(ESTIMATED_DRIVE, step / STEPS) for step in range(STEPS + 1)]
    figure.path(line_through([placed(odom, Point(pose.x, pose.y)) for pose in path]),
                'estimated-path')
    estimate = composed(odom, pose_after(ESTIMATED_DRIVE))
    add_estimated_robot(figure, estimate)
    for point in laser_points():
        figure.circle(*drawn(placed(estimate, point)), 2.6, 'laser-point')


def moment_figure(name: str, heading: str, title: str) -> Figure:
    """Return a drawing with the floor, its heading and the wall of the map."""
    figure = Figure(name, title, HEIGHT, WIDTH)
    figure.rect(FLOOR_MARGIN, FLOOR_MARGIN, WIDTH - 2 * FLOOR_MARGIN, HEIGHT - 2 * FLOOR_MARGIN,
                'floor', corner_radius=5)
    figure.text(16, 25, heading, 'strong')
    figure.path(line_through(WALL), 'wall')
    return figure


def before_correction_figure() -> Figure:
    """Return the drawing with odom on the map frame and the estimate beside the true pose."""
    figure = moment_figure(
        'lv-drift-before', '1 · Before the correction',
        'Before the correction: the axes of odom lie on the axes of map. The estimated pose is '
        'beside the true pose, and the laser points lie beside the walls')
    true_pose, estimate = pose_after(TRUE_DRIVE), pose_after(ESTIMATED_DRIVE)
    add_true_robot(figure, true_pose)
    add_estimate(figure, ORIGIN)
    add_axes(figure, ORIGIN)
    add_text(figure, Point(-4, -17), 'map, odom', 'mono strong')
    add_text(figure, Point(-4, -31), 'axes aligned', 'quiet')
    add_text(figure, Point(20, 132), 'walls on', 'quiet')
    add_text(figure, Point(20, 117), 'the map', 'quiet')
    add_text(figure, Point(160, 163), 'laser points', 'laser-label')
    add_text(figure, Point(10, 26), 'estimated path')
    add_text(figure, Point(true_pose.x - 28, true_pose.y + 22), 'true pose', 'quiet', 'end')
    add_text(figure, Point(estimate.x + 2, estimate.y - 46), 'estimated pose', '', 'middle')
    return figure


def after_correction_figure() -> Figure:
    """Return the drawing with odom moved and turned, so that the estimate is the true pose."""
    figure = moment_figure(
        'lv-drift-after', '2 · After the correction',
        'After the correction: amcl has revised where odom lies on the map. The estimated path '
        'and pose move with odom, and the laser points lie on the walls')
    odom = map_to_odom_after_correction()
    add_estimate(figure, odom)
    add_axes(figure, ORIGIN)
    add_text(figure, Point(5, 6), 'map', 'mono strong')
    add_axes(figure, odom)
    add_text(figure, Point(odom.x - 34, odom.y - 6), 'odom', 'mono strong')
    figure.arrow(*drawn(Point(0, 0)), *drawn(Point(odom.x, odom.y)), 'correction')
    add_text(figure, Point(odom.x + 8, odom.y - 16), 'map → odom', 'mono')
    return figure


def write_drift() -> None:
    """Write the include with the two drawings."""
    drawings = '\n'.join((before_correction_figure().svg(), after_correction_figure().svg()))
    write_include('localization-drift.html', 'localization_drift_figure.py',
                  RULES + LARGE_RULES + DRAWING_RULES + ODOM_RULES + DRIFT_RULES,
                  figure_element([f'<div class="lv-pair">\n{drawings}\n</div>'], CAPTION,
                                 'lv-drawing lv-odom lv-drift'))


if __name__ == '__main__':
    write_drift()

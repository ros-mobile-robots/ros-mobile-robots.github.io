"""Generate the figure of the drift in the odom frame and of amcl's correction on the map.

The page is docs/packages/imu/robot_localization/pose-estimation.md. The script writes
includes/localization-drift.html, which follows the site's light and dark colors: two drawings of
the same moment from above, before and after a correction. The two stand side by side on a wide
screen and one below the other on a phone.

The drawings are computed from one example drive. The robot and the odometry's estimate each
drive an arc, and the estimate's arc is longer and turns less. The laser points are where
beams from the robot's true pose meet the walls. A drawing shows them as the robot sees them:
placed from the estimated pose. After the correction, the transform map → odom is the one that
puts the estimated pose onto the true pose. The errors are much larger than a robot's between two
corrections, so that they show.

Run from the repository root after changing the figure:

    python3 scripts/figures/localization_drift_figure.py
"""

import math
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Tuple

from localization_figures import BG
from localization_figures import DRAWING_RULES
from localization_figures import FG
from localization_figures import FG_LIGHT
from localization_figures import Figure
from localization_figures import LARGE_RULES
from localization_figures import ODOM_RULES
from localization_figures import RULES
from localization_figures import small_robot
from localization_figures import write_parts

WIDTH = 330
HEIGHT = 262
FLOOR_MARGIN = 6
# Where the origin of the map frame is in the drawing
MAP_X = 62
MAP_Y = 204
AXIS_LENGTH = 44
STEPS = 24  # of a path's arc
BEAM_COUNT = 36
# The walls of the map near the robot, as lines from corner to corner, in px from the origin of
# the map frame, x to the right and y up. The upper wall has a corner that sticks out
WALLS = (((20, 150), (92, 150), (92, 128), (130, 128), (130, 150), (212, 150), (212, -30)),)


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


def distance_to_wall(pose: PlanePose, direction: float) -> Optional[float]:
    """Return how far a beam from a pose in a direction gets to a wall, or None without one."""
    beam_x, beam_y = math.cos(direction), math.sin(direction)
    distances = []
    for wall in WALLS:
        for (start_x, start_y), (end_x, end_y) in zip(wall, wall[1:]):
            wall_x, wall_y = end_x - start_x, end_y - start_y
            across = beam_x * wall_y - beam_y * wall_x
            if abs(across) < 1e-9:
                continue  # the beam runs along the wall
            to_x, to_y = start_x - pose.x, start_y - pose.y
            distance = (to_x * wall_y - to_y * wall_x) / across
            along = (to_x * beam_y - to_y * beam_x) / across
            if distance > 0 and 0 <= along <= 1:
                distances.append(distance)
    return min(distances, default=None)


def laser_points() -> List[PlanePose]:
    """Return where the beams from the robot's true pose meet the walls, as the robot sees them.

    The points are in the robot's own frame, base_footprint, with the headings of the beams.
    """
    robot = pose_after(TRUE_DRIVE)
    points = []
    for beam in range(BEAM_COUNT):
        direction = beam * math.tau / BEAM_COUNT
        distance = distance_to_wall(robot, robot.heading + direction)
        if distance is not None:
            points.append(PlanePose(distance * math.cos(direction),
                                    distance * math.sin(direction), direction))
    return points


def map_to_odom_after_correction() -> PlanePose:
    """Return the pose of odom on the map that puts the estimated pose onto the true one."""
    return composed(pose_after(TRUE_DRIVE), inverse(pose_after(ESTIMATED_DRIVE)))


def drawn(x: float, y: float) -> Tuple[float, float]:
    """Return where a position on the map is in the drawing, whose y axis points down."""
    return MAP_X + x, MAP_Y - y


def line_through(points: Sequence[Tuple[float, float]]) -> str:
    """Return the path commands of a line through positions on the map."""
    return 'M' + ' L'.join(f'{x:.1f},{y:.1f}' for x, y in (drawn(*point) for point in points))


def draw_axes(figure: Figure, frame: PlanePose, name: str, name_at: Tuple[float, float]) -> None:
    """Add the two axes of a frame that has a pose on the map, and its name beside the origin."""
    start = drawn(frame.x, frame.y)
    for axis in (PlanePose(AXIS_LENGTH, 0, 0), PlanePose(0, AXIS_LENGTH, 0)):
        tip = composed(frame, axis)
        figure.arrow(*start, *drawn(tip.x, tip.y), 'frame-axis')
    figure.text(start[0] + name_at[0], start[1] + name_at[1], name, 'mono strong')


def drift_figure(corrected: bool) -> Figure:
    """Return the drawing of the moment before or after amcl's correction."""
    odom = map_to_odom_after_correction() if corrected else ORIGIN
    if corrected:
        name, heading = 'lv-drift-after', '2 · After the correction'
        title = ('After the correction: amcl has moved and turned the odom frame on the map. The '
                 'estimated robot stands where the robot is, and the laser points lie on the '
                 'walls')
    else:
        name, heading = 'lv-drift-before', '1 · Before the correction'
        title = ('Before the correction: the odom frame lies on the map frame. The estimated '
                 'robot stands beside the robot, and the laser points lie beside the walls')
    figure = Figure(name, title, HEIGHT, WIDTH)
    figure.rect(FLOOR_MARGIN, FLOOR_MARGIN, WIDTH - 2 * FLOOR_MARGIN, HEIGHT - 2 * FLOOR_MARGIN,
                'floor', corner_radius=5)
    figure.text(16, 25, heading, 'strong')
    for wall in WALLS:
        figure.path(line_through(wall), 'wall')

    robot = pose_after(TRUE_DRIVE)
    estimate = composed(odom, pose_after(ESTIMATED_DRIVE))
    path = [composed(odom, pose_after(ESTIMATED_DRIVE, step / STEPS)) for step in range(STEPS + 1)]
    figure.path(line_through([(pose.x, pose.y) for pose in path]), 'estimated-path')
    if not corrected:
        small_robot(figure, *drawn(robot.x, robot.y), math.degrees(robot.heading), 'start-robot',
                    'start-robot')
    small_robot(figure, *drawn(estimate.x, estimate.y), math.degrees(estimate.heading))
    for point in laser_points():
        seen = composed(estimate, point)
        figure.circle(*drawn(seen.x, seen.y), 2.6, 'laser-point')

    if corrected:
        draw_axes(figure, ORIGIN, 'map', (5, -6))
        draw_axes(figure, odom, 'odom', (-34, 6))
        figure.arrow(*drawn(0, 0), *drawn(odom.x, odom.y), 'correction')
        figure.text(*drawn(odom.x + 8, odom.y - 16), 'map → odom', 'mono')
    else:
        draw_axes(figure, ORIGIN, 'map = odom', (-10, 17))
        figure.text(*drawn(20, 132), 'walls on', 'quiet')
        figure.text(*drawn(20, 117), 'the map', 'quiet')
        figure.text(*drawn(160, 163), 'laser points', 'laser-label')
        figure.text(*drawn(robot.x - 28, robot.y + 22), 'true pose', 'quiet', 'end')
        figure.text(*drawn(estimate.x + 2, estimate.y - 46), 'estimated pose', '', 'middle')
    return figure


def write_drift() -> None:
    """Write the include with the two drawings."""
    pair = ('<div class="lv-pair">\n'
            + '\n'.join(drift_figure(corrected).svg() for corrected in (False, True)) + '\n</div>')
    write_parts(
        'includes/localization-drift.html', [pair],
        'One moment on the map, from above. The errors are drawn much larger than usual.',
        RULES + LARGE_RULES + DRAWING_RULES + ODOM_RULES + DRIFT_RULES,
        'lv-drawing lv-odom lv-drift')


if __name__ == '__main__':
    write_drift()

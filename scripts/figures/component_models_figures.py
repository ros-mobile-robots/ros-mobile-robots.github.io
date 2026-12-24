"""Draw the 25 mm swivel caster for the Component Models pages.

Run python3 scripts/figures/component_models_figures.py from the repository root.
When changing component_models_src_url in mkdocs.yml, compare the dimensions below
with generators/swivel_caster_25mm.py and the frame tests with the part's provenance.
The DiffBot offsets come from diffbot_description at caster_diffbot_src_url.
"""

import math
from typing import List
from typing import NamedTuple
from typing import Sequence

from board_drawings import arrowhead_marker
from board_drawings import closed_path
from board_drawings import convex_hull
from board_drawings import Drawing
from board_drawings import figure_element
from board_drawings import PanelWidths
from board_drawings import Point
from board_drawings import svg_element
from board_drawings import Vector3
from board_drawings import View
from board_drawings import view_from_behind
from board_drawings import write_include

# Millimetres, from the generator's parameter block, lines 131–237.
SWIVEL_AXIS_X = -1.0
STANDOFF_TOP_Z = 15.0
STANDOFF_LENGTH = 10.0
STANDOFF_ACROSS_FLATS = 5.0
PLATE_WIDTH = 31.87
PLATE_THICKNESS = 1.3
SCREW_HEAD_SPAN = 28.5
SCREW_HEAD_DIAMETER = 5.0
HALF_PITCH = (SCREW_HEAD_SPAN - SCREW_HEAD_DIAMETER) / 2
FORK_THICKNESS = 1.4
FORK_OUTER_WIDTH = 18.0
BRIDGE_BOTTOM_Z = -3.75
FORK_TIP_RADIUS = 4.75
CASTER_HEIGHT = 45.0
WHEEL_RADIUS = 25.5 / 2
TREAD_SPAN = 43.0  # approximate span from the plate's front long edge to the back of the tread
AXLE_Z = STANDOFF_TOP_Z - CASTER_HEIGHT + WHEEL_RADIUS
# Assume the swivel axis is midway between the plate's long edges.
AXLE_X = -round(TREAD_SPAN - PLATE_WIDTH / 2 - WHEEL_RADIUS, 1)
WHEEL_X = SWIVEL_AXIS_X + AXLE_X
AXLE_RADIUS = 1.5
BORE_RADIUS = AXLE_RADIUS + 0.1  # the generator's AXLE_CLEARANCE
HUB_HALF_WIDTH = 7.2

# DiffBot's rotation link: the fork visual's origin and the wheel joint, in millimetres.
DIFFBOT_FORK_VISUAL_Z = -20.0
DIFFBOT_WHEEL_JOINT = Vector3(-16.0, 0.0, -40.0)


class Ring(NamedTuple):
    """A circle on the wheel: its distance along the axle and its radius, in millimetres."""

    y: float
    radius: float


# Half of the wheel's outline from the hole to the middle of the tread, without its small rounds.
BORE_EDGE, HUB_EDGE = Ring(-HUB_HALF_WIDTH, BORE_RADIUS), Ring(-HUB_HALF_WIDTH, 4.5)
LIP_EDGE, SHOULDER = Ring(-6.355, 9.6), Ring(-6.355, 10.6)
HALF_OUTLINE = (BORE_EDGE, HUB_EDGE, Ring(-2.8, 4.5), Ring(-2.8, 9.0), LIP_EDGE, SHOULDER,
                Ring(-4.6, 12.4), Ring(0.0, WHEEL_RADIUS))
OUTLINE = HALF_OUTLINE + tuple(Ring(-ring.y, ring.radius) for ring in reversed(HALF_OUTLINE[:-1]))

# The side view looks along +y. SVG coordinates increase downwards.
BASE = Point(176, 109)
PIXELS_PER_MM = 5
SIDE_VIEW = View(right=Vector3(1, 0, 0), up=Vector3(0, 0, 1), scale=PIXELS_PER_MM, origin=BASE)
WIDTH = 360
HEIGHT = 286
HEIGHT_READING_X = 344
DIAMETER_READING_X = 14
SMALLEST_DRAWN_AREA = 0.5  # twice a triangle's area, in square SVG units
PULLED_APART_BY = 44  # SVG units between the pieces of the exploded view
ARROW_STOPS_BEFORE = 9  # SVG units between an arrow's tip and the middle of a dot
WHEEL_VIEW = view_from_behind(7.6, Point(114, 108), azimuth=55, elevation=18)

FG = 'var(--md-default-fg-color)'
RULES = (
    *((f'.md-typeset figure.{name}-figure', 'width:100%;margin:1em auto;max-width:none')
      for name in ('caster', 'wheel', 'gaps')),
    *((f'.{name}-panels', 'display:flex;flex-wrap:wrap;justify-content:center')
      for name in ('caster', 'wheel', 'gaps')),
    ('.md-typeset .caster-view', 'height:auto;min-width:0;--fixed:#946000;--moving:#175fad'),
    ('.md-typeset .caster-figure .caster-view', 'width:100%;max-width:var(--caster-max)'),
    ('.md-typeset .wheel-figure .caster-view',
     'flex:1 1 var(--wheel-basis);max-width:var(--wheel-max)'),
    ('.md-typeset .gaps-figure .caster-view',
     'flex:1 1 var(--gaps-basis);max-width:var(--gaps-max)'),
    ('[data-md-color-scheme=slate] .caster-view', '--fixed:#ffca72;--moving:#91caff'),
    ('.caster-view text', f'fill:{FG};font-size:14px'),
    ('.caster-view .name', 'font-weight:bold'),
    ('.caster-view .code', 'font-family:var(--md-code-font-family,monospace);font-size:13px'),
    ('.caster-view .fixed', 'stroke:var(--fixed);fill:var(--fixed);fill-opacity:.16'),
    ('.caster-view .moving', 'stroke:var(--moving);fill:var(--moving);fill-opacity:.16'),
    ('.caster-view .solid', 'fill-opacity:.55'),
    ('.caster-view .rim', f'fill:none;stroke:{FG};stroke-width:1.6'),
    ('.caster-view .wheel', f'fill:{FG};fill-opacity:.1;stroke:{FG};stroke-width:1.3'),
    ('.caster-view .face', f'fill:var(--md-default-bg-color);stroke:{FG};stroke-width:.8;'
                           'stroke-linejoin:round'),
    ('.caster-view .guide', f'fill:none;stroke:{FG};stroke-dasharray:4 3'),
    ('.caster-view .leader', f'fill:none;stroke:{FG};stroke-width:1.2'),
    ('.caster-view .reading', f'fill:none;stroke:{FG};stroke-width:2.2'),
    ('.caster-view .arrow', f'fill:none;stroke:{FG};stroke-width:2'),
    ('.caster-view .origin', f'fill:{FG}'),
    ('.caster-view .arrow-head', f'fill:{FG}'),
    ('.caster-view .mount', f'fill:var(--md-default-bg-color);stroke:{FG};stroke-width:2'),
    ('.caster-view .disc', f'fill:{FG}'),
    ('.caster-view .disc-number', 'fill:var(--md-default-bg-color);font-weight:bold'),
)


def dimension(value_mm: float) -> str:
    """Format a signed coordinate in millimetres, leaving zero unsigned."""
    return f'{value_mm:+g} mm'.replace('-', '−') if value_mm else '0 mm'


def offset_text(offset: Vector3) -> str:
    """Format a joint's offset in millimetres, in the order of a URDF's xyz."""
    return ', '.join(f'{value:g}' for value in offset).replace('-', '−') + ' mm'


def gap_text(gap_mm: float) -> str:
    """Format a small gap with two significant digits."""
    return f'{gap_mm:.2g} mm'


def draw_base(drawing: Drawing, view: View) -> None:
    """Draw the visible standoffs, the plate and a schematic bearing."""
    scale = view.scale
    top = view.project(Vector3(SWIVEL_AXIS_X, 0, STANDOFF_TOP_Z))
    plate_y = top.y + STANDOFF_LENGTH * scale
    bearing_y = plate_y + PLATE_THICKNESS * scale
    bearing_bottom = view.project(Vector3(0, 0, 0)).y
    bearing_width = 19.6 * scale
    drawing.elements.append('<g class="caster-posts">')
    for offset in (-HALF_PITCH, HALF_PITCH):
        left = top.x + (offset - STANDOFF_ACROSS_FLATS / 2) * scale
        drawing.rect(left, top.y, STANDOFF_ACROSS_FLATS * scale, plate_y - top.y, 'fixed')
    drawing.elements.append('</g>')
    drawing.rect(top.x - PLATE_WIDTH * scale / 2, plate_y, PLATE_WIDTH * scale,
                 bearing_y - plate_y, 'fixed')
    drawing.rect(top.x - bearing_width / 2, bearing_y, bearing_width,
                 bearing_bottom - bearing_y, 'fixed', 7)


def draw_fork(drawing: Drawing, fork: Point, axle: Point, scale: float) -> None:
    """Draw the schematic arm from the fork's origin to the axle."""
    width, collar, back = 24 * scale, 3.2 * scale, 6.2 * scale
    left = fork.x - width / 2
    drawing.line(f'M{left:g} {fork.y:g} h{width:g} v{collar:g} h{-back:g} '
                 f'L{axle.x + 3 * scale:g} {axle.y + 3.2 * scale:g} '
                 f'a{4.4 * scale:g} {4.4 * scale:g} 0 0 1 {-7.4 * scale:g} {-3.6 * scale:g} '
                 f'L{axle.x:g} {fork.y + collar:g} H{left:g} Z', 'moving')
    drawing.circle(axle.x, axle.y, 2.6 * scale, 'moving')


def draw_height(drawing: Drawing, x: float, top_y: float, bottom_y: float) -> None:
    """Draw a vertical length with a bar at both ends."""
    drawing.line(f'M{x} {top_y} V{bottom_y} M{x - 5} {top_y} h10 M{x - 5} {bottom_y} h10',
                 'reading')


def draw_readings(drawing: Drawing, wheel: Point) -> None:
    """Draw the wheel and the two caliper readings that give the axle's height."""
    top = SIDE_VIEW.project(Vector3(SWIVEL_AXIS_X, 0, STANDOFF_TOP_Z)).y
    radius = WHEEL_RADIUS * SIDE_VIEW.scale
    bottom = wheel.y + radius
    drawing.line(f'M{DIAMETER_READING_X} {bottom} H{HEIGHT_READING_X} M85 {top} '
                 f'H{HEIGHT_READING_X} M{DIAMETER_READING_X} {wheel.y - radius} H{wheel.x}',
                 'guide')
    drawing.circle(wheel.x, wheel.y, radius, 'rim')
    drawing.text(79, top + 5, f'z = {dimension(STANDOFF_TOP_Z)}', anchor='end')
    draw_height(drawing, HEIGHT_READING_X, top, bottom)
    drawing.text(HEIGHT_READING_X - 9, 70, f'{CASTER_HEIGHT:g} mm', 'name', 'end')
    draw_height(drawing, DIAMETER_READING_X, wheel.y - radius, bottom)
    drawing.text(DIAMETER_READING_X - 8, bottom + 20, f'{2 * WHEEL_RADIUS:g} mm', 'name')


def draw_heights(drawing: Drawing, wheel: Point) -> None:
    """Label the heights of the base's origin and of the axle."""
    drawing.line(f'M{BASE.x} {BASE.y} H260', 'leader')
    drawing.elements.append('<g class="caster-base">')
    drawing.rect(BASE.x - 2, BASE.y - 2, 4, 4, 'origin')
    drawing.text(266, BASE.y + 5, f'z = {dimension(0)}')
    drawing.elements.append('</g>')
    drawing.elements.append('<g class="caster-wheel">')
    drawing.line(f'M{wheel.x} {wheel.y} H204', 'leader')
    drawing.circle(wheel.x, wheel.y, 3, 'origin')
    drawing.text(211, wheel.y - 5, 'Axle', 'name')
    drawing.text(211, wheel.y + 14, f'z = {dimension(AXLE_Z)}')
    drawing.elements.append('</g>')


def readings_figure() -> str:
    """Return the side view with two readings and the axle's height."""
    drawing = Drawing()
    fork = SIDE_VIEW.project(Vector3(SWIVEL_AXIS_X, 0, 0))
    wheel = SIDE_VIEW.project(Vector3(WHEEL_X, 0, AXLE_Z))
    draw_base(drawing, SIDE_VIEW)
    draw_fork(drawing, fork, wheel, SIDE_VIEW.scale)
    draw_readings(drawing, wheel)
    draw_heights(drawing, wheel)
    panel = svg_element('caster-readings', 'caster-view', (WIDTH, HEIGHT),
                        "Two caliper readings and the axle's height", drawing.elements,
                        markers=())
    caption = ('The caster from the side. The two bold lengths are caliper readings. The fork '
               'and the bearing are schematic.')
    return figure_element('caster', panel, caption, PanelWidths(basis=WIDTH, widest=480))


class JointLabel(NamedTuple):
    """What the exploded view says about one joint."""

    y: float
    name: str
    offset: Vector3
    motion: str


JOINTS = (
    JointLabel(62, 'caster_base_joint', Vector3(-SWIVEL_AXIS_X, 0, -STANDOFF_TOP_Z), 'fixed'),
    JointLabel(140, 'caster_swivel_joint', Vector3(SWIVEL_AXIS_X, 0, 0), 'fork turns about z'),
    JointLabel(218, 'caster_wheel_joint', Vector3(AXLE_X, 0, AXLE_Z), 'wheel rolls about y'),
)


def draw_joint_labels(drawing: Drawing, x: float) -> None:
    """Write each joint's number, name, offset and motion."""
    for number, joint in enumerate(JOINTS, start=1):
        drawing.elements.append('<g class="caster-joint">')
        drawing.number_disc(x, joint.y - 5, number, 'disc', 'disc-number')
        drawing.text(x + 17, joint.y, joint.name, 'code')
        drawing.text(x + 17, joint.y + 19, offset_text(joint.offset))
        drawing.text(x + 17, joint.y + 38, joint.motion)
        drawing.elements.append('</g>')


def draw_offset_arrow(drawing: Drawing, start: Point, end: Point, number: int) -> None:
    """Draw a numbered arrow that stops just before the dot at its end."""
    length = math.dist(start, end)
    reach = 1 - ARROW_STOPS_BEFORE / length
    stop = Point(start.x + reach * (end.x - start.x), start.y + reach * (end.y - start.y))
    drawing.pointer(f'M{start.x:g} {start.y:g} L{stop.x:.1f} {stop.y:.1f}', 'arrow',
                    'caster-joints-head')
    drawing.number_disc((start.x + end.x) / 2 + 15, (start.y + end.y) / 2, number, 'disc',
                        'disc-number')


def joints_figure() -> str:
    """Return the caster pulled apart, with one arrow for each joint's offset."""
    drawing = Drawing()
    view = SIDE_VIEW._replace(scale=3.9, origin=Point(120, 88.5))
    mount = view.project(Vector3(SWIVEL_AXIS_X, 0, STANDOFF_TOP_Z))
    base = view.project(Vector3(0, 0, 0))
    fork = Point(mount.x, base.y + PULLED_APART_BY)
    axle = Point(fork.x + AXLE_X * view.scale, fork.y - AXLE_Z * view.scale)
    wheel = Point(axle.x, axle.y + 1.7 * PULLED_APART_BY)
    draw_base(drawing, view)
    draw_fork(drawing, fork, axle, view.scale)
    drawing.circle(wheel.x, wheel.y, WHEEL_RADIUS * view.scale, 'wheel')
    drawing.line(f'M{axle.x} {axle.y} V{wheel.y}', 'guide')
    for number, (start, end) in enumerate(((mount, base), (base, fork), (fork, axle)), start=1):
        draw_offset_arrow(drawing, start, end, number)
    drawing.rect(mount.x - 5, mount.y - 5, 10, 10, 'mount')
    for point in (base, fork, wheel):
        drawing.circle(point.x, point.y, 4, 'origin')
    drawing.text(mount.x, mount.y - 12, 'caster_mount_link', 'code', 'middle')
    draw_joint_labels(drawing, 212)
    panel = svg_element('caster-joints', 'caster-view', (WIDTH + 16, 328),
                        'The caster pulled apart, with a numbered arrow for each joint',
                        drawing.elements, markers=(arrowhead_marker('caster-joints-head'),))
    caption = ('The caster from the side, pulled apart to show its three pieces. The square is '
               'the point where it meets the robot. Each dot is the origin of a mesh. The numbers '
               'are the distances on the assembled caster. Arrow 2 therefore stands for '
               f'{-SWIVEL_AXIS_X:g} mm to the back, although it is drawn downwards.')
    return figure_element('caster', panel, caption, PanelWidths(basis=WIDTH, widest=500))


def diffbot_figure() -> str:
    """Return the fork's axle beside the wheel's hole with DiffBot's joints unchanged."""
    drawing, scale = Drawing(), 24
    axle = Point(232, 84)
    behind = DIFFBOT_WHEEL_JOINT.x - AXLE_X
    below = DIFFBOT_WHEEL_JOINT.z - (DIFFBOT_FORK_VISUAL_Z + AXLE_Z)
    hole = Point(axle.x + behind * scale, axle.y - below * scale)
    drawing.circle(hole.x, hole.y, BORE_RADIUS * scale, 'rim')
    drawing.circle(axle.x, axle.y, AXLE_RADIUS * scale, 'moving solid')
    drawing.line(f'M{hole.x} {hole.y} H{axle.x + 78} M{axle.x} {axle.y} V{hole.y + 62} '
                 f'M{axle.x} {axle.y} H{axle.x + 78} M{hole.x} {hole.y} V{hole.y + 62}', 'guide')
    draw_height(drawing, axle.x + 70, axle.y, hole.y)
    drawing.line(f'M{hole.x} {hole.y + 54} H{axle.x} M{hole.x} {hole.y + 49} v10 '
                 f'M{axle.x} {hole.y + 49} v10', 'reading')
    for point in (axle, hole):
        drawing.circle(point.x, point.y, 3, 'origin')
    drawing.text(axle.x + 80, (axle.y + hole.y) / 2 + 5, f'{-below:g} mm', 'name')
    drawing.text((hole.x + axle.x) / 2, hole.y + 80, f'{-behind:.1f} mm', 'name', 'middle')
    drawing.text(axle.x, axle.y - 46, "the fork's axle", anchor='middle')
    drawing.text(hole.x - 46, hole.y + 5, "the wheel's hole", anchor='end')
    panel = svg_element('caster-diffbot', 'caster-view', (WIDTH + 16, 240),
                        "The axle lies completely beside the wheel's hole", drawing.elements,
                        markers=())
    caption = ("A close-up of the 25 mm caster from the side. The wheel's joint still has "
               "DiffBot's own numbers. The robot's front is on the right.")
    return figure_element('caster', panel, caption, PanelWidths(basis=WIDTH, widest=460))


def outline_path(rings: Sequence[Ring], centre: Point, scale: float, side: int) -> str:
    """Return the wheel's outline above (side 1) or below (side -1) the axle, axle to the right."""
    points = [f'{centre.x + ring.y * scale:.1f} {centre.y - side * ring.radius * scale:.1f}'
              for ring in rings]
    return 'M' + ' L'.join(points) + ' Z'


def outline_panel() -> str:
    """Return the half outline above the axle, with the wheel's radius."""
    drawing, scale, centre = Drawing(), 11, Point(108, 186)
    drawing.line(outline_path(OUTLINE, centre, scale, 1), 'wheel')
    drawing.line(f'M8 {centre.y} H208', 'guide')
    draw_height(drawing, 212, centre.y - WHEEL_RADIUS * scale, centre.y)
    drawing.line(f'M{centre.x} {centre.y - WHEEL_RADIUS * scale} H212', 'guide')
    drawing.text(204, 38, f'{WHEEL_RADIUS:g} mm', 'name', 'end')
    drawing.text(10, centre.y + 18, 'axle')
    drawing.text(114, 232, '1. The outline', 'name', 'middle')
    return svg_element('wheel-outline', 'caster-view', (228, 244),
                       "Half of the wheel's outline above the axle", drawing.elements, markers=())


def ring_point(view: View, ring: Ring, sector: int, sectors: int) -> Point:
    """Return a point on a ring as drawn."""
    angle = 2 * math.pi * sector / sectors
    return view.project(Vector3(ring.radius * math.cos(angle), ring.y,
                                ring.radius * math.sin(angle)))


def solid_panel() -> str:
    """Return the turned wheel: its silhouette and the edges on the side facing the viewer."""
    drawing, view, sectors = Drawing(), WHEEL_VIEW, 72
    silhouette = convex_hull([ring_point(view, ring, sector, sectors)
                              for ring in OUTLINE for sector in range(sectors)])
    drawing.line(closed_path(silhouette), 'wheel')
    for ring in (SHOULDER, LIP_EDGE, HUB_EDGE, BORE_EDGE):
        drawing.line(closed_path([ring_point(view, ring, sector, sectors)
                                  for sector in range(sectors)]), 'leader')
    drawing.text(114, 232, '2. Turned around the axle', 'name', 'middle')
    return svg_element('wheel-solid', 'caster-view', (228, 244),
                       'The outline turned around the axle', drawing.elements, markers=())


class DrawnTriangle(NamedTuple):
    """A triangle of the wheel as drawn, and how far it lies toward the viewer."""

    depth: float
    corners: List[Point]


def faces_viewer(corners: Sequence[Point]) -> bool:
    """Return whether a drawn triangle shows its outside and is large enough to see."""
    first, second, third = corners
    twice_the_area = ((second.x - first.x) * (third.y - first.y)
                      - (second.y - first.y) * (third.x - first.x))
    return twice_the_area > SMALLEST_DRAWN_AREA


def strip_triangles(view: View, near: Ring, far: Ring, sectors: int) -> List[DrawnTriangle]:
    """Return the triangles between two neighbouring rings, two for each sector."""
    triangles = []
    middle_y, radius = (near.y + far.y) / 2, (near.radius + far.radius) / 2
    for sector in range(sectors):
        angle = 2 * math.pi * (sector + 0.5) / sectors
        depth = view.toward_viewer(Vector3(radius * math.cos(angle), middle_y,
                                           radius * math.sin(angle)))
        start, end = ring_point(view, near, sector, sectors), ring_point(view, far, sector + 1,
                                                                         sectors)
        triangles += [
            DrawnTriangle(depth, [start, ring_point(view, near, sector + 1, sectors), end]),
            DrawnTriangle(depth, [start, end, ring_point(view, far, sector, sectors)])]
    return triangles


def surface_triangles(view: View, sectors: int) -> List[DrawnTriangle]:
    """Return the wheel's visible triangles, the farthest first."""
    rings = OUTLINE[:len(HALF_OUTLINE) + 2]  # as far as the shoulder on the far side
    triangles = [triangle for near, far in zip(rings, rings[1:])
                 for triangle in strip_triangles(view, near, far, sectors)]
    return sorted((triangle for triangle in triangles if faces_viewer(triangle.corners)),
                  key=lambda triangle: triangle.depth)


def triangles_panel() -> str:
    """Return the wheel cut into a few large triangles."""
    drawing = Drawing()
    for triangle in surface_triangles(WHEEL_VIEW, 24):
        drawing.line(closed_path(triangle.corners), 'face')
    drawing.text(114, 232, '3. Cut into triangles', 'name', 'middle')
    return svg_element('wheel-triangles', 'caster-view', (228, 244),
                       'The wheel as a surface of triangles', drawing.elements, markers=())


def wheel_figure() -> str:
    """Return the three steps from an outline to a mesh."""
    caption = ("From one number to a mesh. The drawing leaves out the outline's small rounds and "
               'uses far fewer triangles than the file.')
    panels = '\n'.join((outline_panel(), solid_panel(), triangles_panel()))
    return figure_element('wheel', panels, caption, PanelWidths(basis=200, widest=228))


def draw_cut_fork(drawing: Drawing, axle: Point, scale: float) -> None:
    """Draw the cut through the bridge and both arms, with the holes for the axle."""
    inner, outer = (FORK_OUTER_WIDTH / 2 - FORK_THICKNESS) * scale, FORK_OUTER_WIDTH / 2 * scale
    bridge_y = axle.y - (BRIDGE_BOTTOM_Z - AXLE_Z) * scale
    hole, tip = BORE_RADIUS * scale, FORK_TIP_RADIUS * scale
    drawing.line(closed_path([
        Point(axle.x - outer, axle.y - hole),
        Point(axle.x - outer, bridge_y - FORK_THICKNESS * scale),
        Point(axle.x + outer, bridge_y - FORK_THICKNESS * scale),
        Point(axle.x + outer, axle.y - hole), Point(axle.x + inner, axle.y - hole),
        Point(axle.x + inner, bridge_y), Point(axle.x - inner, bridge_y),
        Point(axle.x - inner, axle.y - hole)]), 'moving')
    for left in (axle.x - outer, axle.x + inner):
        drawing.rect(left, axle.y + hole, FORK_THICKNESS * scale, tip - hole, 'moving')


def section_panel() -> str:
    """Return a cut through the axle, with the gap between the tread and the bridge."""
    drawing, scale, axle = Drawing(), 8.6, Point(116, 158)
    half_length = (FORK_OUTER_WIDTH / 2 + 1.2) * scale
    for side in (1, -1):
        drawing.line(outline_path(OUTLINE, axle, scale, side), 'wheel')
    drawing.rect(axle.x - half_length, axle.y - AXLE_RADIUS * scale, 2 * half_length,
                 2 * AXLE_RADIUS * scale, 'fixed solid', 3)
    draw_cut_fork(drawing, axle, scale)
    above_tread = BRIDGE_BOTTOM_Z - AXLE_Z - WHEEL_RADIUS
    gap_y = axle.y - (WHEEL_RADIUS + above_tread / 2) * scale
    drawing.line(f'M{axle.x} {gap_y:.1f} H222', 'leader')
    drawing.text(226, gap_y + 5, gap_text(above_tread), 'name')
    corner = Point(axle.x + HUB_HALF_WIDTH * scale, axle.y - BORE_RADIUS * scale)
    drawing.circle(corner.x, corner.y, 13, 'rim')
    drawing.line(f'M{corner.x + 13} {corner.y} H222', 'leader')
    drawing.text(226, corner.y + 5, 'enlarged')
    return svg_element('gaps-section', 'caster-view', (300, 286),
                       'Cut through the axle, with the wheel between the arms of the fork',
                       drawing.elements, markers=())


def close_up_panel() -> str:
    """Return the enlarged corner between the arm, the hub and the axle."""
    drawing, scale = Drawing(), 62
    left, arm_x, hole_y = 74, 176, 150  # the arm's inner face and the edge of the wheel's hole
    beside_hub = FORK_OUTER_WIDTH / 2 - FORK_THICKNESS - HUB_HALF_WIDTH
    around_axle = BORE_RADIUS - AXLE_RADIUS
    hub_x, axle_y = arm_x - beside_hub * scale, hole_y + around_axle * scale
    drawing.rect(left, 50, hub_x - left, hole_y - 50, 'wheel', 0)
    drawing.rect(arm_x, 50, 60, hole_y - 50, 'moving', 0)
    drawing.rect(left, axle_y, arm_x + 60 - left, 60, 'fixed solid', 0)
    drawing.line(f'M{hub_x} 40 H{arm_x} M{hub_x} 35 v10 M{arm_x} 35 v10', 'reading')
    drawing.text((hub_x + arm_x) / 2, 28, gap_text(beside_hub), 'name', 'middle')
    draw_height(drawing, left - 9, hole_y, axle_y)
    drawing.text(left - 18, (hole_y + axle_y) / 2 + 5, gap_text(around_axle), 'name', 'end')
    drawing.text((left + hub_x) / 2, 106, 'hub', anchor='middle')
    drawing.text(arm_x + 30, 106, 'arm', anchor='middle')
    drawing.text((left + arm_x + 60) / 2, axle_y + 36, 'axle', anchor='middle')
    return svg_element('gaps-close-up', 'caster-view', (244, 286),
                       'Enlarged: the gaps beside the hub and around the axle', drawing.elements,
                       markers=())


def gaps_figure() -> str:
    """Return the room that the wheel has in its fork."""
    caption = ('A cut through the axle, seen from the front. The bold numbers are the gaps that '
               'the tests check.')
    return figure_element('gaps', f'{section_panel()}\n{close_up_panel()}', caption,
                          PanelWidths(basis=244, widest=330))


def main() -> None:
    """Write the caster's includes for the Component Models pages."""
    for name, figure in (('joints', joints_figure()), ('diffbot', diffbot_figure()),
                         ('readings', readings_figure()), ('wheel', wheel_figure()),
                         ('gaps', gaps_figure())):
        write_include(f'component-models-{name}.html', 'component_models_figures.py', RULES,
                      figure)


if __name__ == '__main__':
    main()

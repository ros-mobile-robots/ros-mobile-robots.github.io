"""Draw what a mesh is and how its origin places a part, for the Component Models pages.

Run python3 scripts/figures/mesh_figures.py from the repository root. The standoff's triangles
come from data/caster-standoff-mesh.json, which extract_standoff_mesh.py writes. When changing
component_models_src_url in mkdocs.yml, write that file again and compare the laser scanner's
dimensions below with provenance/rplidar_a2.md.
"""

from enum import IntEnum
import json
import math
from pathlib import Path
from typing import List
from typing import NamedTuple

from board_drawings import arrowhead_marker
from board_drawings import closed_path
from board_drawings import cross
from board_drawings import Drawing
from board_drawings import figure_element
from board_drawings import PanelWidths
from board_drawings import Point
from board_drawings import svg_element
from board_drawings import Vector3
from board_drawings import View
from board_drawings import view_from_behind
from board_drawings import write_include

DATA = Path(__file__).resolve().parent / 'data'
FG = 'var(--md-default-fg-color)'
PANEL_WIDTH = 344

RULES = (
    ('.md-typeset .mesh-view', 'height:auto;min-width:0;--brass:#946000;--mark:#175fad'),
    *((f'.md-typeset figure.{name}-figure', 'width:100%;margin:1em auto;max-width:none')
      for name in ('mesh', 'origin', 'winding')),
    *((f'.{name}-panels', 'display:flex;flex-wrap:wrap;justify-content:center')
      for name in ('mesh', 'origin', 'winding')),
    *((f'.md-typeset .{name}-figure .mesh-view',
       f'flex:1 1 var(--{name}-basis);max-width:var(--{name}-max)')
      for name in ('mesh', 'origin', 'winding')),
    ('[data-md-color-scheme=slate] .mesh-view', '--brass:#ffca72;--mark:#91caff'),
    ('.mesh-view text', f'fill:{FG};font-size:14px'),
    ('.mesh-view .name', 'font-weight:bold'),
    ('.mesh-view .code', 'font-family:var(--md-code-font-family,monospace);font-size:13px'),
    ('.mesh-view .paper', 'fill:var(--md-default-bg-color)'),
    ('.mesh-view .face', 'stroke:var(--brass);stroke-width:.7;stroke-linejoin:round;'
                         'fill:color-mix(in srgb,var(--brass) 16%,var(--md-default-bg-color))'),
    ('.mesh-view .marked', 'stroke:var(--mark);stroke-width:2;stroke-linejoin:round;'
                           'fill:color-mix(in srgb,var(--mark) 45%,var(--md-default-bg-color))'),
    ('.mesh-view .back', 'stroke:var(--mark);stroke-width:2;stroke-dasharray:6 4;fill:none'),
    ('.mesh-view .dot', f'fill:{FG}'),
    ('.mesh-view .link-origin', f'fill:none;stroke:{FG};stroke-width:2'),
    ('.mesh-view .line', f'fill:none;stroke:{FG};stroke-width:1.3'),
    ('.mesh-view .arrow', f'fill:none;stroke:{FG};stroke-width:1.6'),
    ('.mesh-view .arrow-head', f'fill:{FG}'),
    ('.mesh-view .plate', f'fill:{FG};fill-opacity:.28;stroke:{FG};stroke-width:1.3'),
    ('.mesh-view .part', 'stroke:var(--mark);stroke-width:1.6;fill:var(--mark);fill-opacity:.2'),
    ('.mesh-view .window', 'fill:var(--mark);fill-opacity:.55'),
)


class Face(NamedTuple):
    """One triangle of a mesh, its corners counterclockwise when seen from outside."""

    first: Vector3
    second: Vector3
    third: Vector3


class Slice(NamedTuple):
    """A part of the scanner in the side view, with heights above the scanner's bottom."""

    width: float
    bottom: float
    top: float


class Layer(IntEnum):
    """The order in which the standoff's triangles are drawn."""

    HOLE_BOTTOM = 0
    HOLE_WALL = 1
    OUTSIDE = 2


class CornerLabel(NamedTuple):
    """A corner's letter and where it stands beside the corner."""

    name: str
    right: float
    down: float
    anchor: str


# The standoff, in the frame of the caster's base mesh, in millimetres.
STANDOFF_MIDDLE = Vector3(11.75, -14.75, 0.0)
STANDOFF_TOP_Z = 15.0
HOLE_BOTTOM_Z = 12.0
HOLE_RADIUS = 1.25
SAME_PLACE_MM = 0.01
MARKED_FACE = Face(Vector3(10.3066, -17.25, 14.7), Vector3(13.1934, -17.25, 5.3),
                   Vector3(13.1934, -17.25, 14.7))
CORNER_LABELS = (CornerLabel('A', -12, -4, 'end'), CornerLabel('B', 8, 14, 'start'),
                 CornerLabel('C', 8, -5, 'start'))

# The laser scanner's side view, in millimetres above its bottom.
SCANNER_ORIGIN_HEIGHT = 29.85
SCANNER_HEIGHT = 40.80
SCANNER_BODY = (Slice(width=75.70, bottom=0.0, top=18.60),  # base, neck and head
                Slice(width=71.0, bottom=18.60, top=19.40),
                Slice(width=72.50, bottom=19.40, top=SCANNER_HEIGHT))
SCANNER_WINDOW = Slice(width=58.0, bottom=30.80 - 14.9 / 2, top=30.80 + 14.9 / 2)
PLATE_THICKNESS = 5.0
SCANNER_SCALE = 2.3  # SVG units per millimetre


def centred(view: View, position: Vector3) -> View:
    """Return the view with the position drawn where the view's origin was."""
    drawn = view.project(position)
    return view._replace(origin=Point(2 * view.origin.x - drawn.x, 2 * view.origin.y - drawn.y))


def standoff_faces() -> List[Face]:
    """Return the standoff's triangles from the data file."""
    data = json.loads((DATA / 'caster-standoff-mesh.json').read_text(encoding='utf-8'))
    corners = [Vector3(*corner) for corner in data['corners_mm']]
    return [Face(*(corners[index] for index in face)) for face in data['faces']]


def outward(face: Face) -> Vector3:
    """Return a vector that points out of the part."""
    first, second, third = face
    return cross(Vector3(*(b - a for a, b in zip(first, second))),
                 Vector3(*(c - a for a, c in zip(first, third))))


def layer_of(face: Face) -> Layer:
    """Return the layer of a face, so that the outside covers what lies inside the hole."""
    if all(corner.z == HOLE_BOTTOM_Z for corner in face):
        return Layer.HOLE_BOTTOM
    distances = [math.hypot(corner.x - STANDOFF_MIDDLE.x, corner.y - STANDOFF_MIDDLE.y)
                 for corner in face]
    lowest = min(corner.z for corner in face)
    is_wall = max(distances) < HOLE_RADIUS + SAME_PLACE_MM and lowest < STANDOFF_TOP_Z
    return Layer.HOLE_WALL if is_wall else Layer.OUTSIDE


def visible_faces(view: View) -> List[Face]:
    """Return the triangles whose outside faces the viewer, in drawing order."""
    return sorted((face for face in standoff_faces() if view.toward_viewer(outward(face)) > 1e-6),
                  key=layer_of)


def draw_standoff(drawing: Drawing, view: View) -> None:
    """Draw the visible triangles, the marked one in its own colour."""
    for face in visible_faces(view):
        drawing.line(closed_path([view.project(corner) for corner in face]),
                     'marked' if set(face) == set(MARKED_FACE) else 'face')


def coordinate(value_mm: float) -> str:
    """Return a coordinate with two decimals and a typographic minus."""
    return f'{value_mm:.2f}'.replace('-', '−')


def draw_corner_table(drawing: Drawing, x: float, y: float) -> None:
    """Write the marked triangle's corners as rows of x, y and z."""
    columns = [x + offset for offset in (62, 118, 172)]
    for column, axis in zip(columns, 'xyz'):
        drawing.text(column, y, axis, 'name', 'end')
    for row, (label, corner) in enumerate(zip(CORNER_LABELS, MARKED_FACE), start=1):
        drawing.text(x, y + 22 * row, label.name, 'name')
        for column, value in zip(columns, corner):
            drawing.text(column, y + 22 * row, coordinate(value), anchor='end')
    drawing.text(x, y + 92, 'mm from the origin')


def standoff_panel() -> str:
    """Return the standoff's triangles, with one marked and its corners listed."""
    drawing = Drawing()
    view = centred(view_from_behind(21, Point(84, 150), azimuth=105, elevation=35),
                   STANDOFF_MIDDLE._replace(z=10.0))
    draw_standoff(drawing, view)
    for label, corner in zip(CORNER_LABELS, MARKED_FACE):
        point = view.project(corner)
        drawing.circle(point.x, point.y, 3.5, 'dot')
        drawing.text(point.x + label.right, point.y + label.down, label.name, 'name', label.anchor)
    draw_corner_table(drawing, 166, 118)
    return svg_element('mesh-standoff', 'mesh-view', (PANEL_WIDTH, 290),
                       'A brass standoff drawn as triangles, with the corners of one triangle',
                       drawing.elements, markers=())


def hole_panel() -> str:
    """Return the standoff's open end from above."""
    drawing = Drawing()
    view = centred(view_from_behind(39, Point(PANEL_WIDTH / 2, 138), azimuth=90, elevation=90),
                   STANDOFF_MIDDLE)
    draw_standoff(drawing, view)
    drawing.text(PANEL_WIDTH / 2, 274, 'The same standoff from above', anchor='middle')
    return svg_element('mesh-hole', 'mesh-view', (PANEL_WIDTH, 290),
                       "The standoff's open end from above, with narrow triangles around the hole",
                       drawing.elements, markers=())


def mesh_figure() -> str:
    """Return the standoff from the side and from above."""
    caption = (f"One of the caster's four brass standoffs, with the {len(standoff_faces())} "
               "triangles that it has in the caster's file. One triangle is marked.")
    return figure_element('mesh', f'{standoff_panel()}\n{hole_panel()}', caption,
                          PanelWidths(basis=300, widest=PANEL_WIDTH))


def draw_scanner(drawing: Drawing, bottom: Point, scale: float) -> None:
    """Draw the scanner's side view with the middle of its bottom at a point."""
    for part, css_class, rounding in (*((body, 'part', 2) for body in SCANNER_BODY),
                                      (SCANNER_WINDOW, 'window', 5)):
        drawing.rect(bottom.x - scale * part.width / 2, bottom.y - scale * part.top,
                     scale * part.width, scale * (part.top - part.bottom), css_class, rounding)


def origin_panel(name: str, title: str, raised_by_mm: float) -> str:
    """Return the scanner on its plate, raised by the visual's origin, with the URDF below it."""
    drawing, scale = Drawing(), SCANNER_SCALE
    link = Point(130, 128)  # the link's origin, in the middle of the plate's upper face
    mesh_origin = Point(link.x, link.y - scale * raised_by_mm)
    bottom = Point(link.x, mesh_origin.y + scale * SCANNER_ORIGIN_HEIGHT)
    drawing.text(PANEL_WIDTH / 2, 18, title, 'name', 'middle')
    drawing.rect(20, link.y, 220, scale * PLATE_THICKNESS, 'plate')
    draw_scanner(drawing, bottom, scale)
    drawing.rect(link.x - 6, link.y - 6, 12, 12, 'link-origin')
    drawing.circle(mesh_origin.x, mesh_origin.y, 4, 'dot')
    drawing.line(f'M{link.x + 6} {link.y} H252', 'line')
    drawing.text(256, link.y + 5, 'link origin')
    if raised_by_mm:
        drawing.line(f'M{mesh_origin.x + 4} {mesh_origin.y} H252', 'line')
        drawing.text(256, mesh_origin.y + 5, 'mesh origin')
        drawing.line(f'M246 {link.y - 2} V{mesh_origin.y + 6}', 'arrow')
        drawing.text(256, (link.y + mesh_origin.y) / 2 + 5, f'{raised_by_mm:g} mm')
    else:
        drawing.text(256, link.y + 22, '= mesh origin')
    code = (f'<origin xyz="0 0 {raised_by_mm / 1000:g}"/>' if raised_by_mm
            else 'no <origin> in the visual')
    drawing.text(PANEL_WIDTH / 2, 226, code, 'code', 'middle')
    return svg_element(f'origin-{name}', 'mesh-view', (PANEL_WIDTH, 246), title, drawing.elements,
                       markers=())


def origin_figure() -> str:
    """Return the scanner without and with the visual's origin."""
    sunk = origin_panel('sunk', 'Without <origin>: the scanner sinks in', 0.0)
    raised = origin_panel('raised', 'With <origin>: it stands on the plate', SCANNER_ORIGIN_HEIGHT)
    caption = ('The laser scanner (RPLIDAR A2 size) from the side. The square is the origin of '
               'your link, the dot is the origin of the mesh.')
    return figure_element('origin', f'{sunk}\n{raised}', caption,
                          PanelWidths(basis=300, widest=PANEL_WIDTH))


def runs_counterclockwise(corners: List[Point]) -> bool:
    """Return whether three corners run counterclockwise on the drawing."""
    first, second, third = corners
    return ((second.x - first.x) * (third.y - first.y)
            - (second.y - first.y) * (third.x - first.x)) < 0


def winding_panel(order: str) -> str:
    """Return a triangle with an arrow that follows its corners in an order such as 'ABC'."""
    drawing = Drawing()
    places = {'A': Point(54, 150), 'B': Point(196, 150), 'C': Point(125, 40)}
    corners = [places[letter] for letter in order]
    is_front = runs_counterclockwise(corners)
    side = 'front' if is_front else 'back'
    drawing.line(closed_path(corners), 'marked' if is_front else 'back')
    for letter, (dx, dy) in {'A': (-16, 8), 'B': (8, 8), 'C': (-5, -10)}.items():
        drawing.text(places[letter].x + dx, places[letter].y + dy, letter, 'name')
    mirror = 1 if is_front else -1  # the arrow of the back is the front's, mirrored
    start, end = Point(125 - 24 * mirror, 124), Point(125 - 14 * mirror, 92)
    drawing.pointer(f'M{start.x} {start.y} A26 26 0 1 {0 if is_front else 1} {end.x} {end.y}',
                    'arrow', f'winding-{side}-head')
    drawing.text(125, 186, f'{", ".join(order)}: the {side}', 'name', 'middle')
    direction = 'counterclockwise' if is_front else 'clockwise'
    return svg_element(f'winding-{side}', 'mesh-view', (250, 200),
                       f'The {side} of a triangle: {" ".join(order)} runs {direction}',
                       drawing.elements, markers=(arrowhead_marker(f'winding-{side}-head'),))


def winding_figure() -> str:
    """Return one triangle seen from its front and from its back."""
    caption = ('The order of the corners tells which side of a triangle is its front. The arrow '
               'follows the order.')
    panels = '\n'.join(winding_panel(order) for order in ('ABC', 'CBA'))
    return figure_element('winding', panels, caption,
                          PanelWidths(basis=230, widest=250))


def main() -> None:
    """Write the includes for the Component Models pages."""
    for name, figure in (('mesh', mesh_figure()), ('origin', origin_figure()),
                         ('winding', winding_figure())):
        write_include(f'component-models-{name}.html', 'mesh_figures.py', RULES, figure)


if __name__ == '__main__':
    main()

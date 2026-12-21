"""Draw what a mesh is and how its origin places a part, for the Component Models pages.

Run python3 scripts/figures/mesh_figures.py from the repository root. The standoff's triangles
come from data/caster-standoff-mesh.json, which extract_standoff_mesh.py writes. When changing
component_models_src_url in mkdocs.yml, write that file again and compare the laser scanner's
dimensions below with provenance/rplidar_a2.md.
"""

import json
import math
from pathlib import Path
from typing import List
from typing import NamedTuple

from board_drawings import arrowhead_marker
from board_drawings import cross
from board_drawings import Drawing
from board_drawings import figure_element
from board_drawings import PanelWidths
from board_drawings import Point
from board_drawings import style_element
from board_drawings import svg_element
from board_drawings import Vector3
from board_drawings import View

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


# The standoff, in the frame of the caster's base mesh, in millimetres.
STANDOFF_MIDDLE = Vector3(10.75, -14.75, 0.0)
STANDOFF_TOP_Z = 15.0
HOLE_BOTTOM_Z = 12.0
HOLE_RADIUS = 1.25
MARKED_FACE = Face(Vector3(9.3066, -17.25, 14.7), Vector3(12.1934, -17.25, 5.3),
                   Vector3(12.1934, -17.25, 14.7))

# The laser scanner's side view, in millimetres above its bottom.
SCANNER_ORIGIN_HEIGHT = 29.85
SCANNER_HEIGHT = 40.80
SCANNER_BASE = (75.70, 0.0, 18.60)  # diameter, lower edge, upper edge
SCANNER_NECK = (71.0, 18.60, 19.40)
SCANNER_HEAD = (72.50, 19.40, SCANNER_HEIGHT)
SCANNER_WINDOW = (58.0, 30.80 - 14.9 / 2, 30.80 + 14.9 / 2)
PLATE_THICKNESS = 5.0
SCANNER_SCALE = 2.3  # SVG units per millimetre


def view_from(azimuth: float, elevation: float, scale: float, origin: Point) -> View:
    """Return a view from a direction: degrees from +x toward +y, and degrees above the ground."""
    turn, lift = math.radians(azimuth), math.radians(elevation)
    return View(Vector3(-math.sin(turn), math.cos(turn), 0.0),
                Vector3(-math.sin(lift) * math.cos(turn), -math.sin(lift) * math.sin(turn),
                        math.cos(lift)), scale, origin)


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


def drawing_order(face: Face) -> int:
    """Return the layer of a face: the hole's bottom, then its wall, then the outside."""
    if all(corner.z == HOLE_BOTTOM_Z for corner in face):
        return 0
    distances = [math.hypot(corner.x - STANDOFF_MIDDLE.x, corner.y - STANDOFF_MIDDLE.y)
                 for corner in face]
    lowest = min(corner.z for corner in face)
    return 1 if max(distances) < HOLE_RADIUS + 0.01 and lowest < STANDOFF_TOP_Z else 2


def face_path(view: View, face: Face) -> str:
    """Return the closed path of a projected triangle."""
    corners = [view.project(corner) for corner in face]
    return 'M' + ' L'.join(f'{corner.x:.1f} {corner.y:.1f}' for corner in corners) + ' Z'


def draw_standoff(drawing: Drawing, view: View) -> None:
    """Draw the triangles whose outside faces the viewer, the marked one in its own colour."""
    seen = [face for face in standoff_faces() if view.toward_viewer(outward(face)) > 1e-6]
    for face in sorted(seen, key=drawing_order):
        drawing.line(face_path(view, face), 'marked' if set(face) == set(MARKED_FACE) else 'face')


def coordinate(value_mm: float) -> str:
    """Return a coordinate with two decimals and a typographic minus."""
    return f'{value_mm:.2f}'.replace('-', '−')


def draw_corner_table(drawing: Drawing, x: float, y: float) -> None:
    """Write the marked triangle's corners as rows of x, y and z."""
    columns = [x + offset for offset in (62, 118, 172)]
    for column, axis in zip(columns, 'xyz'):
        drawing.text(column, y, axis, 'name', 'end')
    for row, (name, corner) in enumerate(zip('ABC', MARKED_FACE), start=1):
        drawing.text(x, y + 22 * row, name, 'name')
        for column, value in zip(columns, corner):
            drawing.text(column, y + 22 * row, coordinate(value), anchor='end')
    drawing.text(x, y + 92, 'mm from the mesh origin')


def standoff_panel() -> str:
    """Return the standoff's triangles, with one marked and its corners listed."""
    drawing = Drawing()
    view = centred(view_from(-75, 35, 21, Point(84, 150)), STANDOFF_MIDDLE._replace(z=10.0))
    draw_standoff(drawing, view)
    for name, corner, (dx, dy, anchor) in zip('ABC', MARKED_FACE, (
            (-12, -4, 'end'), (8, 14, 'start'), (8, -5, 'start'))):
        point = view.project(corner)
        drawing.circle(point.x, point.y, 3.5, 'dot')
        drawing.text(point.x + dx, point.y + dy, name, 'name', anchor)
    draw_corner_table(drawing, 166, 118)
    return svg_element('mesh-standoff', 'mesh-view', (PANEL_WIDTH, 290),
                       'A brass standoff drawn as triangles, with the corners of one triangle',
                       drawing.elements, markers=())


def hole_panel() -> str:
    """Return the standoff's open end from above."""
    drawing = Drawing()
    view = centred(view_from(-90, 90, 39, Point(PANEL_WIDTH / 2, 138)), STANDOFF_MIDDLE)
    draw_standoff(drawing, view)
    drawing.text(PANEL_WIDTH / 2, 274, 'The same standoff from above', anchor='middle')
    return svg_element('mesh-hole', 'mesh-view', (PANEL_WIDTH, 290),
                       "The standoff's open end from above, with narrow triangles around the hole",
                       drawing.elements, markers=())


def mesh_figure() -> str:
    """Return the standoff from the side and from above."""
    caption = (f"One of the caster's four brass standoffs, with the {len(standoff_faces())} "
               'triangles of its file. One triangle is marked.')
    return figure_element('mesh', f'{standoff_panel()}\n{hole_panel()}', caption,
                          PanelWidths(basis=300, widest=PANEL_WIDTH))


def draw_scanner(drawing: Drawing, bottom: Point, scale: float) -> None:
    """Draw the scanner's side view with the middle of its bottom at a point."""
    for css_class, parts in (('part', (SCANNER_BASE, SCANNER_NECK, SCANNER_HEAD)),
                             ('window', (SCANNER_WINDOW,))):
        for diameter, low, high in parts:
            drawing.rect(bottom.x - scale * diameter / 2, bottom.y - scale * high,
                         scale * diameter, scale * (high - low), css_class,
                         5 if css_class == 'window' else 2)


def origin_panel(name: str, title: str, raised_by_mm: float, code: str) -> str:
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
    drawing.text(PANEL_WIDTH / 2, 226, code, 'code', 'middle')
    return svg_element(f'origin-{name}', 'mesh-view', (PANEL_WIDTH, 246), title, drawing.elements,
                       markers=())


def origin_figure() -> str:
    """Return the scanner without and with the visual's origin."""
    sunk = origin_panel('sunk', 'Without <origin>: the scanner sinks in', 0.0,
                        'no <origin> in the visual')
    raised = origin_panel('raised', 'With <origin>: it stands on the plate',
                          SCANNER_ORIGIN_HEIGHT,
                          f'<origin xyz="0 0 {SCANNER_ORIGIN_HEIGHT / 1000:g}"/>')
    caption = ('The laser scanner from the side. The square is the origin of your link, the dot '
               'is the origin of the mesh.')
    return figure_element('origin', f'{sunk}\n{raised}', caption,
                          PanelWidths(basis=300, widest=PANEL_WIDTH))


def winding_panel(name: str, title: str, order: str, is_front: bool) -> str:
    """Return a triangle with an arrow in the order of its corners."""
    drawing = Drawing()
    places = {'A': Point(54, 150), 'B': Point(196, 150), 'C': Point(125, 40)}
    corners = [places[letter] for letter in order]
    drawing.line('M' + ' L'.join(f'{corner.x} {corner.y}' for corner in corners) + ' Z',
                 'marked' if is_front else 'back')
    for letter, (dx, dy) in {'A': (-16, 8), 'B': (8, 8), 'C': (-5, -10)}.items():
        drawing.text(places[letter].x + dx, places[letter].y + dy, letter, 'name')
    sweep = 0 if is_front else 1
    start, end = ((101, 124), (111, 92)) if is_front else ((149, 124), (139, 92))
    drawing.line(f'M{start[0]} {start[1]} A26 26 0 1 {sweep} {end[0]} {end[1]}',
                 'arrow" marker-end="url(#winding-' + name + '-head)')
    drawing.text(125, 186, title, 'name', 'middle')
    return svg_element(f'winding-{name}', 'mesh-view', (250, 200),
                       f'{title}, corners in the order {" ".join(order)}', drawing.elements,
                       markers=(arrowhead_marker(f'winding-{name}-head'),))


def winding_figure() -> str:
    """Return one triangle seen from its front and from its back."""
    front = winding_panel('front', 'A, B, C: the front', 'ABC', True)
    back = winding_panel('back', 'C, B, A: the back', 'CBA', False)
    caption = ('The order of the corners tells which side of a triangle is its front. The arrow '
               'follows the order.')
    return figure_element('winding', f'{front}\n{back}', caption,
                          PanelWidths(basis=230, widest=250))


def write_include(name: str, figure: str) -> None:
    """Write a figure with its styles to an include."""
    comment = '<!-- Generated by scripts/figures/mesh_figures.py. -->'
    Path(f'includes/component-models-{name}.html').write_text(
        f'{comment}\n{style_element(RULES)}\n{figure}\n', encoding='utf-8')


def main() -> None:
    """Write the includes for the Component Models pages."""
    write_include('mesh', mesh_figure())
    write_include('origin', origin_figure())
    write_include('winding', winding_figure())


if __name__ == '__main__':
    main()

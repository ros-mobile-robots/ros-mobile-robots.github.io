"""Draw the three origins on the Component Models page in the caster base frame.

Run python3 scripts/figures/component_models_figures.py from the repository root.
When changing component_models_src_url in mkdocs.yml, compare the dimensions below
with generators/swivel_caster_25mm.py and the frame tests with the part's provenance.
"""

from pathlib import Path

from board_drawings import Drawing
from board_drawings import figure_element
from board_drawings import PanelWidths
from board_drawings import Point
from board_drawings import style_element
from board_drawings import svg_element
from board_drawings import Vector3
from board_drawings import View

# Millimetres, from the generator's parameter block, lines 131–153 and 212–217.
SWIVEL_AXIS_X = -1.0
STANDOFF_TOP_Z = 15.0
STANDOFF_LENGTH = 10.0
STANDOFF_ACROSS_FLATS = 5.0
PLATE_WIDTH = 31.87
PLATE_THICKNESS = 1.3
SCREW_HEAD_SPAN = 28.5
SCREW_HEAD_DIAMETER = 5.0
HALF_PITCH = (SCREW_HEAD_SPAN - SCREW_HEAD_DIAMETER) / 2
CASTER_HEIGHT = 45.0
WHEEL_RADIUS = 25.5 / 2
TREAD_SPAN = 43.0  # approximate span from the plate's front long edge to the back of the tread
AXLE_Z = STANDOFF_TOP_Z - CASTER_HEIGHT + WHEEL_RADIUS
# Assume the swivel axis is midway between the plate's long edges.
AXLE_X = -round(TREAD_SPAN - PLATE_WIDTH / 2 - WHEEL_RADIUS, 1)
WHEEL_X = SWIVEL_AXIS_X + AXLE_X

# The side view looks along +y. SVG coordinates increase downwards.
BASE = Point(176, 109)
PIXELS_PER_MM = 5
SIDE_VIEW = View(right=Vector3(1, 0, 0), up=Vector3(0, 0, 1), scale=PIXELS_PER_MM, origin=BASE)
WIDTH = 360
HEIGHT = 286
GUIDE_END_X = 350  # right end of both height guides and of their labels

FG = 'var(--md-default-fg-color)'
RULES = (
    ('.md-typeset figure.caster-figure', 'width:100%;margin:1em auto;max-width:none'),
    ('.caster-panels', 'display:flex;justify-content:center'),
    ('.md-typeset .caster-view', 'width:100%;height:auto;max-width:var(--caster-max);'
                                 '--fixed:#946000;--moving:#175fad'),
    ('[data-md-color-scheme=slate] .caster-view', '--fixed:#ffca72;--moving:#91caff'),
    ('.caster-view text', f'fill:{FG};font-size:14px'),
    ('.caster-view .name', 'font-weight:bold'),
    ('.caster-view .fixed', 'stroke:var(--fixed);fill:var(--fixed);fill-opacity:.16'),
    ('.caster-view .moving', 'stroke:var(--moving);fill:var(--moving);fill-opacity:.16'),
    ('.caster-view .rim', f'fill:none;stroke:{FG};stroke-width:1.6'),
    ('.caster-view .guide', f'fill:none;stroke:{FG};stroke-dasharray:4 3'),
    ('.caster-view .leader', f'fill:none;stroke:{FG};stroke-width:1.2'),
    ('.caster-view .origin', f'fill:{FG}'),
)


def dimension(value_mm: float) -> str:
    """Format a signed coordinate in millimetres, leaving zero unsigned."""
    return f'{value_mm:+g} mm'.replace('-', '−') if value_mm else '0 mm'


def draw_mount(drawing: Drawing, fork: Point) -> None:
    """Draw the visible standoffs with their label, the plate and a schematic bearing."""
    top = SIDE_VIEW.project(Vector3(SWIVEL_AXIS_X, 0, STANDOFF_TOP_Z))
    plate_y = top.y + STANDOFF_LENGTH * PIXELS_PER_MM
    post_width = STANDOFF_ACROSS_FLATS * PIXELS_PER_MM
    plate_width = PLATE_WIDTH * PIXELS_PER_MM
    bearing_y = plate_y + PLATE_THICKNESS * PIXELS_PER_MM
    bearing_width = 98
    drawing.elements.append('<g class="caster-posts">')
    for offset in (-HALF_PITCH, HALF_PITCH):
        centre = top.x + offset * PIXELS_PER_MM
        drawing.rect(centre - post_width / 2, top.y, post_width, plate_y - top.y, 'fixed')
    drawing.elements.append('</g>')
    drawing.rect(top.x - plate_width / 2, plate_y, plate_width, bearing_y - plate_y, 'fixed')
    drawing.rect(fork.x - bearing_width / 2, bearing_y, bearing_width,
                 fork.y - bearing_y, 'fixed', 7)
    drawing.line(f'M85 {top.y} H{GUIDE_END_X}', 'guide')
    drawing.text(GUIDE_END_X, top.y - 9, f'Standoff ends z = {dimension(STANDOFF_TOP_Z)}',
                 anchor='end')


def draw_wheel(drawing: Drawing, wheel: Point) -> None:
    """Draw the tread to scale and label its lowest point."""
    radius = WHEEL_RADIUS * PIXELS_PER_MM
    drawing.circle(wheel.x, wheel.y, radius, 'rim')
    bottom = wheel.y + radius
    drawing.line(f'M{wheel.x} {bottom} H{GUIDE_END_X}', 'guide')
    drawing.text(GUIDE_END_X, bottom + 19, f'Tread z = {dimension(AXLE_Z - WHEEL_RADIUS)}',
                 anchor='end')


def draw_fork(drawing: Drawing, fork: Point, wheel: Point) -> None:
    """Draw the schematic arm over the wheel."""
    arm_width = 120
    left = fork.x - arm_width / 2
    drawing.line(f'M{left} {fork.y} h{arm_width} v16 h-31 '
                 f'L{wheel.x + 15} {wheel.y + 16} a22 22 0 0 1 -37 -18 '
                 f'L{wheel.x} {fork.y + 16} H{left} Z', 'moving')
    drawing.circle(wheel.x, wheel.y, 13, 'moving')


def draw_origins(drawing: Drawing, fork: Point, wheel: Point) -> None:
    """Lead each label to its origin, with the two bearing labels on opposite sides."""
    drawing.line(f'M81 {fork.y} H{fork.x} M{BASE.x} {BASE.y} H260', 'leader')
    drawing.elements.append('<g class="caster-fork">')
    drawing.circle(fork.x, fork.y, 2, 'origin')
    drawing.text(75, fork.y - 5, 'Fork', 'name', 'end')
    drawing.text(75, fork.y + 13, f'x = {dimension(SWIVEL_AXIS_X)}', anchor='end')
    drawing.elements.append('</g>')
    drawing.elements.append('<g class="caster-base">')
    drawing.rect(BASE.x - 2, BASE.y - 2, 4, 4, 'origin')
    drawing.text(266, BASE.y - 5, 'Base', 'name')
    drawing.text(266, BASE.y + 13, f'x = {dimension(0)}')
    drawing.elements.append('</g>')
    drawing.elements.append('<g class="caster-wheel">')
    drawing.line(f'M{wheel.x} {wheel.y} H204', 'leader')
    drawing.circle(wheel.x, wheel.y, 3, 'origin')
    drawing.text(211, wheel.y - 5, 'Wheel centre', 'name')
    drawing.text(211, wheel.y + 14, f'x = {dimension(WHEEL_X)}')
    drawing.text(211, wheel.y + 32, f'z = {dimension(AXLE_Z)}')
    drawing.elements.append('</g>')


def draw_axes(drawing: Drawing) -> None:
    """Draw the directions of the base frame's x and z axes."""
    drawing.line('M26 23 V63 H68 M21 29 L26 23 L31 29 M62 58 L68 63 L62 68', 'leader')
    drawing.text(26, 16, '+z', anchor='middle')
    drawing.text(74, 67, '+x')


def caster_figure() -> str:
    """Return the side view of the straight caster and its caption."""
    drawing = Drawing()
    fork = SIDE_VIEW.project(Vector3(SWIVEL_AXIS_X, 0, 0))
    wheel = SIDE_VIEW.project(Vector3(WHEEL_X, 0, AXLE_Z))
    draw_axes(drawing)
    draw_mount(drawing, fork)
    draw_wheel(drawing, wheel)
    draw_fork(drawing, fork, wheel)
    draw_origins(drawing, fork, wheel)
    panel = svg_element('caster-frames', 'caster-view', (WIDTH, HEIGHT),
                        'Caster origins in the base frame', drawing.elements, markers=())
    caption = ('Side view with the wheel straight back. The fork and base origins share '
               f'z = {dimension(0)}. The fork and bearing outlines are schematic.')
    return figure_element('caster', panel, caption, PanelWidths(basis=WIDTH, widest=480))


def main() -> None:
    """Write the caster include for the Component Models page."""
    comment = '<!-- Generated by scripts/figures/component_models_figures.py. -->'
    content = f'{comment}\n{style_element(RULES)}\n{caster_figure()}\n'
    Path('includes/component-models-caster.html').write_text(content, encoding='utf-8')


if __name__ == '__main__':
    main()

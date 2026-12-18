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

# Millimetres, from the generator's parameter block, lines 131–153 and 210–213.
SWIVEL_AXIS_X = -1.0
STANDOFF_TOP_Z = 15.0
STANDOFF_LENGTH = 10.0
STANDOFF_ACROSS_FLATS = 5.0
PLATE_WIDTH = 31.87
PLATE_THICKNESS = 1.3
HALF_PITCH = (28.5 - 5.0) / 2
CASTER_HEIGHT = 45.0
WHEEL_RADIUS = 25.5 / 2
AXLE_X = -16.0  # provisional, in the fork frame
AXLE_Z = STANDOFF_TOP_Z - CASTER_HEIGHT + WHEEL_RADIUS
WHEEL_X = SWIVEL_AXIS_X + AXLE_X

# The side view looks along +y. SVG coordinates increase downwards.
BASE = Point(176, 109)
PIXELS_PER_MM = 5
WIDTH = 360
HEIGHT = 286

FG = 'var(--md-default-fg-color)'
RULES = (
    ('.md-typeset figure.caster-figure', 'width:100%;margin:1em auto;max-width:none'),
    ('.caster-panels', 'display:flex;justify-content:center'),
    ('.caster-view', 'width:100%;height:auto;max-width:var(--caster-max);'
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


def side_view(x_mm: float, z_mm: float) -> Point:
    """Project a position in the base frame onto the drawing."""
    return Point(BASE.x + PIXELS_PER_MM * x_mm, BASE.y - PIXELS_PER_MM * z_mm)


def dimension(value_mm: float) -> str:
    """Format a signed coordinate in millimetres, leaving zero unsigned."""
    return f'{value_mm:+g} mm'.replace('-', '−') if value_mm else '0 mm'


def draw_mount(drawing: Drawing, fork: Point) -> None:
    """Draw the two visible standoffs, the plate and a schematic bearing."""
    top = side_view(SWIVEL_AXIS_X, STANDOFF_TOP_Z)
    plate_y = top.y + STANDOFF_LENGTH * PIXELS_PER_MM
    post_width = STANDOFF_ACROSS_FLATS * PIXELS_PER_MM
    plate_width = PLATE_WIDTH * PIXELS_PER_MM
    for offset in (-HALF_PITCH, HALF_PITCH):
        centre = top.x + offset * PIXELS_PER_MM
        drawing.rect(centre - post_width / 2, top.y, post_width, plate_y - top.y, 'fixed')
    drawing.rect(top.x - plate_width / 2, plate_y, plate_width,
                 PLATE_THICKNESS * PIXELS_PER_MM, 'fixed')
    drawing.rect(fork.x - 49, plate_y + PLATE_THICKNESS * PIXELS_PER_MM,
                 98, fork.y - plate_y - PLATE_THICKNESS * PIXELS_PER_MM, 'fixed', 7)
    drawing.line(f'M85 {top.y} H350', 'guide')
    drawing.text(350, top.y - 9, f'Standoff ends   z = {dimension(STANDOFF_TOP_Z)}', anchor='end')


def draw_wheel_and_fork(drawing: Drawing, wheel: Point, fork: Point) -> None:
    """Draw the tread to scale and the arm as a simplified outline over the wheel."""
    radius = WHEEL_RADIUS * PIXELS_PER_MM
    drawing.circle(wheel.x, wheel.y, radius, 'rim')
    drawing.circle(wheel.x, wheel.y, radius * 0.75, 'guide')
    drawing.line(f'M{fork.x - 60} {fork.y} h120 v16 h-31 '
                 f'L{wheel.x + 15} {wheel.y + 16} a22 22 0 0 1 -37 -18 '
                 f'L{wheel.x} {fork.y + 16} h20 Z', 'moving')
    drawing.circle(wheel.x, wheel.y, 13, 'moving')
    bottom = wheel.y + radius
    drawing.line(f'M{wheel.x} {bottom} H350', 'guide')
    drawing.text(350, bottom + 19, f'Tread   z = {dimension(AXLE_Z - WHEEL_RADIUS)}', anchor='end')


def draw_origins(drawing: Drawing, fork: Point, wheel: Point) -> None:
    """Lead each label to its origin, with the two bearing labels on opposite sides."""
    drawing.line(f'M81 {fork.y} H{fork.x} M{BASE.x} {BASE.y} H260', 'leader')
    drawing.circle(fork.x, fork.y, 2, 'origin')
    drawing.rect(BASE.x - 2, BASE.y - 2, 4, 4, 'origin')
    drawing.text(75, fork.y - 5, 'Fork', 'name', 'end')
    drawing.text(75, fork.y + 13, f'x = {dimension(SWIVEL_AXIS_X)}', anchor='end')
    drawing.text(266, BASE.y - 5, 'Base', 'name')
    drawing.text(266, BASE.y + 13, f'x = {dimension(0)}')
    drawing.line(f'M{wheel.x} {wheel.y} H204', 'leader')
    drawing.circle(wheel.x, wheel.y, 3, 'origin')
    drawing.text(211, wheel.y - 5, 'Wheel centre', 'name')
    drawing.text(211, wheel.y + 14, f'x = {dimension(WHEEL_X)}')
    drawing.text(211, wheel.y + 32, f'z = {dimension(AXLE_Z)}')


def caster_figure() -> str:
    """Return the side view of the straight caster and its caption."""
    drawing = Drawing()
    fork = side_view(SWIVEL_AXIS_X, 0)
    wheel = side_view(WHEEL_X, AXLE_Z)
    drawing.line('M26 23 V63 H68 M21 29 L26 23 L31 29 M62 58 L68 63 L62 68', 'leader')
    drawing.text(26, 16, '+z', anchor='middle')
    drawing.text(74, 67, '+x')
    draw_mount(drawing, fork)
    draw_wheel_and_fork(drawing, wheel, fork)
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

"""Generate the figure on docs/development/interactive-figures.md.

It writes includes/interactive-figures-flow.html: the way of the interactive figure "Three views
of one drive" from its generator script to the live figure in the reader's browser, as inline SVG
that follows the site's light and dark colors. The figure has one layout, which reads from the
top down on a phone and on a wide screen.

The parts are files of this repository, named by their paths from its root, and the steps are the
steps of the page's numbered list. tests/test_interactive_figures_figures.py checks that each
file exists and does what the figure says of it, and that the page's list has the steps' labels.

Run from the repository root after changing the figure:

    python3 scripts/figures/interactive_figures_figures.py
"""

from typing import Iterator
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Tuple

from board_drawings import Drawing
from board_drawings import style_element
from board_drawings import svg_element

SCRIPT = 'scripts/figures/interactive_figures_figures.py'
INCLUDE = 'includes/interactive-figures-flow.html'

WIDTH = 360
# The stages are bands across the figure, one below the other. A band has its name in its top
# right corner, so that the arrow into the band passes the name on the left
EDGE = 4
BAND_GAP = 8
BAND_NAME_HEIGHT = 26
BAND_BOTTOM_PADDING = 10
# The parts are boxes inside the bands, with their text lines LINE_HEIGHT apart
PART_X = 16
PART_WIDTH = WIDTH - 2 * PART_X
PART_TEXT_X = PART_X + 10
FIRST_BASELINE = 17  # from a part's top to its first text line
LAST_LINE_PADDING = 9  # from a part's last text line to its bottom
LINE_HEIGHT = 15
# An arrow leads down into each part but the first. Its step's number sits on the middle of the
# last ARROW_LENGTH above the part, with the step's label to the right of it
ARROW_X = 44
ARROW_LENGTH = 30
STEP_LABEL_X = ARROW_X + 16

FG = 'var(--md-default-fg-color)'
FG_LIGHT = 'var(--md-default-fg-color--light)'
CODE_FONT = 'var(--md-code-font-family,"Roboto Mono"),monospace'
RULES = (
    ('.md-typeset figure.ifb-figure', 'margin:1em auto;width:100%;max-width:22rem'),
    ('.ifb', 'width:100%;height:auto;font-family:var(--md-text-font-family,Roboto),sans-serif'),
    ('.ifb text', f'fill:{FG};font-size:12px'),
    ('.ifb .stage', 'fill:var(--md-default-fg-color--lightest);'
                    'stroke:var(--md-default-fg-color--lighter);stroke-width:1'),
    ('.ifb .stage-name', f'font-size:11px;font-weight:700;fill:{FG_LIGHT}'),
    ('.ifb .part', f'fill:var(--md-default-bg-color);stroke:{FG_LIGHT};stroke-width:1'),
    ('.ifb .role', 'font-weight:700'),
    ('.ifb .path', f'font-family:{CODE_FONT};font-size:10.5px'),
    ('.ifb .note', f'font-size:11px;fill:{FG_LIGHT}'),
    ('.ifb .arrow', f'fill:none;stroke:{FG_LIGHT};stroke-width:1.3'),
    ('.ifb .arrow-head', f'fill:{FG_LIGHT}'),
    ('.ifb .step-disc', f'fill:{FG}'),
    ('.ifb .step-number', 'fill:var(--md-default-bg-color);font-size:11px;font-weight:700'),
    ('.ifb .step-label', 'font-size:11px'),
)


class Part(NamedTuple):
    """A part of the flow: what it is, its file, and what it holds or does.

    path is the file's path from the repository's root. The live figure is no file and has none.
    """

    role: str
    path: str
    note: str


class Step(NamedTuple):
    """A step of the flow: what happens, and the part that the step leads to.

    label is the bold label of the step's item in the page's numbered list too.
    """

    label: str
    leads_to: Part


class Stage(NamedTuple):
    """A stage of the flow: when its steps happen, and the steps in their order."""

    name: str
    steps: Tuple[Step, ...]


class Box(NamedTuple):
    """A rectangle of the figure: its top left corner, its width and its height."""

    x: float
    y: float
    width: float
    height: float

    @property
    def bottom(self) -> float:
        """Return the y coordinate of the box's lower edge."""
        return self.y + self.height


class PlacedPart(NamedTuple):
    """A part with its box, and the number and the label of the step that leads to it.

    step_number counts the steps from 1. The flow's first part, to which no step leads, has the
    number 0 and an empty label.
    """

    part: Part
    box: Box
    step_number: int
    step_label: str


class PlacedStage(NamedTuple):
    """A stage with its band and its parts, from the top down."""

    name: str
    band: Box
    parts: Tuple[PlacedPart, ...]


MARKER = 'data-ix="motion-lab"'
# The flow starts with the script that a contributor runs
GENERATOR_SCRIPT = Part(
    'Generator script', 'scripts/figures/motion_lab_figures.py',
    'values, texts and the model in Python',
)
FIGURE_INCLUDE = Part(
    'Include', 'includes/motion-lab.html',
    'data as JSON, static drawing, texts, controls',
)
PAGE = Part(
    'Page', 'docs/development/simulation-test.md', 'a snippet line names the include',
)
THEME_TEMPLATE = Part(
    'Theme template', 'docs/custom_theme/main.html',
    f'adds the module on pages with {MARKER}',
)
FIGURE_MODULE = Part(
    "Figure's module", 'docs/custom_theme/js/interactive/motion-lab.js',
    'imports diffdrive.js, the model in JavaScript',
)
LIVE_FIGURE = Part('Live figure', '', 'replaces the static drawing, shows the controls')
STAGES = (
    Stage('You run the script', (
        Step('The script writes the include', FIGURE_INCLUDE),
    )),
    Stage('MkDocs builds the site', (
        Step('The page inserts the include', PAGE),
        Step('MkDocs builds the page with the theme', THEME_TEMPLATE),
    )),
    Stage("In the reader's browser", (
        Step("The browser loads the figure's module", FIGURE_MODULE),
        Step('The module draws the live figure', LIVE_FIGURE),
    )),
)
TITLE = 'The way of the interactive figure from its generator script to the live figure'


def steps() -> List[Step]:
    """Return the flow's steps in their order, across the stages."""
    return [step for stage in STAGES for step in stage.steps]


def parts() -> List[Part]:
    """Return the flow's parts from the top down: the generator script, then each step's part."""
    return [GENERATOR_SCRIPT] + [step.leads_to for step in steps()]


def part_lines(part: Part) -> List[Tuple[str, str]]:
    """Return a part's text lines, each with its CSS class: the role, the path and the note."""
    lines = [(part.role, 'role'), (part.path, 'path'), (part.note, 'note')]
    return [(text, css_class) for text, css_class in lines if text]


def part_height(part: Part) -> float:
    """Return the height of a part's box, which follows from the number of its text lines."""
    return FIRST_BASELINE + (len(part_lines(part)) - 1) * LINE_HEIGHT + LAST_LINE_PADDING


def stage_parts(stage_number: int) -> Iterator[Tuple[Part, str]]:
    """Yield a stage's parts with the label of the step that leads to each.

    The first stage starts with the generator script, to which no step leads.
    """
    if stage_number == 0:
        yield GENERATOR_SCRIPT, ''
    for step in STAGES[stage_number].steps:
        yield step.leads_to, step.label


def placed_stages() -> List[PlacedStage]:
    """Return the stages with their bands and parts placed from the top down.

    An arrow's room lies above the part that the arrow leads to, inside that part's band.
    """
    stages = []
    top = float(EDGE)
    step_number = 0
    for stage_number, stage in enumerate(STAGES):
        y = top + BAND_NAME_HEIGHT
        placed = []
        for part, step_label in stage_parts(stage_number):
            if step_label:
                step_number += 1
                y += ARROW_LENGTH
            box = Box(PART_X, y, PART_WIDTH, part_height(part))
            placed.append(PlacedPart(part, box, step_number if step_label else 0, step_label))
            y = box.bottom
        band = Box(EDGE, top, WIDTH - 2 * EDGE, y + BAND_BOTTOM_PADDING - top)
        stages.append(PlacedStage(stage.name, band, tuple(placed)))
        top = band.bottom + BAND_GAP
    return stages


def draw_band(drawing: Drawing, stage: PlacedStage) -> None:
    """Add a stage's band with the stage's name in its top right corner."""
    drawing.rect(*stage.band, 'stage', 6)
    drawing.text(stage.band.x + stage.band.width - 10, stage.band.y + 17, stage.name,
                 'stage-name', 'end')


def draw_part(drawing: Drawing, placed: PlacedPart) -> None:
    """Add a part's box with its text lines."""
    drawing.rect(*placed.box, 'part', 5)
    for index, (text, css_class) in enumerate(part_lines(placed.part)):
        drawing.text(PART_TEXT_X, placed.box.y + FIRST_BASELINE + index * LINE_HEIGHT, text,
                     css_class)


def draw_step(drawing: Drawing, start_y: float, placed: PlacedPart) -> None:
    """Add the arrow from the part above down to a part, with the step's number and label."""
    end_y = placed.box.y
    drawing.elements.append(f'<path class="arrow" d="M{ARROW_X:g},{start_y:g} V{end_y:g}" '
                            'marker-end="url(#ifb-head)"/>')
    middle_y = end_y - ARROW_LENGTH / 2
    drawing.number_disc(ARROW_X, middle_y, placed.step_number, 'step-disc', 'step-number')
    drawing.text(STEP_LABEL_X, middle_y + 4, placed.step_label, 'step-label')


def flow_drawing() -> Tuple[Drawing, float]:
    """Return the drawing of the flow and its height: the bands, then the arrows and the parts."""
    stages = placed_stages()
    drawing = Drawing()
    for stage in stages:
        draw_band(drawing, stage)
    above: Optional[PlacedPart] = None
    for placed in (placed for stage in stages for placed in stage.parts):
        if above is not None:
            draw_step(drawing, above.box.bottom, placed)
        draw_part(drawing, placed)
        above = placed
    return drawing, stages[-1].band.bottom + EDGE


def flow_svg() -> str:
    """Return the figure's SVG element."""
    drawing, height = flow_drawing()
    return svg_element('ifb', 'ifb', (WIDTH, height), TITLE, drawing.elements)


def flow_caption() -> str:
    """Return the figure's caption as HTML."""
    return ('The way of the interactive figure on Simulation Test, from the script that a '
            'contributor runs to the live figure in the browser. Read the figure from the top '
            'down. The numbered arrows are the steps of the list below, and each band names '
            'when its steps happen.')


def flow_include_html() -> str:
    """Return the include's HTML: a comment that names this script, the style, then the figure."""
    return (f'<!-- Written by {SCRIPT} -->\n{style_element(RULES)}\n'
            f'<figure class="ifb-figure">\n{flow_svg()}\n'
            f'<figcaption>{flow_caption()}</figcaption>\n</figure>\n')


def main() -> None:
    """Write the include of the Interactive Figures page's figure."""
    with open(INCLUDE, 'w', encoding='utf-8') as include:
        include.write(flow_include_html())


if __name__ == '__main__':
    main()

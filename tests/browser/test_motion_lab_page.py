"""Browser tests of the interactive figure on the Simulation Test page, in the built site.

Build the site first, then run from the repository root:

    mkdocs build --strict
    python -m unittest discover -s tests/browser -v

The tests take the figure's values from scripts/figures/motion_lab_figures.py, which writes the
figure's include. They compute each expected number with the script's model in the test's own
process and compare the page's numbers with it. The page carries no expected results.
"""

import contextlib
import html
import math
import re
from typing import Any
from typing import cast
from typing import Dict
from typing import Iterator
from typing import List
from typing import Literal
from typing import NamedTuple
from typing import Tuple
import unittest

from local_site import chromium
from local_site import FAILED_RESOURCE
from local_site import open_page
from local_site import OpenedPage
from local_site import PageLog
from local_site import served_site
from local_site import SITE_HOSTS
from local_site import STOPPED_REQUEST_ERROR
# local_site puts scripts/figures on the import path
import motion_lab_figures as figures
from playwright.sync_api import Browser
from playwright.sync_api import ConsoleMessage
from playwright.sync_api import Error as PlaywrightError
from playwright.sync_api import Locator
from playwright.sync_api import Page
from playwright.sync_api import Request

REMO = figures.ROBOTS[figures.EXAMPLE_ROBOT]
# The configured wheel radius that ends the forward drive on the lower boundary of its check:
# 0.6 m / 1.2 = 0.5 m
BOUNDARY_RADIUS_PERCENT = 120
# The motion table's rows, in its order: a drive's three views
MOTION_TABLE_VIEWS = (
    figures.DrawingView.COMMAND, figures.DrawingView.ODOMETRY, figures.DrawingView.MODEL,
)
PAGE = '/development/simulation-test/'
FIGURE = 'figure[data-ix="motion-lab"]'
# The arc, the drive that the test doesn't have: its button, and the hint that shows in the check
# table's place
ARC = figures.CommandKind.ARC
ARC_BUTTON = f'{FIGURE} [data-command="{ARC.value}"]'
NO_CHECKS_HINT = f'{FIGURE} .ix-no-checks'
# The figure starts within this time, also on a slow CI runner
START_TIMEOUT_MS = 15000
MILLISECONDS_PER_SECOND = 1000
# The model's results are exact up to floating-point rounding
MODEL_PLACES = 9
# Half a unit in the last of the three standard decimal places, plus floating-point slack.
SHOWN_ROUNDING = 0.5e-3 + 1e-9
# The check table's two results, whole
PASSES = '✔ passes'
FAILS = '✖ fails'
# The drawing's sample at the drive's start, its middle and its end
FIRST_SAMPLE = 0
MIDDLE_SAMPLE = figures.DRAWING.intervals // 2
LAST_SAMPLE = figures.DRAWING.intervals
# Both drawings write coordinates to a tenth of a pixel, the live one sometimes unrounded
DRAWN_ROUNDING = 0.1 + 1e-9
# The shapes of a drawing's robots and the command's cross: each with the view of its group, its
# kind, and its coordinates (a polygon's points, a circle's center and radius, a line's ends, the
# numbers of the cross's path)
SHAPES = """svg => [...svg.querySelectorAll(
    '.ix-robot polygon, .ix-robot circle, .ix-robot line, .ix-cross')].map((shape) => {
  const views = ['ix-start', 'ix-model', 'ix-odometry', 'ix-command'];
  const view = views.find((name) => shape.closest('.ix-robot').classList.contains(name));
  const coordinates = {
    polygon: () => shape.getAttribute('points').split(/[ ,]/),
    circle: () => ['cx', 'cy', 'r'].map((name) => shape.getAttribute(name)),
    line: () => ['x1', 'y1', 'x2', 'y2'].map((name) => shape.getAttribute(name)),
    path: () => shape.getAttribute('d').match(/-?[0-9.]+/g),
  }[shape.tagName]();
  return { view, kind: shape.tagName, coordinates: coordinates.map(Number) };
})"""
# The centers (px) of the live drawing's two markers of base_footprint, each found by its role:
# the odometry's ring, and the true pose's dot, which is not the dot of the axle's midpoint
MARKER_CENTERS = """figure => {
  const center = (selector) => {
    const marker = document.querySelector(`${figure} .ix-live-plot ${selector}`);
    return { x: Number(marker.getAttribute('cx')), y: Number(marker.getAttribute('cy')) };
  };
  return {
    odometry: center('.ix-odometry .ix-ring'),
    model: center('.ix-model .ix-dot:not(.ix-axle)'),
  };
}"""
# The number of parts that a reader sees: displayed, and not hidden by CSS visibility either
VISIBLE_COUNT = """parts => parts.filter(
    (part) => part.checkVisibility({ visibilityProperty: true, opacityProperty: true })).length"""
# Both the wide headings and the narrow cards must fit inside clipping ancestors.
VISIBLE_BOX = """element => {
    if (!element.checkVisibility({visibilityProperty: true, opacityProperty: true})) return false;
    const box = element.getBoundingClientRect();
    const ownStyle = getComputedStyle(element);
    if (ownStyle.clip !== 'auto' || ownStyle.clipPath !== 'none') return false;
    for (let parent = element.parentElement; parent; parent = parent.parentElement) {
        const style = getComputedStyle(parent);
        if (style.clip !== 'auto' || style.clipPath !== 'none') return false;
        // A reader can scroll the page to a table unless the dialog locks that axis.
        const isRoot = parent === document.documentElement;
        const clips = overflow => isRoot
            ? overflow === 'hidden' || overflow === 'clip'
            : overflow !== 'visible';
        // The root's client area is the viewport even when the page has scrolled.
        // Other containers clip inside their borders and scrollbars.
        const outer = isRoot ? null : parent.getBoundingClientRect();
        const left = outer ? outer.left + parent.clientLeft : 0;
        const top = outer ? outer.top + parent.clientTop : 0;
        if (clips(style.overflowX) && (box.left < left - 1
                || box.right > left + parent.clientWidth + 1)) return false;
        if (clips(style.overflowY) && (box.top < top - 1
                || box.bottom > top + parent.clientHeight + 1)) return false;
    }
    return box.width > 0 && box.height > 0;
}"""
VISIBLE_HEADERS = """headers => headers.filter(""" + VISIBLE_BOX + """)
    .map(header => header.innerText.trim())"""
# A card's generated label is a block before the value. The gap above the value's first
# text rectangle must hold the label even if the pseudo-element's computed height is auto.
CARD_LABELS = """cells => {
    const visibleBox = """ + VISIBLE_BOX + """;
    return cells.map(cell => {
        if (!visibleBox(cell) || cell.scrollHeight > cell.clientHeight + 1) return null;
        const label = getComputedStyle(cell, '::before');
        const fontSize = parseFloat(label.fontSize);
        if (label.display !== 'block' || label.visibility !== 'visible' || label.opacity === '0'
                || label.clip !== 'auto' || label.clipPath !== 'none' || !(fontSize > 0)
                || parseFloat(label.height) < fontSize || parseFloat(label.width) <= 0) {
            return null;
        }
        const value = document.createRange();
        value.selectNodeContents(cell);
        const labelSpace = value.getBoundingClientRect().top - cell.getBoundingClientRect().top;
        if (labelSpace < fontSize) return null;
        return label.content.replace(/^"|"$/g, '');
    });
}"""
CUT_CELLS = """cells => cells.filter(cell => cell.scrollWidth > cell.clientWidth + 1)
    .map(cell => cell.innerText)"""
# The text of the element that describes the live drawing for screen readers
DESCRIPTION = """figure => document.getElementById(document.querySelector(
    `${figure} .ix-live-plot`).getAttribute('aria-describedby')).textContent"""
# Whether the figure is in the enlarged view's dialog
IN_DIALOG = 'figure => Boolean(figure.closest("dialog"))'
# The parts of the figure that a reader doesn't see whole in the window: not displayed, hidden, or
# beyond an edge of the window
OUTSIDE_WINDOW = """([figure, parts]) => parts.filter((part) => {
    const element = document.querySelector(`${figure} ${part}`);
    const box = element.getBoundingClientRect();
    return box.width === 0 || box.height === 0
        || !element.checkVisibility({ visibilityProperty: true, opacityProperty: true })
        || box.top < 0 || box.left < 0
        || box.bottom > innerHeight || box.right > innerWidth;
})"""
# How far (px) the page scrolls sideways
SIDEWAYS_SCROLL = 'document.documentElement.scrollWidth - document.documentElement.clientWidth'
# Whether the keyboard's place is inside the figure
FOCUS_IN_FIGURE = 'figure => document.querySelector(figure).contains(document.activeElement)'
# Whether the keyboard's place is this element
HAS_FOCUS = 'element => document.activeElement === element'
# The drives (data-drive) of the parts that a reader sees
VISIBLE_DRIVES = """parts => parts.filter(
    (part) => part.checkVisibility({ visibilityProperty: true, opacityProperty: true }))
    .map((part) => part.dataset.drive)"""
# The commands whose buttons are pressed
PRESSED_COMMANDS = """buttons => buttons.filter(
    (button) => button.getAttribute('aria-pressed') === 'true')
    .map((button) => button.dataset.command)"""
# Call a function of diffdrive.js, the module that motion-lab.js imports from its own folder
MODEL_CALL = """async ([name, parameters]) => {
  const figureScript = document.querySelector('script[src$="/motion-lab.js"]');
  const model = await import(new URL('diffdrive.js', figureScript.src));
  return model[name](...parameters);
}"""
# Two full passes through the dialog controls, in each direction.
DIALOG_TAB_PRESSES = 40
# Touch positions in px from the slider's left edge. The two drags end within a tap's reach.
LEFT_PX = 40
MIDDLE_PX = 120
RIGHT_PX = 200
NEARBY_PX = 5
# A touch that stays down this long is no tap: much longer than motion-lab.js's TAP_MAX_MS
LONG_HOLD_MS = 1500
# Long enough to see a paused drive move, if it did: many frames
PAUSE_OBSERVATION_MS = 300
# The drive plays this long before the test pauses it: a fifth of the drive
PLAY_BEFORE_PAUSE_MS = 600
# The page's clock starts at 0 and stands still at this time, which the test reaches much sooner
CLOCK_STANDS_AT_MS = 60000
# Allow the first animation callback to establish its timestamp, then observe movement.
RESUME_OBSERVATION_MS = 64
# Allow one frame before the first callback and one between the last callback and Pause.
FRAME_INTERVAL_LIMIT_MS = 20
# Longer than motion-lab.js's ANNOUNCE_DELAY_MS: a summary that waited would have been written
AFTER_ANNOUNCE_DELAY_MS = 1000
# A value for every slider that is neither the robot's own nor an example's
OTHER_SETTINGS = figures.Settings(
    radius_percent=98, separation_percent=83, offset_mm=45, contact_percent=55,
    tracking_percent=91,
)
PHONE = {'width': 390, 'height': 844, 'is_mobile': True, 'has_touch': True}
SMALL_PHONE = {**PHONE, 'width': 320, 'height': 700}
FULL_HD = {'width': 1920, 'height': 1080}
# motion-lab.js's WIDE_MIN_EM: the Enlarge button shows from this window width on, in em of the
# browser's default font size, which is 16 px unless a reader changes it
ENLARGE_MIN_EM = 60
DEFAULT_FONT_PX = 16
LARGER_FONT_PX = 20
WINDOW_HEIGHT_PX = 900
# The media that emulate_media takes: the screen and paper
Media = Literal['screen', 'print']
PRINT: Media = 'print'
BOTH_MEDIA: Tuple[Media, ...] = ('screen', PRINT)


class ExpectedMotionRow(NamedTuple):
    """A view and its predicted motion at the end of a drive."""

    view: str
    motion: figures.Motion


class ResultTable(NamedTuple):
    """A result table's selector, number of rows and headings."""

    selector: str
    row_count: int
    headings: Tuple[str, ...]

    @property
    def body(self) -> str:
        """Return the selector for this table's rows container."""
        return f'{self.selector} tbody'


MOTION_TABLE = ResultTable(f'{FIGURE} .ix-table:not(.ix-checks)', len(MOTION_TABLE_VIEWS),
                           ('View', 'forward', 'left', 'turned'))


def check_table(kind: figures.CommandKind) -> ResultTable:
    """Return the check table expected for the selected command."""
    return ResultTable(f'{FIGURE} .ix-checks', len(figures.check_rows(kind)),
                       ('Check', 'Allowed', 'This drive', 'Result'))


class ShownMotionRow(NamedTuple):
    """A row of the motion table, as its cells show it: the view and its three values."""

    view: str
    forward: str
    left: str
    turned: str


class ShownCheckRow(NamedTuple):
    """A row of the check table, as its cells show it."""

    name: str
    allowed: str
    value: str
    result: str


class ShownValue(NamedTuple):
    """A table cell's value such as '−0.020 m': its number and its unit."""

    number: float
    unit: str


class ShownPrompt(NamedTuple):
    """An example's question and answer for one drive, as a reader sees them: plain text."""

    question: str
    answer: str


class ShownDrive(NamedTuple):
    """An example's drive at its end in the page, and the same drive computed by the script."""

    page: Page
    example: figures.Example
    kind: figures.CommandKind
    drive: figures.Drive

    @property
    def name(self) -> str:
        """Return the example's key and the drive's kind, for an assertion's message."""
        return f'{self.example.key}, {self.kind.value}'


def table_cells(page: Page, selector: str) -> List[List[str]]:
    """Return the rows of a table body as lists of their cells' texts."""
    cells: List[List[str]] = page.eval_on_selector_all(
        selector, 'rows => rows.map(row => [...row.children].map(cell => cell.innerText.trim()))'
    )
    return cells


def shown_motion_rows(page: Page) -> List[ShownMotionRow]:
    """Return the motion table's rows."""
    return [ShownMotionRow(*cells) for cells in table_cells(page, f'{FIGURE} .ix-motion-rows tr')]


def shown_check_rows(page: Page) -> List[ShownCheckRow]:
    """Return the check table's rows."""
    return [ShownCheckRow(*cells) for cells in table_cells(page, f'{FIGURE} .ix-check-rows tr')]


def parse_shown_value(text: str) -> ShownValue:
    """Return the number and the unit of a cell such as '−0.020 m'."""
    number, unit = text.split()
    return ShownValue(float(number.replace('−', '-')), unit)


def html_text(markup: str) -> str:
    """Return the text that a reader sees of the script's HTML, with single spaces."""
    without_tags = re.sub(r'<[^>]+>', '', markup)
    return ' '.join(html.unescape(without_tags).split())


def document_top_px(page: Page, selector: str) -> float:
    """Return the top of an element in the page, in px from the page's top."""
    top: float = page.eval_on_selector(
        selector, 'element => element.getBoundingClientRect().top + window.scrollY'
    )
    return top


class ShapeKey(NamedTuple):
    """What groups a drawing's shapes: the view of their robot and their kind of SVG element."""

    view: str
    kind: str


class MarkerCenters(NamedTuple):
    """The centers (px) of the odometry's ring and of the true pose's dot in the live drawing."""

    odometry: figures.PixelPoint
    model: figures.PixelPoint


def shapes_by_kind(page: Page, drawing: str) -> Dict[ShapeKey, List[List[float]]]:
    """Return a drawing's shapes grouped by their view and kind, each as its coordinates."""
    groups: Dict[ShapeKey, List[List[float]]] = {}
    for shape in page.eval_on_selector(f'{FIGURE} {drawing}', SHAPES):
        groups.setdefault(ShapeKey(shape['view'], shape['kind']), []).append(shape['coordinates'])
    return groups


def marker_centers(page: Page) -> MarkerCenters:
    """Return where the live drawing shows the odometry's and the true pose's base_footprint."""
    centers = page.evaluate(MARKER_CENTERS, FIGURE)
    return MarkerCenters(
        odometry=figures.PixelPoint(centers['odometry']['x'], centers['odometry']['y']),
        model=figures.PixelPoint(centers['model']['x'], centers['model']['y']),
    )


def call_model(page: Page, function: str, *arguments: Any) -> Any:
    """Return what a function of diffdrive.js returns in the page for the arguments."""
    return page.evaluate(MODEL_CALL, [function, list(arguments)])


def shown_decimal(value: float) -> str:
    """Return a value as the figure writes it: three decimals, a true minus, no negative zero."""
    text = f'{value:.3f}'.replace('-', '−')
    return text.lstrip('−') if float(f'{value:.3f}') == 0 else text


def shown_place(motion: figures.Motion) -> str:
    """Return a motion from the start as the figure's sentences about the arc say it."""
    return (
        f'{shown_decimal(motion.forward)} m forward, {shown_decimal(motion.left)} m left'
        f' and a turn of {shown_decimal(motion.turned)} rad'
    )


def expected_description(drive: figures.Drive, kind: figures.CommandKind, sample: int) -> str:
    """Return what the drawing's description must say at a sample of a drive.

    Each view's displacement from the start, with its unit, at the sample's time.
    """
    start, shown = drive.samples[0], drive.samples[sample]
    command = figures.relative_motion(start.command, shown.command)
    odometry = figures.relative_motion(start.odometry, shown.odometry)
    model = figures.relative_motion(start.frame, shown.frame)
    duration = figures.COMMANDS[kind].duration
    time = f'At {duration * sample / LAST_SAMPLE:.2f} s of {duration:.2f} s, '
    if kind is figures.CommandKind.FORWARD:
        return (
            f'{time}the commanded distance is {shown_decimal(command.forward)} m. The odometry'
            f' reports {shown_decimal(odometry.forward)} m and the robot in the model has'
            f' travelled {shown_decimal(model.forward)} m.'
        )
    if kind is ARC:
        return (
            f'{time}the command gives {shown_place(command)}. The odometry reports'
            f' {shown_place(odometry)}. The model predicts {shown_place(model)}.'
        )
    distance = figures.motion_quantity_value(figures.Quantity.DISTANCE, model)
    return (
        f'{time}the commanded angle is {shown_decimal(command.turned)} rad. The odometry reports'
        f' {shown_decimal(odometry.turned)} rad and the robot in the model has turned'
        f' {shown_decimal(model.turned)} rad. Its base_footprint is {shown_decimal(distance)} m'
        ' from its starting point.'
    )


def live_drawing_scale(
    page: Page, drive: figures.Drive, inputs: figures.ModelInputs
) -> figures.DrawingScale:
    """Map the drive's ground coordinates to pixels at the live drawing's width."""
    width = page.eval_on_selector(f'{FIGURE} .ix-live-plot', 'svg => svg.viewBox.baseVal.width')
    return figures.drawing_scale(width, drive.samples, figures.outline_reach_metres(inputs))


def expected_marker_centers(
    page: Page, drive: figures.Drive, inputs: figures.ModelInputs, sample: int
) -> MarkerCenters:
    """Return where the live drawing must show the two markers at a sample of a drive.

    The script's scale for the live drawing's width maps the sample's poses to pixels.
    """
    scale = live_drawing_scale(page, drive, inputs)
    shown = drive.samples[sample]
    return MarkerCenters(
        odometry=scale.to_pixels(shown.odometry.position),
        model=scale.to_pixels(shown.frame.position),
    )


def live_region_text(page: Page) -> str:
    """Return what the figure's live region holds for screen readers, with single spaces."""
    text: str = page.eval_on_selector(
        f'{FIGURE} .ix-announce[aria-live="polite"]', 'region => region.textContent')
    return ' '.join(text.split())


def shown_prompt(example: figures.Example, kind: figures.CommandKind) -> ShownPrompt:
    """Return an example's question and answer for one command as plain text."""
    values = figures.example_text_values(example, kind)
    prompt = figures.example_prompt(example, kind)
    return ShownPrompt(
        html_text(prompt.question.format(**values)), html_text(prompt.answer.format(**values))
    )


def open_example(page: Page, key: str) -> figures.Example:
    """Advance from a fresh page to the example with the given key."""
    for index, example in enumerate(figures.EXAMPLES):
        if index:
            page.click(f'{FIGURE} .ix-next')
        if example.key == key:
            return example
    raise ValueError(f'No example with key {key}')


def open_settings(page: Page) -> None:
    """Open the settings disclosure by setting its open property."""
    page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => { details.open = true; }')


def set_slider(page: Page, slider: figures.Slider, value: int) -> None:
    """Set a configuration slider and dispatch its input event."""
    page.fill(f'#{slider.element_id}', str(value))
    page.dispatch_event(f'#{slider.element_id}', 'input')


def set_scrubber_step(page: Page, steps: int) -> None:
    """Select a sample on the time slider and dispatch its input event."""
    page.fill(f'{FIGURE} .ix-scrub', str(steps))
    page.dispatch_event(f'{FIGURE} .ix-scrub', 'input')


def set_all_sliders(page: Page, settings: figures.Settings) -> None:
    """Set every configuration slider to its value of the settings."""
    for setting, value in settings._asdict().items():
        set_slider(page, slider_for(setting), value)


def shown_settings(page: Page) -> figures.Settings:
    """Return the values that the configuration sliders hold."""
    return figures.Settings(**{
        setting: int(page.input_value(f'#{slider_for(setting).element_id}'))
        for setting in figures.Settings._fields
    })


def slider_for(setting: str) -> figures.Slider:
    """Return the figure's slider of a setting."""
    return next(slider for slider in figures.CONFIGURATION_SLIDERS + figures.WHAT_IF_SLIDERS
                if slider.setting == setting)


class SimulationTestPageCase(unittest.TestCase):
    """A test case that serves the built site and opens the Simulation Test page in Chromium."""

    base: str
    browser: Browser

    @classmethod
    def setUpClass(cls) -> None:
        """Serve the site and start the browser, with class cleanups that close both."""
        # The class's cleanup closes what started, also when Chromium fails to start
        resources = contextlib.ExitStack()
        cls.addClassCleanup(resources.close)
        cls.base = resources.enter_context(served_site())
        cls.browser = resources.enter_context(chromium())

    def open_simulation_test_page(self, **options: Any) -> OpenedPage:
        """Open the page in a new browser context, which the test's cleanup closes."""
        opened = open_page(self.browser, self.base, PAGE, **options)
        self.addCleanup(opened.context.close)
        return opened

    def open_live_figure(self, **options: Any) -> OpenedPage:
        """Open the page and wait until the figure has started."""
        opened = self.open_simulation_test_page(**options)
        opened.page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=START_TIMEOUT_MS)
        return opened


class MotionLabPageCase(SimulationTestPageCase):
    """Shared checks for the page tests grouped on Interactive Figures."""

    def shown_example_drives(self) -> Iterator[ShownDrive]:
        """Open the figure once and show each example's drives at their end, in turn.

        With reduced motion, the example's button shows its drive's end and its answer at once.
        """
        page = self.open_live_figure(reduced_motion='reduce').page
        for index, example in enumerate(figures.EXAMPLES):
            if index:
                page.click(f'{FIGURE} .ix-next')
            for kind in figures.example_drive_kinds(example):
                page.click(f'{FIGURE} [data-command="{kind.value}"]')
                page.click(f'{FIGURE} [data-example="{example.key}"]')
                yield ShownDrive(page, example, kind, figures.example_drive(example, kind))

    def assert_markers_at(self, page: Page, expected: MarkerCenters, message: str) -> None:
        """Assert that the live drawing shows the two markers of base_footprint at their places."""
        shown = marker_centers(page)
        for view in MarkerCenters._fields:
            marker, place = getattr(shown, view), getattr(expected, view)
            self.assertAlmostEqual(marker.x, place.x, delta=DRAWN_ROUNDING, msg=message)
            self.assertAlmostEqual(marker.y, place.y, delta=DRAWN_ROUNDING, msg=message)

    def assert_drawing_shows_sample(
        self, page: Page, drive: figures.Drive, kind: figures.CommandKind, sample: int
    ) -> None:
        """Assert the time under the drawing and the drawing's description at a sample."""
        duration = figures.COMMANDS[kind].duration
        elapsed = duration * sample / LAST_SAMPLE
        time = (f't = {duration:.2f} s, the end' if sample == LAST_SAMPLE
                else f't = {elapsed:.2f} s of {duration:.2f} s')
        scrub = f'{FIGURE} .ix-scrub'
        self.assertEqual(page.input_value(scrub), str(sample))
        self.assertEqual(page.get_attribute(scrub, 'aria-valuetext'),
                         f'{elapsed:.2f} of {duration:.2f} seconds')
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-time'), time)
        self.assertEqual(page.evaluate(DESCRIPTION, FIGURE),
                         expected_description(drive, kind, sample))

    def assert_table_contents(self, page: Page, kind: figures.CommandKind) -> None:
        """Check that the tables contain all the expected rows with no empty cells."""
        motion_rows, check_rows = shown_motion_rows(page), shown_check_rows(page)
        self.assertEqual(len(motion_rows), MOTION_TABLE.row_count)
        self.assertEqual(len(check_rows), check_table(kind).row_count)
        for row in motion_rows + check_rows:
            self.assertTrue(all(row), row)

    def assert_rows_visible(self, page: Page, table: ResultTable) -> None:
        """Check the visibility of each row and each cell, including the result text."""
        rows = f'{table.body} > tr'
        self.assertEqual(page.eval_on_selector_all(rows, VISIBLE_COUNT), table.row_count, rows)
        for number in range(1, table.row_count + 1):
            cells = f'{rows}:nth-child({number}) > :is(th, td)'
            self.assertEqual(page.eval_on_selector_all(cells, VISIBLE_COUNT),
                             len(table.headings), cells)
        if table != MOTION_TABLE:
            results = f'{rows} > td:last-child span'
            self.assertEqual(page.eval_on_selector_all(results, VISIBLE_COUNT), table.row_count)

    def assert_column_labels(self, page: Page, table: ResultTable) -> None:
        """Check card labels in the narrow check table and real headings everywhere else."""
        first_row = f'{table.body} > tr:first-child'
        cards = page.eval_on_selector(
            first_row, 'row => getComputedStyle(row).display === "grid"')
        if table != MOTION_TABLE and cards:
            cells = f'{table.body} td:is(:nth-child(2), :nth-child(3))'
            labels = page.eval_on_selector_all(cells, CARD_LABELS)
            self.assertEqual(labels, list(table.headings[1:3]) * table.row_count)
        else:
            headers = f'{table.selector} thead th'
            self.assertEqual(page.eval_on_selector_all(headers, CUT_CELLS), [])
            self.assertEqual(page.eval_on_selector_all(headers, VISIBLE_HEADERS),
                             list(table.headings))

    def assert_no_table_overflow(self, page: Page, table: ResultTable) -> None:
        """Check each visible cell against its own width and the table against the figure."""
        cells = f'{table.body} :is(th, td)'
        self.assertEqual(page.eval_on_selector_all(cells, CUT_CELLS), [])
        outside = page.eval_on_selector(table.body, """body => {
            const figure = body.closest('figure').getBoundingClientRect();
            const table = body.closest('table').getBoundingClientRect();
            return table.left < figure.left - 1 || table.right > figure.right + 1;
        }""")
        self.assertFalse(outside, table.body)

    def assert_tables_cut_no_cell(self, page: Page, kind: figures.CommandKind) -> None:
        """Check contents, visibility, labels and fit for all tables of one command."""
        self.assert_table_contents(page, kind)
        for table in (MOTION_TABLE, check_table(kind)):
            if table.row_count:
                self.assert_rows_visible(page, table)
                self.assert_column_labels(page, table)
                self.assert_no_table_overflow(page, table)
        self.assertEqual(page.evaluate(SIDEWAYS_SCROLL), 0)

    def assert_shown_value(
        self, text: str, value: float, quantity: figures.Quantity, message: str
    ) -> None:
        """Assert that a cell shows a value rounded to the table's decimals, with its unit."""
        shown = parse_shown_value(text)
        self.assertAlmostEqual(shown.number, value, delta=SHOWN_ROUNDING, msg=message)
        self.assertEqual(shown.unit, figures.UNITS[quantity], message)

    def assert_motion_table_shows(self, page: Page, drive: figures.Drive, message: str) -> None:
        """Assert that the motion table shows a drive's three views, each with its motion."""
        self.assert_rows_visible(page, MOTION_TABLE)
        names = {entry.view: entry.text for entry in figures.LEGEND}
        expected = (
            ExpectedMotionRow(names[figures.DrawingView.COMMAND], drive.command),
            ExpectedMotionRow(names[figures.DrawingView.ODOMETRY], drive.odometry),
            ExpectedMotionRow(names[figures.DrawingView.MODEL], drive.model),
        )
        rows = shown_motion_rows(page)
        for row, prediction in zip(rows, expected, strict=True):
            name, motion = prediction.view, prediction.motion
            self.assertEqual(row.view, name, message)
            self.assert_shown_value(row.forward, motion.forward, figures.Quantity.FORWARD,
                                    f'{message}, {name}, forward')
            self.assert_shown_value(row.left, motion.left, figures.Quantity.LEFT,
                                    f'{message}, {name}, left')
            self.assert_shown_value(row.turned, motion.turned, figures.Quantity.TURNED,
                                    f'{message}, {name}, turned')

    def assert_check_table_shows(
        self, page: Page, kind: figures.CommandKind, drive: figures.Drive, message: str
    ) -> None:
        """Assert that the check table shows each check of a drive whole, in the test's order.

        A row has the check's name, its allowed range, the drive's value with its unit, and the
        result that the script predicts for the value.
        """
        self.assert_rows_visible(page, check_table(kind))
        rows = shown_check_rows(page)
        expected = figures.check_rows(kind)
        self.assertEqual(page.is_visible(f'{FIGURE} .ix-checks'), bool(expected))
        self.assertEqual([row.name for row in rows], [row.name for row in expected], message)
        for shown, row in zip(rows, expected, strict=True):
            value = figures.row_value(row, drive)
            self.assertEqual(shown.allowed, row.allowed, f'{message}, {row.name}')
            self.assert_shown_value(shown.value, value, row.check.quantity,
                                    f'{message}, {row.name}')
            result = PASSES if figures.passes(row.check, value) else FAILS
            self.assertEqual(shown.result, result, f'{message}, {row.name}')


class TestLoadingAndFallback(MotionLabPageCase):
    """Loading and fallback in the interactive figure."""

    def test_figure_starts_without_page_errors(self) -> None:
        log = self.open_live_figure().log
        self.assertEqual(log.errors, [])

    def test_starting_the_figure_requests_only_the_sites_usual_hosts(self) -> None:
        log = self.open_live_figure().log
        self.assertLessEqual(set(log.other_hosts), SITE_HOSTS)

    def test_the_guide_shows_the_flow_without_the_live_module_or_stylesheet_tags(self) -> None:
        opened = open_page(self.browser, self.base, '/development/interactive-figures/')
        self.addCleanup(opened.context.close)
        page = opened.page
        self.assertTrue(page.is_visible('figure.ifb-figure'))
        self.assertEqual(page.locator('script[src$="/motion-lab.js"]').count(), 0)
        self.assertEqual(page.locator('link[href$="/interactive.css"]').count(), 0)

    def test_live_drawing_replaces_the_static_one_once_the_figure_started(self) -> None:
        page = self.open_live_figure().page
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-static'))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-live-plot'))

    def test_static_version_stays_without_javascript_also_on_paper(self) -> None:
        page = self.open_simulation_test_page(javascript=False).page
        for media in BOTH_MEDIA:
            with self.subTest(media=media):
                page.emulate_media(media=media)
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
                self.assertEqual(
                    page.eval_on_selector_all(f'{FIGURE} .ix-answer', VISIBLE_COUNT),
                    len(figures.EXAMPLES))
                self.assertEqual(
                    page.eval_on_selector_all(f'{FIGURE} [data-live]', VISIBLE_COUNT), 0)
                # The introduction asks for no control that the static version lacks
                self.assertNotIn('Press Play', page.inner_text(f'{FIGURE} .ix-steps'))

    def test_static_version_stays_when_a_script_fails_to_load(self) -> None:
        for missing in ('motion-lab.js', 'diffdrive.js'):
            with self.subTest(missing=missing):
                opened = self.open_simulation_test_page(blocked=(missing,))
                page = opened.page
                # The page has asked for the file, and its modules have settled
                page.wait_for_load_state('networkidle')
                self.assertTrue(any(path.endswith(missing) for path in opened.log.blocked))
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
                self.assertEqual(
                    page.eval_on_selector_all(f'{FIGURE} .ix-answer', VISIBLE_COUNT),
                    len(figures.EXAMPLES))

    def test_paper_shows_the_static_drawing_with_its_own_notes(self) -> None:
        # Printed after the reader moved on to an example whose drive draws the axle's midpoint
        drawing = figures.static_drawing()
        page = self.open_live_figure().page
        open_example(page, 'offset')
        page.emulate_media(media=PRINT)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-live-plot'))
        notes = page.inner_text(f'{FIGURE} .ix-plotnote')
        for note in (drawing.grid_note, drawing.time_note, drawing.example_note):
            self.assertIn(note, notes)
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-legend [data-view="axle"]'))
        self.assertEqual(
            page.eval_on_selector_all(f'{FIGURE} .ix-answer:not([data-live])', VISIBLE_COUNT),
            len(figures.EXAMPLES))


class TestNumbers(MotionLabPageCase):
    """Numbers in the interactive figure."""

    def test_shown_results_follow_a_changed_value(self) -> None:
        slider = slider_for('radius_percent')
        example = figures.EXAMPLES[0]
        kind = example.command
        changed = figures.simulate(
            REMO, figures.COMMANDS[kind], example.settings._replace(radius_percent=slider.lowest)
        )
        rows = figures.check_rows(kind)
        passing = len(rows) - len(figures.failing_checks(kind, changed))
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(f'{FIGURE} .ix-play')
        open_settings(page)
        set_slider(page, slider, slider.lowest)
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-summary'))
        summary = page.inner_text(f'{FIGURE} .ix-summary')
        self.assertIn(f'In the model, the robot drives {shown_decimal(changed.model.forward)} m.',
                      summary)
        self.assertIn(f'{passing} of {len(rows)} checks pass.', summary)

    def test_each_drive_shows_its_example_answer(self) -> None:
        for shown in self.shown_example_drives():
            answer = shown_prompt(shown.example, shown.kind).answer
            self.assertTrue(shown.page.is_visible(f'{FIGURE} .ix-shown-answer'), shown.name)
            self.assertTrue(answer, shown.name)
            self.assertEqual(html_text(shown.page.inner_text(f'{FIGURE} .ix-shown-answer')),
                             f'What happens: {answer}', shown.name)

    def test_motion_table_matches_the_three_predicted_views(self) -> None:
        for shown in self.shown_example_drives():
            self.assert_motion_table_shows(shown.page, shown.drive, shown.name)

    def test_check_table_shows_each_predicted_check(self) -> None:
        for shown in self.shown_example_drives():
            self.assert_check_table_shows(shown.page, shown.kind, shown.drive, shown.name)

    def test_a_value_on_a_tolerance_boundary_passes(self) -> None:
        turned = next(
            check for check in figures.CHECKS[figures.CommandKind.TURN].each_view
            if check.quantity is figures.Quantity.TURNED
        )
        boundary = turned.expected - turned.tolerance
        # The wheels reach the share of their speed that ends the turn exactly on the boundary
        tracking = round(boundary / figures.COMMANDS[figures.CommandKind.TURN].angle * 100)
        slider = slider_for('tracking_percent')
        # With reduced motion, Play shows the drive's end and its results at once
        page = self.open_live_figure(reduced_motion='reduce').page
        open_settings(page)
        page.click(f'{FIGURE} .ix-reset')
        page.click(f'{FIGURE} [data-command="turn"]')
        set_slider(page, slider, tracking)
        page.click(f'{FIGURE} .ix-play')
        row = next(row for row in shown_check_rows(page) if row.name == 'turned, true pose')
        self.assertEqual(row.value, f'{boundary:.3f} rad')
        self.assertEqual(row.result, PASSES)

    def test_a_value_that_rounding_puts_beyond_a_boundary_passes_as_in_the_script(self) -> None:
        # A radius 20 % too big ends the drive at 0.5 m, a rounding error below 0.6 − 0.1 m. The
        # script passes it with its rounding allowance, which the page takes from the include
        kind = figures.CommandKind.FORWARD
        radius = slider_for('radius_percent')
        settings = figures.DEFAULT_SETTINGS._replace(radius_percent=BOUNDARY_RADIUS_PERCENT)
        drive = figures.simulate(REMO, figures.COMMANDS[kind], settings)
        self.assertNotIn('forward, true pose', figures.failing_checks(kind, drive))
        page = self.open_live_figure(reduced_motion='reduce').page
        open_settings(page)
        set_slider(page, radius, BOUNDARY_RADIUS_PERCENT)
        page.click(f'{FIGURE} .ix-play')
        row = next(row for row in shown_check_rows(page) if row.name == 'forward, true pose')
        self.assertEqual(row, ShownCheckRow('forward, true pose', '0.6 ± 0.1 m',
                                            '0.500 m', PASSES))
        self.assertIn('the robot drives 0.500 m.', page.inner_text(f'{FIGURE} .ix-summary'))

    def test_offset_turn_distance_shows_why_fourteen_mm_passes_and_fifteen_fails(self) -> None:
        page = self.open_live_figure().page
        open_example(page, 'offset')
        open_settings(page)
        set_scrubber_step(page, LAST_SAMPLE)
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        name = 'distance from the start, true pose'
        # Chord = 2 * offset * sin(0.75). At 15 mm three decimals would suggest equality.
        cases = {
            14: ShownCheckRow(name, '0 ± 0.02 m', '0.019 m', PASSES),
            15: ShownCheckRow(name, '0 ± 0.02 m', '0.0204 m', FAILS),
        }
        for offset_mm, expected in cases.items():
            with self.subTest(offset_mm=offset_mm):
                slider = slider_for('offset_mm')
                set_slider(page, slider, offset_mm)
                page.dispatch_event(f'#{slider.element_id}', 'change')
                page.clock.run_for(AFTER_ANNOUNCE_DELAY_MS)
                self.assert_rows_visible(page, check_table(figures.CommandKind.TURN))
                row = next(row for row in shown_check_rows(page) if row.name == name)
                self.assertEqual(row, expected)
                distance = f'base_footprint ends {expected.value} from its start.'
                self.assertIn(distance, page.inner_text(f'{FIGURE} .ix-summary'))
                self.assertIn(distance, live_region_text(page))
                self.assertIn(f'base_footprint is {expected.value} from its starting point.',
                              page.evaluate(DESCRIPTION, FIGURE))
                self.assertEqual('Failing: distance from the start (true pose).'
                                 in live_region_text(page), expected.result == FAILS)

    def test_a_failed_agreement_shows_extra_digits_in_both_distances_and_the_gap(self) -> None:
        # At 96 % speed the odometry reports 0.576 m. A radius 5 % too small gives
        # 0.576 / 0.95 = 0.606315... m. Three decimals would put the gap at the limit.
        page = self.open_live_figure(**SMALL_PHONE).page
        open_settings(page)
        settings = figures.Settings(radius_percent=95, tracking_percent=96)
        set_all_sliders(page, settings)
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        set_scrubber_step(page, LAST_SAMPLE)
        page.clock.run_for(AFTER_ANNOUNCE_DELAY_MS)
        self.assert_tables_cut_no_cell(page, figures.CommandKind.FORWARD)
        positions = {row.view: row.forward for row in shown_motion_rows(page)}
        self.assertEqual(positions['odometry'], '0.5760 m')
        self.assertEqual(positions['true pose (model)'], '0.6063 m')
        name = 'odometry and true pose, forward'
        row = next(row for row in shown_check_rows(page) if row.name == name)
        self.assertEqual(row, ShownCheckRow(name, 'at most 0.03 m apart', '0.0303 m', FAILS))
        self.assertIn('0.0303 m apart', live_region_text(page))
        self.assertIn('the robot drives 0.6063 m.', live_region_text(page))


class TestDrawing(MotionLabPageCase):
    """Drawing in the interactive figure."""

    def test_live_robot_outlines_and_markers_match_the_static_ones_at_the_reference_width(
        self,
    ) -> None:
        # The static drawing shows the first example's changed drive at its end. With reduced
        # motion, "Show what happens" shows the same at once
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(f'{FIGURE} [data-example="{figures.EXAMPLES[0].key}"]')
        width = figures.DRAWING.static_width_px
        # The live drawing is as wide as the plot's inside, without its border
        page.eval_on_selector(
            f'{FIGURE} .ix-plot',
            '(plot, width) => {'
            ' plot.style.width = `${width + plot.offsetWidth - plot.clientWidth}px`; }',
            width,
        )
        page.wait_for_function(
            '([figure, width]) => document.querySelector(`${figure} .ix-live-plot`)'
            '.viewBox.baseVal.width === width',
            arg=[FIGURE, width],
        )
        static = shapes_by_kind(page, '.ix-static')
        live = shapes_by_kind(page, '.ix-live-plot')
        self.assertTrue(static, 'the static drawing has no robot')
        self.assertEqual(sorted(live), sorted(static))
        for key, static_shapes in static.items():
            for live_shape, static_shape in zip(live[key], static_shapes, strict=True):
                for live_value, static_value in zip(live_shape, static_shape, strict=True):
                    self.assertAlmostEqual(live_value, static_value, delta=DRAWN_ROUNDING,
                                           msg=str(key))

    def test_the_time_slider_shows_the_examples_drive_before_its_answer(self) -> None:
        # The first example's configured wheel radius is too big: the odometry and the true pose
        # start together, and halfway through the drive the odometry is ahead
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(example)
        inputs = figures.model_inputs(REMO, example.settings)
        page = self.open_live_figure().page
        at_start = expected_marker_centers(page, drive, inputs, FIRST_SAMPLE)
        self.assertAlmostEqual(at_start.odometry.x, at_start.model.x, delta=DRAWN_ROUNDING)
        self.assert_markers_at(page, at_start, 'at the start')
        set_scrubber_step(page, MIDDLE_SAMPLE)
        halfway = expected_marker_centers(page, drive, inputs, MIDDLE_SAMPLE)
        self.assertGreater(halfway.odometry.x, halfway.model.x + 1)
        self.assert_markers_at(page, halfway, 'halfway')
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-shown-answer'))

    def test_markers_follow_the_scale_for_a_wider_configured_outline(self) -> None:
        # The odometry's outline is drawn with the configured separation. The drawing's scale
        # leaves room for it, so the markers lie where the script's scale puts them
        separation = slider_for('separation_percent')
        settings = figures.DEFAULT_SETTINGS._replace(separation_percent=separation.highest)
        kind = figures.EXAMPLES[0].command
        drive = figures.simulate(REMO, figures.COMMANDS[kind], settings)
        inputs = figures.model_inputs(REMO, settings)
        page = self.open_live_figure().page
        open_settings(page)
        page.click(f'{FIGURE} .ix-settings .ix-reset')
        set_slider(page, separation, separation.highest)
        set_scrubber_step(page, LAST_SAMPLE)
        expected = expected_marker_centers(page, drive, inputs, LAST_SAMPLE)
        self.assert_markers_at(page, expected, 'at the end')


class TestExamples(MotionLabPageCase):
    """Examples in the interactive figure."""

    def test_every_example_opens_at_the_start_of_its_drive_with_its_results_waiting(
        self,
    ) -> None:
        page = self.open_live_figure().page
        for index, example in enumerate(figures.EXAMPLES):
            if index:
                page.click(f'{FIGURE} .ix-next')
            self.assertEqual(page.inner_text(f'{FIGURE} .ix-step-count'),
                             f'Example {index + 1} of {len(figures.EXAMPLES)}')
            self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), '0', example.key)
            for waiting in ('.ix-shown-answer', '.ix-summary', '.ix-motion-rows', '.ix-checks'):
                self.assertFalse(page.is_visible(f'{FIGURE} {waiting}'),
                                 f'{example.key}, {waiting}')

    def test_a_changed_value_keeps_the_time_and_the_results_waiting(self) -> None:
        slider = slider_for('radius_percent')
        page = self.open_live_figure().page
        open_settings(page)
        set_slider(page, slider, slider.highest)
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), '0')
        for waiting in ('.ix-summary', '.ix-motion-rows', '.ix-checks'):
            self.assertFalse(page.is_visible(f'{FIGURE} {waiting}'), waiting)

    def test_another_value_hides_the_answer_and_the_examples_button_brings_it_back(self) -> None:
        example = figures.EXAMPLES[0]
        slider = slider_for('radius_percent')
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(f'{FIGURE} [data-example="{example.key}"]')
        open_settings(page)
        set_slider(page, slider, slider.lowest)
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-shown-answer'))
        page.click(f'{FIGURE} [data-example="{example.key}"]')
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-shown-answer'))

    def test_each_drive_opens_with_its_own_visible_question_and_no_results(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        for index, example in enumerate(figures.EXAMPLES):
            if index:
                page.click(f'{FIGURE} .ix-next')
            for kind in figures.example_drive_kinds(example):
                with self.subTest(example=example.key, drive=kind.value):
                    page.click(f'{FIGURE} [data-command="{kind.value}"]')
                    questions = f'{FIGURE} .ix-question'
                    self.assertEqual(page.eval_on_selector_all(questions, VISIBLE_DRIVES),
                                     [kind.value])
                    selected = f'{FIGURE} .ix-current .ix-question[data-drive="{kind.value}"]'
                    self.assertTrue(page.is_visible(selected))
                    question = shown_prompt(example, kind).question
                    self.assertTrue(question)
                    self.assertEqual(html_text(page.inner_text(selected)), question)
                    self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), '0')
                    for waiting in ('.ix-shown-answer', '.ix-summary'):
                        self.assertFalse(page.is_visible(f'{FIGURE} {waiting}'), waiting)
                    self.assertFalse(page.is_visible(MOTION_TABLE.selector))
                    self.assertFalse(page.is_visible(check_table(kind).selector))
                    page.click(f'{FIGURE} .ix-play')

    def test_show_what_happens_plays_the_examples_drive_before_revealing_its_answer(
        self,
    ) -> None:
        page = self.open_live_figure().page
        example = figures.EXAMPLES[0]
        scrub = f'{FIGURE} .ix-scrub'
        page.click(f'{FIGURE} [data-example="{example.key}"]')
        # Right after the click, the drive plays from its start, and the answer and the results
        # of the drive's end wait
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-play'), 'Pause')
        self.assertLess(int(page.input_value(scrub)), LAST_SAMPLE)
        for waiting in ('.ix-shown-answer', '.ix-summary', '.ix-motion-rows', '.ix-checks'):
            self.assertFalse(page.is_visible(f'{FIGURE} {waiting}'), waiting)
        drive_ms = figures.COMMANDS[example.command].duration * MILLISECONDS_PER_SECOND
        page.wait_for_selector(f'{FIGURE} .ix-shown-answer', state='visible',
                               timeout=drive_ms + START_TIMEOUT_MS)
        self.assertEqual(page.input_value(scrub), str(LAST_SAMPLE))
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-play'), 'Play')
        for shown in ('.ix-summary', '.ix-motion-rows', '.ix-checks'):
            self.assertTrue(page.is_visible(f'{FIGURE} {shown}'), shown)

    def test_a_shown_answer_stays_when_the_drive_is_scrubbed_back(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(f'{FIGURE} [data-example="{figures.EXAMPLES[0].key}"]')
        set_scrubber_step(page, 0)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-shown-answer'))

    def test_another_drives_end_never_answers_the_examples_question(self) -> None:
        # Reach the end with other values, go back to the middle, set the example's values again:
        # the results show, but the question waits for its own drive's end. On each drive
        example = figures.EXAMPLES[0]
        slider = slider_for(next(iter(figures.changed_settings(example.settings))))
        own = getattr(example.settings, slider.setting)
        for kind in figures.example_drive_kinds(example):
            with self.subTest(drive=kind.value):
                page = self.open_live_figure().page
                page.click(f'{FIGURE} [data-command="{kind.value}"]')
                open_settings(page)
                set_slider(page, slider, getattr(figures.DEFAULT_SETTINGS, slider.setting))
                set_scrubber_step(page, LAST_SAMPLE)
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-summary'))
                set_scrubber_step(page, MIDDLE_SAMPLE)
                set_slider(page, slider, own)
                self.assertFalse(page.is_visible(f'{FIGURE} .ix-shown-answer'))
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-hint'))
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-summary'))

    def test_an_answered_example_opens_at_its_end_with_its_answer(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(f'{FIGURE} [data-example="{figures.EXAMPLES[0].key}"]')
        page.click(f'{FIGURE} .ix-next')
        page.click(f'{FIGURE} .ix-previous')
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-shown-answer'))


class TestPlayback(MotionLabPageCase):
    """Playback in the interactive figure."""

    def test_play_jumps_to_the_end_without_animation_with_reduced_motion(self) -> None:
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(example)
        page = self.open_live_figure(reduced_motion='reduce').page
        scrub = f'{FIGURE} .ix-scrub'
        set_scrubber_step(page, LAST_SAMPLE // 5)
        page.click(f'{FIGURE} .ix-play')
        self.assertEqual(page.input_value(scrub), str(LAST_SAMPLE))
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-play'), 'Play')
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)

    def test_play_at_the_drives_end_shows_its_start_with_reduced_motion(self) -> None:
        # An example that was played opens at its drive's end. Play then has to show something:
        # the start, and the next Play the end again. The drawing follows the time slider
        page = self.open_live_figure(reduced_motion='reduce').page
        scrub = f'{FIGURE} .ix-scrub'
        last = len(figures.EXAMPLES) - 1
        for _ in range(last):
            page.click(f'{FIGURE} .ix-play')
            page.click(f'{FIGURE} .ix-next')
        page.click(f'{FIGURE} .ix-play')
        page.click(f'{FIGURE} .ix-previous')
        example = figures.EXAMPLES[last - 1]
        drive = figures.example_drive(example)
        self.assertEqual(page.input_value(scrub), str(LAST_SAMPLE))
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)
        page.click(f'{FIGURE} .ix-play')
        self.assertEqual(page.input_value(scrub), '0')
        self.assert_drawing_shows_sample(page, drive, example.command, FIRST_SAMPLE)
        page.click(f'{FIGURE} .ix-play')
        self.assertEqual(page.input_value(scrub), str(LAST_SAMPLE))
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)

    def test_pressing_the_shown_command_keeps_the_time(self) -> None:
        example = figures.EXAMPLES[0]
        page = self.open_live_figure().page
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(f'{FIGURE} [data-command="{example.command.value}"]')
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'),
                         str(MIDDLE_SAMPLE))

    def test_a_changed_value_mid_drive_redraws_the_same_time(self) -> None:
        # Halfway through the first example's drive, the right radius puts the odometry back on
        # the true pose, at the same time and with the answer still waiting
        slider = slider_for('radius_percent')
        page = self.open_live_figure().page
        set_scrubber_step(page, MIDDLE_SAMPLE)
        open_settings(page)
        set_slider(page, slider, getattr(figures.DEFAULT_SETTINGS, slider.setting))
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'),
                         str(MIDDLE_SAMPLE))
        # With the robot's own values, both markers lie on each other, halfway along the drive
        kind = figures.EXAMPLES[0].command
        own_drive = figures.simulate(REMO, figures.COMMANDS[kind], figures.DEFAULT_SETTINGS)
        inputs = figures.model_inputs(REMO, figures.DEFAULT_SETTINGS)
        at_start = expected_marker_centers(page, own_drive, inputs, FIRST_SAMPLE)
        halfway = expected_marker_centers(page, own_drive, inputs, MIDDLE_SAMPLE)
        self.assertGreater(halfway.model.x, at_start.model.x + 1)
        self.assertAlmostEqual(halfway.odometry.x, halfway.model.x, delta=DRAWN_ROUNDING)
        self.assert_markers_at(page, halfway, 'halfway')
        self.assert_drawing_shows_sample(page, own_drive, kind, MIDDLE_SAMPLE)
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-shown-answer'))

    def test_pause_holds_the_time_and_play_goes_on_from_there(self) -> None:
        # The page's clock stands still unless the test moves it, so each step's time is known
        page = self.open_live_figure().page
        scrub = f'{FIGURE} .ix-scrub'
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        page.click(f'{FIGURE} .ix-play')
        page.clock.run_for(PLAY_BEFORE_PAUSE_MS)
        page.click(f'{FIGURE} .ix-play')
        paused = int(page.input_value(scrub))
        drive_ms = figures.COMMANDS[figures.EXAMPLES[0].command].duration * MILLISECONDS_PER_SECOND
        sample_ms = drive_ms / LAST_SAMPLE
        elapsed_min = PLAY_BEFORE_PAUSE_MS - 2 * FRAME_INTERVAL_LIMIT_MS
        self.assertGreaterEqual(paused, math.floor(elapsed_min / sample_ms))
        self.assertLessEqual(paused, math.floor(PLAY_BEFORE_PAUSE_MS / sample_ms))
        page.clock.run_for(PAUSE_OBSERVATION_MS)
        self.assertEqual(int(page.input_value(scrub)), paused)
        page.click(f'{FIGURE} .ix-play')
        page.clock.run_for(RESUME_OBSERVATION_MS)
        resumed = int(page.input_value(scrub))
        self.assertGreater(resumed, paused)
        max_advance = math.floor(RESUME_OBSERVATION_MS / sample_ms)
        self.assertLessEqual(resumed, paused + max_advance)

    def test_earlier_frame_times_never_reverse_or_stop_playback_even_after_resume(self) -> None:
        opened = self.open_live_figure()
        # In a single task, supply frame times on either side of the button handler's clock.
        # An earlier first frame must establish the baseline, also after pausing.
        observed = opened.page.eval_on_selector(FIGURE, """figure => {
            const play = figure.querySelector('.ix-play');
            const scrub = figure.querySelector('.ix-scrub');
            const request = window.requestAnimationFrame, cancel = window.cancelAnimationFrame;
            const now = performance.now;
            let pending;
            const firstFrameMs = 1000, resumeFrameMs = 2000;
            const handlerDelayMs = 12, elapsedMs = 100, backwardStepMs = 50;
            const driveDurationMs = 3000;
            const runFrameAndReadSample = timestamp => {
                const callback = pending;
                pending = undefined;
                callback(timestamp);
                return Number(scrub.value);
            };
            try {
                window.requestAnimationFrame = callback => { pending = callback; return 1; };
                window.cancelAnimationFrame = () => { pending = undefined; };
                performance.now = () => firstFrameMs + handlerDelayMs;
                play.click();
                const start = runFrameAndReadSample(firstFrameMs);
                const moving = runFrameAndReadSample(firstFrameMs + elapsedMs);
                const earlier = runFrameAndReadSample(firstFrameMs + elapsedMs - backwardStepMs);
                play.click();
                performance.now = () => resumeFrameMs + handlerDelayMs;
                play.click();
                const resumed = runFrameAndReadSample(resumeFrameMs);
                const later = runFrameAndReadSample(resumeFrameMs + elapsedMs);
                const end = runFrameAndReadSample(resumeFrameMs + driveDurationMs);
                return {start, moving, earlier, resumed, later, end, button: play.textContent};
            } finally {
                window.requestAnimationFrame = request;
                window.cancelAnimationFrame = cancel;
                performance.now = now;
            }
        }""")
        # Each 100 ms advances five 20 ms samples.
        steps_per_interval = 5
        self.assertEqual(observed, {
            'start': FIRST_SAMPLE, 'moving': steps_per_interval, 'earlier': steps_per_interval,
            'resumed': steps_per_interval, 'later': 2 * steps_per_interval,
            'end': LAST_SAMPLE, 'button': 'Play',
        })
        self.assertTrue(opened.page.is_visible(f'{FIGURE} .ix-shown-answer'))
        self.assertEqual(opened.log.errors, [])


class TestValues(MotionLabPageCase):
    """Values in the interactive figure."""

    def test_reset_next_to_the_examples_sets_every_slider_to_the_robots_own_value(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        set_all_sliders(page, OTHER_SETTINGS)
        self.assertEqual(shown_settings(page), OTHER_SETTINGS)
        page.click(f'{FIGURE} .ix-stepper .ix-reset')
        self.assertEqual(shown_settings(page), figures.DEFAULT_SETTINGS)

    def test_a_double_tap_sets_one_slider_back_to_the_robots_value(self) -> None:
        slider = slider_for('radius_percent')
        other = slider_for('separation_percent')
        page = self.open_live_figure(**PHONE).page
        open_settings(page)
        set_slider(page, other, other.lowest)
        # Start at the default so a reset on the first tap would leave the slider there.
        set_slider(page, slider, getattr(figures.DEFAULT_SETTINGS, slider.setting))
        page.locator(f'#{slider.element_id}').scroll_into_view_if_needed()
        box = page.locator(f'#{slider.element_id}').bounding_box()
        if box is None:
            raise AssertionError('the slider has no box')
        # Tap at a fifth of the slider: the first tap moves the value there, the second resets it
        x, y = box['x'] + box['width'] / 5, box['y'] + box['height'] / 2
        default = str(getattr(figures.DEFAULT_SETTINGS, slider.setting))
        # The page records the value as the second press starts, after the first tap has ended, so
        # that nothing runs between the taps
        page.eval_on_selector(f'#{slider.element_id}', """input => {
            let presses = 0;
            input.addEventListener('pointerdown', () => {
                presses += 1;
                if (presses === 2) input.dataset.afterFirstTap = input.value;
            }, {capture: true});
        }""")
        page.touchscreen.tap(x, y)
        page.touchscreen.tap(x, y)
        after_first_tap = page.eval_on_selector(f'#{slider.element_id}',
                                                'input => input.dataset.afterFirstTap')
        self.assertIsNotNone(after_first_tap)
        self.assertNotEqual(after_first_tap, default)
        self.assertEqual(page.input_value(f'#{slider.element_id}'), default)
        self.assertEqual(page.input_value(f'#{other.element_id}'), str(other.lowest))

    def test_a_long_hold_then_a_tap_resets_no_slider(self) -> None:
        slider = slider_for('radius_percent')
        page = self.open_live_figure(**PHONE).page
        open_settings(page)
        set_slider(page, slider, slider.lowest)
        # A touch held still for LONG_HOLD_MS, then a tap at the same place
        page.evaluate("""async ([selector, holdMs, offsetPx]) => {
            const input = document.querySelector(selector);
            const box = input.getBoundingClientRect();
            const x = box.left + offsetPx, y = box.top + box.height / 2;
            const send = (type) => input.dispatchEvent(new PointerEvent(type,
                {pointerType: 'touch', isPrimary: true, pointerId: 7, bubbles: true,
                 clientX: x, clientY: y}));
            send('pointerdown');
            await new Promise((resolve) => setTimeout(resolve, holdMs));
            send('pointerup');
            send('pointerdown');
            send('pointerup');
        }""", [f'#{slider.element_id}', LONG_HOLD_MS, LEFT_PX])
        self.assertEqual(page.input_value(f'#{slider.element_id}'), str(slider.lowest))

    def test_drags_presses_that_come_back_and_distant_taps_reset_no_slider(self) -> None:
        slider = slider_for('radius_percent')
        page = self.open_live_figure(**PHONE).page
        open_settings(page)
        set_slider(page, slider, slider.lowest)
        # Dispatch touch presses in quick succession. A press is the x positions (px from the
        # slider's left) of its touch: down at the first, a move to each further one, up at the
        # last
        touches = """([selector, presses]) => {
            const input = document.querySelector(selector);
            const box = input.getBoundingClientRect(), y = box.top + box.height / 2;
            const send = (type, x) => input.dispatchEvent(new PointerEvent(type,
                {pointerType: 'touch', isPrimary: true, bubbles: true, clientX: box.left + x,
                 clientY: y}));
            for (const positions of presses) {
                send('pointerdown', positions[0]);
                for (const x of positions.slice(1)) send('pointermove', x);
                send('pointerup', positions.at(-1));
            }
        }"""
        cases = {
            'two drags': [[LEFT_PX, MIDDLE_PX], [RIGHT_PX, MIDDLE_PX + NEARBY_PX]],
            'two presses that come back': [
                [LEFT_PX, MIDDLE_PX, LEFT_PX],
                [LEFT_PX + NEARBY_PX, MIDDLE_PX, LEFT_PX + NEARBY_PX],
            ],
            'two distant taps': [[LEFT_PX, LEFT_PX], [RIGHT_PX, RIGHT_PX]],
        }
        for name, presses in cases.items():
            with self.subTest(presses=name):
                page.evaluate(touches, [f'#{slider.element_id}', presses])
                self.assertEqual(page.input_value(f'#{slider.element_id}'), str(slider.lowest))

    def test_values_other_than_the_examples_show_whole_under_the_sliders(self) -> None:
        example = figures.EXAMPLES[0]
        radius = slider_for('radius_percent')
        offset = slider_for('offset_mm')
        changes = f'{FIGURE} .ix-changes'
        for size in (SMALL_PHONE, PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(**size).page
                open_settings(page)
                # With the example's own values, neither the list nor the note shows
                self.assertFalse(page.is_visible(changes))
                self.assertFalse(page.is_visible(f'{FIGURE} .ix-differs'))
                # Another robot sets the sliders back: the two values change after it
                page.select_option(f'{FIGURE} .ix-robot-select', 'diffbot')
                set_slider(page, radius, OTHER_SETTINGS.radius_percent)
                set_slider(page, offset, OTHER_SETTINGS.offset_mm)
                self.assertTrue(page.is_visible(changes))
                # Under the play bar, a note in the answer's place points to the list
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-differs'))
                self.assertFalse(page.is_visible(f'{FIGURE} .ix-hint'))
                text = page.inner_text(changes)
                for slider in (radius, offset):
                    other = getattr(OTHER_SETTINGS, slider.setting)
                    own = getattr(example.settings, slider.setting)
                    self.assertIn(
                        f'{other} {slider.unit} (the example: {own} {slider.unit})', text)
                self.assertIn('DiffBot (the example: Remo)', text)
                # The whole text shows: it wraps inside the figure, nothing is cut
                cut = page.eval_on_selector(changes, 'line => line.scrollWidth > line.clientWidth'
                                            ' || line.scrollHeight > line.clientHeight + 1')
                self.assertFalse(cut)
                self.assertEqual(page.inner_text(f'{FIGURE} .ix-current .ix-show'),
                                 'Play the example')

    def test_replay_restores_the_examples_robot_and_all_slider_values(self) -> None:
        example = figures.EXAMPLES[0]
        for size in (SMALL_PHONE, PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(**size).page
                open_settings(page)
                robot = f'{FIGURE} .ix-robot-select'
                page.select_option(robot, 'diffbot')
                set_all_sliders(page, OTHER_SETTINGS)
                self.assertEqual(page.input_value(robot), 'diffbot')
                self.assertEqual(shown_settings(page), OTHER_SETTINGS)
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-changes'))
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-differs'))
                page.click(f'{FIGURE} .ix-current .ix-show')
                self.assertEqual(page.input_value(robot), figures.EXAMPLE_ROBOT)
                self.assertEqual(shown_settings(page), example.settings)
                self.assertFalse(page.is_visible(f'{FIGURE} .ix-changes'))
                self.assertFalse(page.is_visible(f'{FIGURE} .ix-differs'))

    def test_another_robot_and_both_resets_set_every_slider_back_and_keep_the_time(self) -> None:
        for change in ('robot', '.ix-stepper .ix-reset', '.ix-settings .ix-reset'):
            with self.subTest(change=change):
                page = self.open_live_figure().page
                open_settings(page)
                set_all_sliders(page, OTHER_SETTINGS)
                set_scrubber_step(page, MIDDLE_SAMPLE)
                if change == 'robot':
                    page.select_option(f'{FIGURE} .ix-robot-select', 'diffbot')
                else:
                    page.click(f'{FIGURE} {change}')
                self.assertEqual(shown_settings(page), figures.DEFAULT_SETTINGS)
                self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), str(MIDDLE_SAMPLE))


class TestLayout(MotionLabPageCase):
    """Layout in the interactive figure."""

    def test_edits_preserve_the_vertical_positions_of_the_plot_and_separation_slider(self) -> None:
        radius = slider_for('radius_percent')
        separation = slider_for('separation_percent')
        offset = slider_for('offset_mm')
        example = figures.EXAMPLES[0]
        for size in ({'width': 1280, 'height': 900}, PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(reduced_motion='reduce', **size).page
                page.click(f'{FIGURE} [data-example="{example.key}"]')
                open_settings(page)
                plot = f'{FIGURE} .ix-plot'
                control = f'#{separation.element_id}'
                plot_top = document_top_px(page, plot)
                control_top = document_top_px(page, control)
                changes = {radius: [radius.lowest, radius.highest], offset: [offset.highest]}
                for slider, values in changes.items():
                    for value in values:
                        set_slider(page, slider, value)
                        self.assertEqual(page.input_value(f'#{slider.element_id}'), str(value))
                        self.assertEqual(document_top_px(page, plot), plot_top)
                        self.assertEqual(document_top_px(page, control), control_top)

    def test_table_cells_show_their_whole_text(self) -> None:
        # The offset turn includes a negative displacement in the left column.
        for size in ({'width': 1440, 'height': 900}, {'width': 1024, 'height': 800},
                     {'width': 768, 'height': 900}, {'width': 660, 'height': 900},
                     PHONE, SMALL_PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(reduced_motion='reduce', **size).page
                page.click(f'{FIGURE} .ix-play')
                self.assert_tables_cut_no_cell(page, figures.CommandKind.FORWARD)
                open_example(page, 'offset')
                page.click(f'{FIGURE} .ix-play')
                true_pose = next(row for row in shown_motion_rows(page)
                                 if row.view == 'true pose (model)')
                self.assertEqual(true_pose.left, '−0.020 m')
                self.assert_tables_cut_no_cell(page, figures.CommandKind.TURN)

    def test_header_check_rejects_headings_hidden_by_the_viewport_or_a_container(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(f'{FIGURE} .ix-play')
        # Lock the page with the headings in view, without the dialog's own scroll area.
        page.locator(f'{MOTION_TABLE.selector} thead').scroll_into_view_if_needed()
        page.eval_on_selector('html', 'root => root.style.overflow = "hidden"')
        headers = f'{MOTION_TABLE.selector} thead th'
        self.assertEqual(page.eval_on_selector_all(headers, VISIBLE_HEADERS),
                         list(MOTION_TABLE.headings))
        # Each change leaves the headings at full size and passes checkVisibility.
        for css in ('transform: translateY(100vh)', 'height: 1px; overflow: auto',
                    'clip-path: inset(50%)'):
            with self.subTest(css=css):
                page.eval_on_selector(f'{FIGURE} .ix-tables',
                                      '(tables, css) => tables.style.cssText = css', css)
                self.assertEqual(page.eval_on_selector_all(headers, VISIBLE_COUNT),
                                 len(MOTION_TABLE.headings))
                self.assertEqual(page.eval_on_selector_all(headers, VISIBLE_HEADERS), [])

    def test_play_button_keeps_its_height_when_it_says_pause(self) -> None:
        page = self.open_live_figure().page
        height = 'button => button.getBoundingClientRect().height'
        height_before_play_px = page.eval_on_selector(f'{FIGURE} .ix-play', height)
        page.click(f'{FIGURE} .ix-play')
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-play'), 'Pause')
        self.assertEqual(page.eval_on_selector(f'{FIGURE} .ix-play', height),
                         height_before_play_px)

    def test_stepper_question_and_command_sit_above_the_drawing(self) -> None:
        page = self.open_live_figure().page
        drawing = document_top_px(page, f'{FIGURE} .ix-plot')
        for part in ('.ix-stepper', '.ix-current .ix-question', '[data-command="turn"]',
                     f'[data-command="{ARC.value}"]'):
            self.assertTrue(page.is_visible(f'{FIGURE} {part}'), part)
            bottom = page.eval_on_selector(
                f'{FIGURE} {part}',
                'element => element.getBoundingClientRect().bottom + window.scrollY',
            )
            self.assertLessEqual(bottom, drawing, part)

    def test_drawing_stays_in_place_from_one_example_to_the_next(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce', **PHONE).page
        first = document_top_px(page, f'{FIGURE} .ix-plot')
        for index, example in enumerate(figures.EXAMPLES):
            if index:
                page.click(f'{FIGURE} .ix-next')
                self.assertEqual(document_top_px(page, f'{FIGURE} .ix-plot'), first, example.key)
            page.click(f'{FIGURE} [data-example="{example.key}"]')
            self.assertEqual(document_top_px(page, f'{FIGURE} .ix-plot'), first, example.key)
            # The other drives' questions share the place
            for other in figures.example_drive_kinds(example)[1:]:
                page.click(f'{FIGURE} [data-command="{other.value}"]')
                self.assertEqual(document_top_px(page, f'{FIGURE} .ix-plot'), first,
                                 f'{example.key}, {other.value}')
            page.click(f'{FIGURE} [data-command="{example.command.value}"]')

    def test_the_initial_page_has_no_sideways_scrolling_on_a_320_px_screen(self) -> None:
        page = self.open_live_figure(**SMALL_PHONE).page
        self.assertEqual(page.evaluate(SIDEWAYS_SCROLL), 0)

    def test_initial_figure_controls_fit_a_320_px_viewport(self) -> None:
        page = self.open_live_figure(**SMALL_PHONE).page
        outside = page.evaluate(f"""(() => {{
            const figure = document.querySelector('{FIGURE}').getBoundingClientRect();
            return [...document.querySelectorAll('{FIGURE} *')].filter((element) => {{
                const box = element.getBoundingClientRect();
                const outside = box.right > figure.right + 1 || box.left < figure.left - 1;
                return box.width > 0 && outside
                    && !element.closest('svg') && !element.closest('.ix-announce');
            }}).map((element) => element.className || element.tagName);
        }})()""")
        self.assertEqual(outside, [])

    def test_wheel_speed_slider_keeps_its_position_when_its_value_crosses_the_examples(
        self,
    ) -> None:
        # With many values changed, the list of changed values is long. The wheel-speed slider
        # stays where it is from before its first change, through the example's value and back
        tracking = slider_for('tracking_percent')
        # Every other slider away from the example's value, so the list is as long as it gets
        changes = {
            setting: value for setting, value in OTHER_SETTINGS._asdict().items()
            if setting != tracking.setting
        }
        for size in (SMALL_PHONE, PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(**size).page
                separation = open_example(page, 'separation')
                own = separation.settings.tracking_percent
                page.click(f'{FIGURE} [data-command="{figures.CommandKind.FORWARD.value}"]')
                open_settings(page)
                page.select_option(f'{FIGURE} .ix-robot-select', 'diffbot')
                for setting, value in changes.items():
                    set_slider(page, slider_for(setting), value)
                selector = f'#{tracking.element_id}'
                self.assertEqual(page.input_value(selector), str(own))
                initial_top = document_top_px(page, selector)
                for value in (own - tracking.step, own, own + tracking.step):
                    set_slider(page, tracking, value)
                    self.assertEqual(page.input_value(selector), str(value))
                    self.assertEqual(document_top_px(page, selector), initial_top)


class TestEnlargedView(MotionLabPageCase):
    """Enlarged view in the interactive figure."""

    def test_enlarged_figure_shows_question_drawing_results_and_values_in_one_window(
        self,
    ) -> None:
        page = self.open_live_figure(reduced_motion='reduce', **FULL_HD).page
        page.click(f'{FIGURE} [data-example="{figures.EXAMPLES[0].key}"]')
        page.click(f'{FIGURE} .ix-enlarge')
        parts = ('.ix-current .ix-question.ix-drive', '.ix-plot', '.ix-playbar',
                 '.ix-shown-answer', '.ix-summary',
                 f"#{slider_for('radius_percent').element_id}",
                 '.ix-check-rows tr:last-child')
        self.assertEqual(page.evaluate(OUTSIDE_WINDOW, [FIGURE, list(parts)]), [])

    def test_enlarged_figure_cuts_no_table_cell(self) -> None:
        # Enlarged on a 1440 px screen, the tables sit in the narrower right-hand column
        page = self.open_live_figure(reduced_motion='reduce', width=1440, height=900).page
        page.click(f'{FIGURE} [data-example="{figures.EXAMPLES[0].key}"]')
        page.click(f'{FIGURE} .ix-enlarge')
        self.assert_tables_cut_no_cell(page, figures.EXAMPLES[0].command)

    def test_escape_brings_the_enlarged_figure_back_to_its_place(self) -> None:
        page = self.open_live_figure(**FULL_HD).page
        before = document_top_px(page, FIGURE)
        page.click(f'{FIGURE} .ix-enlarge')
        self.assertTrue(page.eval_on_selector(FIGURE, IN_DIALOG))
        page.keyboard.press('Escape')
        self.assertFalse(page.eval_on_selector(FIGURE, IN_DIALOG))
        self.assertEqual(document_top_px(page, FIGURE), before)
        self.assertTrue(page.eval_on_selector(
            f'{FIGURE} .ix-enlarge', 'button => document.activeElement === button'))

    def test_tabbing_in_the_dialog_never_focuses_a_background_page_control(self) -> None:
        page = self.open_live_figure(**FULL_HD).page
        page.click(f'{FIGURE} .ix-enlarge')
        for key in ('Tab', 'Shift+Tab'):
            for press in range(DIALOG_TAB_PRESSES):
                page.keyboard.press(key)
                inside = page.evaluate(
                    'figure => !document.activeElement || document.activeElement === document.body'
                    ' || document.querySelector(figure).contains(document.activeElement)', FIGURE)
                self.assertTrue(inside, f'{key} {press + 1}')

    def test_a_narrower_window_brings_the_figure_back_with_its_values_closed(self) -> None:
        slider = slider_for('radius_percent')
        page = self.open_live_figure(**FULL_HD).page
        page.click(f'{FIGURE} .ix-enlarge')
        page.focus(f'#{slider.element_id}')
        page.set_viewport_size({'width': 800, 'height': 900})
        page.wait_for_function('figure => !document.querySelector(figure).closest("dialog")',
                               arg=FIGURE)
        self.assertFalse(
            page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => details.open'))
        self.assertTrue(page.eval_on_selector(
            f'{FIGURE} .ix-settings > summary',
            'summary => document.activeElement === summary && summary.checkVisibility()'))

    def test_beforeprint_returns_the_figure_to_the_page(self) -> None:
        page = self.open_live_figure(**FULL_HD).page
        page.click(f'{FIGURE} .ix-enlarge')
        page.evaluate('() => dispatchEvent(new Event("beforeprint"))')
        self.assertFalse(page.eval_on_selector(FIGURE, IN_DIALOG))

    def test_enlarge_is_hidden_on_a_phone(self) -> None:
        page = self.open_live_figure(**PHONE).page
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-enlarge'))

    def test_enlarge_shows_from_its_width_on(self) -> None:
        threshold_px = ENLARGE_MIN_EM * DEFAULT_FONT_PX
        for width_px, shown in ((threshold_px - 1, False), (threshold_px, True)):
            with self.subTest(width_px=width_px):
                page = self.open_live_figure(width=width_px, height=WINDOW_HEIGHT_PX).page
                self.assertEqual(page.is_visible(f'{FIGURE} .ix-enlarge'), shown)

    def test_enlarge_follows_a_larger_default_font(self) -> None:
        # With a 20 px default font, the width is 1200 px. A width rule in CSS and one in
        # JavaScript could disagree here and show a button that can't open the dialog
        threshold_px = ENLARGE_MIN_EM * LARGER_FONT_PX
        for width_px, shown in ((threshold_px - 1, False), (threshold_px, True)):
            with self.subTest(width_px=width_px):
                page = self.open_live_figure(width=width_px, height=WINDOW_HEIGHT_PX).page
                # A reader's font setting applies from the page's load on, so the page loads again
                page.context.new_cdp_session(page).send(
                    'Page.setFontSizes', {'fontSizes': {'standard': LARGER_FONT_PX}})
                page.reload()
                page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=START_TIMEOUT_MS)
                self.assertFalse(page.evaluate(
                    f'() => matchMedia("(min-width: {width_px / DEFAULT_FONT_PX}em)").matches'))
                self.assertEqual(page.is_visible(f'{FIGURE} .ix-enlarge'), shown)
                if shown:
                    page.click(f'{FIGURE} .ix-enlarge')
                    self.assertTrue(page.eval_on_selector(FIGURE, IN_DIALOG))

    def test_narrowing_below_the_width_brings_the_enlarged_figure_back(self) -> None:
        threshold_px = ENLARGE_MIN_EM * DEFAULT_FONT_PX
        page = self.open_live_figure(width=threshold_px, height=WINDOW_HEIGHT_PX).page
        page.click(f'{FIGURE} .ix-enlarge')
        self.assertTrue(page.eval_on_selector(FIGURE, IN_DIALOG))
        page.set_viewport_size({'width': threshold_px - 1, 'height': WINDOW_HEIGHT_PX})
        page.wait_for_function(f'() => !document.querySelector({FIGURE!r}).closest("dialog")')
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-enlarge'))
        self.assertTrue(page.evaluate(FOCUS_IN_FIGURE, FIGURE))
        self.assertTrue(page.evaluate(
            '() => document.activeElement.checkVisibility()'))


class TestKeyboardAndAccessibleText(MotionLabPageCase):
    """Keyboard and accessible text in the interactive figure."""

    def test_keyboard_seeking_reveals_results_only_at_the_last_sample_and_keeps_them(
        self,
    ) -> None:
        page = self.open_live_figure().page
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(example)
        inputs = figures.model_inputs(REMO, example.settings)
        scrub = f'{FIGURE} .ix-scrub'
        page.focus(scrub)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-hint'))
        page.keyboard.press('ArrowRight')
        self.assert_drawing_shows_sample(page, drive, example.command, FIRST_SAMPLE + 1)
        first_step = expected_marker_centers(page, drive, inputs, FIRST_SAMPLE + 1)
        self.assert_markers_at(page, first_step, 'first step')
        set_scrubber_step(page, LAST_SAMPLE - 2)
        page.press(scrub, 'ArrowRight')
        penultimate = LAST_SAMPLE - 1
        self.assert_drawing_shows_sample(page, drive, example.command, penultimate)
        self.assert_markers_at(page, expected_marker_centers(page, drive, inputs, penultimate),
                               'penultimate step')
        results = ('.ix-shown-answer', '.ix-summary', '.ix-motion-rows', '.ix-checks')
        for part in results:
            self.assertFalse(page.is_visible(f'{FIGURE} {part}'), part)
        page.press(scrub, 'End')
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)
        self.assert_markers_at(page, expected_marker_centers(page, drive, inputs, LAST_SAMPLE),
                               'end')
        for part in results:
            self.assertTrue(page.is_visible(f'{FIGURE} {part}'), part)
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-hint'))
        page.press(scrub, 'Home')
        self.assert_drawing_shows_sample(page, drive, example.command, FIRST_SAMPLE)
        for part in results:
            self.assertTrue(page.is_visible(f'{FIGURE} {part}'), part)

    def test_the_drawings_description_tells_what_it_shows_at_the_sliders_time(self) -> None:
        # For a screen reader, the drawing describes the time that it shows: each view's
        # displacement so far, on the straight drive, on the turn and on the arc
        example = figures.EXAMPLES[0]
        page = self.open_live_figure().page
        for kind in figures.example_drive_kinds(example):
            drive = figures.example_drive(example, kind)
            page.click(f'{FIGURE} [data-command="{kind.value}"]')
            for sample in (FIRST_SAMPLE, MIDDLE_SAMPLE, LAST_SAMPLE):
                with self.subTest(drive=kind.value, sample=sample):
                    set_scrubber_step(page, sample)
                    self.assert_drawing_shows_sample(page, drive, kind, sample)

    def test_the_radius_drives_description_halfway_has_the_values_worked_out_by_hand(
        self,
    ) -> None:
        # Halfway, the command and the odometry are at 0.2 m/s x 1.5 s = 0.300 m. The radius is
        # 10 % too big, so the robot is at 0.300 m / 1.1 = 0.273 m
        page = self.open_live_figure().page
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assertEqual(
            page.evaluate(DESCRIPTION, FIGURE),
            'At 1.50 s of 3.00 s, the commanded distance is 0.300 m. The odometry reports 0.300 m'
            ' and the robot in the model has travelled 0.273 m.',
        )

    def test_the_drawings_description_at_the_start_keeps_the_ends_numbers_back(self) -> None:
        example = figures.EXAMPLES[0]
        end = figures.example_drive(example)
        at_start = self.open_live_figure().page.evaluate(DESCRIPTION, FIGURE)
        for value in (end.odometry.forward, end.model.forward):
            self.assertNotIn(shown_decimal(value), at_start)

    def test_the_live_region_contains_the_new_question_then_the_first_answer(self) -> None:
        page = self.open_live_figure().page
        page.click(f'{FIGURE} .ix-next')
        example = figures.EXAMPLES[1]
        prompt = shown_prompt(example, example.command)
        self.assertEqual(live_region_text(page),
                         f'Example 2 of {len(figures.EXAMPLES)}. {prompt.question}')
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertEqual(live_region_text(page), f'What happens: {prompt.answer}')

    def test_the_live_region_gets_the_changed_drives_summary_after_the_delay(self) -> None:
        page = self.open_live_figure().page
        set_scrubber_step(page, LAST_SAMPLE)
        open_settings(page)
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        before = live_region_text(page)
        self.assertTrue(before)
        radius = slider_for('radius_percent')
        set_slider(page, radius, figures.DEFAULT_SETTINGS.radius_percent)
        page.dispatch_event(f'#{radius.element_id}', 'change')
        self.assertEqual(live_region_text(page), before)
        page.clock.run_for(AFTER_ANNOUNCE_DELAY_MS)
        self.assertEqual(live_region_text(page),
                         'Remo, drive 0.6 m. The odometry reports 0.600 m. In the model,'
                         ' the robot drives 0.600 m. 7 of 7 checks pass.')

    def test_replay_with_reduced_motion_cancels_the_pending_live_summary(self) -> None:
        example = figures.EXAMPLES[0]
        slider = slider_for('radius_percent')
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(f'{FIGURE} .ix-play')
        answer = f'What happens: {shown_prompt(example, example.command).answer}'
        self.assertEqual(live_region_text(page), answer)
        open_settings(page)
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        set_slider(page, slider, slider.lowest)
        page.dispatch_event(f'#{slider.element_id}', 'change')
        page.click(f'{FIGURE} .ix-current .ix-show')
        page.clock.run_for(AFTER_ANNOUNCE_DELAY_MS)
        self.assertEqual(live_region_text(page), answer)
        self.assertTrue(page.eval_on_selector(f'{FIGURE} .ix-shown-answer', HAS_FOCUS))

    def test_show_what_happens_moves_the_keyboard_to_pause_or_to_the_answer(self) -> None:
        example = figures.EXAMPLES[0]
        for motion, focused in {None: '.ix-play', 'reduce': '.ix-shown-answer'}.items():
            with self.subTest(reduced_motion=motion):
                page = self.open_live_figure(reduced_motion=motion).page
                page.focus(f'{FIGURE} [data-example="{example.key}"]')
                page.keyboard.press('Enter')
                self.assertTrue(page.eval_on_selector(
                    f'{FIGURE} {focused}', 'element => document.activeElement === element'))

    def test_the_keyboard_stays_on_the_stepper_at_the_last_example(self) -> None:
        page = self.open_live_figure().page
        page.focus(f'{FIGURE} .ix-next')
        for _ in range(len(figures.EXAMPLES) - 1):
            page.keyboard.press('Enter')
        self.assertTrue(page.is_disabled(f'{FIGURE} .ix-next'))
        self.assertTrue(page.eval_on_selector(
            f'{FIGURE} .ix-previous', 'button => document.activeElement === button'))

    def test_the_keyboard_opens_the_values_and_moves_a_slider(self) -> None:
        slider = slider_for('radius_percent')
        page = self.open_live_figure().page
        page.focus(f'{FIGURE} .ix-settings > summary')
        page.keyboard.press('Enter')
        self.assertTrue(page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => details.open'))
        before = int(page.input_value(f'#{slider.element_id}'))
        output = f'{FIGURE} output[for="{slider.element_id}"]'
        shown = page.inner_text(output)
        page.focus(f'#{slider.element_id}')
        page.keyboard.press('ArrowRight')
        self.assertEqual(int(page.input_value(f'#{slider.element_id}')), before + slider.step)
        self.assertNotEqual(page.inner_text(output), shown)
        self.assertTrue(page.evaluate(FOCUS_IN_FIGURE, FIGURE))


class TestArcAndCommandChanges(MotionLabPageCase):
    """Arc and command changes in the interactive figure."""

    def test_the_arc_button_asks_the_examples_arc_question_from_the_drives_start(self) -> None:
        example = figures.EXAMPLES[0]
        page = self.open_live_figure(reduced_motion='reduce').page
        # The example's own drive is at its end, and the arc starts at its start
        page.click(f'{FIGURE} .ix-play')
        page.click(ARC_BUTTON)
        self.assertEqual(page.eval_on_selector_all(f'{FIGURE} [data-command]', PRESSED_COMMANDS),
                         [ARC.value])
        questions = f'{FIGURE} .ix-current .ix-question'
        self.assertEqual(page.eval_on_selector_all(questions, VISIBLE_DRIVES), [ARC.value])
        self.assertEqual(html_text(page.inner_text(f'{questions}[data-drive="{ARC.value}"]')),
                         shown_prompt(example, ARC).question)
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), '0')
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-summary'))

    def test_the_arc_shows_the_hint_in_the_check_tables_place_from_the_drives_start_on(
        self,
    ) -> None:
        page = self.open_live_figure().page
        self.assertFalse(page.is_visible(NO_CHECKS_HINT))
        page.click(ARC_BUTTON)
        # At the drive's start, while the tables still wait for its end
        self.assertTrue(page.is_visible(NO_CHECKS_HINT))
        self.assertEqual(html_text(page.inner_text(NO_CHECKS_HINT)),
                         html_text(figures.NO_CHECKS_HINT))
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertTrue(page.is_visible(NO_CHECKS_HINT))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-checks'))
        # The motion table shows the prediction, and the hint follows the table
        motion_table = f'{FIGURE} .ix-table:not(.ix-checks)'
        self.assertTrue(page.is_visible(motion_table))
        self.assertEqual(len(shown_motion_rows(page)), len(MOTION_TABLE_VIEWS))
        table_bottom = page.eval_on_selector(
            motion_table, 'table => table.getBoundingClientRect().bottom')
        hint_top = page.eval_on_selector(
            NO_CHECKS_HINT, 'hint => hint.getBoundingClientRect().top')
        self.assertGreaterEqual(hint_top, table_bottom)

    def test_a_drive_of_the_test_after_the_arc_shows_its_checks_again_without_the_hint(
        self,
    ) -> None:
        kind = figures.CommandKind.TURN
        page = self.open_live_figure().page
        page.click(ARC_BUTTON)
        page.click(f'{FIGURE} [data-command="{kind.value}"]')
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertFalse(page.is_visible(NO_CHECKS_HINT))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-checks'))
        self.assertEqual(len(shown_check_rows(page)), len(figures.check_rows(kind)))

    def test_the_arcs_summary_has_the_values_worked_out_by_hand_and_no_count_of_checks(
        self,
    ) -> None:
        # The first example's radius is 10 % too big. The odometry reports the commanded arc on
        # its circle of radius 0.4 m: 0.4 m x sin(1.5 rad) = 0.399 m forward and
        # 0.4 m x (1 - cos(1.5 rad)) = 0.372 m to the left. The robot stops on that circle after
        # 1.5 rad / 1.1 = 1.364 rad: 0.4 m x sin(1.364 rad) = 0.391 m forward and
        # 0.4 m x (1 - cos(1.364 rad)) = 0.318 m to the left
        page = self.open_live_figure().page
        page.click(ARC_BUTTON)
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertEqual(
            page.inner_text(f'{FIGURE} .ix-summary'),
            'Remo, drive 0.6 m along an arc while turning 1.5 rad. The odometry reports 0.399 m'
            ' forward, 0.372 m left and a turn of 1.500 rad. The model predicts'
            ' 0.391 m forward, 0.318 m left and a turn of 1.364 rad. These are predictions.'
            ' The simulation test does not drive an arc.',
        )

    def assert_curve_matches_samples(
        self, drawn: List[figures.PixelPoint], expected: List[figures.PixelPoint]
    ) -> None:
        """Check the drawn points and distinguish the curved path from its chord."""
        self.assertEqual(len(drawn), len(expected))
        for actual, predicted in zip(drawn, expected, strict=True):
            self.assertAlmostEqual(actual.x, predicted.x, delta=DRAWN_ROUNDING)
            self.assertAlmostEqual(actual.y, predicted.y, delta=DRAWN_ROUNDING)
        distance = figures.distance_to_segment(drawn[MIDDLE_SAMPLE], drawn[0], drawn[-1])
        self.assertGreater(distance, DRAWN_ROUNDING)

    def assert_path_ends_at_dot(
        self, page: Page, view: figures.DrawingView, end: figures.PixelPoint
    ) -> None:
        """Compare a path's last point with the center of the corresponding dot."""
        dot = '.ix-dot.ix-axle' if view is figures.DrawingView.AXLE else '.ix-dot:not(.ix-axle)'
        marker = page.locator(f'{FIGURE} .ix-live-plot .ix-model {dot}')
        self.assertTrue(marker.is_visible())
        center = marker.evaluate('dot => ({x: dot.cx.baseVal.value, y: dot.cy.baseVal.value})')
        self.assertAlmostEqual(end.x, center['x'], delta=DRAWN_ROUNDING)
        self.assertAlmostEqual(end.y, center['y'], delta=DRAWN_ROUNDING)

    def assert_axle_dots_on_top(self, axle: Locator) -> None:
        """Check the topmost path at the centers of dots along the offset arc."""
        axle.scroll_into_view_if_needed()
        fractions = [0.25, 0.5, 0.75]
        on_top = axle.evaluate("""(line, fractions) => {
            const pattern = getComputedStyle(line).strokeDasharray;
            const [dash, gap] = pattern.split(/[, ]+/).map(parseFloat);
            const spacing = dash + gap;
            const firstCenter = dash / 2;
            const length = line.getTotalLength();
            const toScreen = line.getScreenCTM();
            return fractions.map(fraction => {
                const index = Math.round((fraction * length - firstCenter) / spacing);
                const center = line.getPointAtLength(firstCenter + index * spacing);
                const point = center.matrixTransform(toScreen);
                const top = document.elementsFromPoint(point.x, point.y)
                    .find(element => element.matches('.ix-path'));
                return top === line;
            });
        }""", fractions)
        self.assertEqual(on_top, [True] * len(fractions), f'axle dots near {fractions} of the arc')

    def assert_arc_path(
        self, page: Page, view: figures.DrawingView, expected: List[figures.PixelPoint]
    ) -> None:
        """Check a visible polyline against its predicted curve and its own end marker."""
        with self.subTest(path=view.value):
            path = page.locator(f'{FIGURE} .ix-live-plot polyline.ix-path.ix-{view.value}')
            self.assertEqual(path.count(), 1)
            self.assertTrue(path.evaluate("""line => {
                const style = getComputedStyle(line);
                return line.checkVisibility({visibilityProperty: true, opacityProperty: true})
                    && style.stroke !== 'none' && parseFloat(style.strokeWidth) > 0
                    && parseFloat(style.strokeOpacity) > 0 && style.clipPath === 'none';
            }"""))
            points = path.evaluate('line => Array.from(line.points, ({x, y}) => ({x, y}))')
            drawn = [figures.PixelPoint(**point) for point in points]
            self.assert_curve_matches_samples(drawn, expected)
            self.assert_path_ends_at_dot(page, view, drawn[-1])
            if view is figures.DrawingView.AXLE:
                self.assert_axle_dots_on_top(path)

    def test_the_arcs_markers_follow_the_curve_that_the_scripts_model_computes(self) -> None:
        for key in ('radius', 'offset'):
            with self.subTest(example=key):
                page = self.open_live_figure().page
                example = open_example(page, key)
                drive = figures.example_drive(example, ARC)
                inputs = figures.model_inputs(REMO, example.settings)
                page.click(ARC_BUTTON)
                at_start = expected_marker_centers(page, drive, inputs, FIRST_SAMPLE)
                self.assert_markers_at(page, at_start, 'at the start')
                minimum_motion_px = 1
                for sample in (MIDDLE_SAMPLE, LAST_SAMPLE):
                    set_scrubber_step(page, sample)
                    expected = expected_marker_centers(page, drive, inputs, sample)
                    # Forward and left on the ground means right and up in the drawing.
                    self.assertGreater(expected.model.x, at_start.model.x + minimum_motion_px)
                    self.assertLess(expected.model.y, at_start.model.y - minimum_motion_px)
                    self.assert_markers_at(page, expected, f'step {sample}')
                scale = live_drawing_scale(page, drive, inputs)
                self.assert_arc_path(page, figures.DrawingView.MODEL, [
                    scale.to_pixels(pose.frame.position) for pose in drive.samples
                ])
                if key == 'offset':
                    self.assert_arc_path(page, figures.DrawingView.AXLE, [
                        scale.to_pixels(pose.axle.position) for pose in drive.samples
                    ])

    def test_the_keyboard_reaches_the_arc_button_after_the_turn_button_and_presses_it(
        self,
    ) -> None:
        page = self.open_live_figure().page
        page.focus(f'{FIGURE} [data-command="{figures.CommandKind.TURN.value}"]')
        page.keyboard.press('Tab')
        self.assertTrue(page.eval_on_selector(ARC_BUTTON, HAS_FOCUS))
        page.keyboard.press('Enter')
        self.assertEqual(page.eval_on_selector_all(f'{FIGURE} [data-command]', PRESSED_COMMANDS),
                         [ARC.value])
        self.assertTrue(page.is_visible(NO_CHECKS_HINT))
        self.assertTrue(page.eval_on_selector(ARC_BUTTON, HAS_FOCUS))

    def test_the_live_region_contains_the_arc_question_and_hint(self) -> None:
        example = figures.EXAMPLES[0]
        page = self.open_live_figure().page
        page.click(ARC_BUTTON)
        self.assertEqual(
            live_region_text(page),
            f'Example 1 of {len(figures.EXAMPLES)}. {shown_prompt(example, ARC).question}'
            f' {html_text(figures.NO_CHECKS_HINT)}',
        )

    def test_the_live_region_contains_the_turn_question_without_the_arc_hint(self) -> None:
        example = figures.EXAMPLES[0]
        other = figures.other_test_command(example.command)
        values = figures.example_text_values(example, other)
        question = html_text(example.other_prompt.question.format(**values))
        page = self.open_live_figure().page
        page.click(f'{FIGURE} [data-command="{other.value}"]')
        self.assertEqual(live_region_text(page),
                         f'Example 1 of {len(figures.EXAMPLES)}. {question}')

    def test_show_what_happens_shows_the_arcs_end_and_answer_at_once_with_reduced_motion(
        self,
    ) -> None:
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(example, ARC)
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(ARC_BUTTON)
        page.click(f'{FIGURE} [data-example="{example.key}"]')
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), str(LAST_SAMPLE))
        self.assert_drawing_shows_sample(page, drive, ARC, LAST_SAMPLE)
        self.assertEqual(html_text(page.inner_text(f'{FIGURE} .ix-shown-answer')),
                         f'What happens: {shown_prompt(example, ARC).answer}')
        self.assertTrue(page.eval_on_selector(f'{FIGURE} .ix-shown-answer', HAS_FOCUS))
        self.assertTrue(page.is_visible(NO_CHECKS_HINT))

    def test_play_jumps_to_the_arcs_end_without_animation_with_reduced_motion(self) -> None:
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(example, ARC)
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(ARC_BUTTON)
        page.click(f'{FIGURE} .ix-play')
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), str(LAST_SAMPLE))
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-play'), 'Play')
        self.assert_drawing_shows_sample(page, drive, ARC, LAST_SAMPLE)

    def test_paper_shows_the_static_drawing_and_nothing_of_the_arc_while_the_arc_shows(
        self,
    ) -> None:
        page = self.open_live_figure().page
        page.click(ARC_BUTTON)
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertTrue(page.is_visible(NO_CHECKS_HINT))
        page.emulate_media(media=PRINT)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
        for live_only in ('.ix-live-plot', '.ix-no-checks', f'[data-command="{ARC.value}"]',
                          '.ix-shown-answer', '.ix-summary'):
            self.assertFalse(page.is_visible(f'{FIGURE} {live_only}'), live_only)
        # Paper has each example's question and answer for the drive that the example opens with
        opening_drives = [example.command.value for example in figures.EXAMPLES]
        for part in ('.ix-question', '.ix-answer'):
            self.assertEqual(page.eval_on_selector_all(f'{FIGURE} {part}', VISIBLE_DRIVES),
                             opening_drives, part)

    def test_the_arc_at_its_end_keeps_the_page_and_the_hint_within_a_narrow_screen(self) -> None:
        for size in (SMALL_PHONE, PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(**size).page
                page.click(ARC_BUTTON)
                set_scrubber_step(page, LAST_SAMPLE)
                self.assertTrue(page.is_visible(NO_CHECKS_HINT))
                self.assertEqual(page.evaluate(SIDEWAYS_SCROLL), 0)
                self.assertTrue(page.eval_on_selector(NO_CHECKS_HINT, """hint => {
                    const box = hint.getBoundingClientRect();
                    return box.left >= 0 && box.right <= document.documentElement.clientWidth
                        && hint.scrollWidth <= hint.clientWidth;
                }"""))

    def test_the_arcs_motion_table_cuts_no_cell_on_a_phone(self) -> None:
        for size in (SMALL_PHONE, PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(**size).page
                page.click(ARC_BUTTON)
                set_scrubber_step(page, LAST_SAMPLE)
                self.assert_tables_cut_no_cell(page, ARC)

    def test_enlarged_figure_shows_the_arcs_question_drawing_answer_and_hint_in_one_window(
        self,
    ) -> None:
        page = self.open_live_figure(reduced_motion='reduce', **FULL_HD).page
        page.click(ARC_BUTTON)
        page.click(f'{FIGURE} [data-example="{figures.EXAMPLES[0].key}"]')
        page.click(f'{FIGURE} .ix-enlarge')
        parts = ('.ix-current .ix-question.ix-drive', '.ix-plot', '.ix-shown-answer',
                 '.ix-summary', '.ix-motion-rows tr:last-child', '.ix-no-checks')
        self.assertEqual(page.evaluate(OUTSIDE_WINDOW, [FIGURE, list(parts)]), [])


class StandInRequest:
    """A request for the page log's tests: the address is all that the log reads of one."""

    def __init__(self, url: str) -> None:
        """Keep the request's address."""
        self.url = url


class StandInConsoleMessage:
    """A console message for the page log's tests: what the log reads of a real one."""

    def __init__(self, kind: str, text: str, args: List[str], location: Dict[str, str]) -> None:
        """Keep the message's kind (Playwright's type), text, arguments and location."""
        self.type = kind
        self.text = text
        self.args = args
        self.location = location


class TestPageLog(SimulationTestPageCase):
    """The page's log tells the test's own stopped requests from failures that are the page's."""

    # A local address that the test below lets fail, as a broken connection would
    UNRELATED_FILE = '/unrelated-file.txt'
    CONNECTION_RESET = 'connectionreset'

    def test_a_request_that_the_test_stopped_is_no_error(self) -> None:
        opened = self.open_simulation_test_page(blocked=('diffdrive.js',))
        opened.page.wait_for_load_state('networkidle')
        self.assertTrue(opened.log.blocked, 'the page never asked for the blocked file')
        self.assertEqual(opened.log.errors, [])

    def test_a_failed_request_that_the_test_did_not_stop_is_an_error(self) -> None:
        opened = self.open_simulation_test_page()
        page = opened.page
        page.wait_for_load_state('networkidle')
        # The page's own route fails the request: the log's routing never sees it
        page.route(f'**{self.UNRELATED_FILE}', lambda route: route.abort(self.CONNECTION_RESET))
        page.evaluate('file => fetch(file).catch(() => null)', self.UNRELATED_FILE)
        failed = [error for error in opened.log.errors if self.UNRELATED_FILE in error]
        self.assertTrue(failed, opened.log.errors)
        self.assertTrue(any('ERR_CONNECTION_RESET' in error for error in failed), failed)

    def test_an_unexpected_failure_at_a_previously_blocked_url_is_logged(self) -> None:
        opened = self.open_simulation_test_page(blocked=(self.UNRELATED_FILE,))
        page = opened.page
        page.wait_for_load_state('networkidle')
        # The test's routing stops the first request to the address: no error
        page.evaluate('file => fetch(file).catch(() => null)', self.UNRELATED_FILE)
        self.assertEqual(opened.log.errors, [])
        # The second request to the same address breaks for another reason, before the routing
        page.route(f'**{self.UNRELATED_FILE}', lambda route: route.abort(self.CONNECTION_RESET),
                   times=1)
        page.evaluate('file => fetch(file).catch(() => null)', self.UNRELATED_FILE)
        failed = [error for error in opened.log.errors if self.UNRELATED_FILE in error]
        self.assertTrue(any('ERR_CONNECTION_RESET' in error for error in failed),
                        opened.log.errors)

    def test_a_page_console_error_at_a_blocked_url_keeps_its_message(self) -> None:
        url = f'{self.base}{self.UNRELATED_FILE}'
        browser_line = f'{FAILED_RESOURCE}: {STOPPED_REQUEST_ERROR}'
        # A page message with more detail, and a page message that quotes the browser's line
        for page_text in (f'{browser_line} while drawing the wheel', browser_line):
            with self.subTest(page_text=page_text):
                log = PageLog()
                log.add_stopped_request(cast(Request, StandInRequest(url)))
                log.add_console_message(cast(ConsoleMessage, StandInConsoleMessage(
                    'error', page_text, ['an argument'], {'url': url})))
                # Checked now: the browser's line that follows can have the same text
                self.assertEqual(log.errors, [page_text])
                log.add_console_message(cast(ConsoleMessage, StandInConsoleMessage(
                    'error', browser_line, [], {'url': url})))
                self.assertEqual(log.errors, [page_text])

    def test_an_error_that_the_page_writes_to_the_console_is_an_error(self) -> None:
        opened = self.open_simulation_test_page()
        opened.page.evaluate('() => console.error("The figure broke")')
        self.assertIn('The figure broke', opened.log.errors)

    def test_a_page_that_fails_to_open_leaves_no_browser_context_open(self) -> None:
        contexts_before = len(self.browser.contexts)
        with self.assertRaises(PlaywrightError):
            open_page(self.browser, self.base, PAGE, blocked=(PAGE,))
        self.assertEqual(len(self.browser.contexts), contexts_before)


class TestDiffDriveModule(SimulationTestPageCase):
    """diffdrive.js gives the results that follow from the geometry, with the limits it is given.

    The cases and their expected results are those of TestKinematics and TestModelLimits in
    tests/test_motion_lab_figures.py. Each test calls the module's function in the page.
    """

    # Values that floating-point numbers hold exactly, so the boundary is the boundary
    EXPECTED = 1.0
    TOLERANCE = 0.25
    BOUNDARY = EXPECTED + TOLERANCE
    SPEED = 1.0
    DURATION = 1.0

    def passes_in_page(self, value: float) -> bool:
        """Return whether a value is within the tolerance, with the script's rounding allowance."""
        page = self.open_simulation_test_page().page
        result: bool = call_model(page, 'withinCheckTolerance', value, self.EXPECTED,
                                  self.TOLERANCE, figures.ROUNDING_ALLOWANCE)
        return result

    def pose_after(self, angular_velocity: float) -> Dict[str, float]:
        """Return the pose after DURATION at SPEED and an angular velocity."""
        page = self.open_simulation_test_page().page
        pose: Dict[str, float] = call_model(page, 'poseAfter', self.SPEED, angular_velocity,
                                            self.DURATION, figures.STRAIGHT_ANGULAR_VELOCITY)
        return pose

    def test_a_motion_is_measured_in_the_frame_of_the_start_pose(self) -> None:
        # The robot looks along the ground's y axis and moves 1 m along it: 1 m forward, not left
        page = self.open_simulation_test_page().page
        start = {'x': 1.0, 'y': 2.0, 'theta': math.pi / 2}
        end = {'x': 1.0, 'y': 3.0, 'theta': math.pi / 2}
        motion = call_model(page, 'relativeMotion', start, end)
        self.assertAlmostEqual(motion['forward'], 1.0, places=MODEL_PLACES)
        self.assertAlmostEqual(motion['left'], 0.0, places=MODEL_PLACES)
        self.assertAlmostEqual(motion['turned'], 0.0, places=MODEL_PLACES)

    def test_a_turning_drive_follows_a_circle(self) -> None:
        # 1 m/s and 1 rad/s give a circle of radius 1 m around (0, 1). After a quarter turn the
        # robot is at (1, 1) and looks along the ground's y axis
        quarter_turn = math.pi / 2
        page = self.open_simulation_test_page().page
        pose = call_model(page, 'poseAfter', 1.0, 1.0, quarter_turn,
                          figures.STRAIGHT_ANGULAR_VELOCITY)
        self.assertAlmostEqual(pose['x'], 1.0, places=MODEL_PLACES)
        self.assertAlmostEqual(pose['y'], 1.0, places=MODEL_PLACES)
        self.assertAlmostEqual(pose['theta'], quarter_turn, places=MODEL_PLACES)

    def test_a_value_on_the_tolerance_boundary_passes(self) -> None:
        self.assertIs(self.passes_in_page(self.BOUNDARY), True)

    def test_a_value_beyond_the_boundary_by_less_than_the_allowance_passes(self) -> None:
        self.assertIs(self.passes_in_page(self.BOUNDARY + figures.ROUNDING_ALLOWANCE / 2), True)

    def test_a_value_beyond_the_boundary_by_more_than_the_allowance_fails(self) -> None:
        self.assertIs(self.passes_in_page(self.BOUNDARY + 2 * figures.ROUNDING_ALLOWANCE), False)

    def test_an_angular_velocity_below_the_straight_limit_drives_straight(self) -> None:
        pose = self.pose_after(figures.STRAIGHT_ANGULAR_VELOCITY / 2)
        self.assertEqual(pose, {'x': self.SPEED * self.DURATION, 'y': 0, 'theta': 0})

    def test_an_angular_velocity_above_the_straight_limit_turns(self) -> None:
        angular = 2 * figures.STRAIGHT_ANGULAR_VELOCITY
        self.assertEqual(self.pose_after(angular)['theta'], angular * self.DURATION)


if __name__ == '__main__':
    unittest.main()

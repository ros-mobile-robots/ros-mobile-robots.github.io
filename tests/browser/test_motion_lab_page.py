"""Browser tests of the interactive figure on the Simulation Test page, in the built site.

Build the site first, then run from the repository root:

    mkdocs build --strict
    python -m unittest discover -s tests/browser -v

The tests take the figure's values from scripts/figures/motion_lab_figures.py, which writes the
figure's include. They compare the tables with the Python model and check both robots' readings and
verdicts against values worked out by hand.
"""

import contextlib
import html
import json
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
from local_site import SITE_DIR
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
ROBOT = f'{FIGURE} .ix-robot-select'
RESET_EXAMPLE = f'{FIGURE} .ix-stepper .ix-reset'
RESET_ROBOT = f'{FIGURE} .ix-settings .ix-reset'
SCRUB = f'{FIGURE} .ix-scrub'
PLAY = f'{FIGURE} .ix-play'
ANSWER = f'{FIGURE} .ix-shown-answer'
SUMMARY = f'{FIGURE} .ix-summary'
READINGS = f'{FIGURE} .ix-readings'
SETUP = f'{FIGURE} .ix-setup'
CUSTOM = f'{FIGURE} .ix-custom'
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
# A quiet interval in which a stale announcement would overwrite the new one.
SETTLE_MS = 1000
FORWARD_DURATION_MS = int(figures.COMMANDS[figures.CommandKind.FORWARD].duration * 1000)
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


class ExpectedPrompt(NamedTuple):
    """An example's question and answer for one drive, as a reader sees them: plain text."""

    question: str
    answer: str


class ShownDrive(NamedTuple):
    """An example's drive at its end in the page, and the same drive computed by the script."""

    page: Page
    robot: figures.Robot
    example: figures.Example
    kind: figures.CommandKind
    drive: figures.Drive

    @property
    def name(self) -> str:
        """Return the example's key and the drive's kind, for an assertion's message."""
        return f'{self.robot.name}, {self.example.key}, {self.kind.value}'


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


def expected_prompt(
    example: figures.Example, kind: figures.CommandKind, robot: figures.Robot = REMO
) -> ExpectedPrompt:
    """Return an example's question and answer for one command as plain text."""
    values = figures.example_text_values(robot, example, kind)
    prompt = figures.example_prompt(example, kind)
    return ExpectedPrompt(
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
    """Commit a value on the range control with Playwright’s input and change events."""
    page.fill(f'#{slider.element_id}', str(value))


def set_scrubber_step(page: Page, steps: int) -> None:
    """Select a sample on the time slider and dispatch its input event."""
    page.fill(f'{FIGURE} .ix-scrub', str(steps))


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

    def example_commands(self) -> Iterator[ShownDrive]:
        """Visit each command on a fresh page per robot, without resetting between commands."""
        for key, robot in figures.ROBOTS.items():
            page = self.open_live_figure(reduced_motion='reduce').page
            open_settings(page)
            page.select_option(ROBOT, key)
            for index, example in enumerate(figures.EXAMPLES):
                if index:
                    page.click(f'{FIGURE} .ix-next')
                for kind in figures.example_drive_kinds(example):
                    page.click(f'{FIGURE} [data-command="{kind.value}"]')
                    drive = figures.example_drive(robot, example, kind)
                    yield ShownDrive(page, robot, example, kind, drive)

    def shown_example_drives(self) -> Iterator[ShownDrive]:
        """Show the end of each drive with the play bar."""
        for shown in self.example_commands():
            shown.page.click(PLAY)
            yield shown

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
        readings = page.text_content(READINGS)
        self.assertTrue(readings and page.is_visible(READINGS))
        self.assertEqual(page.get_attribute(scrub, 'aria-valuetext'),
                         f'{elapsed:.2f} of {duration:.2f} seconds. {readings}')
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
        labels = page.locator('figure.ifb-figure .step-label').all_text_contents()
        steps = page.locator('article ol > li > strong:first-child').all_inner_texts()
        self.assertEqual(len(labels), 5)
        self.assertEqual(steps, [f'{label}:' for label in labels])
        self.assertEqual(page.locator('script[src$="/motion-lab.js"]').count(), 0)
        self.assertEqual(page.locator('link[href$="/interactive.css"]').count(), 0)

    def test_live_drawing_replaces_the_static_one_once_the_figure_started(self) -> None:
        page = self.open_live_figure().page
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-static'))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-live-plot'))

    def test_the_play_bar_is_the_only_way_to_play_the_three_commands(self) -> None:
        page = self.open_live_figure().page
        self.assertEqual(page.locator(f'{FIGURE} [data-command]').all_inner_texts(),
                         ['Drive 0.6 m', 'Turn 1.5 rad', 'Drive an arc'])
        self.assertEqual(page.get_attribute(SCRUB, 'max'), str(LAST_SAMPLE))
        labels = page.locator(f'{FIGURE} button').all_text_contents()
        self.assertEqual(labels.count('Play'), 1)
        self.assertNotIn('Play the example', labels)
        self.assertNotIn('Show what happens', labels)

    def test_static_version_stays_without_javascript_also_on_paper(self) -> None:
        page = self.open_simulation_test_page(javascript=False).page
        for media in BOTH_MEDIA:
            with self.subTest(media=media):
                page.emulate_media(media=media)
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
                ring = page.locator(f'{FIGURE} .ix-static .ix-ring')
                self.assertTrue(ring.evaluate('e => getComputedStyle(e).stroke !== "none"'))
                self.assertEqual(
                    page.eval_on_selector_all(f'{FIGURE} .ix-answer', VISIBLE_COUNT),
                    len(figures.EXAMPLES))
                self.assertEqual(
                    page.eval_on_selector_all(f'{FIGURE} [data-live]', VISIBLE_COUNT), 0)
                # The introduction asks for no control that the static version lacks
                self.assertIn('Compare the ring and dot', page.inner_text(f'{FIGURE} .ix-steps'))
                self.assertNotIn('Extra digits', page.inner_text(f'{FIGURE} figcaption'))

    def test_static_version_stays_when_a_script_or_the_stylesheet_fails_to_load(self) -> None:
        for missing in ('motion-lab.js', 'diffdrive.js', 'interactive.css'):
            with self.subTest(missing=missing):
                opened = self.open_simulation_test_page(blocked=(missing,))
                page = opened.page
                # The page has asked for the file, and its modules have settled
                page.wait_for_load_state('networkidle')
                self.assertTrue(any(path.endswith(missing) for path in opened.log.blocked))
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
                ring = page.locator(f'{FIGURE} .ix-static .ix-ring')
                self.assertTrue(ring.evaluate('e => getComputedStyle(e).stroke !== "none"'))
                self.assertEqual(
                    page.eval_on_selector_all(f'{FIGURE} .ix-answer', VISIBLE_COUNT),
                    len(figures.EXAMPLES))
                self.assertEqual(page.eval_on_selector_all(f'{FIGURE} [data-live]',
                                                           VISIBLE_COUNT), 0)

    def test_startup_error_keeps_the_static_questions_and_answers(self) -> None:
        opened = self.open_simulation_test_page()
        page = opened.page
        page.add_init_script("""const create = document.createElementNS.bind(document);
            document.createElementNS = (ns, tag, ...args) => {
                if (tag === 'polyline' || tag === 'polygon') throw Error('Drawing failed');
                return create(ns, tag, ...args);
            };""")
        page.reload()
        self.assertTrue(any('could not start' in error for error in opened.log.errors))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
        self.assertEqual(page.eval_on_selector_all(f'{FIGURE} [data-live]', VISIBLE_COUNT), 0)
        for part in ('.ix-question', '.ix-answer'):
            self.assertEqual(page.eval_on_selector_all(f'{FIGURE} {part}', VISIBLE_COUNT),
                             len(figures.EXAMPLES))

    def test_search_finds_the_static_examples_without_the_controls_or_arc_prompts(self) -> None:
        index = SITE_DIR / 'search' / 'search_index.json'
        entries = json.loads(index.read_text(encoding='utf-8'))['docs']
        text = ' '.join(html_text(entry['text']) for entry in entries
                        if PAGE.strip('/') in entry['location'])
        self.assertIn('The robot drives 0.545 m.', text)
        for hidden in ('Previous and Next load the new example', 'to reset only that value',
                       'Does the robot leave the commanded circle?', 'The robot ends 6.5 cm'):
            self.assertNotIn(hidden, text)

    def test_paper_shows_the_static_drawing_with_its_own_notes(self) -> None:
        # Printed after the reader moved on to an example whose drive draws the axle's midpoint
        drawing = figures.static_drawing()
        page = self.open_live_figure().page
        open_settings(page)
        page.select_option(ROBOT, 'diffbot')
        open_example(page, 'offset')
        page.emulate_media(media=PRINT)
        self.assertIn('examples show Remo', page.inner_text(f'{FIGURE} .ix-steps'))
        self.assertIn('1.278 rad', page.inner_text(f'{FIGURE} .ix-examples'))
        self.assertNotIn('1.270 rad', page.inner_text(f'{FIGURE} .ix-examples'))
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
        page.click(PLAY)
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
            answer = expected_prompt(shown.example, shown.kind, shown.robot).answer
            self.assertTrue(shown.page.is_visible(f'{FIGURE} .ix-shown-answer'), shown.name)
            self.assertTrue(answer, shown.name)
            self.assertEqual(html_text(shown.page.inner_text(f'{FIGURE} .ix-shown-answer')),
                             f'{shown.robot.name} at 3.00 s. {answer}', shown.name)

    def test_motion_table_matches_the_three_predicted_views(self) -> None:
        for shown in self.shown_example_drives():
            self.assert_motion_table_shows(shown.page, shown.drive, shown.name)

    def test_check_table_shows_each_predicted_check(self) -> None:
        for shown in self.shown_example_drives():
            self.assert_check_table_shows(shown.page, shown.kind, shown.drive, shown.name)

    def test_only_diffbot_fails_turn_agreement_at_forty_percent_contact(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        page.click(RESET_ROBOT)
        page.click(f'{FIGURE} [data-command="turn"]')
        contact = slider_for('contact_percent')
        contact_percent = 40
        set_slider(page, contact, contact_percent)
        set_scrubber_step(page, LAST_SAMPLE)
        # 1.5 rad times center separation divided by contact separation.
        for key in ('remo', 'diffbot', 'remo'):
            page.select_option(ROBOT, key)
            angle = '1.403 rad' if key == 'remo' else '1.399 rad'
            spacing = '154 mm' if key == 'remo' else '148 mm'
            verdict = '5 of 5' if key == 'remo' else '4 of 5'
            expected = figures.Settings(contact_percent=contact_percent)
            self.assertEqual(shown_settings(page), expected)
            self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
            self.assertIn(f'contacts {spacing} apart',
                          page.inner_text(f'output[for="{contact.element_id}"]'))
            self.assertEqual(page.text_content(READINGS),
                             f'Turned · Odometry 1.500 rad · True pose {angle}')
            self.assertEqual(shown_motion_rows(page)[-1].turned, angle)
            self.assertIn(f'{verdict} checks pass.', page.inner_text(SUMMARY))
            self.assertIn(f'{verdict} checks pass.', live_region_text(page))
            expected_result = PASSES if key == 'remo' else FAILS
            self.assertEqual(shown_check_rows(page)[-1].result, expected_result)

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
        page.click(RESET_ROBOT)
        page.click(f'{FIGURE} [data-command="turn"]')
        set_slider(page, slider, tracking)
        page.click(PLAY)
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
        page.click(PLAY)
        row = next(row for row in shown_check_rows(page) if row.name == 'forward, true pose')
        self.assertEqual(row, ShownCheckRow('forward, true pose', '0.6 ± 0.1 m',
                                            '0.500 m', PASSES))
        self.assertIn('the robot drives 0.500 m.', page.inner_text(f'{FIGURE} .ix-summary'))

    def test_offset_turn_distance_shows_why_fourteen_mm_passes_and_fifteen_fails(self) -> None:
        page = self.open_live_figure().page
        open_example(page, 'offset')
        open_settings(page)
        set_scrubber_step(page, LAST_SAMPLE)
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
        set_scrubber_step(page, LAST_SAMPLE)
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
        # motion, the play bar shows the same drive at once
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(PLAY)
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

    def test_the_axle_and_legend_use_diamonds_for_the_midpoint(self) -> None:
        page = self.open_live_figure().page
        open_example(page, 'offset')
        for container in ('.ix-live-plot .ix-model', '.ix-legend [data-view="axle"]'):
            marker = page.locator(f'{FIGURE} {container} polygon.ix-diamond')
            self.assertTrue(marker.is_visible())
            self.assertTrue(marker.evaluate("""marker => {
                const [top, right, bottom, left] = marker.points;
                return marker.points.length === 4 && top.x === bottom.x && right.y === left.y
                    && top.y < left.y && bottom.y > left.y && left.x < top.x && top.x < right.x;
            }"""))

    def assert_radius_comparison(self, page: Page, robot: figures.Robot, preset: bool) -> None:
        """Check the half-time cross, ring, dot and readings independently of the prompt."""
        settings = figures.EXAMPLES[0].settings if preset else figures.DEFAULT_SETTINGS
        self.assertEqual(shown_settings(page), settings)
        inputs = figures.model_inputs(robot, settings)
        kind = figures.CommandKind.FORWARD
        drive = figures.simulate(robot, figures.COMMANDS[kind], settings)
        self.assert_drawing_shows_sample(page, drive, kind, MIDDLE_SAMPLE)
        scale = live_drawing_scale(page, drive, inputs)
        ring = scale.to_pixels(figures.GroundPoint(0.300, 0))
        dot = scale.to_pixels(figures.GroundPoint(0.300 / 1.1 if preset else 0.300, 0))
        self.assert_markers_at(page, MarkerCenters(ring, dot), robot.name)
        cross = page.locator(f'{FIGURE} .ix-live-plot .ix-cross').evaluate("""path => {
            const box = path.getBBox();
            return {x: box.x + box.width / 2, y: box.y + box.height / 2};
        }""")
        self.assertAlmostEqual(cross['x'], ring.x, delta=DRAWN_ROUNDING)
        self.assertAlmostEqual(cross['y'], ring.y, delta=DRAWN_ROUNDING)
        distance = '0.273 m' if preset else '0.300 m'
        self.assertEqual(page.text_content(READINGS),
                         f'Forward · Odometry 0.300 m · True pose {distance}')
        self.assertIn(robot.name, page.inner_text(SETUP))
        if preset:
            radius = '36.3 mm' if robot == REMO else '36.6 mm'
            self.assertIn(radius, page.locator(f'{FIGURE} output').first.inner_text())
            self.assertIn('10 % too big', page.inner_text(f'{FIGURE} .ix-drive'))

    def test_halfway_gap_survives_robot_switches_and_both_resets_keep_time(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assert_radius_comparison(page, REMO, True)
        for key in ('diffbot', 'remo'):
            page.select_option(ROBOT, key)
            self.assert_radius_comparison(page, figures.ROBOTS[key], True)
        for key in ('remo', 'diffbot'):
            page.select_option(ROBOT, key)
            page.click(RESET_ROBOT)
            self.assert_radius_comparison(page, figures.ROBOTS[key], False)
            page.click(RESET_EXAMPLE)
            self.assert_radius_comparison(page, figures.ROBOTS[key], True)
            self.assertFalse(page.is_visible(ANSWER))

    def test_switches_and_resets_keep_playing_and_update_the_final_verdict(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(PLAY)
        for key in ('diffbot', 'remo'):
            page.select_option(ROBOT, key)
            self.assert_radius_comparison(page, figures.ROBOTS[key], True)
            page.click(RESET_ROBOT)
            self.assert_radius_comparison(page, figures.ROBOTS[key], False)
            page.click(RESET_EXAMPLE)
            self.assert_radius_comparison(page, figures.ROBOTS[key], True)
            page.click(f'{FIGURE} [data-command="forward"]')
            self.assertEqual(page.inner_text(PLAY), 'Pause')
        page.clock.run_for(FORWARD_DURATION_MS)
        for key in ('remo', 'diffbot', 'remo'):
            page.select_option(ROBOT, key)
            self.assertIn('6 of 7 checks pass.', page.inner_text(SUMMARY))
            self.assertEqual(shown_check_rows(page)[-1].result, FAILS)
            page.click(RESET_ROBOT)
            self.assertIn('7 of 7 checks pass.', page.inner_text(SUMMARY))
            page.click(RESET_EXAMPLE)
            self.assertIn('0.545 m', page.inner_text(ANSWER))
            self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))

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

    def test_each_drive_opens_with_its_own_visible_question_and_no_results(self) -> None:
        for shown in self.example_commands():
            page, kind = shown.page, shown.kind
            with self.subTest(drive=shown.name):
                self.assertEqual(page.inner_text(SETUP), f'Example values on {shown.robot.name}')
                self.assertEqual(page.eval_on_selector_all(f'{FIGURE} .ix-question',
                                                           VISIBLE_DRIVES), [kind.value])
                question = expected_prompt(shown.example, kind, shown.robot).question
                self.assertEqual(html_text(page.inner_text(f'{FIGURE} .ix-drive')), question)
                self.assertEqual(page.input_value(SCRUB), '0')
                for part in (ANSWER, SUMMARY, MOTION_TABLE.selector, check_table(kind).selector):
                    self.assertFalse(page.is_visible(part), part)
                page.click(PLAY)

    def test_navigation_keeps_diffbot_and_the_disclosure_but_loads_each_preset(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        page.select_option(ROBOT, 'diffbot')
        for opened in (True, False):
            if not opened:
                page.press(f'{FIGURE} .ix-settings > summary', 'Enter')
            for button, example in (('next', figures.EXAMPLES[1]),
                                    ('previous', figures.EXAMPLES[0])):
                page.click(ARC_BUTTON)
                if opened:
                    set_all_sliders(page, OTHER_SETTINGS)
                page.click(f'{FIGURE} .ix-{button}')
                self.assertEqual(page.input_value(ROBOT), 'diffbot')
                self.assertEqual(page.is_visible(ROBOT), opened)
                self.assertEqual(shown_settings(page), example.settings)
                self.assertEqual(page.eval_on_selector_all(f'{FIGURE} [data-command]',
                                                           PRESSED_COMMANDS),
                                 [example.command.value])
                self.assertEqual(page.input_value(SCRUB), '0')

    def test_play_runs_the_shown_drive_before_revealing_its_answer(self) -> None:
        page = self.open_live_figure().page
        example = figures.EXAMPLES[0]
        scrub = f'{FIGURE} .ix-scrub'
        page.click(PLAY)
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
        self.assertEqual(page.inner_text(PLAY), 'Play')
        for shown in ('.ix-summary', '.ix-motion-rows', '.ix-checks'):
            self.assertTrue(page.is_visible(f'{FIGURE} {shown}'), shown)

    def test_rewinding_keeps_only_the_completed_robots_answer_and_timed_results(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        set_scrubber_step(page, LAST_SAMPLE)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        for robot in ('remo', 'diffbot', 'remo'):
            page.select_option(ROBOT, robot)
            self.assertEqual(page.input_value(SCRUB), str(MIDDLE_SAMPLE))
            for part in (ANSWER, SUMMARY, MOTION_TABLE.selector):
                self.assertEqual(page.is_visible(part), robot == 'remo', part)
            if robot == 'remo':
                for part in (ANSWER, SUMMARY):
                    self.assertIn('3.00 s', page.inner_text(part))
                    self.assertIn('0.545 m', page.inner_text(part))
                self.assertIn('0.273 m', page.inner_text(READINGS))
                for caption in page.locator(f'{FIGURE} caption').all_inner_texts():
                    self.assertIn('3.00 s', caption)
        page.click(RESET_ROBOT)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertFalse(page.is_visible(SUMMARY))
        page.click(RESET_EXAMPLE)
        self.assertTrue(page.is_visible(ANSWER))
        self.assertTrue(page.is_visible(SUMMARY))

    def test_another_drives_end_never_answers_the_examples_question(self) -> None:
        for kind in figures.CommandKind:
            with self.subTest(command=kind):
                page = self.open_live_figure().page
                page.click(f'{FIGURE} [data-command="{kind.value}"]')
                open_settings(page)
                page.click(RESET_ROBOT)
                set_scrubber_step(page, LAST_SAMPLE)
                self.assertTrue(page.is_visible(SUMMARY))
                set_scrubber_step(page, MIDDLE_SAMPLE)
                self.assertFalse(page.is_visible(SUMMARY))
                page.click(RESET_EXAMPLE)
                self.assertTrue(page.is_visible(f'{FIGURE} .ix-hint'))
                for part in (ANSWER, SUMMARY, MOTION_TABLE.selector):
                    self.assertFalse(page.is_visible(part), part)
                self.assertNotIn('0.545 m', live_region_text(page))

    def test_only_a_completed_preset_reopens_at_the_end(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        set_scrubber_step(page, LAST_SAMPLE)
        page.click(f'{FIGURE} .ix-next')
        page.click(f'{FIGURE} .ix-previous')
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(ANSWER))
        self.assertEqual(live_region_text(page), page.inner_text(ANSWER))
        page.click(ARC_BUTTON)
        page.click(RESET_ROBOT)
        page.click(f'{FIGURE} [data-command="forward"]')
        self.assertEqual(page.input_value(SCRUB), '0')
        self.assertFalse(page.is_visible(SUMMARY))
        page.click(RESET_EXAMPLE)
        page.click(ARC_BUTTON)
        page.click(f'{FIGURE} [data-command="forward"]')
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(ANSWER))

    def test_a_cancelled_drag_cannot_answer_the_example(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        page.click(RESET_ROBOT)
        set_scrubber_step(page, LAST_SAMPLE)
        radius = page.locator(f'#{slider_for("radius_percent").element_id}')
        radius.dispatch_event('pointerdown')
        radius.evaluate('(input, value) => input.value = value',
                        figures.EXAMPLES[0].settings.radius_percent)
        radius.dispatch_event('input')
        radius.dispatch_event('pointercancel')
        self.assertEqual(radius.input_value(), str(figures.DEFAULT_SETTINGS.radius_percent))
        self.assertIn('7 of 7 checks pass.', live_region_text(page))
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(RESET_EXAMPLE)
        self.assertFalse(page.is_visible(ANSWER))

    def test_only_committed_slider_values_finish_an_example_at_the_end(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        page.click(RESET_ROBOT)
        set_scrubber_step(page, LAST_SAMPLE)
        slider = slider_for('radius_percent')
        radius = page.locator(f'#{slider.element_id}')
        preset = figures.EXAMPLES[0].settings.radius_percent
        radius.evaluate("""(input, value) => {
            input.value = value;
            input.dispatchEvent(new Event('input'));
        }""", preset)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertFalse(page.is_visible(SUMMARY))
        set_slider(page, slider, slider.highest)
        page.click(f'{FIGURE} .ix-next')
        page.click(f'{FIGURE} .ix-previous')
        self.assertEqual(page.input_value(SCRUB), '0')
        page.click(RESET_ROBOT)
        set_scrubber_step(page, LAST_SAMPLE)
        set_slider(page, slider, preset)
        self.assertTrue(page.is_visible(ANSWER))
        self.assertEqual(live_region_text(page), page.inner_text(ANSWER))


class TestPlayback(MotionLabPageCase):
    """Playback in the interactive figure."""

    def test_play_jumps_to_the_end_without_animation_with_reduced_motion(self) -> None:
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(REMO, example)
        page = self.open_live_figure(reduced_motion='reduce').page
        scrub = f'{FIGURE} .ix-scrub'
        self.assertEqual(page.inner_text(PLAY), 'Show the end')
        set_scrubber_step(page, LAST_SAMPLE // 5)
        page.click(PLAY)
        self.assertEqual(page.input_value(scrub), str(LAST_SAMPLE))
        self.assertEqual(page.inner_text(PLAY), 'Show the start')
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)

    def test_play_at_the_drives_end_shows_its_start_with_reduced_motion(self) -> None:
        # An example that was played opens at its drive's end. Play then has to show something:
        # the start, and the next Play the end again. The drawing follows the time slider
        page = self.open_live_figure(reduced_motion='reduce').page
        scrub = f'{FIGURE} .ix-scrub'
        last = len(figures.EXAMPLES) - 1
        for _ in range(last):
            page.click(PLAY)
            page.click(f'{FIGURE} .ix-next')
        page.click(PLAY)
        page.click(f'{FIGURE} .ix-previous')
        example = figures.EXAMPLES[last - 1]
        drive = figures.example_drive(REMO, example)
        self.assertEqual(page.input_value(scrub), str(LAST_SAMPLE))
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)
        page.click(PLAY)
        self.assertEqual(page.input_value(scrub), '0')
        self.assert_drawing_shows_sample(page, drive, example.command, FIRST_SAMPLE)
        self.assertEqual(page.inner_text(PLAY), 'Show the end')
        page.click(PLAY)
        self.assertEqual(page.input_value(scrub), str(LAST_SAMPLE))
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)

    def test_enabling_reduced_motion_pauses_at_the_same_sample(self) -> None:
        page = self.open_live_figure().page
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        page.click(PLAY)
        page.clock.run_for(PLAY_BEFORE_PAUSE_MS)
        paused = page.input_value(SCRUB)
        page.emulate_media(reduced_motion='reduce')
        page.get_by_role('button', name='Show the end').wait_for()
        page.clock.run_for(PAUSE_OBSERVATION_MS)
        self.assertEqual(page.inner_text(PLAY), 'Show the end')
        self.assertEqual(page.input_value(SCRUB), paused)
        page.press(SCRUB, 'End')
        self.assertEqual(page.inner_text(PLAY), 'Show the start')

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
        page.click(PLAY)
        page.clock.run_for(PLAY_BEFORE_PAUSE_MS)
        page.click(PLAY)
        paused = int(page.input_value(scrub))
        drive_ms = figures.COMMANDS[figures.EXAMPLES[0].command].duration * MILLISECONDS_PER_SECOND
        sample_ms = drive_ms / LAST_SAMPLE
        elapsed_min = PLAY_BEFORE_PAUSE_MS - 2 * FRAME_INTERVAL_LIMIT_MS
        self.assertGreaterEqual(paused, math.floor(elapsed_min / sample_ms))
        self.assertLessEqual(paused, math.floor(PLAY_BEFORE_PAUSE_MS / sample_ms))
        page.clock.run_for(PAUSE_OBSERVATION_MS)
        self.assertEqual(int(page.input_value(scrub)), paused)
        page.click(PLAY)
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

    def assert_reset_keeps_drive(self, selector: str, expected: figures.Settings) -> None:
        """Check all five values and the selected drive after a reset."""
        page = self.open_live_figure().page
        open_settings(page)
        page.select_option(ROBOT, 'diffbot')
        page.click(ARC_BUTTON)
        set_all_sliders(page, OTHER_SETTINGS)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assertEqual(shown_settings(page), OTHER_SETTINGS)
        page.click(selector)
        self.assertEqual(shown_settings(page), expected)
        self.assertEqual(page.input_value(ROBOT), 'diffbot')
        self.assertEqual(page.input_value(SCRUB), str(MIDDLE_SAMPLE))
        self.assertEqual(page.get_attribute(ARC_BUTTON, 'aria-pressed'), 'true')
        self.assertEqual(page.inner_text(PLAY), 'Play')

    def test_reset_to_the_example_restores_all_five_example_values_on_diffbot(self) -> None:
        self.assert_reset_keeps_drive(RESET_EXAMPLE, figures.EXAMPLES[0].settings)

    def test_reset_to_the_robot_restores_all_five_nominal_values_on_diffbot(self) -> None:
        self.assert_reset_keeps_drive(RESET_ROBOT, figures.DEFAULT_SETTINGS)

    def test_a_robot_change_keeps_five_custom_values_on_the_same_arc(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        page.click(ARC_BUTTON)
        set_all_sliders(page, OTHER_SETTINGS)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.select_option(ROBOT, 'diffbot')
        self.assertEqual(shown_settings(page), OTHER_SETTINGS)
        self.assertEqual(page.get_attribute(ARC_BUTTON, 'aria-pressed'), 'true')
        self.assertEqual(page.input_value(SCRUB), str(MIDDLE_SAMPLE))
        self.assertEqual(page.inner_text(PLAY), 'Play')

    def test_a_double_click_resets_only_the_selected_slider(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        set_all_sliders(page, OTHER_SETTINGS)
        page.dblclick(f'#{slider_for("radius_percent").element_id}')
        expected = OTHER_SETTINGS._replace(radius_percent=figures.DEFAULT_SETTINGS.radius_percent)
        self.assertEqual(shown_settings(page), expected)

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

    def test_the_question_and_wrapped_list_compare_only_changed_values(self) -> None:
        for size in (SMALL_PHONE, PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(**size).page
                open_settings(page)
                page.select_option(ROBOT, 'diffbot')
                changes = f'{FIGURE} .ix-changes'
                self.assertFalse(page.is_visible(changes))
                smaller_radius = 90
                set_slider(page, slider_for('radius_percent'), smaller_radius)
                for command in figures.CommandKind:
                    page.click(f'{FIGURE} [data-command="{command.value}"]')
                    self.assertIn('Configured wheel radius 90 % (the example: 110 %)',
                                  page.inner_text(CUSTOM))
                    self.assertIn('How do the three views compare', page.inner_text(CUSTOM))
                    self.assertNotIn('too big', live_region_text(page))
                    self.assertEqual(page.eval_on_selector_all(f'{FIGURE} .ix-question',
                                                               VISIBLE_COUNT), 0)
                set_all_sliders(page, OTHER_SETTINGS)
                self.assertIn('5 changes', page.inner_text(CUSTOM))
                self.assertIn('below the sliders', page.inner_text(CUSTOM))
                text = page.inner_text(changes)
                self.assertNotIn('Remo', text)
                for slider in figures.CONFIGURATION_SLIDERS + figures.WHAT_IF_SLIDERS:
                    other = getattr(OTHER_SETTINGS, slider.setting)
                    own = getattr(figures.EXAMPLES[0].settings, slider.setting)
                    self.assertIn(f'{other} {slider.unit} (the example: {own} {slider.unit})',
                                  text)
                self.assertTrue(page.eval_on_selector(changes, VISIBLE_BOX))
                self.assertEqual(page.eval_on_selector_all(changes, CUT_CELLS), [])
                page.press(f'{FIGURE} .ix-settings > summary', 'Enter')
                self.assertEqual(page.inner_text(SETUP), 'Your values on DiffBot')
                self.assertTrue(page.is_visible(CUSTOM))


class TestLayout(MotionLabPageCase):
    """Layout in the interactive figure."""

    def test_drawing_and_controls_stay_put_as_results_appear_and_disappear(self) -> None:
        desktop = {'width': 1440, 'height': WINDOW_HEIGHT_PX}
        for size in (SMALL_PHONE, PHONE, desktop):
            page = self.open_live_figure(**size).page
            open_settings(page)
            for enlarged in ([False, True] if size == desktop else [False]):
                if enlarged:
                    page.click(f'{FIGURE} .ix-enlarge')
                # A control that this layout hides has no place to keep
                positions = """figure => Array.from(
                    figure.querySelectorAll('.ix-plot, input, button, select')).filter(
                    element => element.getClientRects().length > 0).map(element => {
                        const pane = element.closest('.ix-side, .ix-stage');
                        const box = element.getBoundingClientRect();
                        return [box.x, box.y + window.scrollY + pane.scrollTop];
                    })"""
                before = page.eval_on_selector(FIGURE, positions)
                for sample in (LAST_SAMPLE, MIDDLE_SAMPLE):
                    set_scrubber_step(page, sample)
                    for settings in (OTHER_SETTINGS, figures.EXAMPLES[0].settings):
                        set_all_sliders(page, settings)
                        visible = sample == LAST_SAMPLE or settings == figures.EXAMPLES[0].settings
                        self.assertEqual(page.is_visible(SUMMARY), visible)
                        self.assertEqual(page.eval_on_selector(FIGURE, positions), before,
                                         f'{size}, enlarged={enlarged}, sample={sample}')

    def test_dragging_through_the_example_as_playback_ends_does_not_finish_it(self) -> None:
        for size in (SMALL_PHONE, PHONE):
            page = self.open_live_figure(**size).page
            open_settings(page)
            page.click(RESET_ROBOT)
            page.clock.install(time=0)
            page.clock.pause_at(CLOCK_STANDS_AT_MS)
            page.click(PLAY)
            radius = page.locator(f'#{slider_for("radius_percent").element_id}')
            radius.evaluate(
                'input => input.scrollIntoView({block: "center", behavior: "instant"})')
            box = radius.bounding_box()
            if box is None:
                raise AssertionError('the radius slider has no box')
            middle = box['y'] + box['height'] / 2
            page.mouse.move(box['x'] + box['width'] / 2, middle)
            page.mouse.down()
            # Approach 110 % from the left on the native track, allowing for the thumb width.
            for percent in range(65, 81):
                page.mouse.move(box['x'] + box['width'] * percent / 100, middle)
                if radius.input_value() == '110':
                    break
            self.assertEqual(radius.input_value(), '110')
            page.clock.run_for(FORWARD_DURATION_MS + RESUME_OBSERVATION_MS)
            self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
            self.assertFalse(page.is_visible(ANSWER))
            page.mouse.move(box['x'] + box['width'] - 1, middle)
            page.mouse.up()
            self.assertEqual(radius.input_value(), '120')
            self.assertTrue(page.is_visible(SUMMARY))
            self.assertEqual(radius.bounding_box(), box)
            page.click(f'{FIGURE} .ix-next')
            page.click(f'{FIGURE} .ix-previous')
            self.assertEqual(page.input_value(SCRUB), '0')
            self.assertFalse(page.is_visible(ANSWER))

    def test_table_cells_show_their_whole_text(self) -> None:
        # The offset turn includes a negative displacement in the left column.
        for size in ({'width': 1440, 'height': 900}, {'width': 1024, 'height': 800},
                     {'width': 768, 'height': 900}, {'width': 660, 'height': 900},
                     PHONE, SMALL_PHONE):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(reduced_motion='reduce', **size).page
                page.click(PLAY)
                self.assert_tables_cut_no_cell(page, figures.CommandKind.FORWARD)
                open_example(page, 'offset')
                page.click(PLAY)
                true_pose = next(row for row in shown_motion_rows(page)
                                 if row.view == 'true pose (model)')
                expected_left = '−0.020 m'
                self.assertEqual(true_pose.left, expected_left)
                self.assert_tables_cut_no_cell(page, figures.CommandKind.TURN)

    def test_slider_help_meets_text_contrast_in_both_themes_and_the_dialog(self) -> None:
        minimum_contrast = 4.5
        contrast = """elements => elements.map(element => {
            const channels = color => color.match(/[0-9.]+/g).map(Number);
            const luminance = rgb => {
                const [red, green, blue] = rgb.map(value => value / 255)
                    .map(c => c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
                return 0.2126 * red + 0.7152 * green + 0.0722 * blue;
            };
            const style = getComputedStyle(element);
            const ink = channels(style.color);
            const alpha = (ink[3] ?? 1) * Number(style.opacity);
            let surface = element;
            while (getComputedStyle(surface).backgroundColor === 'rgba(0, 0, 0, 0)') {
                surface = surface.parentElement;
            }
            const paper = channels(getComputedStyle(surface).backgroundColor);
            const background = luminance(paper);
            const text = luminance(ink.map((c, i) => alpha * c + (1 - alpha) * paper[i]));
            return (Math.max(text, background) + 0.05) / (Math.min(text, background) + 0.05);
        })"""
        for theme, scheme in (('light', 'default'), ('dark', 'slate')):
            page = self.open_live_figure(width=1440, color_scheme=theme).page
            page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
            open_settings(page)
            for enlarged in (False, True):
                if enlarged:
                    page.click(f'{FIGURE} .ix-enlarge')
                help_text = page.locator(f'{FIGURE} .ix-control small:visible')
                ratios = help_text.evaluate_all(contrast)
                self.assertEqual(len(ratios), len(figures.Settings._fields))
                self.assertGreaterEqual(min(ratios), minimum_contrast, (theme, enlarged))

    def test_header_check_rejects_headings_hidden_by_the_viewport_or_a_container(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(PLAY)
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
        page.click(PLAY)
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
            page.click(PLAY)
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
        page.click(PLAY)
        page.click(f'{FIGURE} .ix-enlarge')
        parts = ('.ix-current .ix-question.ix-drive', '.ix-plot', '.ix-playbar',
                 '.ix-shown-answer', '.ix-summary',
                 f"#{slider_for('radius_percent').element_id}",
                 '.ix-check-rows tr:last-child')
        self.assertEqual(page.evaluate(OUTSIDE_WINDOW, [FIGURE, list(parts)]), [])

    def test_keyboard_reaches_the_last_check_and_back_keeps_open_settings(self) -> None:
        page = self.open_live_figure(width=1440, height=WINDOW_HEIGHT_PX).page
        page.press(f'{FIGURE} .ix-settings summary', 'Enter')
        page.press(ROBOT, 'ArrowDown')
        self.assertEqual(page.input_value(ROBOT), 'diffbot')
        page.press(SCRUB, 'End')
        enlarge = f'{FIGURE} .ix-enlarge'
        page.press(enlarge, 'Enter')
        side = page.locator(f'{FIGURE} .ix-side')
        self.assertEqual(side.get_attribute('tabindex'), '0')
        side.press('End')
        page.wait_for_function("""() => {
            const pane = document.querySelector('.ix-side');
            return pane.scrollTop + pane.clientHeight >= pane.scrollHeight - 1;
        }""")
        self.assertTrue(page.eval_on_selector(f'{FIGURE} .ix-check-rows tr:last-child',
                                              VISIBLE_BOX))
        page.press(enlarge, 'Enter')
        self.assertTrue(page.is_visible(ROBOT))
        self.assertEqual(page.input_value(ROBOT), 'diffbot')
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.eval_on_selector(enlarge, HAS_FOCUS))

    def test_enlarged_figure_cuts_no_table_cell(self) -> None:
        # Enlarged on a 1440 px screen, the tables sit in the narrower right-hand column
        page = self.open_live_figure(reduced_motion='reduce', width=1440, height=900).page
        page.click(PLAY)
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
        drive = figures.example_drive(REMO, example)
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
            drive = figures.example_drive(REMO, example, kind)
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
        end = figures.example_drive(REMO, example)
        at_start = self.open_live_figure().page.evaluate(DESCRIPTION, FIGURE)
        for value in (end.odometry.forward, end.model.forward):
            self.assertNotIn(shown_decimal(value), at_start)

    def test_the_live_region_contains_the_new_question_then_the_first_answer(self) -> None:
        page = self.open_live_figure().page
        page.click(f'{FIGURE} .ix-next')
        example = figures.EXAMPLES[1]
        prompt = expected_prompt(example, example.command)
        self.assertEqual(live_region_text(page),
                         f'Example 2 of {len(figures.EXAMPLES)}. Example values on Remo.'
                         f' {prompt.question}')
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertEqual(live_region_text(page), f'Remo at 3.00 s. {prompt.answer}')

    def test_the_live_region_announces_one_result_and_no_intermediate_samples(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        page.click(RESET_ROBOT)
        self.assertEqual(page.locator(f'{FIGURE} output:not([aria-hidden="true"])').count(), 0)
        page.eval_on_selector(f'{FIGURE} .ix-announce', """region => {
            window.messages = [];
            new MutationObserver(records => records.forEach(record => {
                if (record.addedNodes.length) window.messages.push(region.textContent);
            })).observe(region, {childList: true});
        }""")
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        page.click(PLAY)
        page.clock.run_for(PLAY_BEFORE_PAUSE_MS)
        self.assertEqual(page.evaluate('window.messages'), [])
        page.clock.run_for(FORWARD_DURATION_MS)
        self.assertEqual(page.evaluate('window.messages'), [
            'At 3.00 s. Remo, drive 0.6 m. The odometry reports 0.600 m. In the model,'
            ' the robot drives 0.600 m. 7 of 7 checks pass.'])
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assertIn('Your values on Remo', live_region_text(page))
        self.assertNotIn('checks pass', live_region_text(page))

    def test_a_reset_replaces_an_immediate_or_settled_custom_summary_with_the_answer(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        open_settings(page)
        page.click(RESET_ROBOT)
        page.click(PLAY)
        page.clock.install(time=0)
        page.clock.pause_at(CLOCK_STANDS_AT_MS)
        for wait_ms in (0, SETTLE_MS):
            if wait_ms:
                page.click(RESET_ROBOT)
                page.clock.run_for(wait_ms)
                self.assertIn('7 of 7 checks pass.', live_region_text(page))
            page.click(RESET_EXAMPLE)
            page.clock.run_for(SETTLE_MS)
            self.assertEqual(live_region_text(page), page.inner_text(ANSWER))
            self.assertIn('0.545 m', live_region_text(page))

    def test_resets_dim_at_their_target_and_keep_focus_on_repeated_activation(self) -> None:
        page = self.open_live_figure().page
        open_settings(page)
        self.assertEqual(page.get_attribute(RESET_EXAMPLE, 'aria-disabled'), 'true')
        for button, label in ((RESET_ROBOT, "Reset to the robot's values"),
                              (RESET_EXAMPLE, 'Reset to the example')):
            self.assertEqual(page.inner_text(button), label)
            self.assertEqual(page.get_attribute(button, 'aria-disabled'), 'false')
            page.press(button, 'Enter')
            self.assertEqual(page.get_attribute(button, 'aria-disabled'), 'true')
            self.assertLess(page.eval_on_selector(button, 'b => +getComputedStyle(b).opacity'), 1)
            before = shown_settings(page)
            page.keyboard.press('Space')
            self.assertEqual(shown_settings(page), before)
            self.assertTrue(page.eval_on_selector(button, HAS_FOCUS))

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
        page.click(PLAY)
        page.click(ARC_BUTTON)
        self.assertEqual(page.eval_on_selector_all(f'{FIGURE} [data-command]', PRESSED_COMMANDS),
                         [ARC.value])
        questions = f'{FIGURE} .ix-current .ix-question'
        self.assertEqual(page.eval_on_selector_all(questions, VISIBLE_DRIVES), [ARC.value])
        self.assertEqual(html_text(page.inner_text(f'{questions}[data-drive="{ARC.value}"]')),
                         expected_prompt(example, ARC).question)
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
            'At 3.00 s. Remo, drive 0.6 m along an arc while turning 1.5 rad.'
            ' The odometry reports 0.399 m'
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
        chord_middle = [(start + end) / 2 for start, end in zip(drawn[0], drawn[-1])]
        distance = math.dist(drawn[MIDDLE_SAMPLE], chord_middle)
        self.assertGreater(distance, DRAWN_ROUNDING)

    def assert_path_ends_at_marker(
        self, page: Page, view: figures.DrawingView, end: figures.PixelPoint
    ) -> None:
        """Compare a path's last point with its dot or diamond."""
        symbol = '.ix-diamond' if view is figures.DrawingView.AXLE else '.ix-dot'
        marker = page.locator(f'{FIGURE} .ix-live-plot .ix-model {symbol}')
        self.assertTrue(marker.is_visible())
        center = marker.evaluate("""marker => {
            const box = marker.getBBox();
            return {x: box.x + box.width / 2, y: box.y + box.height / 2};
        }""")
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
            self.assert_path_ends_at_marker(page, view, drawn[-1])
            if view is figures.DrawingView.AXLE:
                self.assert_axle_dots_on_top(path)

    def test_the_arcs_markers_follow_the_curve_that_the_scripts_model_computes(self) -> None:
        for key in ('radius', 'offset'):
            with self.subTest(example=key):
                page = self.open_live_figure().page
                example = open_example(page, key)
                drive = figures.example_drive(REMO, example, ARC)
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
            f'Example 1 of {len(figures.EXAMPLES)}. Example values on Remo.'
            f' {expected_prompt(example, ARC).question}'
            f' {html_text(figures.NO_CHECKS_HINT)}',
        )

    def test_the_live_region_contains_the_turn_question_without_the_arc_hint(self) -> None:
        example = figures.EXAMPLES[0]
        other = figures.OTHER_TEST_COMMAND[example.command]
        values = figures.example_text_values(REMO, example, other)
        question = html_text(example.other_prompt.question.format(**values))
        page = self.open_live_figure().page
        page.click(f'{FIGURE} [data-command="{other.value}"]')
        self.assertEqual(live_region_text(page),
                         f'Example 1 of {len(figures.EXAMPLES)}. Example values on Remo.'
                         f' {question}')

    def test_contact_answers_follow_the_robot_on_the_turn_and_arc_at_the_end(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        open_settings(page)
        open_example(page, 'contact')
        for command in ('turn', 'arc'):
            page.click(f'{FIGURE} [data-command="{command}"]')
            page.press(PLAY, 'Enter')
            self.assertTrue(page.eval_on_selector(PLAY, HAS_FOCUS))
            for robot in ('DiffBot', 'Remo'):
                angle = '1.270 rad' if robot == 'DiffBot' else '1.278 rad'
                gap = '6.5 cm' if robot == 'DiffBot' else '6.3 cm'
                page.select_option(ROBOT, robot.lower())
                answer = page.inner_text(ANSWER)
                self.assertIn(f'{robot} at 3.00 s.', answer)
                self.assertIn(angle, answer)
                self.assertEqual(shown_motion_rows(page)[-1].turned, angle)
                self.assertIn(answer, live_region_text(page))
                if command == 'arc':
                    self.assertIn(gap, answer)
                    self.assertIn('no test checks', live_region_text(page))
                else:
                    self.assertEqual(shown_check_rows(page)[-1].result, FAILS)

    def test_play_jumps_to_the_arcs_end_without_animation_with_reduced_motion(self) -> None:
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(REMO, example, ARC)
        page = self.open_live_figure(reduced_motion='reduce').page
        page.click(ARC_BUTTON)
        page.click(PLAY)
        self.assertEqual(page.input_value(f'{FIGURE} .ix-scrub'), str(LAST_SAMPLE))
        self.assertEqual(page.inner_text(PLAY), 'Show the start')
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
        page.click(PLAY)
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

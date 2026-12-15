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
from playwright.sync_api import CDPSession
from playwright.sync_api import ConsoleMessage
from playwright.sync_api import Error as PlaywrightError
from playwright.sync_api import Locator
from playwright.sync_api import Page
from playwright.sync_api import Request

REMO = figures.ROBOTS[figures.EXAMPLE_ROBOT]
# The configured wheel radius that ends the forward drive on the lower boundary of its check:
# 0.6 m / 1.2 = 0.5 m
BOUNDARY_RADIUS_PERCENT = 120
CONTACT_PERCENT = 40
# The motion table's rows, in its order: a drive's three views
MOTION_TABLE_VIEWS = (
    figures.DrawingView.COMMAND, figures.DrawingView.ODOMETRY, figures.DrawingView.MODEL,
)
PAGE = '/development/simulation-test/'
GUIDE = '/development/interactive-figures/'
FIGURE = 'figure[data-ix="motion-lab"]'
ROBOTS = f'{FIGURE} [data-robot-key]'
SELECTED_ROBOT = f'{ROBOTS}[aria-pressed="true"]'
RESET_EXAMPLE = f'{FIGURE} .ix-stepper .ix-reset'
RESET_ROBOT = f'{FIGURE} .ix-settings .ix-reset'
SCRUB = f'{FIGURE} .ix-scrub'
PLAY = f'{FIGURE} .ix-play'
ANSWER = f'{FIGURE} .ix-shown-answer'
SUMMARY = f'{FIGURE} .ix-summary'
READINGS = f'{FIGURE} .ix-readings'
SETUP = f'{FIGURE} .ix-setup'
CUSTOM = f'{FIGURE} .ix-custom'
HINT = f'{FIGURE} .ix-hint'
DISCLOSURE = f'{FIGURE} .ix-settings > summary'
ENLARGE = f'{FIGURE} .ix-enlarge'
PLOT = f'{FIGURE} .ix-plot'
ARC = figures.CommandKind.ARC
COMMANDS = f'{FIGURE} button[data-drive]'
ARC_BUTTON = f'{FIGURE} button[data-drive="{ARC.value}"]'
FORWARD_BUTTON = f'{FIGURE} button[data-drive="{figures.CommandKind.FORWARD.value}"]'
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
# Group the SVG coordinates by robot and shape.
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
# The number of parts that a reader sees: displayed, and not hidden by CSS visibility either
VISIBLE_COUNT = """parts => parts.filter(
    (part) => part.checkVisibility({ visibilityProperty: true, opacityProperty: true })).length"""
# Compare text with its surface, or a border or rail with its surroundings.
CONTROL_CONTRAST = """(elements, property) => {
    const rgbChannels = color => color.match(/[0-9.]+/g).map(Number);
    const linear = channel => channel <= 0.04045
        ? channel / 12.92 : ((channel + 0.055) / 1.055) ** 2.4;
    function luminance(rgb) {
        const [red, green, blue] = rgb.map(channel => linear(channel / 255));
        return 0.2126 * red + 0.7152 * green + 0.0722 * blue;
    }
    function composite(ink, surface, opacity) {
        const front = ink[3] ?? 1, back = (1 - front) * (surface[3] ?? 1);
        const alpha = front + back;
        const rgb = ink.slice(0, 3).map((channel, index) =>
            (front * channel + back * surface[index]) / (alpha || 1));
        return [...rgb, alpha * opacity];
    }
    function contrast(element) {
        const own = getComputedStyle(element);
        let ink = rgbChannels(own[property]), paper = [0, 0, 0, 0];
        const textColor = property === 'color';
        if (!textColor) ink = composite(ink, paper, Number(own.opacity));
        const surfaceNode = textColor ? element : element.parentElement;
        for (let node = surfaceNode; node; node = node.parentElement) {
            const style = getComputedStyle(node), surface = rgbChannels(style.backgroundColor);
            ink = composite(ink, surface, Number(style.opacity));
            paper = composite(paper, surface, Number(style.opacity));
        }
        const background = luminance(paper), text = luminance(ink);
        return (Math.max(text, background) + 0.05) / (Math.min(text, background) + 0.05);
    }
    return elements.map(contrast);
}"""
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
    .map((button) => button.dataset.drive)"""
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
FRAME_MARGIN_MS = 2 * 20
# A quiet interval in which a stale announcement would overwrite the new one.
SETTLE_MS = 1000
FORWARD_DURATION_MS = int(figures.COMMANDS[figures.CommandKind.FORWARD].duration * 1000)
SAMPLE_MS = FORWARD_DURATION_MS / LAST_SAMPLE
RADIUS = next(slider for slider in figures.CONFIGURATION_SLIDERS
              if slider.setting == figures.Setting.RADIUS)
RADIUS_INPUT = f'#{RADIUS.element_id}'
PRESET_RADIUS = figures.EXAMPLES[0].settings.radius_percent
CUSTOM_RADIUS = 105
PREVIEW_RADIUS = 108
# One pointer for single-press replays interrupted between input and change.
SINGLE_TOUCH = {'pointerId': 1, 'pointerType': 'touch', 'isPrimary': True}
SMALL_RADIUS = 95
NEAR_LIMIT = figures.Settings(radius_percent=95, tracking_percent=96)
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
DESKTOP = {'width': 1440, 'height': WINDOW_HEIGHT_PX}
COLOR_SCHEMES = {'light': 'default', 'dark': 'slate'}
SHORT_DIALOG = {'width': DESKTOP['width'], 'height': 360}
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
    """A robot's selected example and command on the page and the Python prediction."""

    page: Page
    robot: figures.Robot
    example: figures.Example
    kind: figures.CommandKind
    drive: figures.Drive

    @property
    def name(self) -> str:
        """Return the robot, example and command for an assertion's message."""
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


MARKER_CENTER = """marker => {
    const box = marker.getBBox();
    return {x: box.x + box.width / 2, y: box.y + box.height / 2};
}"""
VISIBLE_STROKE = """line => {
    const style = getComputedStyle(line);
    return line.checkVisibility({visibilityProperty: true, opacityProperty: true})
        && line.getTotalLength() > 0 && parseFloat(style.strokeWidth) > 0
        && style.stroke !== 'none' && !/^rgba.*?, 0[)]$/.test(style.stroke)
        && parseFloat(style.strokeOpacity) > 0 && style.clipPath === 'none';
}"""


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
    plot = page.locator(f'{FIGURE} .ix-live-plot')
    ring = plot.locator('.ix-odometry .ix-ring').evaluate(MARKER_CENTER)
    dot = plot.locator('.ix-model .ix-dot').evaluate(MARKER_CENTER)
    return MarkerCenters(odometry=figures.PixelPoint(**ring), model=figures.PixelPoint(**dot))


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
        f' {shown_decimal(model.turned)} rad. The origin of base_footprint is'
        f' {shown_decimal(distance)} m from its start.'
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


def observe_messages(page: Page) -> None:
    """Record each addition to the live region, ignoring removals of old text."""
    page.eval_on_selector(f'{FIGURE} .ix-announce', """region => {
        window.messages = [];
        new MutationObserver(records => records.forEach(record => {
            for (const node of record.addedNodes) window.messages.push(node.textContent);
        })).observe(region, {childList: true});
    }""")


def observe_radius_events(page: Page) -> None:
    """Record the radius slider's pointer and value events from this point on."""
    page.locator(RADIUS_INPUT).evaluate("""input => {
        window.radiusEvents = [];
        for (const type of ['pointerdown', 'pointerup', 'pointercancel', 'input', 'change']) {
            input.addEventListener(type, event => {
                const finger = event instanceof PointerEvent
                    ? (event.isPrimary ? 'first' : 'second') : '';
                window.radiusEvents.push([type, finger, input.valueAsNumber]);
            });
        }
    }""")


def simulate_page_return(page: Page) -> None:
    """Simulate hiding and showing the page while a slider is held."""
    page.evaluate("""() => {
        Object.defineProperty(document, 'hidden', {configurable: true, value: true});
        document.dispatchEvent(new Event('visibilitychange'));
        delete document.hidden;
        document.dispatchEvent(new Event('visibilitychange'));
    }""")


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


def robot_button(key: str) -> str:
    """Return the selector for one of the two robot buttons."""
    return f'{FIGURE} [data-robot-key="{key}"]'


def open_settings(page: Page) -> None:
    """Open the settings disclosure by setting its open property."""
    page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => { details.open = true; }')


def pause_clock(page: Page) -> None:
    """Hold the clock still until the test advances it."""
    page.clock.install(time=0)
    page.clock.pause_at(CLOCK_STANDS_AT_MS)


def set_slider(page: Page, slider: figures.Slider, value: int) -> None:
    """Commit a value on the range control with Playwright’s input and change events."""
    page.fill(f'#{slider.element_id}', str(value))


def preview_radius(radius: Locator, percent: int) -> None:
    """Move the radius slider without committing the value."""
    radius.evaluate('(input, value) => input.value = value', percent)
    radius.dispatch_event('input')


class TouchPoint(NamedTuple):
    """A DevTools touch point in viewport pixels."""

    finger: int
    x: float
    y: float


class RadiusDrag:
    """Drag the native thumb and let Chromium dispatch the pointer, input and change events."""

    def __init__(self, page: Page) -> None:
        """Locate the thumb and its path in the viewport."""
        self.session: CDPSession = page.context.new_cdp_session(page)
        radius = page.locator(RADIUS_INPUT)
        radius.evaluate('input => input.scrollIntoView({block: "center", behavior: "instant"})')
        rail = radius.evaluate("""input => {
            const rail = input.closest('.ix-slider').querySelector('.ix-rail');
            return rail.getBoundingClientRect().toJSON();
        }""")
        self.left = rail['left']
        self.width = rail['width']
        self.moving = TouchPoint(finger=1, x=self.position(int(radius.input_value())),
                                 y=rail['top'] + rail['height'] / 2)

    def position(self, percent: int) -> float:
        """Return the thumb center at this percentage along the rail."""
        fraction = (percent - RADIUS.lowest) / (RADIUS.highest - RADIUS.lowest)
        return self.left + self.width * fraction

    def send(self, event: str, *points: TouchPoint) -> None:
        """Send active points on start or move, the lifted point on end, or cancel all."""
        self.session.send('Input.dispatchTouchEvent', {
            'type': event,
            'touchPoints': [{'id': point.finger, 'x': point.x, 'y': point.y} for point in points],
        })

    def start(self, percent: int) -> None:
        """Press the thumb and drag to the requested radius."""
        self.send('touchStart', self.moving)
        self.move(percent)

    def move(self, percent: int) -> None:
        """Move the first finger in small steps to the target radius."""
        moves = 6
        start = self.moving.x
        distance = self.position(percent) - start
        for step in range(1, moves + 1):
            self.moving = self.moving._replace(x=start + distance * step / moves)
            self.send('touchMove', self.moving)

    def add_stationary_finger(self) -> TouchPoint:
        """Place a second finger beside the first on the same thumb."""
        offset_px = 1
        stationary = self.moving._replace(finger=2, x=self.moving.x + offset_px)
        self.send('touchStart', self.moving, stationary)
        return stationary


def start_radius_drag(page: Page, target: int) -> RadiusDrag:
    """Drag the radius thumb to the target and leave the finger down."""
    drag = RadiusDrag(page)
    drag.start(target)
    return drag


def press_radius_thumb_with_mouse(page: Page, thumb: TouchPoint) -> float:
    """Hold the mouse beside the touch point on the thumb and return its x coordinate."""
    offset_px = 2
    mouse_x = thumb.x + offset_px
    page.mouse.move(mouse_x, thumb.y)
    page.mouse.down()
    return mouse_x


def set_scrubber_step(page: Page, steps: int) -> None:
    """Select a sample on the time slider and dispatch its input event."""
    page.fill(SCRUB, str(steps))


def move_time_keeping_focus(page: Page, steps: int) -> None:
    """Move the time slider as playback does, without taking the focus from a held slider.

    Focusing the time slider would blur the held slider. Chromium confirms a changed range on blur.
    """
    page.locator(SCRUB).evaluate("""(input, steps) => {
        input.value = steps;
        input.dispatchEvent(new Event('input', {bubbles: true}));
    }""", steps)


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

    def editable_page(self, **options: Any) -> Page:
        """Open the figure with settings visible."""
        page = self.open_live_figure(**options).page
        open_settings(page)
        return page

    def assert_pending_straight_preset_at_end(self, page: Page) -> None:
        """Check the release cue and visible tables for a held straight-drive preset."""
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(HINT))
        self.assertEqual(page.inner_text(HINT), 'Release the slider to see the answer.')
        self.assertEqual(live_region_text(page), '')
        self.assertFalse(page.is_visible(ANSWER))
        for part in (SUMMARY, MOTION_TABLE.selector, f'{FIGURE} .ix-checks'):
            self.assertTrue(page.is_visible(part), part)

    def example_commands(self) -> Iterator[ShownDrive]:
        """Visit each command on a fresh page per robot, without resetting between commands."""
        for key, robot in figures.ROBOTS.items():
            page = self.editable_page(reduced_motion='reduce')
            page.click(robot_button(key))
            for index, example in enumerate(figures.EXAMPLES):
                if index:
                    page.click(f'{FIGURE} .ix-next')
                for kind in figures.example_drive_kinds(example):
                    page.click(f'{FIGURE} button[data-drive="{kind.value}"]')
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

    def assert_sample_time(self, page: Page, kind: figures.CommandKind, sample: int) -> None:
        """Check the visible time and the time slider's value and readings."""
        duration = figures.COMMANDS[kind].duration
        elapsed = duration * sample / LAST_SAMPLE
        time = f'{elapsed:.2f} s of {duration:.2f} s'
        self.assertEqual(page.input_value(SCRUB), str(sample))
        readings = page.text_content(READINGS)
        self.assertTrue(readings and page.is_visible(READINGS))
        self.assertEqual(page.get_attribute(SCRUB, 'aria-valuetext'),
                         f'{elapsed:.2f} of {duration:.2f} seconds. {readings}')
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-time'), time)

    def assert_drawing_shows_sample(
        self, page: Page, drive: figures.Drive, kind: figures.CommandKind, sample: int
    ) -> None:
        """Check the time and the drawing's description for the same sample."""
        self.assert_sample_time(page, kind, sample)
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

    def test_back_to_a_reloaded_figure_opens_the_first_example_at_the_start(self) -> None:
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(REMO, example)
        inputs = figures.model_inputs(REMO, example.settings)
        for edited in (False, True):
            with self.subTest(edited=edited):
                page = self.open_live_figure().page
                open_example(page, 'offset')
                if edited:
                    open_settings(page)
                    set_all_sliders(page, OTHER_SETTINGS)
                    page.press(SCRUB, 'End')
                # Playwright disables Chromium's back/forward cache. A new navigation entry
                # distinguishes a reload from a return to the original document in memory.
                page.goto(self.base + GUIDE)
                page.go_back()
                page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=START_TIMEOUT_MS)
                navigation = page.evaluate("performance.getEntriesByType('navigation')[0].type")
                self.assertEqual(navigation, 'back_forward')
                self.assertEqual(shown_settings(page), example.settings)
                for name, value in example.settings._asdict().items():
                    slider = slider_for(name)
                    label = page.text_content(f'output[for="{slider.element_id}"]') or ''
                    spoken = page.get_attribute(f'#{slider.element_id}', 'aria-valuetext') or ''
                    self.assertEqual(label.split(' · ')[0], f'{value} {slider.unit}')
                    self.assertEqual(spoken.split()[0], str(value))
                self.assert_drawing_shows_sample(page, drive, example.command, FIRST_SAMPLE)
                markers = expected_marker_centers(page, drive, inputs, FIRST_SAMPLE)
                self.assert_markers_at(page, markers, 'after Back')
                self.assertFalse(page.is_visible(ANSWER))
                page.press(SCRUB, 'End')
                self.assertIn(expected_prompt(example, example.command).answer,
                              html_text(page.inner_text(ANSWER)))

    def guide_page(self) -> Page:
        """Open the guide without requiring the motion script."""
        opened = open_page(self.browser, self.base, GUIDE)
        self.addCleanup(opened.context.close)
        return opened.page

    def test_the_guide_lists_the_steps_in_the_flow_diagrams_order(self) -> None:
        page = self.guide_page()
        step_count = 5
        self.assertTrue(page.is_visible('figure.ifb-figure'))
        labels = page.locator('figure.ifb-figure .step-label').all_text_contents()
        steps = page.locator('figure.ifb-figure + ol > li > strong:first-child').all_inner_texts()
        self.assertEqual(len(labels), step_count)
        self.assertEqual(steps, [f'{label}:' for label in labels])

    def test_the_guide_omits_the_motion_module_and_stylesheet_tags(self) -> None:
        page = self.guide_page()
        self.assertEqual(page.locator('script[src$="/motion-lab.js"]').count(), 0)
        self.assertEqual(page.locator('link[href$="/interactive.css"]').count(), 0)

    def test_live_drawing_replaces_the_static_one_once_the_figure_started(self) -> None:
        page = self.open_live_figure().page
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-static'))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-live-plot'))

    def test_the_command_buttons_show_the_three_commands(self) -> None:
        page = self.open_live_figure().page
        group = page.locator(FIGURE).get_by_role('group', name='Drive', exact=True)
        self.assertEqual(group.locator('button[data-drive]').all_inner_texts(),
                         ['0.6 m straight', '1.5 rad turn', 'arc'])

    def test_only_the_play_bar_shows_a_play_button(self) -> None:
        page = self.open_live_figure().page
        figure = page.locator(FIGURE)
        play = figure.get_by_role('button', name='Play', exact=True)
        self.assertEqual(play.count(), 1)
        self.assertTrue(play.locator('.ix-icon-play').is_visible())
        self.assertFalse(play.locator('.ix-icon-pause').is_visible())
        self.assertTrue(figure.locator('.ix-player .ix-playbar .ix-play').is_visible())
        for obsolete in ('Play the example', 'Show what happens'):
            self.assertEqual(figure.get_by_role('button', name=obsolete).count(), 0)

    def assert_static_grid(self, drawing: Locator) -> None:
        """Check that the fallback grid has a visible line."""
        self.assertTrue(drawing.locator('.ix-grid line').first.evaluate(VISIBLE_STROKE))

    def assert_static_markers(self, drawing: Locator) -> None:
        """Check the strokes of the cross and ring and the fill of the dot."""
        for part in ('.ix-cross', '.ix-ring'):
            self.assertTrue(drawing.locator(part).first.evaluate(VISIBLE_STROKE), part)
        dot = drawing.locator('.ix-dot')
        self.assertTrue(dot.is_visible())
        self.assertNotEqual(dot.evaluate('dot => getComputedStyle(dot).fill'), 'none')

    def assert_static_paths(self, drawing: Locator) -> None:
        """Check the three paths and the distinct widths of their strokes."""
        for part in ('.ix-path.ix-command', '.ix-path.ix-model', '.ix-path.ix-odometry'):
            self.assertTrue(drawing.locator(part).first.evaluate(VISIBLE_STROKE), part)
        widths = drawing.locator('.ix-path').evaluate_all(
            'paths => paths.map(path => getComputedStyle(path).strokeWidth)')
        self.assertEqual(len(set(widths)), len(MOTION_TABLE_VIEWS))

    def assert_static_dashes(self, drawing: Locator) -> None:
        """Distinguish the dashed command and odometry wheels from solid model wheels."""
        for part in ('.ix-odometry .ix-wheel', '.ix-model .ix-wheel', '.ix-path.ix-command'):
            line = drawing.locator(part).first
            self.assertTrue(line.evaluate(VISIBLE_STROKE), part)
            dashed = line.evaluate("line => getComputedStyle(line).strokeDasharray !== 'none'")
            self.assertEqual(dashed, 'ix-model' not in part, part)

    def assert_static_drawing(self, drawing: Locator) -> None:
        """Check the parts of the drawing that distinguish the three views."""
        self.assertTrue(drawing.is_visible())
        self.assert_static_grid(drawing)
        self.assert_static_markers(drawing)
        self.assert_static_paths(drawing)
        self.assert_static_dashes(drawing)

    def assert_static_prompts(self, page: Page) -> None:
        """Check the five opening questions and answers and their introduction."""
        for part in ('.ix-question', '.ix-answer'):
            self.assertEqual(page.eval_on_selector_all(f'{FIGURE} {part}', VISIBLE_COUNT),
                             len(figures.EXAMPLES))
        self.assertIn('Compare the ring and dot', page.inner_text(f'{FIGURE} .ix-steps'))

    def assert_static_view(self, page: Page) -> None:
        """Check the drawing and all opening prompts without live controls."""
        self.assert_static_drawing(page.locator(f'{FIGURE} .ix-static'))
        self.assert_static_prompts(page)
        self.assertEqual(page.eval_on_selector_all(f'{FIGURE} [data-live]', VISIBLE_COUNT), 0)

    def test_static_version_stays_without_javascript_also_on_paper(self) -> None:
        page = self.open_simulation_test_page(javascript=False).page
        for media in BOTH_MEDIA:
            with self.subTest(media=media):
                page.emulate_media(media=media)
                self.assert_static_view(page)

    def test_static_version_stays_when_a_script_or_the_stylesheet_fails_to_load(self) -> None:
        for missing in ('motion-lab.js', 'diffdrive.js', 'interactive.css'):
            with self.subTest(missing=missing):
                opened = self.open_simulation_test_page(blocked=(missing,))
                opened.page.wait_for_load_state('networkidle')
                self.assertTrue(any(path.endswith(missing) for path in opened.log.blocked))
                self.assert_static_view(opened.page)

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
        self.assert_static_view(page)

    def test_search_indexes_only_the_five_opening_prompts_from_the_figure(self) -> None:
        index = SITE_DIR / 'search' / 'search_index.json'
        entries = json.loads(index.read_text(encoding='utf-8'))['docs']
        location = f'{PAGE.lstrip("/")}#three-views-of-the-motion'
        text, = [entry['text'] for entry in entries if entry['location'] == location]
        self.assert_opening_prompts_indexed(text)
        self.assert_no_extra_figure_text(html_text(text))

    def assert_opening_prompts_indexed(self, text: str) -> None:
        """Match one indexed list against the five opening pairs in order."""
        expected = [expected_prompt(example, example.command) for example in figures.EXAMPLES]
        lists = re.findall(r'<ol>(.*?)</ol>', text, re.DOTALL)
        self.assertIn([f'{prompt.question} {prompt.answer}' for prompt in expected], [
            [html_text(item) for item in re.findall(r'<li>(.*?)</li>', items, re.DOTALL)]
            for items in lists])

    def assert_no_extra_figure_text(self, text: str) -> None:
        """Reject alternate prompts, controls, legend, notes and caption in search."""
        self.assertNotRegex(text, r"Reset to the example's values\s*Enlarge")
        self.assertNotRegex(text, r'Drive\s*0[.]6 m straight\s*1[.]5 rad turn')
        for leak in ('Previous and Next load', 'to reset only that value', "axle's midpoint",
                     'Does the robot leave the commanded circle?', 'The robot ends 6.5 cm',
                     'The drawing shows Remo', 'The cross marks the command',
                     'Grid:', 'Example 1 at the end of the drive', '3.00 s, the end'):
            self.assertNotIn(leak, text)

    def test_paper_shows_the_static_drawing_with_its_own_notes(self) -> None:
        # Printed after the reader moved on to an example whose drive draws the axle's midpoint
        drawing = figures.static_drawing()
        page = self.editable_page()
        page.click(robot_button('diffbot'))
        open_example(page, 'offset')
        page.emulate_media(media=PRINT)
        self.assertIn('The drawing shows Remo', page.inner_text(f'{FIGURE} .ix-steps'))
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
        page = self.editable_page(reduced_motion='reduce')
        page.click(PLAY)
        set_slider(page, RADIUS, RADIUS.lowest)
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(SUMMARY))
        # 0.6 m / 0.8 = 0.75 m fails both true distance and agreement.
        self.assertIn('the robot drives 0.750 m. 5 of 7 checks pass.', page.inner_text(SUMMARY))

    def test_each_drive_shows_its_example_answer(self) -> None:
        for shown in self.shown_example_drives():
            answer = expected_prompt(shown.example, shown.kind, shown.robot).answer
            self.assertTrue(shown.page.is_visible(ANSWER), shown.name)
            number = figures.EXAMPLES.index(shown.example) + 1
            command = 'straight drive' if shown.kind.value == 'forward' else shown.kind.value
            context = f'Example {number} on {shown.robot.name}, {command} at 3.00 s.'
            self.assertEqual(html_text(shown.page.inner_text(ANSWER)), f'{context} {answer}')

    def test_motion_table_matches_the_three_predicted_views(self) -> None:
        for shown in self.shown_example_drives():
            self.assert_motion_table_shows(shown.page, shown.drive, shown.name)

    def test_check_table_shows_each_predicted_check(self) -> None:
        for shown in self.shown_example_drives():
            self.assert_check_table_shows(shown.page, shown.kind, shown.drive, shown.name)

    def assert_contact_setting(self, page: Page, settings: figures.Settings, spacing: str) -> None:
        """Check the settings and contact spacing at the end."""
        self.assertEqual(shown_settings(page), settings)
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        contact = slider_for('contact_percent')
        self.assertIn(f'contacts {spacing} apart',
                      page.inner_text(f'output[for="{contact.element_id}"]'))

    def assert_turn_readings(self, page: Page, angle: str) -> None:
        """Compare both readings with hand calculations using the two separations."""
        self.assertEqual(page.text_content(READINGS),
                         f'Turned · Odometry 1.500 rad · True pose {angle}')
        self.assertEqual(shown_motion_rows(page)[-1].turned, angle)

    def assert_turn_summary(self, page: Page, passes: bool) -> None:
        """Check the visible and announced counts for the turn."""
        verdict = '5 of 5' if passes else '4 of 5'
        self.assertIn(f'{verdict} checks pass.', page.inner_text(SUMMARY))
        self.assertIn(f'{verdict} checks pass.', live_region_text(page))

    def assert_turn_verdict(self, page: Page, passes: bool) -> None:
        """Check agreement after both views pass the angle and displacement checks."""
        self.assert_turn_summary(page, passes)
        per_view_checks = ['turned', 'distance from the start']
        self.assert_check_results(page, per_view_checks, PASSES if passes else FAILS)

    def assert_check_results(
        self, page: Page, per_view_checks: List[str], agreement: str
    ) -> None:
        """Check that the named per-view rows pass and the agreement has its own verdict."""
        rows = shown_check_rows(page)
        expected = [f'{check}, {view}' for view in ('odometry', 'true pose')
                    for check in per_view_checks]
        self.assertEqual([row.name for row in rows[:-1]], expected)
        self.assertEqual([row.result for row in rows], [PASSES] * len(expected) + [agreement])

    def test_only_diffbot_fails_turn_agreement_at_forty_percent_contact(self) -> None:
        page = self.editable_page()
        page.click(RESET_ROBOT)
        page.click(f'{FIGURE} button[data-drive="turn"]')
        settings = figures.Settings(contact_percent=CONTACT_PERCENT)
        set_slider(page, slider_for('contact_percent'), settings.contact_percent)
        set_scrubber_step(page, LAST_SAMPLE)
        for key in ('remo', 'diffbot', 'remo'):
            page.click(robot_button(key))
            self.assert_contact_setting(page, settings, '154 mm' if key == 'remo' else '148 mm')
            self.assert_turn_readings(page, '1.403 rad' if key == 'remo' else '1.399 rad')
            self.assert_turn_verdict(page, key == 'remo')

    def test_both_angles_at_the_lower_limit_pass_at_eighty_percent_speed(self) -> None:
        page = self.editable_page()
        page.click(f'{FIGURE} button[data-drive="turn"]')
        page.click(RESET_ROBOT)
        boundary_speed_percent = 80
        set_slider(page, slider_for('tracking_percent'), boundary_speed_percent)
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertEqual(page.text_content(READINGS),
                         'Turned · Odometry 1.200 rad · True pose 1.200 rad')
        self.assert_turn_verdict(page, True)

    def test_the_forward_limit_passes_after_resetting_the_contact_experiment(self) -> None:
        page = self.editable_page()
        page.click(f'{FIGURE} button[data-drive="turn"]')
        set_slider(page, slider_for('contact_percent'), CONTACT_PERCENT)
        page.click(RESET_ROBOT)
        self.assertEqual(shown_settings(page).contact_percent,
                         figures.DEFAULT_SETTINGS.contact_percent)
        page.click(FORWARD_BUTTON)
        set_slider(page, RADIUS, BOUNDARY_RADIUS_PERCENT)
        set_scrubber_step(page, LAST_SAMPLE)
        rows = shown_check_rows(page)
        self.assertIn(ShownCheckRow('forward, true pose', '0.6 ± 0.1 m', '0.500 m', PASSES), rows)
        self.assert_check_results(page, ['forward', 'left', 'turned'], FAILS)
        self.assertIn('the robot drives 0.500 m.', page.inner_text(SUMMARY))

    def test_offset_turn_distance_shows_why_fourteen_mm_passes_and_fifteen_fails(self) -> None:
        page = self.editable_page()
        open_example(page, 'offset')
        set_scrubber_step(page, LAST_SAMPLE)
        name = 'distance from the start, true pose'
        # Chord = 2 * offset * sin(0.75). At 15 mm three decimals would suggest equality.
        passing_mm, failing_mm = 14, 15
        cases = {
            passing_mm: ShownCheckRow(name, '0 ± 0.02 m', '0.019 m', PASSES),
            failing_mm: ShownCheckRow(name, '0 ± 0.02 m', '0.0204 m', FAILS),
        }
        for offset_mm, expected in cases.items():
            with self.subTest(offset_mm=offset_mm):
                slider = slider_for('offset_mm')
                set_slider(page, slider, offset_mm)
                self.assert_rows_visible(page, check_table(figures.CommandKind.TURN))
                row = next(row for row in shown_check_rows(page) if row.name == name)
                self.assertEqual(row, expected)
                self.assert_offset_distance(page, expected)

    def assert_offset_distance(self, page: Page, expected: ShownCheckRow) -> None:
        """Check the distance and verdict in the summary and accessible descriptions."""
        distance = f'The origin of base_footprint ends {expected.value} from its start.'
        self.assertIn(distance, page.inner_text(SUMMARY))
        self.assertIn(distance, live_region_text(page))
        self.assertIn(distance.replace(' ends ', ' is '), page.evaluate(DESCRIPTION, FIGURE))
        self.assertEqual('Failing: distance from the start (true pose).' in live_region_text(page),
                         expected.result == FAILS)

    def test_a_failed_agreement_shows_extra_digits_in_both_distances_and_the_gap(self) -> None:
        # At 96 % speed the odometry reports 0.576 m. A radius 5 % too small gives
        # 0.576 / 0.95 = 0.606315... m. Three decimals would put the gap at the limit.
        page = self.editable_page(**SMALL_PHONE)
        set_all_sliders(page, NEAR_LIMIT)
        set_scrubber_step(page, LAST_SAMPLE)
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
            PLOT,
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
                const coordinateTolerance = 0.001;
                const [top, right, bottom, left] = marker.points;
                return marker.points.length === 4 && top.x === bottom.x && right.y === left.y
                    && top.y < left.y && left.x < top.x
                    && Math.abs(top.x * 2 - left.x - right.x) < coordinateTolerance
                    && Math.abs(left.y * 2 - top.y - bottom.y) < coordinateTolerance;
            }"""))

    def assert_halfway_markers(self, page: Page, robot: figures.Robot, preset: bool) -> None:
        """Check the cross, ring and dot from the halfway distance and radius ratio."""
        settings = figures.EXAMPLES[0].settings if preset else figures.DEFAULT_SETTINGS
        kind = figures.CommandKind.FORWARD
        drive = figures.simulate(robot, figures.COMMANDS[kind], settings)
        scale = live_drawing_scale(page, drive, figures.model_inputs(robot, settings))
        halfway_m, radius_ratio = 0.300, 1.1 if preset else 1.0
        ring = scale.to_pixels(figures.GroundPoint(halfway_m, 0))
        dot = scale.to_pixels(figures.GroundPoint(halfway_m / radius_ratio, 0))
        self.assert_markers_at(page, MarkerCenters(ring, dot), robot.name)
        cross = page.locator(f'{FIGURE} .ix-live-plot .ix-cross').evaluate(MARKER_CENTER)
        self.assertAlmostEqual(cross['x'], ring.x, delta=DRAWN_ROUNDING)
        self.assertAlmostEqual(cross['y'], ring.y, delta=DRAWN_ROUNDING)
        self.assert_drawing_shows_sample(page, drive, kind, MIDDLE_SAMPLE)

    def assert_radius_prompt(self, page: Page, robot: figures.Robot, preset: bool) -> None:
        """Identify the setup and the selected question."""
        self.assertIn(robot.name, page.inner_text(SETUP))
        if preset:
            self.assertIn('10 % too big', page.inner_text(f'{FIGURE} .ix-drive'))
        else:
            self.assertIn('100 % (110 % in the example)', page.inner_text(CUSTOM))

    def assert_radius_settings(self, page: Page, robot: figures.Robot, preset: bool) -> None:
        """Check the five values and the configured radius in millimetres."""
        expected = figures.EXAMPLES[0].settings if preset else figures.DEFAULT_SETTINGS
        self.assertEqual(shown_settings(page), expected)
        radii = {'Remo': '36.3 mm', 'DiffBot': '36.6 mm'} if preset else {
            'Remo': '33.0 mm', 'DiffBot': '33.3 mm'}
        self.assertIn(radii[robot.name], page.locator(f'{FIGURE} output').first.inner_text())

    def assert_radius_comparison(self, page: Page, robot: figures.Robot, preset: bool) -> None:
        """Check the halfway comparison after a switch or reset."""
        self.assert_radius_settings(page, robot, preset)
        self.assert_radius_prompt(page, robot, preset)
        self.assert_halfway_markers(page, robot, preset)
        distance = '0.273 m' if preset else '0.300 m'
        self.assertEqual(page.text_content(READINGS),
                         f'Forward · Odometry 0.300 m · True pose {distance}')
        self.assertEqual(page.get_attribute(PLAY, 'aria-label'), 'Play')
        self.assertFalse(page.is_visible(ANSWER))

    def test_halfway_gap_survives_robot_switches(self) -> None:
        page = self.editable_page()
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assert_radius_comparison(page, REMO, True)
        for key in ('diffbot', 'remo'):
            page.click(robot_button(key))
            self.assert_radius_comparison(page, figures.ROBOTS[key], True)

    def test_the_halfway_gap_follows_the_selected_reset(self) -> None:
        page = self.editable_page()
        set_scrubber_step(page, MIDDLE_SAMPLE)
        for key, robot in figures.ROBOTS.items():
            page.click(robot_button(key))
            page.click(RESET_ROBOT)
            self.assert_radius_comparison(page, robot, False)
            page.click(RESET_EXAMPLE)
            self.assert_radius_comparison(page, robot, True)

    def test_switches_and_resets_keep_playing_from_the_same_sample(self) -> None:
        page = self.editable_page()
        pause_clock(page)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(PLAY)
        remaining_ms = FORWARD_DURATION_MS // 2
        for key in ('diffbot', 'remo'):
            for action in (robot_button(key), RESET_ROBOT, RESET_EXAMPLE, FORWARD_BUTTON):
                before = page.input_value(SCRUB)
                page.click(action)
                self.assert_radius_settings(page, figures.ROBOTS[key], action != RESET_ROBOT)
                self.assertEqual(page.input_value(SCRUB), before)
                self.assertEqual(page.get_attribute(PLAY, 'aria-label'), 'Pause')
                page.clock.run_for(RESUME_OBSERVATION_MS)
                remaining_ms -= RESUME_OBSERVATION_MS
                self.assertGreater(int(page.input_value(SCRUB)), int(before))
        page.clock.run_for(remaining_ms - 1)
        self.assertLess(int(page.input_value(SCRUB)), LAST_SAMPLE)
        page.clock.run_for(FRAME_MARGIN_MS + 1)
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertEqual(page.get_attribute(PLAY, 'aria-label'), 'Play')

    def test_switches_and_resets_update_the_final_verdict(self) -> None:
        page = self.editable_page()
        set_scrubber_step(page, LAST_SAMPLE)
        for key in ('diffbot', 'remo'):
            page.click(robot_button(key))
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
        page = self.editable_page()
        page.click(RESET_ROBOT)
        set_slider(page, separation, separation.highest)
        set_scrubber_step(page, LAST_SAMPLE)
        expected = expected_marker_centers(page, drive, inputs, LAST_SAMPLE)
        self.assert_markers_at(page, expected, 'at the end')


class TestExamples(MotionLabPageCase):
    """Examples in the interactive figure."""

    def assert_selected_prompt(self, shown: ShownDrive) -> None:
        """Check the selected command, example, robot and visible question."""
        page, kind = shown.page, shown.kind
        number = figures.EXAMPLES.index(shown.example) + 1
        self.assertEqual(page.inner_text(f'{FIGURE} .ix-step-count'),
                         f'Example {number} of {len(figures.EXAMPLES)}')
        self.assertEqual(page.inner_text(SETUP), f'Example values on {shown.robot.name}')
        self.assertEqual(page.eval_on_selector_all(f'{FIGURE} .ix-question', VISIBLE_DRIVES),
                         [kind.value])
        question = expected_prompt(shown.example, kind, shown.robot).question
        self.assertEqual(html_text(page.inner_text(f'{FIGURE} .ix-drive')), question)
        self.assertEqual(page.eval_on_selector_all(COMMANDS, PRESSED_COMMANDS), [kind.value])

    def assert_hidden_results(self, page: Page, kind: figures.CommandKind) -> None:
        """Check that neither the answer nor the numerical results are visible."""
        for part in (ANSWER, SUMMARY, MOTION_TABLE.selector, check_table(kind).selector):
            self.assertFalse(page.is_visible(part), part)

    def test_each_drive_opens_on_its_unanswered_question(self) -> None:
        for shown in self.example_commands():
            with self.subTest(drive=shown.name):
                self.assert_selected_prompt(shown)
                self.assertEqual(shown.page.input_value(SCRUB), str(FIRST_SAMPLE))
                self.assert_hidden_results(shown.page, shown.kind)
                shown.page.click(PLAY)

    def test_navigation_loads_each_preset_in_the_current_view(self) -> None:
        page = self.editable_page()
        page.click(robot_button('diffbot'))
        routes = {'next': figures.EXAMPLES[1:], 'previous': figures.EXAMPLES[-2::-1]}
        for opened in (True, False):
            if not opened:
                page.press(DISCLOSURE, 'Enter')
            for button, examples in routes.items():
                for example in examples:
                    page.click(ARC_BUTTON)
                    if opened:
                        set_all_sliders(page, OTHER_SETTINGS)
                    page.click(f'{FIGURE} .ix-{button}')
                    self.assertEqual(page.inner_text(SELECTED_ROBOT), 'DiffBot')
                    self.assertTrue(page.is_visible(SELECTED_ROBOT))
                    self.assertEqual(page.is_visible(RADIUS_INPUT), opened)
                    self.assertEqual(shown_settings(page), example.settings)
                    pressed = page.eval_on_selector_all(COMMANDS, PRESSED_COMMANDS)
                    self.assertEqual(pressed, [example.command.value])
                    self.assertEqual(page.input_value(SCRUB), str(FIRST_SAMPLE))

    def test_play_runs_the_shown_drive_before_revealing_its_answer(self) -> None:
        page = self.open_live_figure().page
        self.assertEqual(page.get_attribute(SCRUB, 'max'), str(LAST_SAMPLE))
        page.click(PLAY)
        self.assertEqual(page.get_attribute(PLAY, 'aria-label'), 'Pause')
        self.assertLess(int(page.input_value(SCRUB)), LAST_SAMPLE)
        for waiting in ('.ix-shown-answer', '.ix-summary', '.ix-motion-rows', '.ix-checks'):
            self.assertFalse(page.is_visible(f'{FIGURE} {waiting}'), waiting)
        page.wait_for_selector(ANSWER, timeout=FORWARD_DURATION_MS + START_TIMEOUT_MS)
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertEqual(page.get_attribute(PLAY, 'aria-label'), 'Play')
        for shown in ('.ix-summary', '.ix-motion-rows', '.ix-checks'):
            self.assertTrue(page.is_visible(f'{FIGURE} {shown}'), shown)

    def preview_return_to_preset(self, radius: Locator) -> None:
        """Move away from the starting value and back, without a change event."""
        for value in (CUSTOM_RADIUS, PRESET_RADIUS):
            preview_radius(radius, value)

    def assert_rewound_preview(self, page: Page, saved: bool, height_px: int) -> None:
        """Check the held hint, then release on the original radius without advancing time."""
        radius = page.locator(RADIUS_INPUT)
        radius.dispatch_event('pointerdown')
        self.preview_return_to_preset(radius)
        cue = 'Release the slider to show the saved results.' if saved else figures.HINT_TEXT
        self.assertTrue(page.is_visible(HINT))
        self.assertEqual(page.inner_text(HINT), cue)
        self.assertEqual(page.eval_on_selector(HINT, 'hint => hint.offsetHeight'), height_px)
        self.assert_hidden_results(page, figures.CommandKind.FORWARD)
        self.assertEqual(live_region_text(page), '')
        radius.dispatch_event('pointerup')
        self.assertEqual(page.input_value(SCRUB), str(MIDDLE_SAMPLE))
        self.assertEqual(page.is_visible(ANSWER), saved)

    def test_rewinding_keeps_only_the_completed_robots_answer_and_timed_results(self) -> None:
        page = self.editable_page(**SMALL_PHONE)
        height = page.eval_on_selector(HINT, 'hint => hint.offsetHeight')
        set_scrubber_step(page, LAST_SAMPLE)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        for robot in ('remo', 'diffbot', 'remo'):
            page.click(robot_button(robot))
            self.assert_rewound_preview(page, saved=robot == 'remo', height_px=height)
            for part in (ANSWER, SUMMARY, MOTION_TABLE.selector):
                self.assertEqual(page.is_visible(part), robot == 'remo', part)
            if robot == 'remo':
                for part in (ANSWER, SUMMARY):
                    self.assertIn('3.00 s', page.inner_text(part))
                    self.assertIn('0.545 m', page.inner_text(part))
                self.assertIn('0.273 m', page.inner_text(READINGS))
                for caption in page.locator(f'{FIGURE} caption').all_inner_texts():
                    self.assertIn('3.00 s', caption)

    def test_a_rewound_answer_depends_on_matching_the_example_settings(self) -> None:
        page = self.editable_page()
        set_scrubber_step(page, LAST_SAMPLE)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(RESET_ROBOT)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertFalse(page.is_visible(SUMMARY))
        page.click(RESET_EXAMPLE)
        self.assertTrue(page.is_visible(ANSWER))
        self.assertTrue(page.is_visible(SUMMARY))

    def test_another_drives_end_never_answers_the_examples_question(self) -> None:
        for kind in figures.CommandKind:
            with self.subTest(command=kind):
                page = self.editable_page()
                page.click(f'{FIGURE} button[data-drive="{kind.value}"]')
                page.click(RESET_ROBOT)
                set_scrubber_step(page, LAST_SAMPLE)
                self.assertTrue(page.is_visible(SUMMARY))
                set_scrubber_step(page, MIDDLE_SAMPLE)
                self.assertFalse(page.is_visible(SUMMARY))
                self.assertNotIn('checks pass', live_region_text(page))
                page.click(RESET_EXAMPLE)
                self.assertTrue(page.is_visible(HINT))
                for part in (ANSWER, SUMMARY, MOTION_TABLE.selector):
                    self.assertFalse(page.is_visible(part), part)
                self.assertNotIn('0.545 m', live_region_text(page))

    def test_only_a_completed_preset_reopens_at_the_end(self) -> None:
        page = self.editable_page()
        set_scrubber_step(page, LAST_SAMPLE)
        page.click(f'{FIGURE} .ix-next')
        page.click(f'{FIGURE} .ix-previous')
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(ANSWER))
        self.assertEqual(live_region_text(page), page.inner_text(ANSWER))
        context = 'Example 1 on Remo, straight drive at 3.00 s.'
        self.assertTrue(live_region_text(page).startswith(context))
        page.click(ARC_BUTTON)
        page.click(RESET_ROBOT)
        page.click(FORWARD_BUTTON)
        self.assertEqual(page.input_value(SCRUB), '0')
        self.assertFalse(page.is_visible(SUMMARY))
        page.click(RESET_EXAMPLE)
        page.click(ARC_BUTTON)
        page.click(FORWARD_BUTTON)
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.is_visible(ANSWER))

    def preview_radius_at_end(self, page: Page) -> Locator:
        """Drag from the robot's value to the preset without committing it."""
        page.click(RESET_ROBOT)
        set_scrubber_step(page, LAST_SAMPLE)
        radius = page.locator(RADIUS_INPUT)
        radius.dispatch_event('pointerdown')
        preview_radius(radius, PRESET_RADIUS)
        return radius

    def test_a_cancelled_drag_cannot_answer_the_example(self) -> None:
        page = self.editable_page()
        radius = self.preview_radius_at_end(page)
        self.assert_pending_straight_preset_at_end(page)
        radius.dispatch_event('pointercancel')
        self.assertEqual(radius.input_value(), str(figures.DEFAULT_SETTINGS.radius_percent))
        self.assertIn('7 of 7 checks pass.', live_region_text(page))
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(RESET_EXAMPLE)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertEqual(page.inner_text(HINT), figures.HINT_TEXT)

    def test_only_committed_slider_values_finish_an_example_at_the_end(self) -> None:
        page = self.editable_page()
        radius = self.preview_radius_at_end(page)
        self.assert_pending_straight_preset_at_end(page)
        radius.dispatch_event('pointerup')
        self.assert_pending_straight_preset_at_end(page)
        radius.dispatch_event('change')
        self.assertTrue(page.is_visible(ANSWER))
        self.assertFalse(page.is_visible(HINT))
        self.assertEqual(live_region_text(page), page.inner_text(ANSWER))
        radius.dispatch_event('pointerdown')
        self.assertTrue(page.is_visible(ANSWER))
        self.preview_return_to_preset(radius)
        self.assert_pending_straight_preset_at_end(page)
        radius.dispatch_event('pointerup')
        self.assertTrue(page.is_visible(ANSWER))
        self.assertEqual(live_region_text(page), page.inner_text(ANSWER))


class TestPlayback(MotionLabPageCase):
    """Playback in the interactive figure."""

    def test_play_jumps_to_the_end_without_animation_with_reduced_motion(self) -> None:
        example = figures.EXAMPLES[0]
        page = self.open_live_figure(reduced_motion='reduce').page
        one_fifth = LAST_SAMPLE // 5
        for kind in (example.command, ARC):
            page.click(f'{FIGURE} button[data-drive="{kind.value}"]')
            self.assertEqual(page.inner_text(PLAY), 'Show the end')
            set_scrubber_step(page, one_fifth)
            page.click(PLAY)
            self.assertEqual(page.inner_text(PLAY), 'Show the start')
            drive = figures.example_drive(REMO, example, kind)
            self.assert_drawing_shows_sample(page, drive, kind, LAST_SAMPLE)

    def test_play_at_the_drives_end_shows_its_start_with_reduced_motion(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce').page
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(REMO, example)
        page.click(PLAY)
        page.click(f'{FIGURE} .ix-next')
        page.click(f'{FIGURE} .ix-previous')
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)
        page.click(PLAY)
        self.assert_drawing_shows_sample(page, drive, example.command, FIRST_SAMPLE)
        self.assertEqual(page.inner_text(PLAY), 'Show the end')
        page.click(PLAY)
        self.assert_drawing_shows_sample(page, drive, example.command, LAST_SAMPLE)

    def test_enabling_reduced_motion_pauses_at_the_same_sample(self) -> None:
        page = self.open_live_figure().page
        pause_clock(page)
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
        page = self.open_live_figure().page
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(FORWARD_BUTTON)
        self.assertEqual(page.input_value(SCRUB), str(MIDDLE_SAMPLE))

    def test_a_changed_value_mid_drive_redraws_the_same_time(self) -> None:
        page = self.editable_page()
        set_scrubber_step(page, MIDDLE_SAMPLE)
        set_slider(page, RADIUS, figures.DEFAULT_SETTINGS.radius_percent)
        kind = figures.CommandKind.FORWARD
        drive = figures.simulate(REMO, figures.COMMANDS[kind], figures.DEFAULT_SETTINGS)
        inputs = figures.model_inputs(REMO, figures.DEFAULT_SETTINGS)
        self.assert_drawing_shows_sample(page, drive, kind, MIDDLE_SAMPLE)
        halfway = expected_marker_centers(page, drive, inputs, MIDDLE_SAMPLE)
        self.assert_markers_at(page, halfway, 'halfway')
        self.assertFalse(page.is_visible(ANSWER))

    def test_playback_resumes_from_the_paused_sample(self) -> None:
        page = self.open_live_figure().page
        pause_clock(page)
        page.click(PLAY)
        page.clock.run_for(PLAY_BEFORE_PAUSE_MS)
        page.click(PLAY)
        paused = int(page.input_value(SCRUB))
        elapsed_min = PLAY_BEFORE_PAUSE_MS - FRAME_MARGIN_MS
        self.assertGreaterEqual(paused, math.floor(elapsed_min / SAMPLE_MS))
        self.assertLessEqual(paused, math.floor(PLAY_BEFORE_PAUSE_MS / SAMPLE_MS))
        page.clock.run_for(PAUSE_OBSERVATION_MS)
        self.assertEqual(int(page.input_value(SCRUB)), paused)
        page.click(PLAY)
        page.clock.run_for(RESUME_OBSERVATION_MS)
        resumed = int(page.input_value(SCRUB))
        self.assertGreater(resumed, paused)
        max_advance = math.floor(RESUME_OBSERVATION_MS / SAMPLE_MS)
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
                const button = play.getAttribute('aria-label');
                return {start, moving, earlier, resumed, later, end, button};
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
        self.assertTrue(opened.page.is_visible(ANSWER))
        self.assertEqual(opened.log.errors, [])


class TestValues(MotionLabPageCase):
    """Values in the interactive figure."""

    def custom_arc(self) -> Page:
        """Pause the arc halfway with five custom settings."""
        page = self.editable_page()
        page.click(ARC_BUTTON)
        set_all_sliders(page, OTHER_SETTINGS)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        return page

    def assert_paused_arc(self, page: Page) -> None:
        """Check the selected robot, command, time and playback state."""
        self.assertEqual(page.inner_text(SELECTED_ROBOT), 'DiffBot')
        self.assertEqual(page.input_value(SCRUB), str(MIDDLE_SAMPLE))
        self.assertEqual(page.get_attribute(ARC_BUTTON, 'aria-pressed'), 'true')
        self.assertEqual(page.get_attribute(PLAY, 'aria-label'), 'Play')

    def assert_reset_keeps_drive(self, selector: str, expected: figures.Settings) -> None:
        """Check the five-value reset on the same paused arc."""
        page = self.custom_arc()
        page.click(robot_button('diffbot'))
        self.assertEqual(shown_settings(page), OTHER_SETTINGS)
        page.click(selector)
        self.assertEqual(shown_settings(page), expected)
        self.assert_paused_arc(page)

    def test_reset_to_the_example_restores_all_five_example_values_on_diffbot(self) -> None:
        self.assert_reset_keeps_drive(RESET_EXAMPLE, figures.EXAMPLES[0].settings)

    def test_reset_to_the_robot_restores_all_five_nominal_values_on_diffbot(self) -> None:
        self.assert_reset_keeps_drive(RESET_ROBOT, figures.DEFAULT_SETTINGS)

    def test_a_robot_change_keeps_five_custom_values_on_the_same_arc(self) -> None:
        page = self.custom_arc()
        page.click(robot_button('diffbot'))
        self.assertEqual(shown_settings(page), OTHER_SETTINGS)
        self.assert_paused_arc(page)

    def off_center_point(self, page: Page) -> figures.PixelPoint:
        """Locate a point one quarter of the way along the radius slider."""
        radius = page.locator(RADIUS_INPUT)
        radius.scroll_into_view_if_needed()
        box = radius.bounding_box()
        if box is None:
            self.fail('Missing radius slider')
        return figures.PixelPoint(box['x'] + box['width'] / 4, box['y'] + box['height'] / 2)

    def test_a_double_click_resets_only_the_selected_slider(self) -> None:
        page = self.editable_page()
        set_all_sliders(page, OTHER_SETTINGS)
        point = self.off_center_point(page)
        page.mouse.click(point.x, point.y)
        default = figures.DEFAULT_SETTINGS.radius_percent
        clicked = int(page.input_value(RADIUS_INPUT))
        self.assertNotIn(clicked, (OTHER_SETTINGS.radius_percent, default))
        page.mouse.dblclick(point.x, point.y)
        self.assertEqual(shown_settings(page), OTHER_SETTINGS._replace(radius_percent=default))

    def test_a_double_tap_sets_one_slider_back_to_the_robots_value(self) -> None:
        page = self.editable_page(**PHONE)
        default = figures.DEFAULT_SETTINGS.radius_percent
        expected = OTHER_SETTINGS._replace(radius_percent=default)
        set_all_sliders(page, expected)
        point = self.off_center_point(page)
        # Observe the first tap without delaying the second.
        radius = page.locator(RADIUS_INPUT)
        radius.evaluate("""input => {
            let presses = 0;
            input.addEventListener('pointerdown', () => {
                if (++presses === 2) input.dataset.afterFirstTap = input.value;
            }, {capture: true});
        }""")
        page.touchscreen.tap(point.x, point.y)
        page.touchscreen.tap(point.x, point.y)
        first = radius.get_attribute('data-after-first-tap')
        self.assertIsNotNone(first)
        self.assertNotEqual(first, str(default))
        self.assertEqual(shown_settings(page), expected)

    def test_a_double_tap_filters_only_a_duplicate_double_click_on_that_slider(self) -> None:
        separation = slider_for('separation_percent')
        defaults = figures.DEFAULT_SETTINGS
        for device in ('mouse', 'pen'):
            with self.subTest(device=device):
                page = self.editable_page()
                set_all_sliders(page, OTHER_SETTINGS)
                # Create the events together so the duplicate falls inside the tap interval.
                values = page.locator(RADIUS_INPUT).evaluate("""(radius, args) => {
                    const separation = document.getElementById(args.other);
                    const press = pointerType => ['pointerdown', 'pointerup'].map(type =>
                        new PointerEvent(type, {bubbles: true, isPrimary: true, pointerType}));
                    const tap = press('touch'), click = press(args.device);
                    const dblclick = new MouseEvent('dblclick', {bubbles: true});
                    const send = event => radius.dispatchEvent(event);
                    tap.forEach(send);
                    tap.forEach(send);
                    const reset = radius.value;
                    radius.value = args.custom;
                    send(new Event('change'));
                    separation.dispatchEvent(dblclick);
                    send(dblclick);
                    const afterDuplicate = radius.value;
                    click.forEach(send);
                    click.forEach(send);
                    send(dblclick);
                    return {reset, afterDuplicate};
                }""", {'other': separation.element_id, 'custom': CUSTOM_RADIUS, 'device': device})
                self.assertEqual(values['reset'], str(defaults.radius_percent))
                self.assertEqual(values['afterDuplicate'], str(CUSTOM_RADIUS))
                self.assertEqual(shown_settings(page), OTHER_SETTINGS._replace(
                    radius_percent=defaults.radius_percent,
                    separation_percent=defaults.separation_percent))

    def test_a_long_hold_then_a_tap_resets_no_slider(self) -> None:
        page = self.editable_page(**PHONE)
        set_slider(page, RADIUS, RADIUS.lowest)
        # A touch held still for LONG_HOLD_MS, then a tap at the same place
        page.evaluate("""async ([selector, holdMs, offsetPx]) => {
            const input = document.querySelector(selector);
            const box = input.getBoundingClientRect();
            const pointerId = 7;
            const clientX = box.left + offsetPx, clientY = box.top + box.height / 2;
            const send = (type) => input.dispatchEvent(new PointerEvent(type,
                {pointerType: 'touch', isPrimary: true, pointerId, bubbles: true,
                 clientX, clientY}));
            send('pointerdown');
            await new Promise((resolve) => setTimeout(resolve, holdMs));
            send('pointerup');
            send('pointerdown');
            send('pointerup');
        }""", [RADIUS_INPUT, LONG_HOLD_MS, LEFT_PX])
        self.assertEqual(page.input_value(RADIUS_INPUT), str(RADIUS.lowest))

    def test_gestures_outside_the_double_tap_limits_leave_the_slider_alone(self) -> None:
        page = self.editable_page(**PHONE)
        set_slider(page, RADIUS, RADIUS.lowest)
        # Dispatch touch presses in quick succession. A press is the x positions (px from the
        # slider's left) of its touch: down at the first, a move to each further one, up at the
        # last
        touches = """([selector, presses]) => {
            const input = document.querySelector(selector);
            const box = input.getBoundingClientRect(), clientY = box.top + box.height / 2;
            const send = (type, offsetX) => input.dispatchEvent(new PointerEvent(type,
                {pointerType: 'touch', isPrimary: true, bubbles: true,
                 clientX: box.left + offsetX, clientY}));
            for (const positions of presses) {
                send('pointerdown', positions[0]);
                for (const offsetX of positions.slice(1)) send('pointermove', offsetX);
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
                page.evaluate(touches, [RADIUS_INPUT, presses])
                self.assertEqual(page.input_value(RADIUS_INPUT), str(RADIUS.lowest))

    def test_one_change_replaces_the_example_question_on_every_command(self) -> None:
        page = self.editable_page(**SMALL_PHONE)
        smaller_radius = 90
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-changes'))
        set_slider(page, RADIUS, smaller_radius)
        for command in figures.CommandKind:
            page.click(f'{FIGURE} button[data-drive="{command.value}"]')
            self.assertIn(f'Configured wheel radius is {smaller_radius} %'
                          f' ({PRESET_RADIUS} % in the example)',
                          page.inner_text(CUSTOM))
            self.assertIn('How do the three views compare', page.inner_text(CUSTOM))
            self.assertNotIn('too big', live_region_text(page))
            self.assertEqual(page.eval_on_selector_all(f'{FIGURE} .ix-question', VISIBLE_COUNT), 0)
            self.assertEqual(page.input_value(SCRUB), str(FIRST_SAMPLE))
            self.assertFalse(page.is_visible(SUMMARY))

    def test_the_question_points_to_the_comparison_even_with_settings_closed(self) -> None:
        page = self.editable_page(**PHONE)
        page.click(robot_button('diffbot'))
        set_all_sliders(page, OTHER_SETTINGS)
        self.assertIn('5 changes from example 1. Compare the values', page.inner_text(CUSTOM))
        text = page.inner_text(f'{FIGURE} .ix-changes')
        self.assertNotIn('Remo', text)
        for slider in figures.CONFIGURATION_SLIDERS + figures.WHAT_IF_SLIDERS:
            other = getattr(OTHER_SETTINGS, slider.setting)
            own = getattr(figures.EXAMPLES[0].settings, slider.setting)
            self.assertIn(f'{other} {slider.unit} ({own} {slider.unit} in the example)', text)
        page.press(DISCLOSURE, 'Enter')
        self.assertEqual(page.inner_text(SETUP), 'Your values on DiffBot')
        cue = 'Open ‘Change the values yourself’ to compare'
        page.locator(CUSTOM).filter(has_text=cue).wait_for()
        self.assertIn(cue, live_region_text(page))


class TestLayout(MotionLabPageCase):
    """Layout in the interactive figure."""

    def test_only_segment_buttons_rise_above_their_neighbors_on_keyboard_focus(self) -> None:
        page = self.open_live_figure(**DESKTOP).page
        layout = """button => {
            const style = getComputedStyle(button);
            return {position: style.position, order: style.zIndex};
        }"""
        level = 'button => Number(getComputedStyle(button).zIndex) || 0'
        enlarge = page.locator(ENLARGE)
        segment = page.locator(robot_button('remo'))
        neighbor = page.locator(robot_button('diffbot'))
        before = enlarge.evaluate(layout)
        page.focus(RESET_EXAMPLE)
        for key in ('Tab', 'Shift+Tab'):
            page.keyboard.press(key)
            self.assertTrue(enlarge.evaluate('button => button.matches(":focus-visible")'))
            self.assertEqual(enlarge.evaluate(layout), before)
            page.keyboard.press('Tab')
            self.assertEqual(enlarge.evaluate(layout), before)
            self.assertTrue(segment.evaluate(HAS_FOCUS))
            self.assertGreater(segment.evaluate(level), neighbor.evaluate(level))

    def assert_summary_outline(self, summary: Locator, blue: str) -> None:
        """Check the keyboard outline and its clearance below the sticky header."""
        outline = summary.evaluate("""summary => {
            const style = getComputedStyle(summary);
            const edge = parseFloat(style.outlineWidth) + parseFloat(style.outlineOffset);
            const box = summary.getBoundingClientRect();
            const header = document.querySelector('.md-header').getBoundingClientRect();
            return {color: style.outlineColor, style: style.outlineStyle,
                    width: style.outlineWidth, offset: style.outlineOffset,
                    visible: summary.matches(':focus-visible') && summary.checkVisibility()
                        && box.top - edge >= header.bottom && box.bottom + edge <= innerHeight};
        }""")
        self.assertEqual(outline, {'color': blue, 'style': 'solid', 'width': '2px',
                                   'offset': '2px', 'visible': True})

    def test_both_summaries_keep_the_blue_keyboard_outline_in_both_themes(self) -> None:
        for size in (PHONE, DESKTOP):
            for theme, scheme in COLOR_SCHEMES.items():
                page = self.open_live_figure(color_scheme=theme, **size).page
                page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
                blue = page.eval_on_selector(
                    PLAY, 'button => getComputedStyle(button).backgroundColor')
                page.focus(SCRUB)
                for selector in (DISCLOSURE, f'{FIGURE} figcaption summary'):
                    with self.subTest(size=size, theme=theme, summary=selector):
                        page.keyboard.press('Tab')
                        summary = page.locator(selector)
                        self.assertTrue(summary.evaluate('node => node.matches(".focus-visible")'))
                        self.assert_summary_outline(summary, blue)
                        summary.evaluate('node => node.classList.remove("focus-visible")')
                        self.assert_summary_outline(summary, blue)

    def test_disabled_buttons_keep_a_solid_border_at_the_enabled_width(self) -> None:
        page = self.editable_page()
        enabling_actions = {f'{FIGURE} .ix-previous': f'{FIGURE} .ix-next',
                            RESET_EXAMPLE: RESET_ROBOT}
        border = 'button => getComputedStyle(button).borderTopStyle'
        width = 'button => button.offsetWidth'
        weight = 'button => +getComputedStyle(button).fontWeight'
        for selector, enable in enabling_actions.items():
            button = page.locator(selector)
            self.assertTrue(button.is_disabled())
            self.assertEqual(button.evaluate(border), 'solid')
            disabled_width = button.evaluate(width)
            disabled_weight = button.evaluate(weight)
            page.click(enable)
            self.assertTrue(button.is_enabled())
            self.assertEqual(button.evaluate(width), disabled_width)
            self.assertGreater(button.evaluate(weight), disabled_weight)

    def test_only_values_that_differ_from_the_robot_have_a_tint(self) -> None:
        page = self.editable_page()
        background = 'output => getComputedStyle(output).backgroundColor'
        radius = page.locator(f'output[for="{RADIUS.element_id}"]')
        transparent = 'rgba(0, 0, 0, 0)'
        self.assertNotEqual(radius.evaluate(background), transparent)
        page.click(RESET_ROBOT)
        for output in page.locator(f'{FIGURE} output').all():
            self.assertEqual(output.evaluate(background), transparent)
        page.click(RESET_EXAMPLE)
        self.assertNotEqual(radius.evaluate(background), transparent)

    def test_readings_drop_the_separators_when_they_stack(self) -> None:
        for size in (SMALL_PHONE, PHONE, DESKTOP):
            with self.subTest(width=size['width']):
                page = self.open_live_figure(**size).page
                readings = page.locator(READINGS)
                stacked = size != DESKTOP
                visible = readings.inner_text()
                position = 'value => value.getBoundingClientRect().toJSON()'
                odometry = readings.locator('.ix-odometry').evaluate(position)
                true_pose = readings.locator('.ix-model').evaluate(position)
                if stacked:
                    self.assertNotIn('·', visible)
                    self.assertEqual(odometry['left'], true_pose['left'])
                    self.assertLessEqual(odometry['bottom'], true_pose['top'])
                else:
                    self.assertIn('Forward · Odometry 0.000 m · True pose 0.000 m', visible)
                    self.assertEqual(odometry['top'], true_pose['top'])
                self.assertIn('Forward · Odometry 0.000 m · True pose 0.000 m',
                              page.get_attribute(SCRUB, 'aria-valuetext') or '')

    def assert_tick_paints_pixels(self, tick: Locator) -> None:
        """Check that removing only the tick's ink changes the pixels under its box."""
        painted = tick.screenshot()
        without_ink = tick.screenshot(style='.ix-tick { background: transparent !important; }')
        self.assertNotEqual(painted, without_ink)

    def test_the_radius_tick_stays_visible_under_focus_hover_and_press(self) -> None:
        for palette in ('none', 'active'):
            with self.subTest(forced_colors=palette):
                page = self.editable_page(forced_colors=palette, **DESKTOP)
                page.click(RESET_ROBOT)
                radius = page.locator(RADIUS_INPUT)
                radius.evaluate(
                    'input => input.scrollIntoView({block: "center", behavior: "instant"})')
                tick = page.locator(f'.ix-slider:has({RADIUS_INPUT}) .ix-tick')
                for key in ('ArrowLeft', 'ArrowRight', 'ArrowRight', 'ArrowLeft'):
                    radius.press(key)
                    self.assertTrue(radius.evaluate('input => input.matches(":focus-visible")'))
                    self.assert_tick_paints_pixels(tick)
                radius.hover()
                self.assert_tick_paints_pixels(tick)
                page.mouse.down()
                self.assertTrue(radius.evaluate('input => input.matches(":active")'))
                nominal = figures.DEFAULT_SETTINGS.radius_percent
                self.assertEqual(radius.input_value(), str(nominal))
                self.assert_tick_paints_pixels(tick)
                page.mouse.up()

    def assert_range_fill(self, page: Page, slider: figures.Slider, value: int) -> None:
        """Compare the painted interval and tick with positions along the rendered rail."""
        control = page.locator(f'#{slider.element_id}')
        boxes = control.evaluate("""input => {
            const slider = input.closest('.ix-slider');
            const rail = slider.querySelector('.ix-rail');
            const fill = slider.querySelector('.ix-fill');
            const tick = slider.querySelector('.ix-tick');
            const bounds = rail.getBoundingClientRect();
            const interval = fill.getBoundingClientRect();
            const mark = tick.getBoundingClientRect();
            return {left: bounds.left, width: bounds.width, tick: mark.left + mark.width / 2,
                    start: interval.left, end: interval.right, tickHeight: mark.height,
                    railHeight: bounds.height, fillHeight: interval.height,
                    railColor: getComputedStyle(rail).backgroundColor,
                    fillColor: getComputedStyle(fill).backgroundColor};
        }""")
        self.assertEqual(control.input_value(), str(value))
        self.assertGreater(boxes['width'], 0)
        self.assertGreater(boxes['tickHeight'], boxes['railHeight'])
        self.assertGreater(boxes['fillHeight'], 0)
        self.assertNotEqual(boxes['fillColor'], boxes['railColor'])
        self.assertNotEqual(boxes['fillColor'], 'rgba(0, 0, 0, 0)')
        pixels_per_unit = boxes['width'] / (slider.highest - slider.lowest)
        nominal = getattr(figures.DEFAULT_SETTINGS, slider.setting)
        origin = boxes['left'] + pixels_per_unit * (nominal - slider.lowest)
        expected_thumb_px = boxes['left'] + pixels_per_unit * (value - slider.lowest)
        subpixel_tolerance = 0.1
        self.assertAlmostEqual(boxes['tick'], origin, delta=subpixel_tolerance)
        self.assertAlmostEqual(boxes['start'], min(origin, expected_thumb_px),
                               delta=subpixel_tolerance)
        self.assertAlmostEqual(boxes['end'], max(origin, expected_thumb_px),
                               delta=subpixel_tolerance)

    def test_each_slider_colors_only_the_distance_from_either_robots_value(self) -> None:
        page = self.editable_page(**DESKTOP)
        for slider in figures.CONFIGURATION_SLIDERS + figures.WHAT_IF_SLIDERS:
            own = getattr(figures.DEFAULT_SETTINGS, slider.setting)
            other = getattr(OTHER_SETTINGS, slider.setting)
            for value in (slider.lowest, other, slider.highest, own):
                set_slider(page, slider, value)
                for robot in ('diffbot', 'remo'):
                    with self.subTest(setting=slider.setting, value=value, robot=robot):
                        page.click(robot_button(robot))
                        self.assert_range_fill(page, slider, value)

    def assert_coarse_pointer_targets(self, page: Page) -> None:
        """Measure both dimensions of every visible control on a touch screen."""
        minimum_px = 44
        self.assertTrue(page.evaluate('matchMedia("(any-pointer: coarse)").matches'))
        controls = page.locator(f'{FIGURE} :is(button, input, summary):visible')
        sizes = controls.evaluate_all("""controls => controls.map(control => {
            const box = control.getBoundingClientRect();
            return {name: control.id || control.className || control.innerText,
                    width: box.width, height: box.height};
        })""")
        self.assertTrue(sizes)
        for target in sizes:
            self.assertGreaterEqual(min(target['height'], target['width']), minimum_px,
                                    target['name'])

    def test_coarse_pointer_targets_are_at_least_44_pixels_in_both_dimensions(self) -> None:
        touch_desktop = {**DESKTOP, 'has_touch': True}
        for size in (SMALL_PHONE, PHONE, touch_desktop):
            for motion in ('no-preference', 'reduce'):
                with self.subTest(size=size, motion=motion):
                    page = self.editable_page(reduced_motion=motion, **size)
                    self.assert_coarse_pointer_targets(page)
                    self.assertEqual(page.evaluate(SIDEWAYS_SCROLL), 0)

    def assert_settings_columns(self, page: Page, adjacent: bool) -> None:
        """Check the locations of the two groups of sliders on the rendered page."""
        groups = page.locator(f'{FIGURE} .ix-settings-group')
        first, second = groups.evaluate_all("""groups => groups.map(group => {
            const {left, top, right, bottom} = group.getBoundingClientRect();
            return {left, top, right, bottom};
        })""")
        self.assertTrue(groups.first.is_visible())
        self.assertTrue(groups.last.is_visible())
        if adjacent:
            self.assertEqual(first['top'], second['top'])
            self.assertLessEqual(first['right'], second['left'])
        else:
            self.assertEqual(first['left'], second['left'])
            self.assertLessEqual(first['bottom'], second['top'])

    def test_the_settings_share_a_row_only_on_the_full_desktop_page(self) -> None:
        page = self.editable_page(**DESKTOP)
        self.assert_settings_columns(page, adjacent=True)
        page.click(ENLARGE)
        self.assert_settings_columns(page, adjacent=False)
        self.assert_settings_columns(self.editable_page(**PHONE), adjacent=False)

    def test_changing_results_preserves_the_figure_layout(self) -> None:
        for size in (SMALL_PHONE, PHONE, DESKTOP):
            page = self.editable_page(**size)
            for enlarged in ([False, True] if size == DESKTOP else [False]):
                if enlarged:
                    page.click(ENLARGE)
                # A control that this layout hides has no place to keep
                positions = """figure => [...figure.querySelectorAll(
                    '.ix-plot, input, button, .ix-settings > summary'
                )].filter(element => element.getClientRects().length > 0).map(element => {
                    const pane = element.closest('.ix-side, .ix-stage');
                    const box = element.getBoundingClientRect();
                    return {left: box.left, top: box.top + window.scrollY + pane.scrollTop};
                })"""
                before = page.eval_on_selector(FIGURE, positions)
                for key in ('diffbot', 'remo'):
                    page.click(robot_button(key))
                    self.assertEqual(page.eval_on_selector(FIGURE, positions), before,
                                     f'{size}, enlarged={enlarged}, robot={key}')
                for sample in (LAST_SAMPLE, MIDDLE_SAMPLE):
                    set_scrubber_step(page, sample)
                    for settings in (OTHER_SETTINGS, figures.EXAMPLES[0].settings):
                        set_all_sliders(page, settings)
                        visible = sample == LAST_SAMPLE or settings == figures.EXAMPLES[0].settings
                        self.assertEqual(page.is_visible(SUMMARY), visible)
                        self.assertEqual(page.eval_on_selector(FIGURE, positions), before,
                                         f'{size}, enlarged={enlarged}, sample={sample}')

    def test_dragging_through_the_example_as_playback_ends_does_not_finish_it(self) -> None:
        for size in (SMALL_PHONE, PHONE, DESKTOP, SHORT_DIALOG):
            with self.subTest(size=size):
                page = self.editable_page(**size)
                page.click(RESET_ROBOT)
                if size == SHORT_DIALOG:
                    page.click(ENLARGE)
                pause_clock(page)
                page.click(PLAY)
                radius = page.locator(RADIUS_INPUT)
                if size == SHORT_DIALOG:
                    side = page.locator(f'{FIGURE} .ix-side')
                    side.evaluate('pane => pane.scrollTop = pane.clientHeight / 10')
                    self.assertGreater(side.evaluate('pane => pane.scrollTop'), 0)
                else:
                    radius.evaluate(
                        'input => input.scrollIntoView({block: "center", behavior: "instant"})')
                self.assert_drag_keeps_position(page, radius)
                page.click(f'{FIGURE} .ix-next')
                page.click(f'{FIGURE} .ix-previous')
                self.assertEqual(page.input_value(SCRUB), '0')
                self.assertFalse(page.is_visible(ANSWER))

    def assert_held_distances(self, page: Page, forward: str, gap: str) -> None:
        """Read both live tables and the summary before the slider is released."""
        self.assertEqual(live_region_text(page), '')
        self.assertFalse(page.is_visible(ANSWER))
        self.assertIn(f'the robot drives {forward}.', page.inner_text(SUMMARY))
        self.assertTrue(page.is_visible(MOTION_TABLE.selector))
        true_pose = next(row for row in shown_motion_rows(page) if row.view == 'true pose (model)')
        self.assertEqual(true_pose.forward, forward)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-checks'))
        self.assertEqual(shown_check_rows(page)[-1], ShownCheckRow(
            'odometry and true pose, forward', 'at most 0.03 m apart', gap, FAILS))

    def assert_custom_release(self, page: Page, summary: str) -> None:
        """Check that the custom result survives release without an example answer."""
        self.assertEqual(page.inner_text(SUMMARY), summary)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertIn('the robot drives 0.500 m.', live_region_text(page))

    def assert_drag_keeps_position(self, page: Page, radius: Locator) -> None:
        """Compare viewport boxes from pointer down through the preset and release."""
        plot = page.locator(PLOT)
        track, drawing = radius.bounding_box(), plot.bounding_box()
        if track is None or drawing is None:
            self.fail('Missing radius slider or drawing')

        def assert_viewport_positions() -> None:
            """Compare the slider and drawing with their pre-drag rectangles."""
            self.assertEqual(radius.bounding_box(), track)
            self.assertEqual(plot.bounding_box(), drawing)

        middle = track['y'] + track['height'] / 2

        def assert_stable_approach_to_preset() -> None:
            """Drag from the left and check each step, allowing for the native thumb width."""
            margin_before_points, margin_after_points = 10, 5
            target = (PRESET_RADIUS - RADIUS.lowest) / (RADIUS.highest - RADIUS.lowest)
            start = round(target * 100) - margin_before_points
            end = round(target * 100) + margin_after_points
            page.mouse.move(track['x'] + track['width'] / 2, middle)
            page.mouse.down()
            for percent in range(start, end + 1):
                page.mouse.move(track['x'] + track['width'] * percent / 100, middle)
                assert_viewport_positions()
                if int(radius.input_value()) == PRESET_RADIUS:
                    return
            self.fail('The drag never reached the preset radius')

        assert_stable_approach_to_preset()
        self.assertEqual(page.inner_text(HINT), figures.HINT_TEXT)
        cue = page.locator(HINT).bounding_box()
        page.clock.run_for(FORWARD_DURATION_MS + FRAME_MARGIN_MS)
        self.assert_pending_straight_preset_at_end(page)
        self.assertEqual(page.locator(HINT).bounding_box(), cue)
        self.assert_held_distances(page, forward='0.545 m', gap='0.055 m')
        assert_viewport_positions()
        page.mouse.move(track['x'] + track['width'] - 1, middle)
        self.assertEqual(int(radius.input_value()), BOUNDARY_RADIUS_PERCENT)
        self.assertFalse(page.is_visible(HINT))
        self.assert_held_distances(page, forward='0.500 m', gap='0.100 m')
        assert_viewport_positions()
        summary = page.inner_text(SUMMARY)
        page.mouse.up()
        self.assert_custom_release(page, summary)
        assert_viewport_positions()

    def test_table_cells_show_their_whole_text(self) -> None:
        for size in (DESKTOP, {'width': 1024, 'height': 800}, {'width': 768, 'height': 900},
                     {'width': 660, 'height': 900}, PHONE, SMALL_PHONE):
            with self.subTest(width=size['width']):
                page = self.editable_page(reduced_motion='reduce', **size)
                page.click(PLAY)
                self.assert_tables_cut_no_cell(page, figures.CommandKind.FORWARD)
                set_all_sliders(page, NEAR_LIMIT)
                self.assert_tables_cut_no_cell(page, figures.CommandKind.FORWARD)
                open_example(page, 'offset')
                page.click(PLAY)
                true_pose = next(row for row in shown_motion_rows(page)
                                 if row.view == 'true pose (model)')
                expected_left = '−0.020 m'
                self.assertEqual(true_pose.left, expected_left)
                self.assert_tables_cut_no_cell(page, figures.CommandKind.TURN)

    def assert_control_text_contrast(self, page: Page) -> None:
        """Check labels, values, symbols that inherit text color and both forms of help."""
        minimum_contrast = 4.5
        help_text = page.locator(f'{FIGURE} .ix-controls small:visible')
        self.assertEqual(help_text.count(), len(figures.Settings._fields) + 1)
        parts = page.locator(
            f'{FIGURE} :is(.ix-controls small, .ix-controls code, .ix-settings summary, '
            '.ix-choice, .ix-time, button, label, output, .ix-icon):visible')
        ratios = parts.evaluate_all(CONTROL_CONTRAST, 'color')
        self.assertGreaterEqual(min(ratios), minimum_contrast)

    def assert_control_edge_contrast(self, page: Page) -> None:
        """Check the button and disclosure outlines and the rails against their surroundings."""
        minimum_contrast = 3
        borders = page.locator(f'{FIGURE} :is(button, .ix-settings):visible')
        rails = page.locator(f'{FIGURE} .ix-rail:visible')
        self.assertEqual(rails.count(), len(figures.Settings._fields) + 1)
        self.assertGreaterEqual(min(borders.evaluate_all(CONTROL_CONTRAST, 'borderTopColor')),
                                minimum_contrast)
        self.assertGreaterEqual(min(rails.evaluate_all(CONTROL_CONTRAST, 'backgroundColor')),
                                minimum_contrast)

    def test_controls_meet_contrast_limits_in_both_themes_and_the_dialog(self) -> None:
        for theme, scheme in COLOR_SCHEMES.items():
            page = self.editable_page(width=DESKTOP['width'], color_scheme=theme)
            page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
            for enlarged in (False, True):
                if enlarged:
                    page.click(ENLARGE)
                with self.subTest(theme=theme, enlarged=enlarged):
                    self.assert_control_text_contrast(page)
                    self.assert_control_edge_contrast(page)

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
        height_before_play_px = page.eval_on_selector(PLAY, height)
        page.click(PLAY)
        self.assertEqual(page.get_attribute(PLAY, 'aria-label'), 'Pause')
        self.assertTrue(page.is_visible(f'{PLAY} .ix-icon-pause'))
        self.assertFalse(page.is_visible(f'{PLAY} .ix-icon-play'))
        self.assertEqual(page.eval_on_selector(PLAY, height), height_before_play_px)

    def test_stepper_question_and_command_sit_above_the_drawing(self) -> None:
        page = self.open_live_figure().page
        drawing = document_top_px(page, PLOT)
        for part in ('.ix-stepper', '.ix-current .ix-question', '[data-robot-key]',
                     'button[data-drive="turn"]',
                     f'button[data-drive="{ARC.value}"]'):
            self.assertTrue(page.is_visible(f'{FIGURE} {part}'), part)
            bottom = page.eval_on_selector(
                f'{FIGURE} {part}',
                'element => element.getBoundingClientRect().bottom + window.scrollY',
            )
            self.assertLessEqual(bottom, drawing, part)

    def test_drawing_stays_in_place_from_one_example_to_the_next(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce', **PHONE).page
        first = document_top_px(page, PLOT)
        for index, example in enumerate(figures.EXAMPLES):
            if index:
                page.click(f'{FIGURE} .ix-next')
                self.assertEqual(document_top_px(page, PLOT), first, example.key)
            page.click(PLAY)
            self.assertEqual(document_top_px(page, PLOT), first, example.key)
            # The other drives' questions share the place
            for other in figures.example_drive_kinds(example)[1:]:
                page.click(f'{FIGURE} button[data-drive="{other.value}"]')
                self.assertEqual(document_top_px(page, PLOT), first,
                                 f'{example.key}, {other.value}')
            page.click(f'{FIGURE} button[data-drive="{example.command.value}"]')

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

    def test_the_space_below_the_speed_slider_fits_every_change_list(self) -> None:
        tracking = slider_for('tracking_percent')
        selector = f'#{tracking.element_id}'
        changes = f'{FIGURE} .ix-changes'
        for size in (SMALL_PHONE, PHONE):
            page = self.editable_page(**size)
            own = open_example(page, 'separation').settings.tracking_percent
            page.click(FORWARD_BUTTON)
            page.click(robot_button('diffbot'))
            set_all_sliders(page, OTHER_SETTINGS._replace(tracking_percent=own))
            initial_top = document_top_px(page, selector)
            for value in (own - tracking.step, own, own + tracking.step):
                set_slider(page, tracking, value)
                self.assertEqual(page.input_value(selector), str(value))
                self.assertEqual(document_top_px(page, selector), initial_top)
                self.assertTrue(page.eval_on_selector(changes, VISIBLE_BOX))
                self.assertEqual(page.eval_on_selector_all(changes, CUT_CELLS), [])


class TestEnlargedView(MotionLabPageCase):
    """Enlarged view in the interactive figure."""

    def test_enlarging_keeps_the_space_between_consecutive_settings(self) -> None:
        page = self.editable_page(**DESKTOP)
        following = page.locator(f'{FIGURE} .ix-control + .ix-control')
        gaps = """controls => controls.map(control => control.getBoundingClientRect().top
            - control.previousElementSibling.getBoundingClientRect().bottom)"""
        on_page = following.evaluate_all(gaps)
        self.assertGreater(min(on_page), 0)
        page.click(ENLARGE)
        self.assertEqual(following.evaluate_all(gaps), on_page)

    def test_the_enlarged_drive_fits_in_one_window(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce', **FULL_HD).page
        page.click(PLAY)
        page.click(ENLARGE)
        parts = ('.ix-current .ix-question.ix-drive', '.ix-plot', '.ix-playbar',
                 '.ix-shown-answer', '.ix-summary',
                 RADIUS_INPUT,
                 '.ix-check-rows tr:last-child')
        self.assertEqual(page.evaluate(OUTSIDE_WINDOW, [FIGURE, list(parts)]), [])

    def test_keyboard_reaches_the_last_check_in_the_side_pane(self) -> None:
        page = self.open_live_figure(**DESKTOP).page
        page.press(SCRUB, 'End')
        page.press(ENLARGE, 'Enter')
        side = page.locator(f'{FIGURE} .ix-side')
        self.assertEqual(side.get_attribute('tabindex'), '0')
        page.focus(SCRUB)
        # Reach the pane by Tab even if the caption has a focusable disclosure.
        for _ in range(DIALOG_TAB_PRESSES):
            page.keyboard.press('Tab')
            if side.evaluate(HAS_FOCUS):
                break
        self.assertTrue(side.evaluate(HAS_FOCUS))
        page.keyboard.press('End')
        page.wait_for_function("""() => {
            const pane = document.querySelector('.ix-side');
            return pane.scrollTop + pane.clientHeight >= pane.scrollHeight - 1;
        }""")
        self.assertTrue(page.eval_on_selector(f'{FIGURE} .ix-check-rows tr:last-child',
                                              VISIBLE_BOX))

    def test_closing_the_dialog_restores_the_page_state(self) -> None:
        page = self.open_live_figure(**DESKTOP).page
        page.press(DISCLOSURE, 'Enter')
        page.press(robot_button('diffbot'), 'Enter')
        page.press(SCRUB, 'End')
        page.press(ENLARGE, 'Enter')
        page.keyboard.press('Enter')
        self.assertTrue(page.is_visible(RADIUS_INPUT))
        self.assertEqual(page.inner_text(SELECTED_ROBOT), 'DiffBot')
        self.assertEqual(page.input_value(SCRUB), str(LAST_SAMPLE))
        self.assertTrue(page.eval_on_selector(ENLARGE, HAS_FOCUS))

    def test_enlarged_figure_cuts_no_table_cell(self) -> None:
        # Enlarged on a 1440 px screen, the tables sit in the narrower right-hand column
        page = self.open_live_figure(reduced_motion='reduce', **DESKTOP).page
        page.click(PLAY)
        page.click(ENLARGE)
        self.assert_tables_cut_no_cell(page, figures.EXAMPLES[0].command)

    def test_escape_brings_the_enlarged_figure_back_to_its_place(self) -> None:
        page = self.open_live_figure(**FULL_HD).page
        before = document_top_px(page, FIGURE)
        page.click(ENLARGE)
        self.assertTrue(page.eval_on_selector(FIGURE, IN_DIALOG))
        page.keyboard.press('Escape')
        self.assertFalse(page.eval_on_selector(FIGURE, IN_DIALOG))
        self.assertEqual(document_top_px(page, FIGURE), before)
        self.assertTrue(page.eval_on_selector(ENLARGE, HAS_FOCUS))

    def test_tabbing_in_the_dialog_never_focuses_a_background_page_control(self) -> None:
        page = self.open_live_figure(**FULL_HD).page
        page.click(ENLARGE)
        for key in ('Tab', 'Shift+Tab'):
            for press in range(DIALOG_TAB_PRESSES):
                page.keyboard.press(key)
                inside = page.evaluate(
                    'figure => !document.activeElement || document.activeElement === document.body'
                    ' || document.querySelector(figure).contains(document.activeElement)', FIGURE)
                self.assertTrue(inside, f'{key} {press + 1}')

    def test_a_narrower_window_brings_the_figure_back_with_its_values_closed(self) -> None:
        narrower_width_px = 800
        page = self.open_live_figure(**FULL_HD).page
        page.click(ENLARGE)
        page.focus(RADIUS_INPUT)
        page.set_viewport_size({'width': narrower_width_px, 'height': WINDOW_HEIGHT_PX})
        page.wait_for_function('figure => !document.querySelector(figure).closest("dialog")',
                               arg=FIGURE)
        self.assertFalse(
            page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => details.open'))
        self.assertTrue(page.eval_on_selector(
            DISCLOSURE,
            'summary => document.activeElement === summary && summary.checkVisibility()'))

    def test_beforeprint_returns_the_figure_to_the_page(self) -> None:
        page = self.open_live_figure(**FULL_HD).page
        page.click(ENLARGE)
        page.evaluate('() => dispatchEvent(new Event("beforeprint"))')
        self.assertFalse(page.eval_on_selector(FIGURE, IN_DIALOG))

    def test_enlarge_is_hidden_on_a_phone(self) -> None:
        page = self.open_live_figure(**PHONE).page
        self.assertFalse(page.is_visible(ENLARGE))

    def enlarge_visibility(self, font_px: int) -> Dict[int, bool]:
        """Return the expected visibility just below and at the threshold."""
        threshold_px = ENLARGE_MIN_EM * font_px
        return {threshold_px - 1: False, threshold_px: True}

    def test_enlarge_shows_from_its_width_on(self) -> None:
        for width_px, shown in self.enlarge_visibility(DEFAULT_FONT_PX).items():
            with self.subTest(width_px=width_px):
                page = self.open_live_figure(width=width_px, height=WINDOW_HEIGHT_PX).page
                self.assertEqual(page.is_visible(ENLARGE), shown)

    def test_enlarge_follows_a_larger_default_font(self) -> None:
        # With a 20 px default font, the width is 1200 px. A width rule in CSS and one in
        # JavaScript could disagree here and show a button that can't open the dialog
        for width_px, shown in self.enlarge_visibility(LARGER_FONT_PX).items():
            with self.subTest(width_px=width_px):
                page = self.open_live_figure(width=width_px, height=WINDOW_HEIGHT_PX).page
                # A reader's font setting applies from the page's load on, so the page loads again
                page.context.new_cdp_session(page).send(
                    'Page.setFontSizes', {'fontSizes': {'standard': LARGER_FONT_PX}})
                page.reload()
                page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=START_TIMEOUT_MS)
                self.assertFalse(page.evaluate(
                    f'() => matchMedia("(min-width: {width_px / DEFAULT_FONT_PX}em)").matches'))
                self.assertEqual(page.is_visible(ENLARGE), shown)
                if shown:
                    page.click(ENLARGE)
                    self.assertTrue(page.eval_on_selector(FIGURE, IN_DIALOG))

    def test_narrowing_below_the_width_brings_the_enlarged_figure_back(self) -> None:
        threshold_px = ENLARGE_MIN_EM * DEFAULT_FONT_PX
        page = self.open_live_figure(width=threshold_px, height=WINDOW_HEIGHT_PX).page
        page.click(ENLARGE)
        self.assertTrue(page.eval_on_selector(FIGURE, IN_DIALOG))
        page.set_viewport_size({'width': threshold_px - 1, 'height': WINDOW_HEIGHT_PX})
        page.wait_for_function(f'() => !document.querySelector({FIGURE!r}).closest("dialog")')
        self.assertFalse(page.is_visible(ENLARGE))
        self.assertTrue(page.evaluate(FOCUS_IN_FIGURE, FIGURE))
        self.assertTrue(page.evaluate(
            '() => document.activeElement.checkVisibility()'))


class TestKeyboardAndAccessibleText(MotionLabPageCase):
    """Keyboard and accessible text in the interactive figure."""

    def test_only_the_displayed_example_is_in_the_accessible_list(self) -> None:
        page = self.editable_page()
        items = page.locator(f'{FIGURE} .ix-examples').get_by_role('listitem')
        for example in figures.EXAMPLES[:2]:
            if example != figures.EXAMPLES[0]:
                page.click(f'{FIGURE} .ix-next')
            self.assertEqual(items.count(), 1)
            self.assertEqual(items.get_attribute('data-example-item'), example.key)
        page.click(RESET_ROBOT)
        self.assertEqual(items.count(), 0)
        page.emulate_media(media=PRINT)
        self.assertEqual(items.count(), len(figures.EXAMPLES))

    def test_keyboard_seeking_keeps_results_once_it_reaches_the_end(self) -> None:
        page = self.open_live_figure().page
        example = figures.EXAMPLES[0]
        drive = figures.example_drive(REMO, example)
        inputs = figures.model_inputs(REMO, example.settings)
        self.assertTrue(page.is_visible(HINT))
        page.press(SCRUB, 'ArrowRight')
        self.assert_drawing_shows_sample(page, drive, example.command, FIRST_SAMPLE + 1)
        first = expected_marker_centers(page, drive, inputs, FIRST_SAMPLE + 1)
        self.assert_markers_at(page, first, 'first step')
        set_scrubber_step(page, LAST_SAMPLE - 2)
        for key, sample in {'ArrowRight': LAST_SAMPLE - 1, 'End': LAST_SAMPLE, 'Home': 0}.items():
            page.press(SCRUB, key)
            self.assert_drawing_shows_sample(page, drive, example.command, sample)
            markers = expected_marker_centers(page, drive, inputs, sample)
            self.assert_markers_at(page, markers, key)
            checks = check_table(example.command)
            for part in (ANSWER, SUMMARY, MOTION_TABLE.selector, checks.selector):
                self.assertEqual(page.is_visible(part), key != 'ArrowRight', part)
            self.assertEqual(page.is_visible(HINT), key == 'ArrowRight')

    def test_the_drawings_description_tells_what_it_shows_at_the_sliders_time(self) -> None:
        # For a screen reader, the drawing describes the time that it shows: each view's
        # displacement so far, on the straight drive, on the turn and on the arc
        example = figures.EXAMPLES[0]
        page = self.open_live_figure().page
        for kind in figures.example_drive_kinds(example):
            drive = figures.example_drive(REMO, example, kind)
            page.click(f'{FIGURE} button[data-drive="{kind.value}"]')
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
        expected = f'Example 2 on Remo, turn at 3.00 s. {prompt.answer}'
        self.assertEqual(live_region_text(page), expected)

    def test_playback_announces_only_the_final_result(self) -> None:
        page = self.editable_page()
        page.click(RESET_ROBOT)
        self.assertEqual(page.locator(f'{FIGURE} output:not([aria-hidden="true"])').count(), 0)
        observe_messages(page)
        pause_clock(page)
        page.click(PLAY)
        page.clock.run_for(PLAY_BEFORE_PAUSE_MS)
        self.assertEqual(page.evaluate('window.messages'), [])
        page.clock.run_for(FORWARD_DURATION_MS)
        self.assertEqual(page.evaluate('window.messages'), [
            'Remo at 3.00 s. The command was to drive 0.6 m. The odometry reports 0.600 m.'
            ' In the model, the robot drives 0.600 m. 7 of 7 checks pass.'])
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assertIn('Your values on Remo', live_region_text(page))
        self.assertNotIn('checks pass', live_region_text(page))

    def test_a_stationary_press_across_the_finish_delays_one_result_until_release(self) -> None:
        hold_before_end_ms = 160
        for percent in (PRESET_RADIUS, CUSTOM_RADIUS):
            with self.subTest(radius=percent):
                page = self.editable_page()
                if percent == CUSTOM_RADIUS:
                    set_slider(page, RADIUS, percent)
                observe_messages(page)
                pause_clock(page)
                page.click(PLAY)
                page.clock.run_for(FORWARD_DURATION_MS - hold_before_end_ms)
                self.assertTrue(MIDDLE_SAMPLE < int(page.input_value(SCRUB)) < LAST_SAMPLE)
                page.dispatch_event(RADIUS_INPUT, 'pointerdown')
                page.clock.run_for(hold_before_end_ms + FRAME_MARGIN_MS)
                self.assert_sample_time(page, figures.CommandKind.FORWARD, LAST_SAMPLE)
                self.assertTrue(page.is_visible(MOTION_TABLE.selector))
                self.assertTrue(page.is_visible(SUMMARY))
                self.assertFalse(page.is_visible(ANSWER))
                self.assertEqual(page.evaluate('window.messages'), [])
                page.dispatch_event(RADIUS_INPUT, 'pointerup')
                self.assertEqual(page.is_visible(ANSWER), percent == PRESET_RADIUS)
                result = ANSWER if percent == PRESET_RADIUS else SUMMARY
                self.assertEqual(page.evaluate('window.messages'), [page.text_content(result)])

    def test_seeking_to_the_end_counts_but_waits_for_release_to_announce(self) -> None:
        page = self.open_live_figure().page
        observe_messages(page)
        page.dispatch_event(SCRUB, 'pointerdown')
        set_scrubber_step(page, LAST_SAMPLE)
        self.assert_sample_time(page, figures.CommandKind.FORWARD, LAST_SAMPLE)
        self.assertEqual(page.evaluate('window.messages'), [])
        page.dispatch_event(SCRUB, 'pointerup')
        self.assertTrue(page.is_visible(ANSWER))
        self.assertEqual(page.evaluate('window.messages'), [page.text_content(ANSWER)])
        page.press(SCRUB, 'Home')
        self.assertTrue(page.is_visible(ANSWER))

    def test_cancelling_a_touch_restores_the_radius_while_the_mouse_stays_down(self) -> None:
        page = self.editable_page(**PHONE)
        drag = RadiusDrag(page)
        press_radius_thumb_with_mouse(page, drag.moving)
        observe_messages(page)
        drag.start(SMALL_RADIUS)
        self.assertEqual(page.input_value(RADIUS_INPUT), str(SMALL_RADIUS))
        move_time_keeping_focus(page, LAST_SAMPLE)
        drag.send('touchCancel')
        self.assertEqual(page.input_value(RADIUS_INPUT), str(PRESET_RADIUS))
        move_time_keeping_focus(page, MIDDLE_SAMPLE)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertEqual(page.evaluate('window.messages'), [])
        page.mouse.up()
        self.assertIn('0.545 m', page.inner_text(ANSWER))
        self.assert_one_result(page, answered=True)

    def test_cancelling_a_track_press_restores_the_radius_while_the_mouse_stays_down(self) -> None:
        for cancel_touch in (True, False):
            with self.subTest(cancel_touch=cancel_touch):
                page = self.editable_page(**PHONE)
                drag = RadiusDrag(page)
                press_radius_thumb_with_mouse(page, drag.moving)
                self.assertEqual(page.input_value(RADIUS_INPUT), str(PRESET_RADIUS))
                observe_messages(page)
                observe_radius_events(page)
                track_point = drag.moving._replace(x=drag.position(SMALL_RADIUS))
                drag.send('touchStart', track_point)
                self.assertEqual(page.input_value(RADIUS_INPUT), str(SMALL_RADIUS))
                move_time_keeping_focus(page, LAST_SAMPLE)
                self.assertFalse(page.is_visible(ANSWER))

                if cancel_touch:
                    drag.send('touchCancel')
                    expected_radius = PRESET_RADIUS
                    ending = ['pointercancel']
                    self.assert_pending_straight_preset_at_end(page)
                else:
                    drag.send('touchEnd', track_point)
                    expected_radius = SMALL_RADIUS
                    ending = ['pointerup', 'change']
                    self.assertFalse(page.is_visible(ANSWER))
                    self.assertEqual(live_region_text(page), '')
                self.assertEqual(page.input_value(RADIUS_INPUT), str(expected_radius))
                events = page.evaluate('window.radiusEvents.splice(0).map(([type]) => type)')
                self.assertEqual(events, ['pointerdown', 'input', *ending])
                self.assertEqual(page.evaluate('window.messages'), [])

                page.mouse.up()
                self.assertEqual(page.input_value(RADIUS_INPUT), str(expected_radius))
                self.assertEqual(page.evaluate('window.radiusEvents.map(([type]) => type)'),
                                 ['pointerup'])
                self.assertFalse(page.is_visible(HINT))
                self.assertIn('0.545 m' if cancel_touch else '0.632 m', live_region_text(page))
                self.assert_one_result(page, answered=cancel_touch)

    def test_page_return_shows_the_confirmed_result_after_both_mouse_and_touch_move(self) -> None:
        movement_px = 1
        for cancel_before_hide in (False, True):
            with self.subTest(cancel_before_hide=cancel_before_hide):
                page = self.editable_page(**PHONE)
                drag = RadiusDrag(page)
                mouse_x = press_radius_thumb_with_mouse(page, drag.moving)
                page.mouse.move(mouse_x + movement_px, drag.moving.y)
                self.assertEqual(page.input_value(RADIUS_INPUT), str(PRESET_RADIUS))
                observe_messages(page)
                drag.start(SMALL_RADIUS)
                self.assertEqual(page.input_value(RADIUS_INPUT), str(SMALL_RADIUS))
                observe_radius_events(page)
                move_time_keeping_focus(page, LAST_SAMPLE)
                if cancel_before_hide:
                    drag.send('touchCancel')
                events = page.evaluate('window.radiusEvents.map(([type]) => type)')
                self.assertEqual(events, ['pointercancel', 'change'] if cancel_before_hide else [])
                self.assertFalse(page.is_visible(ANSWER))
                self.assertEqual(page.evaluate('window.messages'), [])

                simulate_page_return(page)
                expected_radius = SMALL_RADIUS if cancel_before_hide else PRESET_RADIUS
                self.assertEqual(page.input_value(RADIUS_INPUT), str(expected_radius))
                self.assert_sample_time(page, figures.CommandKind.FORWARD, LAST_SAMPLE)
                self.assertFalse(page.is_visible(HINT))
                expected_distance = '0.632 m' if cancel_before_hide else '0.545 m'
                self.assertIn(expected_distance, live_region_text(page))
                self.assert_one_result(page, answered=not cancel_before_hide)
                if not cancel_before_hide:
                    drag.send('touchCancel')
                page.mouse.up()
                self.assert_one_result(page, answered=not cancel_before_hide)

    def assert_commit_on_second_lift(self, page: Page, drag: RadiusDrag, target: int) -> None:
        """Check that the second finger's release confirms the drag while the first stays down."""
        self.assertEqual(page.input_value(RADIUS_INPUT), str(target))
        observe_radius_events(page)
        stationary = drag.add_stationary_finger()
        drag.send('touchEnd', stationary)
        self.assertEqual(page.evaluate('window.radiusEvents.splice(0)'), [
            ['pointerdown', 'second', target], ['pointerup', 'second', target],
            ['change', '', target],
        ])
        self.assertEqual(page.evaluate('window.messages'), [])

    def test_the_first_fingers_release_reveals_the_preset_committed_by_the_second(self) -> None:
        page = self.editable_page(**PHONE)
        set_slider(page, RADIUS, SMALL_RADIUS)
        set_scrubber_step(page, LAST_SAMPLE)
        observe_messages(page)
        drag = start_radius_drag(page, PRESET_RADIUS)
        self.assert_commit_on_second_lift(page, drag, PRESET_RADIUS)
        self.assert_pending_straight_preset_at_end(page)
        drag.move(figures.DEFAULT_SETTINGS.radius_percent)
        self.assertEqual(page.input_value(RADIUS_INPUT), str(PRESET_RADIUS))
        self.assert_pending_straight_preset_at_end(page)
        drag.send('touchEnd', drag.moving)
        self.assertEqual(page.evaluate('window.radiusEvents'),
                         [['pointerup', 'first', PRESET_RADIUS]])
        self.assertIn('0.545 m', live_region_text(page))
        self.assert_one_result(page, answered=True)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assertTrue(page.is_visible(ANSWER))

    def test_cancelling_the_first_finger_keeps_the_radius_committed_by_the_second(self) -> None:
        page = self.editable_page(**PHONE)
        set_scrubber_step(page, LAST_SAMPLE)
        observe_messages(page)
        drag = start_radius_drag(page, SMALL_RADIUS)
        self.assert_commit_on_second_lift(page, drag, SMALL_RADIUS)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertEqual(live_region_text(page), '')
        drag.send('touchCancel')
        self.assertEqual(page.evaluate('window.radiusEvents'),
                         [['pointercancel', 'first', SMALL_RADIUS]])
        self.assertEqual(page.input_value(RADIUS_INPUT), str(SMALL_RADIUS))
        self.assertIn(f'{SMALL_RADIUS} %', page.inner_text(f'output[for="{RADIUS.element_id}"]'))
        spoken = page.get_attribute(RADIUS_INPUT, 'aria-valuetext') or ''
        self.assertTrue(spoken.startswith(f'{SMALL_RADIUS} percent,'))
        settings = figures.Settings(radius_percent=SMALL_RADIUS)
        kind = figures.CommandKind.FORWARD
        drive = figures.simulate(REMO, figures.COMMANDS[kind], settings)
        inputs = figures.model_inputs(REMO, settings)
        self.assert_markers_at(page, expected_marker_centers(page, drive, inputs, LAST_SAMPLE),
                               'after cancellation')
        self.assertIn('0.632 m', page.inner_text(READINGS))
        self.assertIn('0.632 m', live_region_text(page))
        self.assert_one_result(page, answered=False)

    def test_cancelling_both_fingers_before_change_discards_the_preview(self) -> None:
        page = self.editable_page(**PHONE)
        set_slider(page, RADIUS, SMALL_RADIUS)
        set_scrubber_step(page, LAST_SAMPLE)
        observe_messages(page)
        drag = start_radius_drag(page, PRESET_RADIUS)
        self.assertEqual(page.input_value(RADIUS_INPUT), str(PRESET_RADIUS))
        observe_radius_events(page)
        drag.add_stationary_finger()
        self.assert_pending_straight_preset_at_end(page)
        drag.send('touchCancel')
        events = page.evaluate('window.radiusEvents.map(([type]) => type)')
        self.assertEqual(events, ['pointerdown', 'pointercancel', 'pointercancel'])
        self.assertEqual(page.input_value(RADIUS_INPUT), str(SMALL_RADIUS))
        self.assert_one_result(page, answered=False)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        page.click(RESET_EXAMPLE)
        self.assertFalse(page.is_visible(ANSWER))

    def assert_one_result(self, page: Page, *, answered: bool) -> None:
        """Check that the live region received only the visible answer or custom summary."""
        self.assertEqual(page.is_visible(ANSWER), answered)
        self.assertTrue(page.is_visible(SUMMARY))
        result = ANSWER if answered else SUMMARY
        self.assertEqual(page.evaluate('window.messages'), [page.text_content(result)])

    def test_cancelling_a_preview_keeps_the_radius_set_with_an_arrow_key(self) -> None:
        page = self.editable_page()
        radius = page.locator(RADIUS_INPUT)
        observe_messages(page)
        radius.dispatch_event('pointerdown', SINGLE_TOUCH)
        radius.press('ArrowLeft')
        committed = str(PRESET_RADIUS - RADIUS.step)
        self.assertEqual(radius.input_value(), committed)
        preview_radius(radius, PREVIEW_RADIUS)
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertEqual(page.evaluate('window.messages'), [])
        radius.dispatch_event('pointercancel', SINGLE_TOUCH)
        self.assertEqual(radius.input_value(), committed)
        self.assertIn('0.550 m', live_region_text(page))
        self.assert_one_result(page, answered=False)
        set_scrubber_step(page, MIDDLE_SAMPLE)
        set_slider(page, RADIUS, PRESET_RADIUS)
        self.assertFalse(page.is_visible(ANSWER))
        self.assertTrue(page.is_visible(HINT))

    def test_releasing_at_the_old_radius_after_a_key_press_waits_for_change(self) -> None:
        page = self.editable_page()
        radius = page.locator(RADIUS_INPUT)
        observe_messages(page)
        radius.dispatch_event('pointerdown', SINGLE_TOUCH)
        radius.press('ArrowLeft')
        preview_radius(radius, PRESET_RADIUS)
        set_scrubber_step(page, LAST_SAMPLE)
        # Replay pointerup before change so the test can inspect the pending result.
        radius.dispatch_event('pointerup', SINGLE_TOUCH)
        self.assert_pending_straight_preset_at_end(page)
        self.assertEqual(page.evaluate('window.messages'), [])
        radius.dispatch_event('change')
        self.assert_one_result(page, answered=True)

    def test_cancelling_a_preview_keeps_the_settings_from_next_or_reset(self) -> None:
        next_button = f'{FIGURE} .ix-next'
        targets = {
            next_button: figures.EXAMPLES[1].settings,
            RESET_EXAMPLE: figures.EXAMPLES[0].settings,
            RESET_ROBOT: figures.DEFAULT_SETTINGS,
            RADIUS_INPUT: figures.DEFAULT_SETTINGS,
        }
        for control, expected in targets.items():
            with self.subTest(control=control):
                page = self.editable_page()
                if control == RESET_EXAMPLE:
                    set_slider(page, RADIUS, CUSTOM_RADIUS)
                radius = page.locator(RADIUS_INPUT)
                observe_messages(page)
                radius.dispatch_event('pointerdown', SINGLE_TOUCH)
                if control == RADIUS_INPUT:
                    radius.dispatch_event('dblclick')
                else:
                    page.press(control, 'Enter')
                preview_radius(radius, PREVIEW_RADIUS)
                set_scrubber_step(page, LAST_SAMPLE)
                self.assertEqual(page.evaluate('window.messages'), [])
                radius.dispatch_event('pointercancel', SINGLE_TOUCH)
                self.assertEqual(shown_settings(page), expected)
                answered = control in (next_button, RESET_EXAMPLE)
                self.assert_one_result(page, answered=answered)
                if control == next_button:
                    self.assertIn('Example 2 on Remo, turn at 3.00 s.', live_region_text(page))
                set_scrubber_step(page, MIDDLE_SAMPLE)
                self.assertEqual(page.is_visible(ANSWER), answered)

    def test_cancelling_a_new_drag_restores_the_last_completed_drag(self) -> None:
        page = self.editable_page(**PHONE)
        set_scrubber_step(page, LAST_SAMPLE)
        first = RadiusDrag(page)
        first.start(CUSTOM_RADIUS)
        first.send('touchEnd', first.moving)
        self.assertEqual(page.input_value(RADIUS_INPUT), str(CUSTOM_RADIUS))
        observe_messages(page)
        second = RadiusDrag(page)
        second.start(SMALL_RADIUS)
        self.assertEqual(page.input_value(RADIUS_INPUT), str(SMALL_RADIUS))
        second.send('touchCancel')
        self.assertEqual(page.input_value(RADIUS_INPUT), str(CUSTOM_RADIUS))
        self.assertIn('0.571 m', live_region_text(page))
        self.assert_one_result(page, answered=False)

    def test_returning_to_the_page_restores_the_answer_after_missing_releases(self) -> None:
        page = self.editable_page(**PHONE)
        observe_messages(page)
        drag = start_radius_drag(page, SMALL_RADIUS)
        self.assertEqual(page.input_value(RADIUS_INPUT), str(SMALL_RADIUS))
        drag.add_stationary_finger()
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertEqual(page.evaluate('window.messages'), [])
        simulate_page_return(page)
        self.assertEqual(page.input_value(RADIUS_INPUT), str(PRESET_RADIUS))
        self.assert_one_result(page, answered=True)
        drag.send('touchCancel')
        set_scrubber_step(page, MIDDLE_SAMPLE)
        self.assert_one_result(page, answered=True)

    def test_reusing_a_pointer_id_on_another_slider_cancels_the_abandoned_preview(self) -> None:
        page = self.editable_page()
        radius = page.locator(RADIUS_INPUT)
        separation = page.locator(f'#{slider_for("separation_percent").element_id}')
        # Let the mouse release normally but keep the figure from seeing the end of the drag.
        page.evaluate("""() => {
            for (const type of ['pointerup', 'change']) {
                window.addEventListener(type, event => event.stopPropagation(),
                                        {capture: true, once: true});
            }
        }""")
        radius.click()
        self.assertNotEqual(radius.input_value(), str(PRESET_RADIUS))
        separation.click()
        self.assertEqual(radius.input_value(), str(PRESET_RADIUS))
        observe_messages(page)
        radius.dispatch_event('pointerdown', SINGLE_TOUCH)
        preview_radius(radius, PREVIEW_RADIUS)
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertEqual(page.evaluate('window.messages'), [])
        radius.dispatch_event('pointercancel', SINGLE_TOUCH)
        self.assertEqual(radius.input_value(), str(PRESET_RADIUS))
        self.assert_one_result(page, answered=True)

    def test_a_reset_replaces_an_immediate_or_settled_custom_summary_with_the_answer(self) -> None:
        page = self.editable_page(reduced_motion='reduce')
        page.click(RESET_ROBOT)
        page.click(PLAY)
        pause_clock(page)
        for wait_ms in (0, SETTLE_MS):
            if wait_ms:
                page.click(RESET_ROBOT)
                page.clock.run_for(wait_ms)
                self.assertIn('7 of 7 checks pass.', live_region_text(page))
            page.click(RESET_EXAMPLE)
            page.clock.run_for(SETTLE_MS)
            self.assertEqual(live_region_text(page), page.inner_text(ANSWER))
            self.assertIn('0.545 m', live_region_text(page))

    def assert_reset_disabled(self, page: Page, button: str) -> None:
        """Check that the reset looks and acts disabled at its target."""
        self.assertEqual(page.get_attribute(button, 'aria-disabled'), 'true')
        opacity = page.eval_on_selector(button, 'button => +getComputedStyle(button).opacity')
        self.assertLess(opacity, 1)
        before = shown_settings(page)
        page.keyboard.press('Space')
        self.assertEqual(shown_settings(page), before)

    def test_a_disabled_reset_retains_focus_on_repeated_activation(self) -> None:
        page = self.editable_page()
        self.assertEqual(page.get_attribute(RESET_EXAMPLE, 'aria-disabled'), 'true')
        labels = {RESET_ROBOT: "Reset to the robot's values",
                  RESET_EXAMPLE: "Reset to the example's values"}
        for button, label in labels.items():
            self.assertEqual(page.inner_text(button), label)
            self.assertEqual(page.get_attribute(button, 'aria-disabled'), 'false')
            page.press(button, 'Enter')
            self.assertTrue(page.eval_on_selector(button, HAS_FOCUS))
            self.assert_reset_disabled(page, button)
            self.assertTrue(page.eval_on_selector(button, HAS_FOCUS))

    def test_the_keyboard_stays_on_the_stepper_at_the_last_example(self) -> None:
        page = self.open_live_figure().page
        page.focus(f'{FIGURE} .ix-next')
        for _ in range(len(figures.EXAMPLES) - 1):
            page.keyboard.press('Enter')
        self.assertTrue(page.is_disabled(f'{FIGURE} .ix-next'))
        self.assertTrue(page.eval_on_selector(
            f'{FIGURE} .ix-previous', 'button => document.activeElement === button'))

    def test_the_keyboard_switches_robots_with_the_settings_folded(self) -> None:
        page = self.open_live_figure().page
        group = page.locator(FIGURE).get_by_role('group', name='Robot', exact=True)
        remo = group.get_by_role('button', name='Remo')
        diffbot = group.get_by_role('button', name='DiffBot')
        self.assertFalse(page.is_visible(RADIUS_INPUT))
        self.assertTrue(remo.is_visible())
        self.assertTrue(diffbot.is_visible())
        remo.focus()
        page.keyboard.press('Tab')
        self.assertTrue(diffbot.evaluate(HAS_FOCUS))
        page.keyboard.press('Space')
        self.assertEqual(diffbot.get_attribute('aria-pressed'), 'true')
        self.assertEqual(remo.get_attribute('aria-pressed'), 'false')
        self.assertEqual(page.inner_text(SETUP), 'Example values on DiffBot')
        self.assertFalse(page.is_visible(RADIUS_INPUT))
        self.assertFalse(page.is_visible(ANSWER))

    def test_the_keyboard_adjusts_the_radius_from_the_closed_settings(self) -> None:
        page = self.open_live_figure().page
        page.focus(DISCLOSURE)
        page.keyboard.press('Enter')
        self.assertTrue(page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => details.open'))
        before = int(page.input_value(RADIUS_INPUT))
        output = f'{FIGURE} output[for="{RADIUS.element_id}"]'
        shown = page.inner_text(output)
        page.focus(RADIUS_INPUT)
        page.keyboard.press('ArrowRight')
        self.assertEqual(int(page.input_value(RADIUS_INPUT)), before + RADIUS.step)
        self.assertNotEqual(page.inner_text(output), shown)
        self.assertTrue(page.evaluate(FOCUS_IN_FIGURE, FIGURE))


class TestArcAndCommandChanges(MotionLabPageCase):
    """Arc and command changes in the interactive figure."""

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
        page.click(f'{FIGURE} button[data-drive="{kind.value}"]')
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
            page.inner_text(SUMMARY),
            'Remo at 3.00 s. The command was to drive 0.6 m along an arc while turning 1.5 rad.'
            ' The odometry reports 0.399 m'
            ' forward, 0.372 m left and a turn of 1.500 rad. The model predicts'
            ' 0.391 m forward, 0.318 m left and a turn of 1.364 rad. These are predictions.'
            ' The simulation test does not drive an arc.',
        )

    def assert_curve_matches_samples(
        self, drawn: List[figures.PixelPoint], expected: List[figures.PixelPoint]
    ) -> None:
        """Compare every drawn sample with the predicted curve."""
        self.assertEqual(len(drawn), len(expected))
        for actual, predicted in zip(drawn, expected, strict=True):
            self.assertAlmostEqual(actual.x, predicted.x, delta=DRAWN_ROUNDING)
            self.assertAlmostEqual(actual.y, predicted.y, delta=DRAWN_ROUNDING)

    def assert_path_bends(self, drawn: List[figures.PixelPoint]) -> None:
        """Distinguish the halfway point of the arc from the midpoint of its chord."""
        start, end = drawn[0], drawn[-1]
        middle = figures.PixelPoint((start.x + end.x) / 2, (start.y + end.y) / 2)
        self.assertGreater(math.dist(drawn[MIDDLE_SAMPLE], middle), DRAWN_ROUNDING)

    def assert_path_ends_at_marker(
        self, page: Page, view: figures.DrawingView, end: figures.PixelPoint
    ) -> None:
        """Compare a path's last point with its dot or diamond."""
        symbol = '.ix-diamond' if view is figures.DrawingView.AXLE else '.ix-dot'
        marker = page.locator(f'{FIGURE} .ix-live-plot .ix-model {symbol}')
        self.assertTrue(marker.is_visible())
        center = marker.evaluate(MARKER_CENTER)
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
            self.assertTrue(path.evaluate(VISIBLE_STROKE))
            points = path.evaluate('line => Array.from(line.points, ({x, y}) => ({x, y}))')
            drawn = [figures.PixelPoint(**point) for point in points]
            self.assert_curve_matches_samples(drawn, expected)
            self.assert_path_bends(drawn)
            self.assert_path_ends_at_marker(page, view, drawn[-1])
            if view is figures.DrawingView.AXLE:
                self.assert_axle_dots_on_top(path)

    def test_radius_and_offset_markers_follow_the_predicted_arcs_on_remo(self) -> None:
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

    def test_the_keyboard_selects_the_arc_from_the_turn_button(self) -> None:
        page = self.open_live_figure().page
        page.focus(f'{FIGURE} button[data-drive="{figures.CommandKind.TURN.value}"]')
        page.keyboard.press('Tab')
        self.assertTrue(page.eval_on_selector(ARC_BUTTON, HAS_FOCUS))
        page.keyboard.press('Enter')
        self.assertEqual(page.eval_on_selector_all(COMMANDS, PRESSED_COMMANDS), [ARC.value])
        self.assertTrue(page.is_visible(NO_CHECKS_HINT))
        self.assertTrue(page.eval_on_selector(ARC_BUTTON, HAS_FOCUS))
        page.press(PLAY, 'Enter')
        self.assertTrue(page.eval_on_selector(PLAY, HAS_FOCUS))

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
        question = expected_prompt(example, other).question
        page = self.open_live_figure().page
        page.click(ARC_BUTTON)
        self.assertIn(figures.NO_CHECKS_HINT, live_region_text(page))
        page.click(f'{FIGURE} button[data-drive="{other.value}"]')
        self.assertEqual(live_region_text(page),
                         f'Example 1 of {len(figures.EXAMPLES)}. Example values on Remo.'
                         f' {question}')

    def test_contact_answers_follow_the_robot_on_the_turn_and_arc_at_the_end(self) -> None:
        page = self.editable_page(reduced_motion='reduce')
        open_example(page, 'contact')
        for command in ('turn', 'arc'):
            page.click(f'{FIGURE} button[data-drive="{command}"]')
            page.click(PLAY)
            for robot in ('DiffBot', 'Remo'):
                angle = '1.270 rad' if robot == 'DiffBot' else '1.278 rad'
                gap = '6.5 cm' if robot == 'DiffBot' else '6.3 cm'
                page.click(robot_button(robot.lower()))
                answer = page.inner_text(ANSWER)
                self.assertIn(f'on {robot}, {command} at 3.00 s.', answer)
                self.assertIn(angle, answer)
                self.assertEqual(shown_motion_rows(page)[-1].turned, angle)
                self.assertIn(answer, live_region_text(page))
                if command == 'arc':
                    self.assertIn(gap, answer)
                    self.assertIn('no test checks', live_region_text(page))
                else:
                    self.assertEqual(shown_check_rows(page)[-1].result, FAILS)

    def test_printing_the_arc_shows_only_the_static_figure(self) -> None:
        page = self.open_live_figure().page
        page.click(ARC_BUTTON)
        set_scrubber_step(page, LAST_SAMPLE)
        self.assertTrue(page.is_visible(NO_CHECKS_HINT))
        page.emulate_media(media=PRINT)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-static'))
        for live_only in ('.ix-live-plot', '.ix-no-checks', f'button[data-drive="{ARC.value}"]',
                          '.ix-shown-answer', '.ix-summary'):
            self.assertFalse(page.is_visible(f'{FIGURE} {live_only}'), live_only)
        # Paper has each example's question and answer for the drive that the example opens with
        opening_drives = [example.command.value for example in figures.EXAMPLES]
        for part in ('.ix-question', '.ix-answer'):
            self.assertEqual(page.eval_on_selector_all(f'{FIGURE} {part}', VISIBLE_DRIVES),
                             opening_drives, part)

    def test_the_completed_arc_fits_a_narrow_screen(self) -> None:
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

    def test_the_enlarged_arc_fits_in_one_window(self) -> None:
        page = self.open_live_figure(reduced_motion='reduce', **FULL_HD).page
        page.click(ARC_BUTTON)
        page.click(PLAY)
        page.click(ENLARGE)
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

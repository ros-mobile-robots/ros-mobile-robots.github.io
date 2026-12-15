"""Browser tests of the URDF explorer on the Robot Description page, in the built site.

Build the site first, then run from the repository root:

    mkdocs build --strict
    python -m unittest discover -s tests/browser -v
"""

from collections import Counter
import contextlib
import json
import math
from pathlib import Path
import sys
import time
from typing import Any
from typing import Iterator
from typing import NamedTuple
from typing import TypedDict
import unittest
from unittest import mock
from urllib.parse import urlparse

from local_site import chromium
from local_site import open_page
from local_site import OpenedPage
from local_site import served_site
from local_site import SITE_DIR
from local_site import SITE_HOSTS
from playwright.sync_api import Browser
from playwright.sync_api import JSHandle
from playwright.sync_api import Locator
from playwright.sync_api import Page
from playwright.sync_api import Request

# The explorer's build script has the list of the files that are the 3D view's code
SCRIPTS = Path(__file__).resolve().parent.parent.parent / 'scripts'
sys.path.insert(0, str(SCRIPTS / 'urdf-explorer'))

PAGE = '/robot-description/'
FIGURE = 'figure[data-ix="urdf-explorer"]'
LOAD_TIMEOUT_MS = 120000
FAILURE_TIMEOUT_MS = 60000
BEFORE_OPEN_MS = 500
WHEEL_DELTA = 120
MID_MOVE_MS = 128
AFTER_MOVE_MS = 400
SMALL_PHONE_WIDTH = 320
PHONE_WIDTH = 390
PHONE_HEIGHT = 844
DESKTOP_WIDTH = 1440
DESKTOP_HEIGHT = 900
WINDOWS = [
    {'width': DESKTOP_WIDTH, 'height': DESKTOP_HEIGHT},
    {'width': 1024, 'height': 768},
    {'width': PHONE_WIDTH, 'height': PHONE_HEIGHT},
]
LARGE_WINDOW = {'width': 2000, 'height': 1050}
THEMES = {'light': 'default', 'dark': 'slate'}
CANVAS_EDGE = 1  # Maximum absolute x, y or depth in normalized device coordinates.
CUBE = f'{FIGURE} .ix-view-cube'
CUBE_HELP = 'Click a cube face to look from that side. Drag the cube to turn.'
PAST_THRESHOLD_PX = 6  # One pixel beyond the picking tolerance.
# Both cap presets offset x by 0.1 mm at a distance of at least 455 mm.
CAP_HEADING_TOLERANCE = 0.00023
# FRAMING measures the camera's gaze from the eye toward the target.
CUBE_DIRECTIONS: dict[str, list[float]] = {
    'Front': [-1, 0, 0], 'Back': [1, 0, 0],
    'Left': [0, -1, 0], 'Right': [0, 1, 0],
    'Top': [0, 0, -1], 'Below': [0, 0, 1],
}
WHEEL_STATE = f"""() => {{
    const root = document.querySelector('{FIGURE}');
    return {{
        distance: root.ixView.debug().camera.position.length(),
        page: window.scrollY,
        dialog: root.querySelector('dialog').scrollTop,
    }};
}}"""
# What the 3D view needs. None of it may be requested before the reader opens the view
VIEW_FILES = (
    'three-0.170.0', 'urdf-loader-0.13.1', 'urdf-explorer-view.js', '.urdf', '.glb',
    'robot05.json',
)
# Where the site keeps its own scripts and the explorer's data
VIEW_FOLDERS = ('/js/', '/resources/urdf-explorer/')

# The positions of a robot's link frames in its root frame, in mm
POSITIONS = f"""() => {{
    const model = document.querySelector('{FIGURE}').ixView.debug().model;
    const result = {{}};
    for (const link of Object.values(model.links)) {{
        link.updateWorldMatrix(true, false);
        const matrix = link.matrixWorld.elements;
        result[link.name] = matrix.slice(12, 15).map((value) => Math.round(value * 1e4) / 10);
    }}
    return result;
}}"""
# The direction of a link's x axis in the root frame
X_AXIS = f"""(name) => {{
    const link = document.querySelector('{FIGURE}').ixView.debug().model.links[name];
    link.updateWorldMatrix(true, false);
    const axis = [...link.matrixWorld.elements].slice(0, 3);
    return axis.map((value) => Math.round(value * 1e3) / 1e3);
}}"""
# In normalized device coordinates, positive y points up and negative x points left.
POLE_DIRECTIONS = f"""() => {{
    const {{ camera, model }} = document.querySelector('{FIGURE}').ixView.debug();
    const base = model.links.base_link;
    const project = (x, y) =>
        base.localToWorld(base.position.clone().set(x, y, 0)).project(camera);
    const origin = project(0, 0);
    const distance = 0.05;  // 50 mm along each axis of base_link
    const forward = project(distance, 0).sub(origin);
    const left = project(0, distance).sub(origin);
    return {{
        forwardX: forward.x, forwardY: forward.y, leftX: left.x, leftY: left.y,
    }};
}}"""
# The slider, its output and accessible text, and the two wheel joint angles in degrees
WHEELS = f"""() => {{
    const root = document.querySelector('{FIGURE}');
    const {{ model }} = root.ixView.debug();
    const data = JSON.parse(root.querySelector('.ix-data').textContent);
    const slider = root.querySelector('.ix-wheels');
    return {{
        slider: slider.value,
        shown: slider.closest('.ix-control').querySelector('output').textContent,
        aria: slider.getAttribute('aria-valuetext'),
        joints: data.wheelJoints.map(
            (name) => Math.round(model.joints[name].angle * 180 / Math.PI)),
    }};
}}"""
# The buttons of the link list that reach beyond the inside of their panel or cut their name
# off, with the distance in px by which they do
BUTTONS_OUTSIDE_PANEL = """(tree) => {
    const panel = tree.closest('.ix-panel');
    const box = panel.getBoundingClientRect(), style = getComputedStyle(panel);
    const left = box.left + parseFloat(style.paddingLeft);
    const right = box.right - parseFloat(style.paddingRight);
    const outside = [];
    for (const button of tree.querySelectorAll('button')) {
        const own = button.getBoundingClientRect();
        const beyond = Math.max(left - own.left, own.right - right);
        const cut = button.scrollWidth - button.clientWidth;
        if (beyond > 0.5 || cut > 0) outside.push([button.dataset.link, Math.max(beyond, cut)]);
    }
    return outside;
}"""


# Project a point in the footprint frame into the canvas in CSS pixels.
CANVAS_POINT = """async (root, center) => {
    await new Promise(requestAnimationFrame);
    const {camera} = root.ixView.debug();
    const point = camera.position.clone().fromArray(center).project(camera);
    const canvas = root.querySelector('.ix-canvas');
    return {x: (1 + point.x) * canvas.clientWidth / 2,
            y: (1 - point.y) * canvas.clientHeight / 2};
}"""
CASTER_BASE = 'rear_caster_base_link'
CASTER_WHEEL = 'rear_caster_wheel_link'
CASTER_HUB_M = [-0.14165, 0, 0.0148]
# The fork covers the hub in Side. Pick the exposed tire below it.
CASTER_TIRE_M = [CASTER_HUB_M[0], 0, 0.005]
# The base joint is 4.5 mm above chassis_link. Its center of mass is 20 mm below the joint.
CASTER_CENTER_M = [-0.0185 - 0.076, 0, 0.0503 + 0.0045 - 0.020]

# Project the eight corners of each bounding box. The canvas edges are at −1 and +1.
FRAMING = """async (root, clockPaused) => {
    if (!clockPaused) await new Promise(requestAnimationFrame);
    const {camera, content, selectionBox, state, target} = root.ixView.debug();
    const project = camera.projectionMatrix.clone().multiply(camera.matrixWorldInverse);
    const extent = box => {
        const {min, max} = box.applyMatrix4(project);
        return Math.max(Math.abs(min.x), Math.abs(min.y), Math.abs(max.x), Math.abs(max.y));
    };
    const bounds = part => selectionBox.box.clone().setFromObject(part);
    const selectedPart = layer => {
        const part = content[layer].find(item =>
            item.visible && item.parent.name === state.selected);
        return part ? extent(bounds(part)) : null;
    };
    const direction = camera.getWorldDirection(camera.position.clone());
    return {
        direction: direction.toArray(),
        eye: camera.position.toArray(),
        target: target.toArray(), radius: camera.position.distanceTo(target),
        robot: Math.max(...content.visual.map(part => extent(bounds(part)))),
        selected: selectionBox.visible ? extent(selectionBox.box.clone()) : null,
        visual: selectedPart('visual'), collision: selectedPart('collision'),
    };
}"""


class ScreenPoint(NamedTuple):
    """A mouse position in CSS pixels from the viewport's top left."""

    x: float
    y: float


def screen_center(element: Locator) -> ScreenPoint:
    """Return the center of the element's screen rectangle, also for a skewed square."""
    box = element.bounding_box()
    if box is None:
        raise ValueError(f'No screen rectangle for {element}')
    return ScreenPoint(round(box['x'] + box['width'] / 2), round(box['y'] + box['height'] / 2))


def cube_face(page: Page, name: str) -> Locator:
    """Find the square by the name drawn beside the square in its SVG group."""
    return page.locator(f'{CUBE} g').filter(has_text=name).locator('rect')


def cube_capture(page: Page) -> JSHandle:
    """Track capture of the next mouse press on the cube by its actual pointer ID."""
    return page.locator(CUBE).evaluate_handle("""svg => {
        let pointerId;
        svg.addEventListener('pointerdown', event => {
            pointerId = event.pointerId;
        }, {once: true});
        return {
            active: () => svg.hasPointerCapture(pointerId),
            cancel: () => svg.dispatchEvent(new PointerEvent('pointercancel', {pointerId})),
            release: () => svg.releasePointerCapture(pointerId),
        };
    }""")


def camera_messages(page: Page) -> JSHandle:
    """Record each change to the camera's live region, including repeated messages."""
    return page.locator(f'{FIGURE} .ix-camera [role="status"]').evaluate_handle("""region => {
        const log = [];
        const observer = new MutationObserver(records => {
            for (const record of records) log.push(record.target.textContent);
        });
        observer.observe(region, {childList: true, subtree: true, characterData: true});
        return log;
    }""")


def canvas_events(page: Page) -> JSHandle:
    """Record each mouse press, release and click received by the canvas."""
    return page.locator(f'{FIGURE} .ix-canvas').evaluate_handle("""canvas => {
        const received = [];
        for (const type of ['pointerdown', 'pointerup', 'click']) {
            canvas.addEventListener(type, () => received.push(type));
        }
        return received;
    }""")


def scene_draws(page: Page) -> JSHandle:
    """Count completed renders of the robot's scene."""
    return page.locator(FIGURE).evaluate_handle("""root => {
        const scene = root.ixView.debug().model.parent;
        let count = 0;
        scene.onAfterRender = () => count++;
        return () => count;
    }""")


class CameraWindow(NamedTuple):
    """The page and display settings for a camera check."""

    page: Page
    theme: str
    width: int
    enlarged: bool


class Bounds(TypedDict):
    """The edges and size of a browser rectangle in CSS pixels."""

    left: float
    right: float
    top: float
    bottom: float
    width: float
    height: float


class WheelProjection(NamedTuple):
    """The wheel frame and drawing edges in viewport coordinates."""

    canvas: Bounds
    cube: Bounds
    origin: ScreenPoint
    tips: dict[str, ScreenPoint]


def project_wheel_frame(page: Page) -> WheelProjection:
    """Read both rectangles and project the actual axis segments after the next draw."""
    frame = page.locator(FIGURE).evaluate("""async (root, name) => {
        await new Promise(requestAnimationFrame);
        const {model, camera, content} = root.ixView.debug();
        const axes = content.frames.find(frame => frame.parent === model.links[name]);
        const segments = axes.geometry.getAttribute('position');
        const canvas = root.querySelector('.ix-canvas').getBoundingClientRect();
        const cube = root.querySelector('.ix-view-cube').getBoundingClientRect();
        const project = index => {
            const point = axes.position.clone().fromBufferAttribute(segments, index);
            axes.localToWorld(point).project(camera);
            return {x: canvas.left + (1 + point.x) * canvas.width / 2,
                y: canvas.top + (1 - point.y) * canvas.height / 2};
        };
        // Each segment starts at the origin and ends at its tip.
        return {canvas: canvas.toJSON(), cube: cube.toJSON(), origin: project(0),
            tips: {x: project(1), y: project(3), z: project(5)}};
    }""", LEFT_WHEEL)
    return WheelProjection(
        frame['canvas'], frame['cube'], ScreenPoint(**frame['origin']),
        {name: ScreenPoint(**tip) for name, tip in frame['tips'].items()},
    )


class CameraLayout(TypedDict):
    """One measurement of the drawing, controls, help lines and projected robot."""

    frame: Bounds
    canvas: Bounds
    views: list[Bounds]
    turns: list[Bounds]
    zoom: list[Bounds]
    toggle: Bounds
    frame_buttons: list[Bounds]
    lines: list[Bounds]
    framed: bool
    fits: bool
    enlarged: bool
    small: list[str]
    blocked: list[str]
    robot: float


class Preset(NamedTuple):
    """The expected button, visible layers and selection of one lesson step."""

    key: str
    label: str
    layers: set[str]
    selection: str | None


LEFT_WHEEL = 'front_left_wheel'
LINK_COUNT = 11
FRAMES = Preset('frames', '4. Frames', {'visual', 'frames'}, LEFT_WHEEL)
PRESETS = [
    Preset('visual', '1. What you see', {'visual'}, None),
    Preset('collision', '2. What collides', {'visual', 'collision'}, LEFT_WHEEL),
    Preset('inertia', '3. Where the mass is', {'visual', 'inertia', 'com'}, LEFT_WHEEL),
    FRAMES,
]
LAYER_LABELS = {
    'visual': 'Visual shapes', 'collision': 'Collision shapes', 'inertia': 'Inertia boxes',
    'com': 'Centers of mass', 'frames': 'Frames',
}

# Count objects that are visible all the way up to the scene, including their ancestors.
LAYER_STATE = """(root) => {
    const { content, state } = root.ixView.debug();
    const visible = (object) => {
        for (let node = object; node; node = node.parent) {
            if (!node.visible) return false;
            if (node.isScene) {
                let drawn = false;
                object.traverseVisible(child => {
                    if (child.geometry && child.material.visible) drawn = true;
                });
                return drawn;
            }
        }
        return false;
    };
    const inputs = [...root.querySelectorAll('[data-layer]')];
    const label = root.querySelector('.ix-frame-label');
    return {
        counts: Object.fromEntries(Object.entries(content).map(([layer, objects]) =>
            [layer, objects.filter(visible).length])),
        checked: inputs.filter(input => input.checked).map(input => input.dataset.layer),
        labels: Object.fromEntries(inputs.map(input =>
            [input.dataset.layer, input.closest('label').textContent.trim()])),
        selected: state.selected,
        label: label.hidden ? null : label.textContent,
        tree: [...root.querySelectorAll('.ix-tree [aria-pressed=true]')]
            .map(button => button.dataset.link),
        info: root.querySelector('.ix-link-name')?.textContent ?? null,
        canvas: root.querySelector('.ix-canvas').getAttribute('aria-label'),
    };
}"""

# Box dimensions, center and direction of the inertial z axis in the robot's root frame.
INERTIA = f"""(name) => {{
    const {{ content, model }} = document.querySelector('{FIGURE}').ixView.debug();
    const belongsToLink = object => object.parent.parent === model.links[name];
    const box = content.inertia.find(belongsToLink);
    const dot = content.com.find(belongsToLink);
    box.geometry.computeBoundingBox();
    const size = box.geometry.boundingBox.getSize(box.position.clone());
    size.multiply(box.getWorldScale(box.position.clone()));
    const center = object => object.getWorldPosition(object.position.clone()).toArray();
    const axis = box.getWorldDirection(box.position.clone()).toArray();
    return {{
        size: size.toArray(), axis, box: center(box), dot: center(dot),
        visible: box.visible && dot.visible,
    }};
}}"""


class TestBuiltRobotFiles(unittest.TestCase):
    """The files that MkDocs distributes with the explorer."""

    def test_the_built_site_has_only_diffbots_files_and_preserves_their_bytes(self) -> None:
        """Check the complete resource tree, including the plate, notices and poster."""
        from build import DATA_DIR

        built = SITE_DIR / 'resources' / 'urdf-explorer'
        files = {path.relative_to(DATA_DIR) for path in DATA_DIR.rglob('*') if path.is_file()}
        self.assertEqual({path.relative_to(built) for path in built.rglob('*') if path.is_file()},
                         files)
        self.assertEqual(list(built.glob('*.urdf')), [built / 'diffbot.urdf'])
        for name in files:
            self.assertEqual((built / name).read_bytes(), (DATA_DIR / name).read_bytes(), name)


class TestUrdfExplorerPage(unittest.TestCase):
    """The explorer in the page: nothing loads before it is opened, and it shows the URDF."""

    base: str
    browser: Browser

    @classmethod
    def setUpClass(cls) -> None:
        """Serve the site and start Chromium with WebGL for the explorer's 3D view."""
        # If Chromium fails to start, unittest skips tearDownClass but runs class cleanups.
        resources = contextlib.ExitStack()
        cls.addClassCleanup(resources.close)
        cls.base = resources.enter_context(served_site())
        cls.browser = resources.enter_context(chromium(webgl=True))

    def open_robot_description(self, **options: Any) -> OpenedPage:
        """Open Robot Description and close its browser context after the test."""
        opened = open_page(self.browser, self.base, PAGE, **options)
        self.addCleanup(opened.context.close)
        return opened

    def open_view(self, **options: Any) -> OpenedPage:
        """Open the page and wait for the explorer's 3D view."""
        opened = self.open_robot_description(**options)
        opened.page.click(f'{FIGURE} .ix-open')
        opened.page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=LOAD_TIMEOUT_MS)
        return opened

    def view_requests(self, page: Page) -> Counter[str]:
        """Record the local scripts and robot files the page requests from now on."""
        files: Counter[str] = Counter()

        def record_file(request: Request) -> None:
            """Keep the path of a local file, excluding the poster."""
            if request.url.startswith(f'{self.base}/'):
                path = urlparse(request.url).path
                if path.startswith(VIEW_FOLDERS) and not path.endswith('.webp'):
                    files[path] += 1

        page.on('request', record_file)
        return files

    def test_page_requests_no_3d_files_before_the_view_opens(self) -> None:
        """Check that the site's request handler saw no attempt to load the view's files."""
        opened = self.open_robot_description(blocked=VIEW_FILES)
        opened.page.wait_for_timeout(BEFORE_OPEN_MS)
        self.assertEqual(opened.log.blocked, [])
        self.assertTrue(opened.page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertFalse(opened.page.is_visible(f'{FIGURE} .ix-camera'))
        self.assertTrue(opened.page.is_visible(f'{FIGURE} .ix-open'))
        self.assertEqual(opened.log.errors, [])

    def test_opening_the_view_requests_each_counted_local_file_once(self) -> None:
        """Compare the local requests from the click onwards with the build script's list."""
        from build import VIEWER_FILES

        page = self.open_robot_description().page
        figure = page.locator(FIGURE)
        self.assertRegex(figure.locator('.ix-download').inner_text(), r'^About \d\.\d MB$')
        data = json.loads(figure.locator('.ix-data').text_content() or '')
        fetched = self.view_requests(page)
        figure.locator('.ix-open').click()
        page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=LOAD_TIMEOUT_MS)
        counted = {f'/js/{file}' for file in VIEWER_FILES}
        counted.add(f'/resources/urdf-explorer/{data["urdf"]}')
        models = set(data['visuals'].values())
        counted.update(f'/resources/urdf-explorer/meshes/{file}' for file in models)
        self.assertEqual(fetched, Counter(counted))
        self.assertEqual(figure.locator('[data-step="visual"]:focus').count(), 1)

    def test_opening_the_view_shows_the_canvas_and_hint_without_errors_or_extra_hosts(
        self,
    ) -> None:
        """Check the page log and the two elements that replace the poster."""
        opened = self.open_view()
        page = opened.page
        self.assertEqual(opened.log.errors, [])
        self.assertLessEqual(set(opened.log.other_hosts), SITE_HOSTS)
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-canvas'))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-view-hint'))

    def test_opening_the_view_keeps_the_caption_first_and_below_the_stage(self) -> None:
        """Check the caption's parent, child order and placement with and without a dialog."""
        page = self.open_robot_description().page
        figure = page.locator(FIGURE)
        for live in (False, True):
            with self.subTest(live=live):
                if live:
                    figure.locator('.ix-open').click()
                    page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=LOAD_TIMEOUT_MS)
                self.assertEqual(figure.locator('figcaption').count(), 1)
                self.assertTrue(figure.evaluate("""root => {
                    const caption = root.querySelector('figcaption');
                    const stage = root.querySelector('.ix-stage').getBoundingClientRect();
                    return root.firstElementChild === caption &&
                        caption.getBoundingClientRect().top >= stage.bottom;
                }"""))

    def test_the_single_robot_has_one_tree_button_per_link_and_no_selector(self) -> None:
        """Compare the live tree with DiffBot's link names."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        self.assertEqual(figure.locator('select').count(), 0)
        positions = page.evaluate(POSITIONS)
        self.assertEqual(len(positions), LINK_COUNT)
        buttons = figure.locator('.ix-tree button').evaluate_all(
            'buttons => buttons.map(button => button.dataset.link)'
        )
        self.assertCountEqual(buttons, positions.keys())

    def test_diffbot_base_chassis_and_wheels_are_at_their_footprint_positions(self) -> None:
        """Check frame positions in mm, rounded to the nearest 0.1 mm."""
        base_height_mm = 50.3
        chassis_x_mm = -18.5
        half_track_mm = 69
        hub_height_mm = 33.3
        page = self.open_view().page
        positions = page.evaluate(POSITIONS)
        self.assertEqual(positions['base_footprint'], [0, 0, 0])
        self.assertEqual(positions['base_link'], [0, 0, base_height_mm])
        self.assertEqual(positions['front_left_wheel'], [0, half_track_mm, hub_height_mm])
        self.assertEqual(positions['front_right_wheel'], [0, -half_track_mm, hub_height_mm])
        self.assertEqual(positions['chassis_link'], [chassis_x_mm, 0, base_height_mm])

    def test_frames_names_the_wheel_when_the_chassis_or_no_link_is_selected(self) -> None:
        """Turn the wheels with the chassis selected, then click empty space."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        figure.locator('[data-link="chassis_link"]').click()
        quarter_turn_degrees = 90
        figure.locator('.ix-wheels').fill(str(quarter_turn_degrees))
        self.assertEqual(page.evaluate(WHEELS)['joints'], [quarter_turn_degrees] * 2)
        instruction = figure.locator('[data-step-text="frames"]:not(.ix-derived):visible')
        expected = (
            'Select the left drive wheel. Set Turn the drive wheels to 0°, then slide to +90°. '
            "The wheel's x axis turns from forward to down. "
            'The base frames stay fixed with x forward, y left and z up.'
        )
        self.assertEqual(figure.locator('.ix-link-name').inner_text(), 'chassis_link')
        self.assertIn('x points forward', figure.locator('.ix-info').inner_text())
        self.assertEqual(instruction.inner_text(), expected)
        inset_px = 10
        figure.locator('.ix-canvas').click(position={'x': inset_px, 'y': inset_px})
        self.assertIsNone(figure.evaluate(LAYER_STATE)['selected'])
        self.assertEqual(instruction.inner_text(), expected)

    def test_the_left_wheels_x_axis_points_down_in_the_drawing_and_text_at_90_degrees(
        self,
    ) -> None:
        """Compare the actual axis segments and their labels after a positive quarter turn."""
        page = self.open_view().page
        page.click(f'{FIGURE} [data-step="frames"]')
        self.assertEqual(page.evaluate(X_AXIS, LEFT_WHEEL), [1, 0, 0])
        info = page.locator(f'{FIGURE} .ix-info')
        self.assertIn('x points forward', info.inner_text())
        page.fill(f'{FIGURE} .ix-wheels', '90')
        self.assertIn('x points down. y points left. z points forward.', info.inner_text())
        axes = page.eval_on_selector(FIGURE, """async (root, name) => {
            await new Promise(requestAnimationFrame);
            const {model, camera, content} = root.ixView.debug();
            const helper = content.frames.find(frame => frame.parent === model.links[name]);
            const canvas = root.querySelector('.ix-canvas').getBoundingClientRect();
            const origin = helper.getWorldPosition(helper.position.clone());
            const segments = helper.geometry.getAttribute('position');
            const ends = [1, 3, 5].map(index =>
                helper.localToWorld(origin.clone().fromBufferAttribute(segments, index)));
            const direction = ends[0].clone().sub(origin).normalize();
            const distances = ends.map((end, index) => {
                const tip = end.project(camera);
                const marker = root.querySelectorAll('.ix-axis-label')[index];
                const box = marker.getBoundingClientRect();
                return Math.hypot(
                    box.left + box.width / 2 - canvas.left - (1 + tip.x) * canvas.width / 2,
                    box.top + box.height / 2 - canvas.top - (1 - tip.y) * canvas.height / 2);
            });
            return {visible: helper.visible, direction: direction.toArray(), distances};
        }""", LEFT_WHEEL)
        self.assertTrue(axes['visible'])
        self.assert_vector(axes['direction'], [0, 0, -1])
        markers = page.locator(f'{FIGURE} .ix-axis-label:visible')
        self.assertEqual(markers.all_text_contents(), ['x', 'y', 'z'])
        max_label_distance_px = 12
        self.assertLess(max(axes['distances']), max_label_distance_px)

    def assert_axis_label_gaps(self, page: Page) -> None:
        """Measure the three edge gaps after the viewer has placed the circular labels."""
        gaps = page.eval_on_selector(FIGURE, """async root => {
            await new Promise(requestAnimationFrame);
            const labels = [...root.querySelectorAll('.ix-axis-label:not([hidden])')];
            const circles = labels.map(label => {
                const box = label.getBoundingClientRect();
                return {name: label.textContent, x: box.x + box.width / 2,
                    y: box.y + box.height / 2, radius: Math.max(box.width, box.height) / 2};
            });
            return Object.fromEntries(circles.map((circle, index) => {
                const next = circles[(index + 1) % circles.length];
                const distance = Math.hypot(circle.x - next.x, circle.y - next.y);
                return [circle.name + next.name, distance - circle.radius - next.radius];
            }));
        }""")
        minimum_gap_px = 2
        self.assertCountEqual(gaps, ['xy', 'yz', 'zx'])
        for pair, gap in gaps.items():
            self.assertGreaterEqual(gap, minimum_gap_px, f'{pair}: {gaps}')

    def test_axis_labels_stay_separate_in_top_and_zoomed_out_front_views_on_a_phone(self) -> None:
        """Check Top at 45° and Front at +90° after six and eight clicks on Zoom out."""
        page = self.open_view(
            width=PHONE_WIDTH, height=PHONE_HEIGHT, is_mobile=True, has_touch=True,
            reduced_motion='reduce',
        ).page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        figure.locator('[data-view="top"]').click()
        top_angle_degrees = 45
        figure.locator('.ix-wheels').fill(str(top_angle_degrees))
        self.assert_axis_label_gaps(page)
        self.assertIn('x points along (0.707, 0, -0.707)', figure.locator('.ix-info').inner_text())
        figure.locator('[data-view="front"]').click()
        front_angle_degrees = 90
        figure.locator('.ix-wheels').fill(str(front_angle_degrees))
        zoom_out = figure.get_by_role('button', name='Zoom out')
        camera_x = 'root => root.ixView.debug().camera.position.x'
        previous_x_m = figure.evaluate(camera_x)
        clicks = 0
        for target in (6, 8):
            with self.subTest(zoom_out_clicks=target):
                while clicks < target:
                    zoom_out.click()
                    clicks += 1
                current_x_m = figure.evaluate(camera_x)
                self.assertGreater(current_x_m, previous_x_m)
                previous_x_m = current_x_m
                self.assert_axis_label_gaps(page)

    def test_each_view_button_moves_the_camera_and_reset_restores_the_first_view(self) -> None:
        """Check the actual camera position and the pressed button on opening, clicks and reset."""
        from build import VIEWS

        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        buttons = figure.locator('[data-view]')
        self.assertEqual(buttons.all_text_contents(), ['3D', 'Front', 'Side', 'Top', 'Below'])
        pressed = figure.locator('[data-view][aria-pressed="true"]')
        position = 'root => root.ixView.debug().camera.position.toArray()'
        first = VIEWS[0]
        self.assertEqual(pressed.all_text_contents(), [first.label])
        self.assert_vector(figure.evaluate(position), list(first.position))
        for view in [*VIEWS[1:], first]:
            with self.subTest(view=view.label):
                figure.get_by_role('button', name=view.label, exact=True).click()
                self.assertEqual(pressed.all_text_contents(), [view.label])
                self.assert_vector(figure.evaluate(position), list(view.position))
        figure.locator('[data-view="side"]').click()
        figure.locator('.ix-settings summary').click()
        figure.locator('.ix-reset').click()
        self.assertEqual(pressed.all_text_contents(), [first.label])
        self.assert_vector(figure.evaluate(position), list(first.position))

    def test_a_fit_interrupting_top_keeps_the_direction_and_releases_the_button(self) -> None:
        """Stop between 3D and Top with either fit button or the whole-view key."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        figure.locator(f'[data-link="{CASTER_WHEEL}"]').click()
        pressed = figure.locator('[data-view][aria-pressed="true"]')
        for control in ('.ix-whole', '.ix-focus', '0'):
            with self.subTest(control=control):
                figure.locator('[data-view="3d"]').click()
                page.clock.run_for(AFTER_MOVE_MS)
                figure.locator('[data-view="top"]').click()
                page.clock.run_for(MID_MOVE_MS)
                middle = figure.evaluate(FRAMING, True)
                self.assertEqual(pressed.all_text_contents(), ['Top'])
                self.assertGreater(middle['direction'][2], -0.999)
                self.assertLess(middle['direction'][2], -0.5)
                if control == '0':
                    figure.locator('.ix-canvas').press(control)
                else:
                    figure.locator(control).click()
                page.clock.run_for(AFTER_MOVE_MS)
                final = figure.evaluate(FRAMING, True)
                self.assert_vector(final['direction'], middle['direction'])
                self.assertNotEqual(final['eye'], middle['eye'])
                self.assertEqual(pressed.count(), 0)

    def open_timed_view(self, *, enlarged: bool = True, phone: bool = False) -> Page:
        """Open the drawing and pause its clock before the first timed move."""
        page = self.open_view(
            width=PHONE_WIDTH if phone else DESKTOP_WIDTH,
            height=PHONE_HEIGHT if phone else DESKTOP_HEIGHT,
            is_mobile=phone, has_touch=phone, reduced_motion='no-preference',
        ).page
        if enlarged:
            page.click(f'{FIGURE} .ix-enlarge')
        clock_start_ms = 60000
        page.clock.install(time=0)
        page.clock.pause_at(clock_start_ms)
        return page

    def open_cube(self) -> Page:
        """Show the wide drawing in the dialog with instant camera moves."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT,
                              reduced_motion='reduce').page
        page.click(f'{FIGURE} .ix-enlarge')
        return page

    def show_cube_faces(self, page: Page, start: str) -> None:
        """Expose the front left, right side or rear right of the robot."""
        figure = page.locator(FIGURE)
        view = 'side' if start == 'side' else '3d'
        figure.locator(f'[data-view="{view}"]').click()
        if start == 'rear':
            half_turn_steps = 8
            downward_steps = 2
            canvas = figure.locator('.ix-canvas')
            for _ in range(half_turn_steps):
                canvas.press('ArrowRight')
            for _ in range(downward_steps):
                canvas.press('ArrowDown')
        page.evaluate('() => new Promise(requestAnimationFrame)')

    def assert_visible_faces(self, page: Page, names: list[str]) -> None:
        """Check which faces are painted and which names belong to those faces."""
        labels = page.locator(f'{CUBE} rect:visible').evaluate_all("""squares =>
            squares.map(square => square.parentNode.querySelector('text').textContent)""")
        self.assertCountEqual(labels, names)

    def assert_cube_direction(self, page: Page, name: str) -> None:
        """Compare the camera's gaze with the named axis after the next draw."""
        direction = page.locator(FIGURE).evaluate(FRAMING)['direction']
        if name in ('Top', 'Below'):
            self.assertLess(math.dist(direction, CUBE_DIRECTIONS[name]), CAP_HEADING_TOLERANCE)
        else:
            self.assert_vector(direction, CUBE_DIRECTIONS[name])

    def assert_upright_cube_label(self, page: Page, name: str) -> None:
        """Check that the named face has visible, horizontal text in screen coordinates."""
        label = page.locator(f'{CUBE} g').filter(has_text=name).locator('text:visible')
        self.assertEqual(label.all_text_contents(), [name])
        self.assertTrue(label.evaluate("""text => {
            const matrix = text.getScreenCTM();
            const axisTolerance = 1e-6;
            return matrix.a > 0 && matrix.d > 0 &&
                Math.abs(matrix.b) < axisTolerance && Math.abs(matrix.c) < axisTolerance;
        }"""))

    def assert_label_fits_face(self, page: Page, name: str) -> None:
        """Check all four corners of the visible word against the painted face."""
        self.assertTrue(cube_face(page, name).evaluate("""square => {
            const box = square.parentNode.querySelector('text').getBoundingClientRect();
            const toFace = square.getScreenCTM().inverse();
            return [box.left, box.right].every(horizontal =>
                [box.top, box.bottom].every(vertical =>
                    square.isPointInFill(new DOMPoint(horizontal, vertical)
                        .matrixTransform(toFace))));
        }"""), name)

    def test_cube_cap_names_read_horizontally_before_a_click(self) -> None:
        """Read both caps at an angle and after turning sideways from the opening view."""
        page = self.open_cube()
        canvas = page.locator(f'{FIGURE} .ix-canvas')
        sideways_steps = 2
        for start, name in {'3d': 'Top', 'rear': 'Below'}.items():
            with self.subTest(start=start):
                if start == 'rear':
                    self.show_cube_faces(page, start)
                self.assert_upright_cube_label(page, name)
                self.assert_label_fits_face(page, name)
                for _ in range(sideways_steps):
                    canvas.press('ArrowRight')
                page.evaluate('() => new Promise(requestAnimationFrame)')
                self.assert_upright_cube_label(page, name)
                self.assert_label_fits_face(page, name)

    def test_a_thin_below_face_keeps_its_title_without_cramped_text(self) -> None:
        """Tilt up one step from the rear view until only a sliver of Below remains."""
        page = self.open_cube()
        self.show_cube_faces(page, 'rear')
        page.locator(f'{FIGURE} .ix-canvas').press('ArrowUp')
        page.evaluate('() => new Promise(requestAnimationFrame)')
        face = page.locator(f'{CUBE} g').filter(has_text='Below')
        self.assertTrue(face.locator('rect').is_visible())
        self.assertFalse(face.locator('text').is_visible())
        self.assertEqual(face.locator('title').text_content(), 'Below')

    def test_each_visible_cube_face_turns_the_camera_to_its_named_axis(self) -> None:
        """Click every exposed square, including the thin faces in the Side preset."""
        page = self.open_cube()
        views = {
            '3d': ['Front', 'Left', 'Top'],
            'side': ['Front', 'Right', 'Top'],
            'rear': ['Back', 'Right', 'Below'],
        }
        for start, names in views.items():
            for name in names:
                with self.subTest(start=start, face=name):
                    self.show_cube_faces(page, start)
                    self.assert_visible_faces(page, names)
                    page.mouse.click(*screen_center(cube_face(page, name)))
                    self.assert_cube_direction(page, name)
                    self.assert_visible_faces(page, [name])
                    self.assertEqual(page.locator(f'{CUBE} text:visible').count(), 1)
                    self.assert_upright_cube_label(page, name)

    def assert_same_orbit(self, actual: dict[str, Any], expected: dict[str, Any]) -> None:
        """Compare the orbit center and radius independently of the direction."""
        self.assert_vector(actual['target'], expected['target'])
        self.assertAlmostEqual(actual['radius'], expected['radius'])

    def assert_cap_heading(self, page: Page, name: str) -> None:
        """Check forward and left in the drawn footprint frame."""
        axes = page.evaluate(POLE_DIRECTIONS)
        self.assertGreater(axes['forwardY'], 0)
        if name == 'Top':
            self.assertLess(axes['leftX'], 0)
        else:
            self.assertGreater(axes['leftX'], 0)

    def test_both_cube_caps_keep_forward_up_after_a_pan(self) -> None:
        """Project the robot's forward and left axes from each side of the ground plane."""
        page = self.open_cube()
        figure = page.locator(FIGURE)
        for name, start in {'Top': '3d', 'Below': 'rear'}.items():
            with self.subTest(face=name):
                self.show_cube_faces(page, start)
                original = figure.evaluate(FRAMING)
                self.middle_drag(page, shift=False)
                panned = figure.evaluate(FRAMING)
                self.assertNotEqual(panned['target'], original['target'])
                page.mouse.click(*screen_center(cube_face(page, name)))
                self.assert_cube_direction(page, name)
                self.assert_same_orbit(figure.evaluate(FRAMING), panned)
                self.assert_cap_heading(page, name)

    def assert_frames_lesson(self, page: Page, wheels: dict[str, Any]) -> None:
        """Check the Frames selection, layers and wheel settings after a camera command."""
        self.assert_preset(page, FRAMES)
        self.assertEqual(page.evaluate(WHEELS), wheels)

    def test_a_cube_click_keeps_the_wheel_lesson_without_picking_the_canvas(self) -> None:
        """Press a face in Frames with the wheel turned and compare all lesson controls."""
        page = self.open_cube()
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        quarter_turn_degrees = 90
        figure.locator('.ix-wheels').fill(str(quarter_turn_degrees))
        self.assert_preset(page, FRAMES)
        wheels = page.evaluate(WHEELS)
        events = canvas_events(page)
        page.mouse.click(*screen_center(cube_face(page, 'Left')))
        self.assert_cube_direction(page, 'Left')
        self.assertEqual(events.json_value(), [])
        self.assert_frames_lesson(page, wheels)

    def test_a_cube_click_at_the_five_pixel_threshold_announces_the_chosen_face_once(self) -> None:
        """Release at the picking threshold and count status changes through the turn."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        messages = camera_messages(page)
        start = screen_center(cube_face(page, 'Left'))
        tolerance_px = 5
        page.mouse.move(*start)
        page.mouse.down()
        page.mouse.move(start.x + tolerance_px, start.y)
        page.mouse.up()
        page.clock.run_for(AFTER_MOVE_MS)
        self.assertEqual(messages.json_value(), ['Left view.'])
        self.assertEqual(figure.locator('[data-view][aria-pressed="true"]').count(), 0)
        self.assert_vector(figure.evaluate(FRAMING, True)['direction'], CUBE_DIRECTIONS['Left'])

    def settle_on_caster(self, page: Page) -> dict[str, Any]:
        """Return the settled visual-only close-up before turning the cube."""
        self.start_caster_close_up(page)
        page.clock.run_for(AFTER_MOVE_MS)
        return page.locator(FIGURE).evaluate(FRAMING, True)

    def turn_caster_to_front(self, page: Page) -> dict[str, Any]:
        """Click the thin Front face in Side and wait for the turn to finish."""
        page.mouse.click(*screen_center(cube_face(page, 'Front')))
        page.clock.run_for(AFTER_MOVE_MS)
        return page.locator(FIGURE).evaluate(FRAMING, True)

    def assert_front_clearance(self, page: Page, framing: dict[str, Any]) -> None:
        """Allow the camera's near distance beyond the front of the URDF collision box."""
        # diffbot.urdf places chassis_joint behind the axle and centers the box on it.
        chassis_center_x_m = -0.0185
        chassis_length_m = 0.195
        front_edge_m = chassis_center_x_m + chassis_length_m / 2
        near_m = 0.010
        self.assertEqual(page.locator(FIGURE).evaluate('root => root.ixView.debug().camera.near'),
                         near_m)
        mesh_rounding_m = 1e-8  # Three.js stores the box vertices as 32-bit floats.
        self.assertGreaterEqual(framing['eye'][0] + mesh_rounding_m, front_edge_m + near_m)

    def test_a_cube_turn_around_the_caster_ends_clear_of_the_front_of_the_robot(self) -> None:
        """Measure the corrected eye position at the end of the turn to Front."""
        page = self.open_timed_view()
        close = self.settle_on_caster(page)
        front = self.turn_caster_to_front(page)
        self.assert_vector(front['direction'], CUBE_DIRECTIONS['Front'])
        self.assert_vector(front['target'], close['target'])
        self.assertGreater(front['radius'], close['radius'])
        self.assert_front_clearance(page, front)

    def assert_caster_collision_added(self, page: Page) -> None:
        """Enable the collision layer and verify the selected caster has a visible cylinder."""
        figure = page.locator(FIGURE)
        self.assertNotIn('collision', figure.evaluate(LAYER_STATE)['checked'])
        figure.locator('[data-layer="collision"]').check()
        page.clock.run_for(AFTER_MOVE_MS)
        shown = figure.evaluate(LAYER_STATE)
        self.assertIn('collision', shown['checked'])
        self.assertEqual(shown['selected'], CASTER_WHEEL)
        self.assertIsNotNone(figure.evaluate(FRAMING, True)['collision'])

    def assert_focused_caster_refits(self, page: Page, front: dict[str, Any]) -> None:
        """Restore link focus at the same heading and verify the layer can move the target."""
        figure = page.locator(FIGURE)
        figure.locator('[data-layer="collision"]').uncheck()
        figure.locator('.ix-focus').click()
        page.clock.run_for(AFTER_MOVE_MS)
        focused = self.assert_camera_view(page, front, [])
        self.assert_same_orbit(focused, front)
        self.assert_caster_collision_added(page)
        refit = figure.evaluate(FRAMING, True)
        self.assertGreater(refit['target'][0], focused['target'][0])
        self.assertLess(refit['radius'], focused['radius'])

    def test_adding_collision_keeps_the_caster_orbit_after_a_cube_turn(self) -> None:
        """Compare the orbit before and after the toggle, then repeat with link focus."""
        page = self.open_timed_view()
        self.settle_on_caster(page)
        front = self.turn_caster_to_front(page)
        self.assert_vector(front['direction'], CUBE_DIRECTIONS['Front'])
        self.assert_caster_collision_added(page)
        after = self.assert_camera_view(page, front, [])
        self.assert_same_orbit(after, front)
        self.assert_focused_caster_refits(page, front)

    def assert_turn_in_progress(self, page: Page, initial: dict[str, Any], name: str) -> None:
        """Check that the gaze has approached the chosen face without reaching it."""
        during = page.locator(FIGURE).evaluate(FRAMING, True)
        heading = CUBE_DIRECTIONS[name]
        remaining = math.dist(during['direction'], heading)
        self.assertGreater(remaining, CAP_HEADING_TOLERANCE)
        self.assertLess(remaining, math.dist(initial['direction'], heading))

    def test_a_cube_click_interrupts_side_at_the_displayed_distance(self) -> None:
        """Check that the new turn starts at the displayed pose and takes time to finish."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        figure.locator('[data-view="side"]').click()
        page.clock.run_for(MID_MOVE_MS)
        middle = figure.evaluate(FRAMING, True)
        page.mouse.click(*screen_center(cube_face(page, 'Front')))
        self.assert_camera_view(page, middle, [])
        page.clock.run_for(MID_MOVE_MS)
        self.assert_turn_in_progress(page, middle, 'Front')
        page.clock.run_for(AFTER_MOVE_MS)
        final = figure.evaluate(FRAMING, True)
        self.assert_vector(final['direction'], CUBE_DIRECTIONS['Front'])
        self.assert_same_orbit(final, middle)

    def test_a_new_view_wins_during_a_cube_press_or_turn(self) -> None:
        """Activate Side by keyboard before releasing the face or midway through the turn."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        side = figure.locator('[data-view="side"]')
        side.click()
        page.clock.run_for(AFTER_MOVE_MS)
        expected = figure.evaluate(FRAMING, True)
        for held in (True, False):
            with self.subTest(held=held):
                figure.locator('[data-view="3d"]').click()
                page.clock.run_for(AFTER_MOVE_MS)
                initial = figure.evaluate(FRAMING, True)
                capture = cube_capture(page)
                page.mouse.move(*screen_center(cube_face(page, 'Top')))
                page.mouse.down()
                if held:
                    self.assertTrue(capture.evaluate('press => press.active()'))
                else:
                    page.mouse.up()
                    page.clock.run_for(MID_MOVE_MS)
                    self.assert_turn_in_progress(page, initial, 'Top')
                side.press('Enter')
                if held:
                    page.mouse.up()
                page.clock.run_for(AFTER_MOVE_MS)
                self.assert_camera_view(page, expected, ['Side'])

    def test_reduced_motion_finishes_a_cube_turn_before_the_next_frame(self) -> None:
        """Read the camera on the paused clock immediately after the click."""
        page = self.open_timed_view()
        page.emulate_media(reduced_motion='reduce')
        page.mouse.click(*screen_center(cube_face(page, 'Left')))
        pose = page.locator(FIGURE).evaluate(FRAMING, True)
        self.assert_vector(pose['direction'], CUBE_DIRECTIONS['Left'])

    def canvas_drag_view(self, page: Page, travel: ScreenPoint) -> dict[str, Any]:
        """Record the reference orbit after dragging the canvas from its center."""
        figure = page.locator(FIGURE)
        center = screen_center(figure.locator('.ix-canvas'))
        page.mouse.move(*center)
        page.mouse.down()
        page.mouse.move(center.x + travel.x, center.y + travel.y)
        page.mouse.up()
        page.clock.run_for(AFTER_MOVE_MS)
        return figure.evaluate(FRAMING, True)

    def assert_cube_drag_started(self, page: Page, initial: dict[str, Any]) -> ScreenPoint:
        """Drag past the picking threshold and check the gaze before the next movement."""
        face = screen_center(cube_face(page, 'Left'))
        page.mouse.move(*face)
        page.mouse.down()
        page.mouse.move(face.x - PAST_THRESHOLD_PX, face.y)
        first = page.locator(FIGURE).evaluate(FRAMING, True)
        self.assertNotEqual(first['direction'], initial['direction'])
        return face

    def assert_drag_outside_cube(
        self, page: Page, release: ScreenPoint, expected: dict[str, Any],
    ) -> None:
        """Move left of the SVG and compare the camera with the reference before release."""
        page.mouse.move(*release)
        left = page.locator(CUBE).evaluate('svg => svg.getBoundingClientRect().left')
        self.assertLess(release.x, left)
        self.assert_camera_view(page, expected, [])

    def test_a_cube_drag_turns_like_a_canvas_drag_through_release_outside_the_cube(
        self,
    ) -> None:
        """Compare a two-part cube drag with the same displacement on the canvas."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        travel = ScreenPoint(-120, 64)
        expected = self.canvas_drag_view(page, travel)
        figure.locator('[data-view="3d"]').click()
        page.clock.run_for(AFTER_MOVE_MS)
        initial = figure.evaluate(FRAMING, True)
        messages = camera_messages(page)
        face = self.assert_cube_drag_started(page, initial)
        release = ScreenPoint(face.x + travel.x, face.y + travel.y)
        self.assert_drag_outside_cube(page, release, expected)
        page.mouse.up()
        page.clock.run_for(AFTER_MOVE_MS)
        after = self.assert_camera_view(page, expected, [])
        self.assert_same_orbit(after, initial)
        self.assertEqual(messages.json_value(), [])

    def test_a_vertical_cube_drag_stops_at_each_pole(self) -> None:
        """Drag down past Top and back up past Below without releasing the pointer."""
        page = self.open_cube()
        figure = page.locator(FIGURE)
        travel = figure.locator('.ix-canvas').evaluate('node => node.clientHeight / 2')
        start = screen_center(cube_face(page, 'Front'))
        page.mouse.move(*start)
        page.mouse.down()
        pole_tolerance = 0.00001
        for name, height in {'Top': start.y + travel, 'Below': start.y}.items():
            with self.subTest(pole=name):
                page.mouse.move(start.x, height)
                direction = figure.evaluate(FRAMING)['direction']
                self.assertLess(math.dist(direction, CUBE_DIRECTIONS[name]), pole_tolerance)
        before_release = figure.evaluate(FRAMING)
        page.mouse.up()
        self.assert_vector(figure.evaluate(FRAMING)['direction'], before_release['direction'])

    def test_cancelling_a_cube_press_prevents_a_snap_on_release(self) -> None:
        """Cancel the actual mouse pointer, release capture or hide the drawing mid-press."""
        page = self.open_cube()
        figure = page.locator(FIGURE)
        drawing = figure.locator('.ix-drawing')
        before = figure.evaluate(FRAMING)
        messages = camera_messages(page)
        for reason in ('pointercancel', 'lostpointercapture', 'hidden'):
            with self.subTest(reason=reason):
                capture = cube_capture(page)
                face = screen_center(cube_face(page, 'Front'))
                page.mouse.move(*face)
                page.mouse.down()
                within_tolerance_px = 1
                page.mouse.move(face.x + within_tolerance_px, face.y)
                self.assertTrue(capture.evaluate('press => press.active()'))
                if reason == 'pointercancel':
                    capture.evaluate('press => press.cancel()')
                elif reason == 'lostpointercapture':
                    capture.evaluate('press => press.release()')
                else:
                    drawing.evaluate(f"node => node.style.width = '{PHONE_WIDTH}px'")
                    self.assert_cube_visibility(page, visible=False)
                    drawing.evaluate("node => node.style.removeProperty('width')")
                    self.assert_cube_visibility(page, visible=True)
                self.assertFalse(capture.evaluate('press => press.active()'))
                page.mouse.move(*face)
                page.mouse.up()
                self.assert_camera_view(page, before, [])
                self.assertEqual(messages.json_value(), [])

    def assert_drag_capture_lost(self, page: Page, capture: JSHandle) -> None:
        """Release the active drag and check capture and hover after the next event."""
        self.assertTrue(capture.evaluate('press => press.active()'))
        capture.evaluate('press => press.release()')
        # A new pointer event delivers lostpointercapture before the next hit test.
        page.mouse.move(*screen_center(page.locator(f'{FIGURE} .ix-canvas')))
        self.assertFalse(capture.evaluate('press => press.active()'))
        self.assertEqual(page.locator(f'{CUBE} .ix-hover').count(), 0)

    def assert_drag_ignored(self, page: Page, dragged: dict[str, Any], messages: JSHandle) -> None:
        """Move back over the cube and release without turning or choosing a face."""
        front = screen_center(cube_face(page, 'Front'))
        page.mouse.move(*front)
        self.assert_camera_view(page, dragged, [])
        page.mouse.up()
        page.clock.run_for(AFTER_MOVE_MS)
        after = self.assert_camera_view(page, dragged, [])
        self.assert_same_orbit(after, dragged)
        self.assertEqual(messages.json_value(), [])

    def test_losing_capture_during_a_cube_drag_ends_only_that_gesture(self) -> None:
        """Release capture mid-drag, cross a face again and try a fresh click."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        hover = page.locator(f'{CUBE} .ix-hover')
        messages = camera_messages(page)
        initial = figure.evaluate(FRAMING, True)
        capture = cube_capture(page)
        page.mouse.move(*screen_center(cube_face(page, 'Left')))
        self.assertEqual(hover.count(), 1)
        self.assert_cube_drag_started(page, initial)
        self.assertEqual(hover.count(), 0)
        page.clock.run_for(AFTER_MOVE_MS)
        dragged = figure.evaluate(FRAMING, True)
        self.assert_drag_capture_lost(page, capture)
        self.assert_drag_ignored(page, dragged, messages)
        page.mouse.click(*screen_center(cube_face(page, 'Front')))
        page.clock.run_for(AFTER_MOVE_MS)
        self.assert_vector(figure.evaluate(FRAMING, True)['direction'], CUBE_DIRECTIONS['Front'])
        self.assertEqual(messages.json_value(), ['Front view.'])

    def assert_front_left_gap(self, page: Page, point: ScreenPoint) -> None:
        """Locate the canvas between the opening view's adjacent Front and Left faces."""
        neighbors = page.locator(FIGURE).evaluate("""(root, point) => {
            const besidePx = 2;
            const hit = offset => document.elementFromPoint(point.x + offset, point.y);
            const face = offset => hit(offset).parentNode.querySelector('title')?.textContent;
            return {left: face(-besidePx), right: face(besidePx),
                canvas: hit(0) === root.querySelector('.ix-canvas')};
        }""", point._asdict())
        self.assertEqual(neighbors, {'left': 'Front', 'right': 'Left', 'canvas': True})

    def test_clicking_the_gap_between_front_and_left_leaves_the_view_unchanged(self) -> None:
        """Click the shared edge and check that the camera neither snaps nor posts a status."""
        page = self.open_cube()
        before = page.locator(FIGURE).evaluate(FRAMING)
        messages = camera_messages(page)
        edge = screen_center(page.locator(CUBE))
        self.assert_front_left_gap(page, edge)
        page.mouse.click(*edge)
        after = page.locator(FIGURE).evaluate(FRAMING)
        self.assert_vector(after['direction'], before['direction'])
        self.assert_same_orbit(after, before)
        self.assertEqual(messages.json_value(), [])

    def test_the_canvas_still_orbits_after_a_cube_click_and_a_miss(self) -> None:
        """Miss just above the square in Front, then drag from the center of the canvas."""
        page = self.open_cube()
        figure = page.locator(FIGURE)
        page.mouse.click(*screen_center(cube_face(page, 'Front')))
        self.assert_cube_direction(page, 'Front')
        cube = page.locator(CUBE)
        above_face = cube.evaluate("""svg => {
            const box = svg.getBoundingClientRect();
            const insetPx = 4;
            return {x: box.left + box.width / 2, y: box.top + insetPx};
        }""")
        events = canvas_events(page)
        page.mouse.click(**above_face)
        self.assertEqual(events.json_value(), ['pointerdown', 'pointerup', 'click'])
        before = figure.evaluate(FRAMING)
        start = screen_center(figure.locator('.ix-canvas'))
        travel_px = 40
        page.mouse.move(*start)
        page.mouse.down()
        page.mouse.move(start.x + travel_px, start.y)
        page.mouse.up()
        after = figure.evaluate(FRAMING)
        self.assertNotAlmostEqual(after['direction'][1], before['direction'][1])

    def test_hover_marks_a_cube_face_without_redrawing_the_idle_scene(self) -> None:
        """Check the painted outline on entry, exit and re-entry with the clock paused."""
        page = self.open_timed_view()
        draws = scene_draws(page)
        page.mouse.click(*screen_center(cube_face(page, 'Front')))
        page.clock.run_for(AFTER_MOVE_MS)
        count = draws.evaluate('read => read()')
        self.assertGreater(count, 0)
        face = cube_face(page, 'Front')
        canvas = page.locator(f'{FIGURE} .ix-canvas')
        stroke_width = 'square => parseFloat(getComputedStyle(square).strokeWidth)'
        page.mouse.move(*screen_center(canvas))
        ordinary = face.evaluate(stroke_width)
        for visit in ('first', 'repeat'):
            with self.subTest(visit=visit):
                page.mouse.move(*screen_center(face))
                self.assertGreater(face.evaluate(stroke_width), ordinary)
                page.mouse.move(*screen_center(canvas))
                self.assertEqual(face.evaluate(stroke_width), ordinary)
        page.clock.run_for(AFTER_MOVE_MS)
        self.assertEqual(draws.evaluate('read => read()'), count)

    def test_the_cube_follows_the_page_theme_while_the_view_is_open(self) -> None:
        """Compare the face, outline, lettering and hover stroke across a palette change."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT,
                              color_scheme='light').page
        face = cube_face(page, 'Front')
        colors = {}
        for theme, scheme in THEMES.items():
            if theme == 'dark':
                page.locator('[data-md-component="palette"] label:visible').click()
            page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
            page.locator(CUBE).evaluate("""svg =>
                svg.scrollIntoView({block: 'center', behavior: 'instant'})""")
            page.mouse.move(*screen_center(page.locator(f'{FIGURE} .ix-canvas')))
            colors[theme] = face.evaluate("""square => {
                const text = square.parentNode.querySelector('text');
                const style = getComputedStyle(square);
                return {face: style.fill, outline: style.stroke,
                    text: getComputedStyle(text).fill};
            }""")
            page.mouse.move(*screen_center(face))
            colors[theme]['hover'] = face.evaluate('square => getComputedStyle(square).stroke')
            self.assertNotEqual(colors[theme]['hover'], colors[theme]['outline'])
        for part, light in colors['light'].items():
            self.assertNotEqual(colors['dark'][part], light, part)

    def assert_cube_visibility(self, page: Page, *, visible: bool) -> None:
        """Check the cube and its mouse instructions together after resizing."""
        page.evaluate('() => new Promise(done => requestAnimationFrame(() => '
                      'requestAnimationFrame(done)))')
        cube = page.locator(CUBE)
        self.assertEqual(cube.count(), 1)
        self.assertEqual(cube.is_visible(), visible)
        hint = page.locator(f'{FIGURE} .ix-gestures')
        self.assertEqual(CUBE_HELP in hint.inner_text() and hint.is_visible(), visible)

    def assert_cube_position(self, page: Page) -> None:
        """Keep the cube inside the top right of the canvas."""
        figure = page.locator(FIGURE)
        bounds = 'node => node.getBoundingClientRect().toJSON()'
        cube = page.locator(CUBE).evaluate(bounds)
        canvas = figure.locator('.ix-canvas').evaluate(bounds)
        self.assert_inside_frame(cube, canvas)
        maximum_inset_px = 8
        self.assertLess(cube['top'] - canvas['top'], maximum_inset_px)
        self.assertLess(canvas['right'] - cube['right'], maximum_inset_px)

    def assert_cube_clears_labels(self, page: Page) -> None:
        """Compare the cube's edges with the visible axis labels and selected link's name."""
        bounds = 'node => node.getBoundingClientRect().toJSON()'
        cube = page.locator(CUBE).evaluate(bounds)
        figure = page.locator(FIGURE)
        labels = figure.locator('.ix-axis-label:visible, .ix-frame-label:visible')
        self.assertCountEqual(labels.all_text_contents(), ['x', 'y', 'z', LEFT_WHEEL])
        for label in labels.all():
            box = label.evaluate(bounds)
            self.assertTrue(box['right'] < cube['left'] or box['top'] > cube['bottom'], box)

    def open_wheel_below(self) -> Page:
        """Set up a wide inline drawing with the unturned left wheel in Frames."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT,
                              reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        drawing_width_px = 688
        figure.locator('.ix-drawing').evaluate(
            '(node, width) => node.style.width = width + "px"', drawing_width_px)
        figure.locator('[data-step="frames"]').click()
        figure.locator('[data-view="below"]').click()
        return page

    def zoom_in(self, page: Page, presses: int) -> None:
        """Press Zoom in and let each reduced-motion view draw before the next press."""
        button = page.locator(FIGURE).get_by_role('button', name='Zoom in', exact=True)
        for _ in range(presses):
            button.click()
            page.evaluate('() => new Promise(requestAnimationFrame)')

    def assert_wheel_tips_straddle_cube(self, frame: WheelProjection) -> None:
        """Require x inside the cube, y off the canvas and z directly below the cube."""
        self.assert_inside_frame(frame.cube, frame.canvas)
        for name in ('x', 'z'):
            self.assertGreater(frame.tips[name].x, frame.cube['left'])
            self.assertLess(frame.tips[name].x, frame.cube['right'])
        self.assertGreater(frame.tips['x'].y, frame.cube['top'])
        self.assertLess(frame.tips['x'].y, frame.cube['bottom'])
        self.assertGreater(frame.tips['y'].x, frame.canvas['right'])
        self.assertGreater(frame.tips['z'].y, frame.cube['bottom'])
        self.assertLess(frame.tips['z'].y, frame.canvas['bottom'])

    def assert_only_z_beside_tip(self, page: Page, frame: WheelProjection) -> None:
        """Compare the one remaining letter with the independently projected z tip."""
        letter = page.locator(f'{FIGURE} .ix-axis-label:visible')
        self.assertEqual(letter.all_text_contents(), ['z'])
        box = letter.evaluate('node => node.getBoundingClientRect().toJSON()')
        self.assert_inside_frame(box, frame.canvas)
        self.assertGreater(box['top'], frame.cube['bottom'])
        center = ScreenPoint(box['left'] + box['width'] / 2, box['top'] + box['height'] / 2)
        radius = max(box['width'], box['height']) / 2
        rounding_px = 1  # The camera uses the canvas size rounded to whole CSS pixels.
        self.assertAlmostEqual(math.dist(center, frame.tips['z']), radius, delta=rounding_px)

    def test_axis_letters_stay_by_visible_tips_when_zooming_below_the_wheel(self) -> None:
        """Keep z below the cube, then take all three tips past the right edge."""
        page = self.open_wheel_below()
        self.assert_preset(page, FRAMES)
        self.assertEqual(page.evaluate(WHEELS)['joints'], [0, 0])
        self.assert_cube_visibility(page, visible=True)
        self.zoom_in(page, presses=4)
        frame = project_wheel_frame(page)
        self.assert_wheel_tips_straddle_cube(frame)
        self.assert_only_z_beside_tip(page, frame)
        self.zoom_in(page, presses=2)
        frame = project_wheel_frame(page)
        for name, tip in frame.tips.items():
            self.assertGreater(tip.x, frame.canvas['right'], name)
        self.assertEqual(page.locator(f'{FIGURE} .ix-axis-label:visible').count(), 0)

    def assert_name_beside_cube(self, page: Page, frame: WheelProjection) -> None:
        """Check that the clamped wheel name fits to the left at the projected height."""
        label = page.locator(f'{FIGURE} .ix-frame-label:visible')
        self.assertEqual(label.text_content(), LEFT_WHEEL)
        box = label.evaluate('node => node.getBoundingClientRect().toJSON()')
        self.assert_inside_frame(box, frame.canvas)
        self.assertGreater(box['top'], frame.cube['top'])
        self.assertLess(box['bottom'], frame.cube['bottom'])
        self.assertLess(box['right'], frame.cube['left'])
        max_gap_px = 8
        self.assertLess(frame.cube['left'] - box['right'], max_gap_px)
        self.assertLess(abs(box['bottom'] - frame.origin.y), max_gap_px)

    def test_the_wheel_name_clears_the_cube_with_frames_off(self) -> None:
        """Move the selected link beyond the right edge at the height of the cube."""
        page = self.open_wheel_below()
        figure = page.locator(FIGURE)
        figure.locator('.ix-settings summary').click()
        figure.locator('[data-layer="frames"]').uncheck()
        self.assertNotIn('frames', figure.evaluate(LAYER_STATE)['checked'])
        self.zoom_in(page, presses=6)
        frame = project_wheel_frame(page)
        self.assertGreater(frame.origin.x, frame.canvas['right'])
        self.assertGreater(frame.origin.y, frame.cube['top'])
        self.assertLess(frame.origin.y, frame.cube['bottom'])
        self.assert_name_beside_cube(page, frame)

    def assert_cube_resizes(self, page: Page) -> None:
        """Narrow the drawing and restore its normal width without changing the window."""
        drawing = page.locator(f'{FIGURE} .ix-drawing')
        self.assert_cube_visibility(page, visible=True)
        drawing.evaluate(f"node => node.style.width = '{PHONE_WIDTH}px'")
        self.assert_cube_visibility(page, visible=False)
        drawing.evaluate("node => node.style.removeProperty('width')")
        self.assert_cube_visibility(page, visible=True)

    def assert_left_face_hit(self, page: Page) -> None:
        """Check that the visible Left face still receives a click at its new position."""
        page.mouse.click(*screen_center(cube_face(page, 'Left')))
        self.assert_cube_direction(page, 'Left')

    def test_the_cube_tracks_the_drawing_through_resize_enlarge_and_close(self) -> None:
        """Narrow a desktop drawing, then hit a face after scrolling in each wide layout."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT,
                              reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        drawing = figure.locator('.ix-drawing')
        self.assert_cube_resizes(page)
        figure.locator('[data-step="frames"]').click()
        for layout in ('inline', 'enlarged', 'short', 'closed'):
            with self.subTest(layout=layout):
                if layout == 'short':
                    page.set_viewport_size({'width': PHONE_HEIGHT, 'height': PHONE_WIDTH})
                elif layout in ('enlarged', 'closed'):
                    page.set_viewport_size({'width': DESKTOP_WIDTH, 'height': DESKTOP_HEIGHT})
                    figure.locator('.ix-enlarge').click()
                figure.locator('[data-view="3d"]').click()
                if layout in ('inline', 'closed'):
                    drawing.evaluate("""node =>
                        node.scrollIntoView({block: 'center', behavior: 'instant'})""")
                self.assert_cube_visibility(page, visible=True)
                self.assert_cube_position(page)
                self.assert_cube_clears_labels(page)
                self.assert_left_face_hit(page)

    def test_the_cube_is_hidden_on_phones_touch_only_screens_and_in_print(self) -> None:
        """Check narrow and wide touch layouts and a desktop with print media enabled."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT).page
        page.set_viewport_size({'width': PHONE_WIDTH, 'height': PHONE_HEIGHT})
        self.assert_cube_visibility(page, visible=False)
        page.set_viewport_size({'width': DESKTOP_WIDTH, 'height': DESKTOP_HEIGHT})
        self.assert_cube_visibility(page, visible=True)
        page.emulate_media(media='print')
        self.assert_cube_visibility(page, visible=False)
        touch = self.open_view(width=PHONE_WIDTH, height=PHONE_HEIGHT, is_mobile=True,
                               has_touch=True).page
        self.assert_cube_visibility(touch, visible=False)
        touch.set_viewport_size({'width': DESKTOP_WIDTH, 'height': DESKTOP_HEIGHT})
        self.assert_cube_visibility(touch, visible=False)
        touch.locator(f'{FIGURE} .ix-enlarge').tap()
        self.assert_cube_visibility(touch, visible=False)

    def test_tab_moves_from_the_canvas_to_the_first_lesson_step_past_the_cube(self) -> None:
        """Check the next focus target with a wide inline drawing."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT).page
        figure = page.locator(FIGURE)
        self.assertTrue(page.locator(CUBE).is_visible())
        figure.locator('.ix-canvas').focus()
        page.keyboard.press('Tab')
        self.assertTrue(figure.locator('[data-step="visual"]:focus-visible').is_visible())

    def assert_top_directions(self, page: Page) -> None:
        """Click Top and check the projected directions of the robot's forward and left axes."""
        page.click(f'{FIGURE} [data-view="top"]')
        page.evaluate('() => new Promise(requestAnimationFrame)')
        directions = page.evaluate(POLE_DIRECTIONS)
        self.assertGreater(directions['forwardY'], 0)
        self.assertLess(directions['leftX'], 0)

    def test_top_shows_forward_up_and_left_to_the_left_before_and_after_a_drag(self) -> None:
        """Check both axes, drag the camera away from Top and select Top again."""
        page = self.open_view(reduced_motion='reduce').page
        self.assert_top_directions(page)
        height = f"document.querySelector('{FIGURE}').ixView.debug().camera.position.z"
        top_height = page.evaluate(height)
        canvas = page.locator(f'{FIGURE} .ix-canvas')
        canvas.scroll_into_view_if_needed()
        box = canvas.bounding_box()
        if box is None:
            self.fail('The 3D canvas is hidden')
        center_x = box['x'] + box['width'] / 2
        center_y = box['y'] + box['height'] / 2
        page.mouse.move(center_x, center_y)
        page.mouse.down()
        page.mouse.move(center_x + box['height'] / 2, center_y - box['height'] / 4)
        page.mouse.up()
        self.assertLess(page.evaluate(height), top_height)
        self.assert_top_directions(page)
        self.assertAlmostEqual(page.evaluate(height), top_height)

    def test_below_looks_up_at_all_the_parts(self) -> None:
        """Check the direction and the outermost projected corner of every visual."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('.ix-enlarge').click()
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                figure.get_by_role('button', name='Below', exact=True).click()
                framing = figure.evaluate(FRAMING)
                self.assertGreater(framing['direction'][2], 0.999)
                self.assertLess(framing['robot'], 1)

    def test_tilting_past_top_or_below_preserves_both_projected_axes(self) -> None:
        """Compare forward and left during and after three outward tilts at each pole."""
        page = self.open_timed_view(enlarged=False)
        figure = page.locator(FIGURE)
        tilts = 3
        projection_tolerance = 0.001  # One thousandth of a canvas half-width or half-height.
        for reduced in (True, False):
            page.emulate_media(reduced_motion='reduce' if reduced else 'no-preference')
            for view, key in [('top', 'ArrowUp'), ('below', 'ArrowDown')]:
                with self.subTest(view=view, reduced_motion=reduced):
                    figure.locator(f'[data-view="{view}"]').click()
                    page.clock.run_for(AFTER_MOVE_MS)
                    initial = page.evaluate(POLE_DIRECTIONS)
                    figure.locator('.ix-canvas').focus()
                    for _ in range(tilts):
                        page.keyboard.press(key)
                        for elapsed in (MID_MOVE_MS, AFTER_MOVE_MS - MID_MOVE_MS):
                            page.clock.run_for(elapsed)
                            axes = page.evaluate(POLE_DIRECTIONS)
                            for axis, value in initial.items():
                                self.assertAlmostEqual(axes[axis], value,
                                                       delta=projection_tolerance, msg=axis)

    def assert_camera_turns(self, page: Page, *, keyboard: bool) -> None:
        """Check the viewing direction after each turn and its inverse from the 3D view."""
        figure = page.locator(FIGURE)
        start = figure.evaluate(FRAMING)['direction']

        def turn(key: str) -> list[float]:
            """Turn once and return the camera's forward direction in the footprint frame."""
            if keyboard:
                page.keyboard.press(key)
            else:
                figure.locator(f'[data-turn="{key}"]').click()
            return figure.evaluate(FRAMING)['direction']

        # From the front left, moving the camera left brings it closer to the front.
        self.assertLess(turn('ArrowLeft')[0], start[0])
        self.assert_vector(turn('ArrowRight'), start)
        self.assertLess(turn('ArrowUp')[2], start[2])
        self.assert_vector(turn('ArrowDown'), start)

    def test_the_four_arrows_turn_and_tilt_the_view(self) -> None:
        """Use all four camera buttons with only the default layers."""
        page = self.open_view(reduced_motion='reduce').page
        page.click(f'{FIGURE} .ix-enlarge')
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                self.assert_camera_turns(page, keyboard=False)

    def test_the_canvas_keys_turn_zoom_and_fit_without_scrolling_until_tab(self) -> None:
        """Tab into the drawing and compare camera direction, projected size and scroll."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        for size in WINDOWS:
            page.set_viewport_size({'width': size['width'], 'height': size['height']})
            for enlarged in (False, True):
                with self.subTest(size=size, enlarged=enlarged):
                    if enlarged:
                        figure.locator('.ix-enlarge').click()
                    figure.locator('[data-view="3d"]').click()
                    figure.locator('.ix-enlarge').focus()
                    hint = figure.locator('.ix-view-hint')
                    hint_height = hint.evaluate('node => node.offsetHeight')
                    page.keyboard.press('Tab')
                    canvas = figure.locator('.ix-canvas:focus-visible')
                    self.assertTrue(canvas.is_visible())
                    # A hint of another height would move the controls below it during a press.
                    self.assertEqual(hint.evaluate('node => node.offsetHeight'), hint_height)
                    outline = canvas.evaluate('node => getComputedStyle(node).outlineStyle')
                    self.assertNotEqual(outline, 'none')
                    self.assertIn('Arrows', hint.inner_text())
                    scroll = page.evaluate(WHEEL_STATE)['page']
                    self.assert_camera_turns(page, keyboard=True)
                    start = figure.evaluate(FRAMING)
                    for key in ('+', '='):
                        page.keyboard.press(key)
                        self.assertGreater(figure.evaluate(FRAMING)['robot'], start['robot'], key)
                        page.keyboard.press('-')
                        self.assertAlmostEqual(figure.evaluate(FRAMING)['robot'], start['robot'])
                    for _ in range(3):
                        page.keyboard.press('+')
                    self.assertGreater(figure.evaluate(FRAMING)['robot'], 1)
                    page.keyboard.press('0')
                    whole = figure.evaluate(FRAMING)
                    self.assertLess(whole['robot'], 1)
                    self.assert_vector(whole['direction'], start['direction'])
                    self.assertEqual(page.evaluate(WHEEL_STATE)['page'], scroll)
                    page.keyboard.press('Tab')
                    self.assertFalse(canvas.is_visible())
                    if enlarged:
                        page.keyboard.press('Escape')

    def test_a_held_arrow_turns_one_way_until_the_camera_settles_on_release(self) -> None:
        """Check the sign of the horizontal cross product through repeats and release."""
        page = self.open_timed_view(enlarged=False)
        figure = page.locator(FIGURE)
        repeat_ms = 32
        repeats = 12
        for key, sign in [('ArrowRight', 1), ('ArrowLeft', -1)]:
            with self.subTest(key=key):
                # Take over from a turn in the opposite direction.
                preset = 'side' if sign > 0 else '3d'
                figure.locator(f'[data-view="{preset}"]').click()
                page.clock.run_for(MID_MOVE_MS)
                previous = figure.evaluate(FRAMING, True)['direction']
                figure.locator('.ix-canvas').focus()
                for interval in [AFTER_MOVE_MS] + [repeat_ms] * repeats:
                    page.keyboard.down(key)
                    page.clock.run_for(interval)
                    current = figure.evaluate(FRAMING, True)['direction']
                    turn = previous[0] * current[1] - previous[1] * current[0]
                    self.assertGreater(sign * turn, 0)
                    previous = current
                page.keyboard.up(key)
                page.clock.run_for(AFTER_MOVE_MS)
                settled = figure.evaluate(FRAMING, True)['direction']
                turn = previous[0] * settled[1] - previous[1] * settled[0]
                self.assertGreaterEqual(sign * turn, 0)
                page.clock.run_for(AFTER_MOVE_MS)
                self.assert_vector(figure.evaluate(FRAMING, True)['direction'], settled)

    def assert_link_fills_view(self, page: Page) -> None:
        """Check that the caster fills much of the view and Whole robot retains the lesson."""
        figure = page.locator(FIGURE)
        close = figure.evaluate(FRAMING)
        selected = figure.evaluate(LAYER_STATE)
        minimum_extent = 0.35
        self.assertGreater(close['selected'], minimum_extent)
        self.assertLess(close['selected'], 1)
        self.assertLess(close['visual'], 1)
        if 'collision' in selected['checked']:
            self.assertLess(close['collision'], 1)
        self.assertGreater(close['robot'], 1)
        self.assertEqual(selected['selected'], CASTER_WHEEL)
        figure.get_by_role('button', name='Whole robot').click()
        whole = figure.evaluate(FRAMING)
        self.assertLess(whole['robot'], 1)
        self.assert_vector(whole['direction'], close['direction'])
        self.assertEqual(figure.evaluate(LAYER_STATE), selected)

    def test_zoom_to_link_frames_the_selection_with_its_collision_shape(self) -> None:
        """Fit both caster wheel positions and return to the same overlay and direction."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('.ix-enlarge').click()
        self.assertTrue(figure.locator('.ix-focus').is_disabled())
        figure.locator('[data-view="side"]').click()
        figure.locator('[data-step="collision"]').click()
        figure.locator(f'[data-link="{CASTER_WHEEL}"]').click()
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                figure.get_by_role('button', name='Zoom to link').click()
                self.assert_link_fills_view(page)

    def start_caster_close_up(self, page: Page, view: str = 'side') -> None:
        """Start a visual-only caster close-up in the chosen view on the paused clock."""
        figure = page.locator(FIGURE)
        figure.locator('[data-step="visual"]').click()
        figure.locator(f'[data-view="{view}"]').click()
        page.clock.run_for(AFTER_MOVE_MS)
        figure.locator(f'[data-link="{CASTER_WHEEL}"]').click()
        figure.locator('.ix-focus').click()

    def test_adding_collision_during_or_after_zoom_fits_both_caster_shapes(self) -> None:
        """Project the tire and the offset cylinder independently of the selection box."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        for delay in (MID_MOVE_MS, AFTER_MOVE_MS):
            with self.subTest(delay_ms=delay):
                self.start_caster_close_up(page)
                page.clock.run_for(delay)
                figure.locator('[data-layer="collision"]').check()
                page.clock.run_for(AFTER_MOVE_MS)
                self.assert_caster_shapes_fit(page, clock_paused=True)

    def assert_caster_shapes_fit(self, page: Page, *, clock_paused: bool) -> None:
        """Check that the close-up shows both the caster tire and its cylinder."""
        figure = page.locator(FIGURE)
        close = figure.evaluate(FRAMING, clock_paused)
        self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], CASTER_WHEEL)
        self.assertLess(close['visual'], 1)
        self.assertLess(close['collision'], 1)
        self.assertGreater(close['robot'], 1)

    def assert_camera_view(
        self, page: Page, expected: dict[str, Any], pressed_views: list[str],
    ) -> dict[str, Any]:
        """Check the pose and pressed buttons and return the projections from that view."""
        figure = page.locator(FIGURE)
        final = figure.evaluate(FRAMING, True)
        self.assert_vector(final['eye'], expected['eye'])
        self.assert_vector(final['direction'], expected['direction'])
        pressed = figure.locator('[data-view][aria-pressed="true"]')
        self.assertEqual(pressed.all_text_contents(), pressed_views)
        return final

    def assert_drive_wheel_view(self, page: Page, expected: dict[str, Any], view: str) -> None:
        """Check the camera pose, pressed button and projected drive wheel."""
        final = self.assert_camera_view(page, expected, [view])
        self.assertEqual(page.locator(FIGURE).evaluate(LAYER_STATE)['selected'], LEFT_WHEEL)
        self.assertLess(final['visual'], 1)
        self.assertLess(final['selected'], 1)

    def test_the_collision_lesson_lets_side_and_whole_robot_finish(self) -> None:
        """Compare the final camera poses with uninterrupted moves to Side and Whole robot."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        side_button = figure.locator('[data-view="side"]')
        whole_button = figure.locator('.ix-whole')
        side_button.click()
        page.clock.run_for(AFTER_MOVE_MS)
        side = figure.evaluate(FRAMING, True)
        whole_button.click()
        page.clock.run_for(AFTER_MOVE_MS)
        whole = figure.evaluate(FRAMING, True)
        for button, expected in [(side_button, side), (whole_button, whole)]:
            for delay in (0, MID_MOVE_MS):
                with self.subTest(button=button.inner_text(), delay_ms=delay):
                    if button is side_button:
                        figure.locator('[data-step="visual"]').click()
                        figure.locator('[data-view="top"]').click()
                    else:
                        self.start_caster_close_up(page)
                    page.clock.run_for(AFTER_MOVE_MS)
                    button.click()
                    if delay:
                        page.clock.run_for(delay)
                    figure.locator('[data-step="collision"]').click()
                    page.clock.run_for(AFTER_MOVE_MS)
                    self.assert_drive_wheel_view(page, expected, 'Side')
                    self.assertLess(figure.evaluate(FRAMING, True)['robot'], 1)

    def test_the_mass_lesson_stops_a_zoom_on_the_same_drive_wheel(self) -> None:
        """Start the mass lesson while the tire still fits during the second zoom."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        figure.locator('[data-step="collision"]').click()
        initial = figure.evaluate(FRAMING, True)
        zoom_in = figure.locator('[data-zoom="1"]')
        zoom_interval_ms = 96
        lesson_delay_ms = 64
        zoom_in.click()
        page.clock.run_for(zoom_interval_ms)
        zoom_in.click()
        page.clock.run_for(lesson_delay_ms)
        middle = figure.evaluate(FRAMING, True)
        self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], LEFT_WHEEL)
        self.assertGreater(middle['visual'], initial['visual'])
        self.assertLess(middle['visual'], 1)
        figure.locator('[data-step="inertia"]').click()
        page.clock.run_for(AFTER_MOVE_MS)
        self.assert_drive_wheel_view(page, middle, '3D')

    def test_the_mass_lesson_shows_the_drive_wheel_during_or_after_caster_zoom(self) -> None:
        """Replace the caster as the subject and project the actual drive tire."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        for delay, zoom in [(MID_MOVE_MS, False), (AFTER_MOVE_MS, False), (MID_MOVE_MS, True)]:
            with self.subTest(delay_ms=delay, zoom=zoom):
                self.start_caster_close_up(page)
                page.clock.run_for(delay)
                if zoom:
                    figure.locator('.ix-canvas').press('+')
                figure.locator('[data-step="inertia"]').click()
                page.clock.run_for(AFTER_MOVE_MS)
                self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], LEFT_WHEEL)
                self.assertLess(figure.evaluate(FRAMING, True)['visual'], 1)

    def test_the_mass_lesson_keeps_a_manual_view_that_shows_the_drive_wheel(self) -> None:
        """Compare the eye and viewing direction before and after the step change."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('[data-view="side"]').click()
        figure.locator('[data-turn="ArrowRight"]').click()
        before = figure.evaluate(FRAMING)
        figure.locator('[data-step="inertia"]').click()
        after = figure.evaluate(FRAMING)
        self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], LEFT_WHEEL)
        self.assertLess(after['visual'], 1)
        self.assert_vector(after['eye'], before['eye'])
        self.assert_vector(after['direction'], before['direction'])

    def test_double_click_or_tap_frames_the_tire_without_scrolling_the_lesson(self) -> None:
        """Pick the exposed tire in Side with each device and check the scrolled panel."""
        page = self.open_view(reduced_motion='reduce', has_touch=True).page
        figure = page.locator(FIGURE)
        canvas = figure.locator('.ix-canvas')
        panel = figure.locator('.ix-explorer')
        figure.locator('.ix-enlarge').click()
        for size in WINDOWS:
            page.set_viewport_size({'width': size['width'], 'height': size['height']})
            for touch in (False, True):
                with self.subTest(size=size, touch=touch):
                    figure.locator('[data-step="visual"]').click()
                    figure.locator('[data-view="side"]').click()
                    point = figure.evaluate(CANVAS_POINT, CASTER_TIRE_M)
                    offset = panel.evaluate("""node => {
                        node.scrollTop = node.scrollHeight;
                        return node.scrollTop;
                    }""")
                    if size['width'] < DESKTOP_WIDTH:
                        self.assertGreater(offset, 0)
                    if touch:
                        self.double_tap(page, point)
                    else:
                        canvas.dblclick(position=point)
                    self.assertEqual(panel.evaluate('node => node.scrollTop'), offset)
                    self.assert_link_fills_view(page)

    def double_tap(self, page: Page, position: dict[str, float]) -> None:
        """Send two taps 150 ms apart by their own timestamps, however long the drawing takes."""
        box = page.locator(f'{FIGURE} .ix-canvas').bounding_box()
        if box is None:
            self.fail('Missing canvas')
        finger = {'x': box['x'] + position['x'], 'y': box['y'] + position['y']}
        session = page.context.new_cdp_session(page)
        first_tap = time.time()
        tap_interval_s = 0.15
        tap_duration_s = 0.05
        for tap_start in (first_tap, first_tap + tap_interval_s):
            session.send('Input.dispatchTouchEvent', {
                'type': 'touchStart', 'touchPoints': [finger], 'timestamp': tap_start,
            })
            session.send('Input.dispatchTouchEvent', {
                'type': 'touchEnd', 'touchPoints': [], 'timestamp': tap_start + tap_duration_s,
            })
        session.detach()

    def test_tapping_the_caster_after_keyboard_zoom_selects_it_on_a_phone(self) -> None:
        """Switch from the keyboard hint to touch and tap the intended link in both themes."""
        for theme in ('light', 'dark'):
            with self.subTest(theme=theme):
                page = self.open_view(width=PHONE_WIDTH, height=PHONE_HEIGHT, is_mobile=True,
                                      has_touch=True, color_scheme=theme,
                                      reduced_motion='reduce').page
                figure = page.locator(FIGURE)
                canvas = figure.locator('.ix-canvas')
                figure.locator('.ix-enlarge').tap()
                self.assertIn('Choose a link under Links', figure.evaluate(LAYER_STATE)['canvas'])
                figure.locator('[data-link="right_motor"]').tap()
                canvas.focus()
                for key in ('ArrowLeft', 'ArrowLeft', 'ArrowUp', '+', '+', '0'):
                    page.keyboard.press(key)
                self.assertIn('Arrows', figure.locator('.ix-view-hint').inner_text())
                figure.locator(f'[data-link="{CASTER_WHEEL}"]').tap()
                figure.locator('.ix-focus').tap()
                shown = figure.evaluate(LAYER_STATE)
                self.assertEqual(shown['selected'], CASTER_WHEEL)
                self.assertIn('under Selected link', shown['canvas'])

    def test_vertical_swipes_scroll_the_page_and_tilt_only_when_enlarged(self) -> None:
        """Send a one-finger drag through Chromium's native touch handling."""
        page = self.open_view(is_mobile=True, has_touch=True, reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        canvas = figure.locator('.ix-canvas')
        touch_action = 'node => getComputedStyle(node).touchAction'
        figure.locator('.ix-settings summary').click()
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                canvas.scroll_into_view_if_needed()
                hint = figure.locator('.ix-view-hint').inner_text()
                self.assertIn('Swipe sideways', hint)
                self.assertIn('Swipe vertically to scroll', hint)
                self.assertEqual(canvas.evaluate(touch_action), 'pan-y')
                self.assert_inline_swipe_keeps_caster_view(page)
                figure.locator('.ix-enlarge').click()
                self.assertIn('two fingers', figure.locator('.ix-view-hint').inner_text())
                # Chromium also tilts with pan-y here, because nothing around the drawing scrolls.
                self.assertEqual(canvas.evaluate(touch_action), 'none')
                figure.locator('[data-view="3d"]').click()
                start = figure.evaluate(FRAMING)
                self.touch_drag(page, spread=False)
                end = figure.evaluate(FRAMING)
                minimum_tilt_change = 0.1
                tilt_change = end['direction'][2] - start['direction'][2]
                self.assertGreater(tilt_change, minimum_tilt_change)
                figure.locator('.ix-enlarge').click()

    def assert_inline_swipe_keeps_caster_view(self, page: Page) -> None:
        """Scroll over the close-up in Top and add the collision layer after the swipe."""
        figure = page.locator(FIGURE)
        figure.locator('[data-step="visual"]').click()
        figure.locator('[data-view="top"]').click()
        figure.locator(f'[data-link="{CASTER_WHEEL}"]').click()
        figure.locator('.ix-focus').click()
        inline = figure.evaluate(FRAMING)
        before = page.evaluate(WHEEL_STATE)['page']
        self.touch_drag(page, spread=False)
        page.wait_for_function('previous => scrollY > previous', arg=before)
        after = figure.evaluate(FRAMING)
        self.assert_vector(after['eye'], inline['eye'])
        self.assert_vector(after['direction'], inline['direction'])
        figure.locator('[data-layer="collision"]').check()
        pressed = figure.locator('[data-view][aria-pressed="true"]')
        self.assertEqual(pressed.all_text_contents(), ['Top'])
        self.assert_caster_shapes_fit(page, clock_paused=False)

    @contextlib.contextmanager
    def inline_swipe(self, page: Page, *, cancel_delay_ms: int) -> Iterator[None]:
        """Hold a finger on the drawing, move it up and cancel the touch on the paused clock."""
        canvas = page.locator(f'{FIGURE} .ix-canvas')
        canvas.scroll_into_view_if_needed()
        box = canvas.bounding_box()
        if box is None:
            self.fail('Missing canvas')
        finger = {'x': box['x'] + box['width'] / 2, 'y': box['y'] + box['height'] / 2}
        travel_px = 6
        session = page.context.new_cdp_session(page)
        session.send('Input.dispatchTouchEvent', {'type': 'touchStart', 'touchPoints': [finger]})
        try:
            yield
            finger['y'] -= travel_px
            session.send('Input.dispatchTouchEvent', {
                'type': 'touchMove', 'touchPoints': [finger],
            })
            page.clock.run_for(cancel_delay_ms)
        finally:
            session.send('Input.dispatchTouchEvent', {'type': 'touchCancel', 'touchPoints': []})
            session.detach()

    def test_a_cancelled_swipe_lets_the_mass_lesson_finish_on_time(self) -> None:
        """Compare the drive tire and camera with an uninterrupted move from the caster."""
        page = self.open_timed_view(enlarged=False, phone=True)
        figure = page.locator(FIGURE)
        pressed = figure.locator('[data-view][aria-pressed="true"]')

        def start_lesson() -> None:
            """Choose the mass lesson after the Side close-up settles."""
            self.start_caster_close_up(page)
            page.clock.run_for(AFTER_MOVE_MS)
            figure.locator('[data-step="inertia"]').click()

        start_lesson()
        page.clock.run_for(AFTER_MOVE_MS)
        expected = figure.evaluate(FRAMING, True)
        self.assertEqual(pressed.all_text_contents(), ['Side'])
        start_lesson()
        page.clock.run_for(MID_MOVE_MS)
        cancel_delay_ms = 32
        with self.inline_swipe(page, cancel_delay_ms=cancel_delay_ms):
            self.assertEqual(pressed.count(), 0)
        page.clock.run_for(MID_MOVE_MS)
        self.assert_drive_wheel_view(page, expected, 'Side')
        self.assertAlmostEqual(figure.evaluate(FRAMING, True)['visual'], expected['visual'])

    def test_cancelling_a_swipe_preserves_a_newer_camera_command(self) -> None:
        """Check the new view before and after adding collision shapes in both motion modes."""
        page = self.open_timed_view(enlarged=False, phone=True)
        page.locator(f'{FIGURE} .ix-settings summary').click()
        pressed_views = {'ArrowRight': [], 'Side': ['Side'], 'Whole robot': ['Top']}
        for reduced in (False, True):
            page.emulate_media(reduced_motion='reduce' if reduced else 'no-preference')
            for command, pressed in pressed_views.items():
                with self.subTest(reduced_motion=reduced, command=command):
                    self.assert_command_survives_swipe(page, command, pressed)

    def assert_command_survives_swipe(
        self, page: Page, command: str, pressed: list[str],
    ) -> None:
        """Compare a command during a touch with the same command on its own."""
        figure = page.locator(FIGURE)
        arrow = command == 'ArrowRight'
        view = 'side' if arrow else 'top'

        def issue_command() -> None:
            """Use the canvas key or activate the button without another pointer."""
            if arrow:
                figure.locator('.ix-canvas').press(command)
            else:
                figure.get_by_role('button', name=command, exact=True).dispatch_event('click')

        self.start_caster_close_up(page, view)
        page.clock.run_for(AFTER_MOVE_MS)
        issue_command()
        page.clock.run_for(AFTER_MOVE_MS)
        expected = figure.evaluate(FRAMING, True)
        during_move_ms = 64
        cancel_delay_ms = 16
        for delay in (during_move_ms, AFTER_MOVE_MS):
            with self.subTest(delay_ms=delay):
                self.start_caster_close_up(page, view)
                page.clock.run_for(AFTER_MOVE_MS)
                with self.inline_swipe(page, cancel_delay_ms=cancel_delay_ms):
                    self.assertEqual(figure.locator('[data-view][aria-pressed="true"]').count(), 0)
                    issue_command()
                    page.clock.run_for(delay)
                page.clock.run_for(AFTER_MOVE_MS)
                self.assert_camera_view(page, expected, pressed)
                self.assert_collision_keeps_view(page, expected, pressed)

    def assert_collision_keeps_view(
        self, page: Page, expected: dict[str, Any], pressed: list[str],
    ) -> None:
        """Check that adding the caster cylinder does not pull the camera back to the link."""
        figure = page.locator(FIGURE)
        figure.locator('[data-layer="collision"]').check()
        page.clock.run_for(AFTER_MOVE_MS)
        self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], CASTER_WHEEL)
        final = self.assert_camera_view(page, expected, pressed)
        self.assertIsNotNone(final['collision'])

    def touch_drag(self, page: Page, *, spread: bool) -> None:
        """Drag up with one finger or spread two fingers while moving their midpoint."""
        box = page.locator(f'{FIGURE} .ix-canvas').bounding_box()
        if box is None:
            self.fail('Missing canvas')
        center_x = box['x'] + box['width'] / 2
        center_y = box['y'] + box['height'] / 2
        session = page.context.new_cdp_session(page)
        steps = 5
        travel = box['height'] / 8
        for step in range(steps + 1):
            fraction = step / steps
            if spread:
                radius = (1 + fraction) * min(box['height'], box['width']) / 8
                middle = center_x + fraction * travel
                points = [{'x': middle - radius, 'y': center_y, 'id': 1},
                          {'x': middle + radius, 'y': center_y, 'id': 2}]
            else:
                points = [{'x': center_x, 'y': center_y - fraction * travel, 'id': 1}]
            session.send('Input.dispatchTouchEvent', {
                'type': 'touchMove' if step else 'touchStart', 'touchPoints': points,
            })
        session.send('Input.dispatchTouchEvent', {'type': 'touchEnd', 'touchPoints': []})
        session.detach()

    def test_two_fingers_zoom_and_pan_without_turning_or_selecting_a_link(self) -> None:
        """Track the size of the robot and the horizontal position of a centered point."""
        from build import CAMERA_TARGET

        page = self.open_view(is_mobile=True, has_touch=True, reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('.ix-enlarge').click()
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                figure.locator('[data-view="3d"]').click()
                before = figure.evaluate(FRAMING)
                center = figure.evaluate(CANVAS_POINT, list(CAMERA_TARGET))
                self.touch_drag(page, spread=True)
                after = figure.evaluate(FRAMING)
                moved = figure.evaluate(CANVAS_POINT, list(CAMERA_TARGET))
                minimum_pan_px = 10
                self.assertGreater(moved['x'] - center['x'], minimum_pan_px)
                self.assertGreater(after['robot'], 1.25 * before['robot'])
                self.assert_vector(after['direction'], before['direction'])
                self.assertIsNone(figure.evaluate(LAYER_STATE)['selected'])

    def middle_drag(self, page: Page, *, shift: bool) -> None:
        """Drag diagonally from the canvas center so a dolly would change the distance."""
        canvas = page.locator(f'{FIGURE} .ix-canvas')
        canvas.scroll_into_view_if_needed()
        box = canvas.bounding_box()
        if box is None:
            self.fail('Missing canvas')
        center_x = box['x'] + box['width'] / 2
        center_y = box['y'] + box['height'] / 2
        travel = box['height'] / 8
        page.mouse.move(center_x, center_y)
        if shift:
            page.keyboard.down('Shift')
        try:
            page.mouse.down(button='middle')
            page.mouse.move(center_x + travel, center_y + travel / 2)
            page.mouse.up(button='middle')
        finally:
            if shift:
                page.keyboard.up('Shift')

    def test_middle_drag_pans_without_turning_zooming_or_changing_the_selection(self) -> None:
        """Measure the target displacement in metres with the left drive wheel selected."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        minimum_shift_m = 0.01
        for enlarged in (False, True):
            with self.subTest(enlarged=enlarged):
                if enlarged:
                    figure.locator('.ix-enlarge').click()
                before = figure.evaluate(FRAMING)
                self.middle_drag(page, shift=False)
                after = figure.evaluate(FRAMING)
                self.assertGreater(math.dist(before['target'], after['target']), minimum_shift_m)
                self.assert_vector(after['direction'], before['direction'])
                self.assertAlmostEqual(after['radius'], before['radius'])
                self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], LEFT_WHEEL)

    def test_shift_middle_drag_turns_without_panning_zooming_or_changing_the_selection(
        self,
    ) -> None:
        """Compare unit viewing directions while orbiting the selected drive wheel."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator(f'[data-link="{LEFT_WHEEL}"]').click()
        figure.locator('.ix-focus').click()
        minimum_change = 0.1
        for enlarged in (False, True):
            with self.subTest(enlarged=enlarged):
                if enlarged:
                    figure.locator('.ix-enlarge').click()
                before = figure.evaluate(FRAMING)
                self.middle_drag(page, shift=True)
                after = figure.evaluate(FRAMING)
                change = math.dist(before['direction'], after['direction'])
                self.assertGreater(change, minimum_change)
                self.assert_vector(after['target'], before['target'])
                self.assertAlmostEqual(after['radius'], before['radius'])
                self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], LEFT_WHEEL)

    def test_a_drag_takes_over_mid_turn_and_reduced_motion_skips_the_turn(self) -> None:
        """Pause halfway to Top, interrupt the move, then compare an immediate view change."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        direction = """root => {
            const {camera} = root.ixView.debug();
            return camera.getWorldDirection(camera.position.clone()).toArray();
        }"""
        initial_direction = figure.evaluate(direction)
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                page.emulate_media(reduced_motion='no-preference')
                figure.locator('[data-view="top"]').click()
                page.clock.run_for(MID_MOVE_MS)
                middle = figure.evaluate(direction)
                self.assertLess(middle[2], -0.5)
                self.assertGreater(middle[2], -0.999)
                box = figure.locator('.ix-canvas').bounding_box()
                if box is None:
                    self.fail('Missing canvas')
                center_x = box['x'] + box['width'] / 2
                center_y = box['y'] + box['height'] / 2
                page.mouse.move(center_x, center_y)
                page.mouse.down()
                page.mouse.move(center_x + box['height'] / 8, center_y)
                page.mouse.up()
                dragged = figure.evaluate(direction)
                self.assertNotAlmostEqual(dragged[0], middle[0])
                page.clock.run_for(AFTER_MOVE_MS)
                self.assert_vector(figure.evaluate(direction), dragged)
                figure.locator('[data-view="top"]').click()
                page.clock.run_for(AFTER_MOVE_MS)
                self.assertLess(figure.evaluate(direction)[2], -0.999)
                page.emulate_media(reduced_motion='reduce')
                figure.locator('[data-view="3d"]').click()
                self.assert_vector(figure.evaluate(direction), initial_direction)

    def assert_chassis_origin_in_view(self, page: Page) -> None:
        """Check that the chassis origin projects inside the canvas and between the clip planes."""
        origin = page.locator(FIGURE).evaluate("""root => {
            const {camera, model} = root.ixView.debug();
            const chassis = model.links.chassis_link;
            const point = chassis.getWorldPosition(chassis.position.clone()).project(camera);
            return {x: point.x, y: point.y, depth: point.z};
        }""")
        for coordinate in ('x', 'y', 'depth'):
            self.assertLessEqual(abs(origin[coordinate]), CANVAS_EDGE, coordinate)

    def assert_zoom_extent(self, extent: float, *, zoomed_in: bool) -> None:
        """Require a cropped close-up or a whole robot large enough to see."""
        minimum_extent = 0.05
        if zoomed_in:
            self.assertGreater(extent, CANVAS_EDGE)
        else:
            self.assertGreater(extent, minimum_extent)
            self.assertLess(extent, CANVAS_EDGE)

    def test_repeated_zoom_stops_outside_the_robot_and_keeps_it_in_sight(self) -> None:
        """Check the framing at both zoom limits and compare the orbit after one more press."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('.ix-enlarge').click()
        press_count = 30
        for size in WINDOWS:
            page.set_viewport_size({'width': size['width'], 'height': size['height']})
            for zoom in ('Zoom in', 'Zoom out'):
                with self.subTest(size=size, zoom=zoom):
                    figure.locator('[data-view="front"]').click()
                    button = figure.get_by_role('button', name=zoom, exact=True)
                    button.evaluate("""(node, presses) => {
                        for (let count = 0; count < presses; count++) node.click();
                    }""", press_count)
                    framing = figure.evaluate(FRAMING)
                    self.assert_front_clearance(page, framing)
                    self.assert_chassis_origin_in_view(page)
                    self.assert_zoom_extent(framing['robot'], zoomed_in=zoom == 'Zoom in')
                    button.evaluate('node => node.click()')
                    self.assert_same_orbit(figure.evaluate(FRAMING), framing)

    def test_drawing_stops_at_the_zoom_limit_and_resumes_on_wheel_input(self) -> None:
        """Count completed scene draws at the caster, then scroll away from the limit."""
        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        draws = scene_draws(page)
        for control in ('[data-view="below"]', f'[data-link="{CASTER_WHEEL}"]',
                        '.ix-focus', '[data-zoom="1"]', '[data-zoom="1"]'):
            figure.locator(control).click()
            page.clock.run_for(AFTER_MOVE_MS)
        eye = figure.evaluate(FRAMING, True)['eye']
        minimum_distance_m = 0.06
        self.assertAlmostEqual(math.dist(eye, CASTER_HUB_M), minimum_distance_m, places=4)
        stopped = draws.evaluate('count => count()')
        self.assertGreater(stopped, 0)
        page.clock.run_for(AFTER_MOVE_MS)
        self.assertEqual(draws.evaluate('count => count()'), stopped)
        figure.locator('.ix-canvas').dispatch_event('wheel', {'deltaY': WHEEL_DELTA})
        page.clock.run_for(AFTER_MOVE_MS)
        self.assertGreater(draws.evaluate('count => count()'), stopped)
        self.assertNotEqual(figure.evaluate(FRAMING, True)['eye'], eye)

    def assert_step_explanation(self, page: Page, preset: Preset) -> None:
        """Check the active button and the visible instruction and axle dimensions."""
        figure = page.locator(FIGURE)
        button = figure.locator(f'[data-step="{preset.key}"]')
        self.assertEqual(button.text_content(), preset.label)
        pressed = figure.locator('[data-step][aria-pressed="true"]')
        self.assertEqual(pressed.all_text_contents(), [preset.label])
        explanation = figure.locator('.ix-step-texts p:visible:not(.ix-derived)')
        self.assertEqual(explanation.get_attribute('data-step-text'), preset.key)
        self.assertTrue(explanation.inner_text().strip())
        self.assertEqual(figure.locator('.ix-derived').is_visible(), preset.key == 'frames')

    def assert_layers(self, shown: dict[str, Any], preset: Preset) -> None:
        """Compare visible scene objects and labelled checkboxes with the expected layers."""
        # Two links have only frames. Every other link has one object in each layer.
        frame_only_links = 2
        counts = dict.fromkeys(LAYER_LABELS, 0)
        for layer in preset.layers:
            counts[layer] = LINK_COUNT if layer == 'frames' else LINK_COUNT - frame_only_links
        self.assertEqual(shown['counts'], counts)
        self.assertCountEqual(shown['checked'], preset.layers)
        self.assertEqual(shown['labels'], LAYER_LABELS)

    def assert_selection(self, shown: dict[str, Any], preset: Preset) -> None:
        """Check that the label, panel, tree and canvas agree on the selected link."""
        for field in ('selected', 'label', 'info'):
            self.assertEqual(shown[field], preset.selection, field)
        self.assertEqual(shown['tree'], [preset.selection] if preset.selection else [])
        if preset.selection:
            self.assertIn(f'link {preset.selection} selected', shown['canvas'])
        else:
            self.assertNotIn('selected', shown['canvas'])

    def assert_preset(self, page: Page, preset: Preset) -> None:
        """Inspect the current step without activating it again."""
        page.evaluate('() => new Promise(requestAnimationFrame)')
        self.assert_step_explanation(page, preset)
        shown = page.locator(FIGURE).evaluate(LAYER_STATE)
        self.assert_layers(shown, preset)
        self.assert_selection(shown, preset)

    def test_each_preset_shows_its_layers_and_labels(self) -> None:
        """Return to the first step from a selection so clearing it is observable too."""
        page = self.open_view().page
        for preset in [*PRESETS, PRESETS[0]]:
            with self.subTest(preset=preset.key):
                page.click(f'{FIGURE} [data-step="{preset.key}"]')
                self.assert_preset(page, preset)

    def test_collision_shows_the_selected_wheels_shape_and_mass(self) -> None:
        """Read the selected link's fixed values from the panel."""
        page = self.open_view().page
        page.click(f'{FIGURE} [data-step="collision"]')
        info = page.inner_text(f'{FIGURE} .ix-info')
        self.assertIn(LEFT_WHEEL, info)
        self.assertIn('sphere, radius 33.3 mm', info)
        self.assertIn('32 g', info)
        self.assertIn('model: 65 mm wheel', info)

    def assert_vector(self, actual: list[float], expected: list[float]) -> None:
        """Compare all three coordinates in metres or direction cosines."""
        self.assertEqual(len(actual), len(expected))
        for value, target in zip(actual, expected):
            self.assertAlmostEqual(value, target, places=7)

    def test_the_wheel_inertia_box_has_its_axle_along_negative_link_y(self) -> None:
        """Check the cylinder's equivalent box dimensions and rotated z axis at rest."""
        page = self.open_view().page
        page.click(f'{FIGURE} [data-step="inertia"]')
        wheel = page.evaluate(INERTIA, LEFT_WHEEL)
        radius = 0.0333
        width = math.sqrt(3) * radius
        self.assertTrue(wheel['visible'])
        self.assert_vector(wheel['size'], [width, width, 0.025])
        self.assert_vector(wheel['axis'], [0, -1, 0])
        self.assert_vector(wheel['box'], [0, 0.069, radius])
        info = page.inner_text(f'{FIGURE} .ix-info')
        self.assertIn('Moments about inertial x, y, z (ixx, iyy, izz)', info)
        self.assertIn('Box sides along inertial x × y × z: 57.7 × 57.7 × 25 mm', info)

    def test_the_caster_box_and_dot_are_20_mm_below_the_base_joint(self) -> None:
        """Check the offset center in the footprint frame and the box sides in metres."""
        page = self.open_view().page
        page.click(f'{FIGURE} [data-step="inertia"]')
        caster = page.evaluate(INERTIA, CASTER_BASE)
        box_side_m = 0.040
        self.assertTrue(caster['visible'])
        self.assert_vector(caster['size'], [box_side_m] * 3)
        self.assert_vector(caster['box'], CASTER_CENTER_M)
        self.assert_vector(caster['dot'], CASTER_CENTER_M)

    def test_only_the_three_caster_visuals_move_back_to_the_plate_holes(self) -> None:
        """Check world positions with the collisions, inertia boxes and centers visible."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="inertia"]').click()
        figure.locator('.ix-settings summary').click()
        figure.locator('[data-layer="collision"]').check()
        pivot_x_m = -0.0955
        holes_x_m = -0.12565
        # The base origin is forward of the swivel axis. The wheel trails the fork.
        origins_m = {CASTER_BASE: 0.001, 'rear_caster_rotation_link': 0,
                     'rear_caster_wheel_link': -0.016}
        for name, offset in origins_m.items():
            with self.subTest(link=name):
                positions = figure.evaluate("""(root, name) => {
                    const link = root.ixView.debug().model.links[name];
                    const worldX = part => part.getWorldPosition(link.position.clone()).x;
                    return {frame: worldX(link),
                            visual: worldX(link.children.find(part => part.isURDFVisual)),
                            collision: worldX(link.children.find(part => part.isURDFCollider))};
                }""", name)
                self.assertAlmostEqual(positions['visual'], holes_x_m + offset)
                self.assertAlmostEqual(positions['frame'], pivot_x_m + offset)
                self.assertAlmostEqual(positions['collision'], pivot_x_m + offset)
                inertia = page.evaluate(INERTIA, name)
                self.assertAlmostEqual(inertia['box'][0], pivot_x_m + offset)
                self.assertAlmostEqual(inertia['dot'][0], pivot_x_m + offset)

    def test_the_caster_name_follows_the_mesh_but_the_axes_start_at_the_urdf_hub(self) -> None:
        """Project the two hubs in Side and reselect the caster after choosing Frames."""
        figure = self.open_view(reduced_motion='reduce').page.locator(FIGURE)
        figure.locator('[data-view="side"]').click()
        wheel = figure.locator(f'[data-link="{CASTER_WHEEL}"]')
        wheel.click()
        hub = figure.evaluate(CANVAS_POINT, CASTER_HUB_M)
        left = figure.evaluate("""root => {
            const edge = selector => root.querySelector(selector).getBoundingClientRect().left;
            return edge('.ix-frame-label') - edge('.ix-canvas');
        }""")
        label_gap_px = 8
        rounding_px = 1
        self.assertAlmostEqual(left, hub['x'] + label_gap_px, delta=rounding_px)
        figure.locator('[data-step="frames"]').click()
        wheel.click()
        origin = figure.evaluate("""root => {
            const {content, state} = root.ixView.debug();
            const axes = content.frames.find(part =>
                part.visible && part.parent.name === state.selected);
            return axes.getWorldPosition(axes.position.clone()).toArray();
        }""")
        urdf_hub_m = [-0.1115, 0, 0.0148]
        self.assert_vector(origin, urdf_hub_m)

    def test_the_caster_note_appears_for_a_selected_caster_or_a_visible_overlay(self) -> None:
        """Follow selection, a preset and a custom layer choice in the enlarged view."""
        figure = self.open_view().page.locator(FIGURE)
        note = figure.locator('.ix-caster-note')
        self.assertFalse(note.is_visible())
        figure.locator('.ix-enlarge').click()
        for part in ('base', 'rotation', 'wheel'):
            figure.locator(f'[data-link="rear_caster_{part}_link"]').click()
            self.assertTrue(note.is_visible())
        figure.locator('[data-link="chassis_link"]').click()
        self.assertFalse(note.is_visible())
        figure.locator('[data-step="collision"]').click()
        self.assertTrue(note.is_visible())
        figure.locator('[data-layer="visual"]').uncheck()
        self.assertFalse(note.is_visible())

    def test_the_caster_dot_alone_selects_the_base_and_bounds_its_center(self) -> None:
        """Click the projected center, then click empty space to clear the selection."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        figure.locator('.ix-settings summary').click()
        figure.locator('[data-layer="com"]').check()
        figure.locator('[data-layer="visual"]').uncheck()
        self.assertEqual(figure.evaluate(LAYER_STATE)['checked'], ['com'])
        canvas = figure.locator('.ix-canvas')
        canvas.scroll_into_view_if_needed()
        point = figure.evaluate(CANVAS_POINT, CASTER_CENTER_M)
        canvas.click(position=point)
        self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], CASTER_BASE)
        bounds = figure.evaluate("""root => {
            const {selectionBox} = root.ixView.debug();
            const {box, visible} = selectionBox;
            return {visible, center: box.getCenter(box.min.clone()).toArray(),
                    size: box.getSize(box.min.clone()).toArray()};
        }""")
        self.assertTrue(bounds['visible'])
        self.assert_vector(bounds['center'], CASTER_CENTER_M)
        dot_diameter = 0.008
        self.assert_vector(bounds['size'], [dot_diameter] * 3)
        canvas.click(position={'x': 10, 'y': 10})
        self.assertIsNone(figure.evaluate(LAYER_STATE)['selected'])
        self.assertFalse(figure.evaluate('root => root.ixView.debug().selectionBox.visible'))

    def test_a_custom_layer_hides_the_frames_explanation_until_the_preset_returns(self) -> None:
        """Check both the instruction and the axle dimensions after a custom choice."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        frames = figure.locator('[data-step="frames"]')
        frames.click()
        self.assert_preset(page, FRAMES)
        figure.locator('.ix-settings summary').click()
        figure.locator('[data-layer="frames"]').uncheck()
        self.assertEqual(figure.locator('[data-step][aria-pressed=true]').count(), 0)
        self.assertEqual(figure.locator('[data-step-text]:visible').count(), 0)
        self.assertEqual(figure.locator('.ix-axis-label:visible').count(), 0)
        frames.click()
        self.assert_preset(page, FRAMES)

    def test_the_plate_and_both_motors_are_selectable_from_above(self) -> None:
        """Click the solid nose of the plate and each gearbox seen through the sheet."""
        page = self.open_view(reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('[data-view="top"]').click()
        plate_tip_m = [0.055, 0, 0.0528]
        left_gearbox_m = [0, 0.041, 0.0333]
        right_gearbox_m = [0, -0.041, 0.0333]
        for name, point in [('chassis_link', plate_tip_m), ('left_motor', left_gearbox_m),
                            ('right_motor', right_gearbox_m)]:
            with self.subTest(link=name):
                position = figure.evaluate(CANVAS_POINT, point)
                figure.locator('.ix-canvas').click(position=position)
                self.assertEqual(figure.locator('.ix-link-name').inner_text(), name)

    def test_the_shaft_meshes_point_outwards_along_the_drive_axes(self) -> None:
        """Compare the centers of the GLB shaft bounds to the hubs in world coordinates."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        for side, sign in [('left', 1), ('right', -1)]:
            with self.subTest(side=side):
                actual = figure.evaluate("""(root, side) => {
                    const {model} = root.ixView.debug();
                    const motor = model.links[side + '_motor'];
                    const shaft = motor.getObjectByName('shaft');
                    shaft.geometry.computeBoundingBox();
                    const bounds = shaft.geometry.boundingBox;
                    const center = bounds.getCenter(shaft.position.clone());
                    const tip = shaft.localToWorld(center.clone().setY(bounds.max.y));
                    const base = shaft.localToWorld(center.clone().setY(bounds.min.y));
                    const wheel = model.links['front_' + side + '_wheel'];
                    const hub = wheel.getWorldPosition(center.clone());
                    return {axis: tip.clone().sub(base).normalize().toArray(),
                            offset: tip.sub(hub).toArray()};
                }""", side)
                self.assert_vector(actual['axis'], [0, sign, 0])
                self.assertAlmostEqual(actual['offset'][0], 0, places=7)
                self.assertAlmostEqual(actual['offset'][2], 0, places=7)
                self.assertLess(actual['offset'][1] * sign, 0)

    def test_every_visible_mesh_has_zero_metalness_when_the_view_opens(self) -> None:
        """Check the materials on the displayed meshes, including both motors and the caster."""
        figure = self.open_view().page.locator(FIGURE)
        metalness = figure.evaluate("""root => {
            const {content} = root.ixView.debug();
            const values = [];
            for (const visual of content.visual) {
                visual.traverseVisible(mesh => {
                    if (mesh.isMesh) values.push(mesh.material.metalness);
                });
            }
            return values;
        }""")
        self.assertEqual(set(metalness), {0})

    def assert_acrylic_sheet(self, sheet: dict[str, Any], openings: int, fade: float) -> None:
        """Check line heights in local mm and the four opacities on one sheet."""
        thickness_mm = 3
        surface_opacity = 0.30
        upper_opacity = 0.95
        lower_opacity = 0.60
        opening_opacity = 0.55
        surface = sheet['surface']
        self.assertEqual([surface['bottom'], surface['top']], [0, thickness_mm])
        self.assertAlmostEqual(surface['opacity'], surface_opacity * fade)
        self.assertCountEqual(
            [rim['bottom'] for rim in sheet['outlines']], [0, thickness_mm]
        )
        self.assertEqual(len(sheet['openings']), openings)
        for rim in sheet['outlines']:
            opacity = upper_opacity if rim['bottom'] == thickness_mm else lower_opacity
            self.assertAlmostEqual(rim['opacity'], opacity * fade)
        for rim in sheet['openings']:
            self.assertEqual(rim['bottom'], thickness_mm)
            self.assertAlmostEqual(rim['opacity'], opening_opacity * fade)
        for rim in [*sheet['outlines'], *sheet['openings']]:
            self.assertEqual(rim['top'], rim['bottom'])
        for part in [surface, *sheet['outlines'], *sheet['openings']]:
            self.assertTrue(part['transparent'])
            self.assertFalse(part['write'])

    def assert_visual_materials(self, sample: dict[str, Any], fade: float) -> None:
        """Check the plate, all four upright brackets and an opaque motor shaft."""
        plate_openings = 99
        bracket_openings = 2
        bracket_count = 4
        bracket_depth_mm = 25
        bracket_top_mm = 7
        self.assert_acrylic_sheet(sample['plate'], plate_openings, fade)
        self.assertEqual(len(sample['brackets']), bracket_count)
        for bracket in sample['brackets']:
            self.assertAlmostEqual(bracket['bottom'], -bracket_depth_mm)
            self.assertAlmostEqual(bracket['top'], bracket_top_mm)
            self.assert_acrylic_sheet(bracket, bracket_openings, fade)
        motor = sample['motor']
        self.assertAlmostEqual(motor['opacity'], fade)
        self.assertEqual(motor['transparent'], fade < 1)
        self.assertEqual(motor['write'], fade == 1)

    def test_each_overlay_fades_the_plate_brackets_and_rims_and_reset_restores_them(self) -> None:
        """Compare every acrylic surface and line with its own expected height and opacity."""
        figure = self.open_view().page.locator(FIGURE)
        materials = """root => {
            const {model} = root.ixView.debug();
            const plate = model.links.chassis_link.getObjectByProperty('isMesh', true);
            const motor = model.links.left_motor.getObjectByName('shaft');
            const material = object => ({
                opacity: object.material.opacity, transparent: object.material.transparent,
                write: object.material.depthWrite,
            });
            const sheet = mesh => {
                mesh.geometry.computeBoundingBox();
                const bounds = mesh.geometry.boundingBox;
                const surface = {...material(mesh), bottom: bounds.min.z, top: bounds.max.z};
                const outlines = [], openings = [];
                for (const rim of mesh.children.filter(child => child.isLine)) {
                    rim.geometry.computeBoundingBox();
                    const box = rim.geometry.boundingBox.clone().applyMatrix4(rim.matrix);
                    // Both outlines span the entire sheet. An opening ends inside it.
                    const outer = box.min.x === bounds.min.x && box.max.x === bounds.max.x;
                    const group = outer ? outlines : openings;
                    group.push({...material(rim), bottom: box.min.z, top: box.max.z});
                }
                return {surface, outlines, openings};
            };
            const brackets = plate.children.filter(child => child.isMesh).map(bracket => {
                const profile = sheet(bracket);
                // In the plate's coordinates the bracket stands on edge.
                const box = bracket.geometry.boundingBox.clone().applyMatrix4(bracket.matrix);
                return {...profile, bottom: box.min.z, top: box.max.z};
            });
            return {plate: sheet(plate), brackets, motor: material(motor)};
        }"""
        initial = figure.evaluate(materials)
        self.assert_visual_materials(initial, fade=1)
        fade_factor = 0.16
        for preset in PRESETS[1:]:
            with self.subTest(preset=preset.key):
                figure.locator(f'[data-step="{preset.key}"]').click()
                self.assert_visual_materials(figure.evaluate(materials), fade=fade_factor)
        figure.locator('.ix-settings summary').click()
        figure.locator('.ix-reset').click()
        self.assertEqual(figure.evaluate(materials), initial)

    def test_enter_on_the_chassis_button_shows_its_visual_and_mass(self) -> None:
        """Select DiffBot's chassis from the tree without a pointer."""
        page = self.open_view().page
        page.focus(f'{FIGURE} .ix-tree button[data-link="chassis_link"]')
        page.keyboard.press('Enter')
        info = page.inner_text(f'{FIGURE} .ix-info')
        self.assertIn('chassis_link', info)
        self.assertIn('model: acrylic plate and motor brackets', info)
        self.assertIn('771 g', info)

    def assert_retry_layout(self, page: Page, *, button_above: bool) -> None:
        """Check that the button box and message fit on opposite sides of the poster."""
        layout = page.locator(f'{FIGURE} .ix-view3d').evaluate("""async view => {
            await document.fonts.ready;
            const box = selector => view.querySelector(selector).getBoundingClientRect();
            const inside = (inner, outer) =>
                inner.left >= outer.left && inner.right <= outer.right &&
                inner.top >= outer.top && inner.bottom <= outer.bottom;
            const bounds = view.getBoundingClientRect();
            const start = box('.ix-view3d-start');
            const message = box('.ix-status');
            return {
                buttonInside: inside(box('.ix-open'), start),
                startInside: inside(start, bounds),
                messageInside: inside(message, bounds),
                startAbove: start.bottom <= message.top,
                messageAbove: message.bottom <= start.top,
            };
        }""")
        self.assertTrue(layout['buttonInside'])
        self.assertTrue(layout['startInside'])
        self.assertTrue(layout['messageInside'])
        self.assertTrue(layout['startAbove'] if button_above else layout['messageAbove'])

    def assert_both_motors_loaded(self, page: Page) -> None:
        """Check that one live canvas replaces the error and both motors have shafts."""
        figure = page.locator(FIGURE)
        self.assertEqual(figure.locator('.ix-canvas').count(), 1)
        self.assertFalse(figure.locator('.ix-status').is_visible())
        self.assertTrue(figure.evaluate("""root => {
            const {model} = root.ixView.debug();
            return ['left_motor', 'right_motor'].every(name =>
                model.links[name].getObjectByName('shaft')?.isMesh);
        }"""))

    def test_the_button_stays_clear_of_the_error_and_retries_the_motor_download(self) -> None:
        """Abort the shared motor file once, then click again at each screen width."""
        motor = 'dg01d_e_gearmotor.glb'
        meshes = '/resources/urdf-explorer/meshes/'
        for width in (SMALL_PHONE_WIDTH, PHONE_WIDTH, DESKTOP_WIDTH):
            with self.subTest(width=width):
                phone = width != DESKTOP_WIDTH
                page = self.open_robot_description(
                    width=width, height=PHONE_HEIGHT, is_mobile=phone, has_touch=phone,
                ).page
                page.route(f'**/{motor}', lambda route: route.abort(), times=1)
                fetched = self.view_requests(page)
                self.assert_failed_start(page)
                self.assertEqual(fetched[meshes + motor], 1)
                self.assert_retry_layout(page, button_above=phone)
                page.locator(f'{FIGURE} .ix-open').click()
                page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=LOAD_TIMEOUT_MS)
                self.assertEqual(fetched[meshes + motor], 2)
                self.assertEqual(fetched[meshes + 'tt_motor_wheel_65mm.glb'], 1)
                self.assert_both_motors_loaded(page)

    def test_diffbots_link_buttons_and_names_fit_the_panel_at_both_widths(self) -> None:
        """Measure the tree buttons and their overflow at desktop and small phone widths."""
        phone = {'height': 700, 'is_mobile': True, 'has_touch': True}
        for width, options in ((1280, {}), (320, phone)):
            with self.subTest(width=width):
                page = self.open_view(width=width, **options).page
                tree = f'{FIGURE} .ix-tree'
                longest = f'{tree} [data-link="rear_caster_rotation_link"]'
                self.assertTrue(page.is_visible(longest))
                self.assertEqual(page.eval_on_selector(tree, BUTTONS_OUTSIDE_PANEL), [])

    def test_the_slider_output_aria_value_and_joints_start_at_zero(self) -> None:
        """Read the output and aria-valuetext alongside both joint angles."""
        page = self.open_view().page
        self.assertEqual(
            page.evaluate(WHEELS),
            {'slider': '0', 'shown': '0°', 'aria': '0 degrees', 'joints': [0, 0]},
        )

    def assert_phone_clearance(self, page: Page) -> None:
        """Check the top of the live view against the header and the controls against the fold."""
        bounds = page.locator(FIGURE).evaluate("""async root => {
            await new Promise(requestAnimationFrame);
            const box = selector => root.querySelector(selector).getBoundingClientRect();
            const header = document.querySelector('.md-header').getBoundingClientRect();
            return {
                header: header.bottom, view: box('.ix-canvas').top,
                label: box('.ix-frame-label').top, slider: box('.ix-wheels').bottom,
                steps: box('.ix-steps').bottom, viewport: innerHeight,
            };
        }""")
        self.assertGreaterEqual(bounds['view'], bounds['header'])
        self.assertGreaterEqual(bounds['label'], bounds['view'])
        self.assertLessEqual(bounds['slider'], bounds['viewport'])
        self.assertLessEqual(bounds['steps'], bounds['viewport'])

    def test_the_inline_frames_label_clears_the_phone_header_with_the_slider_in_view(
        self,
    ) -> None:
        """Turn the wheels, then scroll to the figure, step and slider in turn."""
        page = self.open_view(width=PHONE_WIDTH, height=PHONE_HEIGHT,
                              is_mobile=True, has_touch=True).page
        figure = page.locator(FIGURE)
        frames = figure.locator('[data-step="frames"]')
        slider = figure.locator('.ix-wheels')
        frames.click()
        quarter_turn_degrees = 90
        slider.fill(str(quarter_turn_degrees))
        self.assert_phone_clearance(page)
        for target, alignment in [(figure, 'start'), (frames, 'center'), (slider, 'center')]:
            with self.subTest(target=target):
                target.evaluate(
                    "(element, block) => element.scrollIntoView({block, behavior: 'instant'})",
                    alignment,
                )
                self.assert_phone_clearance(page)

    def assert_wheel_and_slider_visible(self, page: Page, *, enlarged: bool) -> None:
        """Check the selected wheel's projected bounds, hub, name and slider together."""
        figure = page.locator(FIGURE)
        if enlarged:
            figure.locator('.ix-enlarge').click()
            page.wait_for_selector(f'{FIGURE} dialog[open]')
            figure.locator('.ix-wheels').scroll_into_view_if_needed()
        figure.locator('.ix-canvas').evaluate(
            "canvas => canvas.scrollIntoView({block: 'center', behavior: 'instant'})"
        )
        shown = figure.evaluate("""async root => {
            await new Promise(requestAnimationFrame);
            const {model, camera, state, content} = root.ixView.debug();
            const link = model.links[state.selected];
            const hub = link.getWorldPosition(link.position.clone()).project(camera);
            const canvas = root.querySelector('.ix-canvas');
            const box = canvas.getBoundingClientRect();
            const x = box.left + (1 + hub.x) * box.width / 2;
            const y = box.top + (1 - hub.y) * box.height / 2;
            const label = root.querySelector('.ix-frame-label').getBoundingClientRect();
            const slider = root.querySelector('.ix-wheels');
            const range = slider.getBoundingClientRect();
            return {
                wheel: state.selected,
                drawn: content.visual.some(part => part.parent === link && part.visible),
                hub: document.elementFromPoint(x, y) === canvas,
                label: label.left >= box.left && label.right <= box.right &&
                    label.top >= box.top && label.bottom <= box.bottom,
                slider: range.top > box.bottom && range.bottom <= innerHeight &&
                    range.left >= 0 && range.right <= innerWidth &&
                    document.elementFromPoint(range.left + range.width / 2,
                        range.top + range.height / 2) === slider,
            };
        }""")
        self.assertEqual(shown, {
            'wheel': LEFT_WHEEL, 'drawn': True, 'hub': True, 'label': True, 'slider': True,
        })
        self.assertLess(figure.evaluate(FRAMING)['visual'], CANVAS_EDGE)

    def test_the_selected_wheel_and_slider_share_a_phone_screen_inline_and_enlarged(
        self,
    ) -> None:
        """Check Frames on both phone widths in each theme."""
        for theme, scheme in [('light', 'default'), ('dark', 'slate')]:
            page = self.open_view(width=PHONE_WIDTH, height=PHONE_HEIGHT, is_mobile=True,
                                  has_touch=True, color_scheme=theme).page
            page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
            page.click(f'{FIGURE} [data-step="frames"]')
            for width in (PHONE_WIDTH, SMALL_PHONE_WIDTH):
                page.set_viewport_size({'width': width, 'height': PHONE_HEIGHT})
                for enlarged in (False, True):
                    with self.subTest(theme=theme, width=width, enlarged=enlarged):
                        self.assert_wheel_and_slider_visible(page, enlarged=enlarged)
                    if enlarged:
                        page.keyboard.press('Escape')

    def test_the_table_fits_its_cells_and_scrolls_to_the_last_column_in_each_theme(
        self,
    ) -> None:
        """Open the table in each theme and scroll to its right edge."""
        for width in (PHONE_WIDTH, DESKTOP_WIDTH):
            for theme, scheme in [('light', 'default'), ('dark', 'slate')]:
                with self.subTest(width=width, theme=theme):
                    page = self.open_robot_description(width=width, color_scheme=theme).page
                    page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
                    page.click(f'{FIGURE} .ix-link-table summary')
                    table = page.locator(f'{FIGURE} .ix-table-scroll')
                    self.assertEqual(table.count(), 1)
                    self.assertTrue(table.is_visible())
                    measured = table.evaluate("""async region => {
                        await document.fonts.ready;
                        const cells = [...region.querySelectorAll('th, td')];
                        const names = [...region.querySelectorAll('tbody th code')];
                        const viewport = region.getBoundingClientRect();
                        const fits = cell => {
                            const box = cell.getBoundingClientRect();
                            return box.left >= viewport.left - 1 &&
                                   box.right <= viewport.right + 1;
                        };
                        const first = names.every(fits);
                        region.scrollLeft = region.scrollWidth;
                        const last = [...region.querySelectorAll('tr > :last-child')];
                        return {
                            local: viewport.left >= 0 && viewport.right <= innerWidth,
                            first, end: last.every(fits),
                            clipped: cells.filter(cell => cell.scrollWidth > cell.clientWidth
                                || cell.scrollHeight > cell.clientHeight)
                                .map(cell => cell.textContent),
                            headers: [...region.querySelectorAll('thead th')]
                                .map(cell => cell.textContent),
                        };
                    }""")
                    self.assertTrue(measured['local'])
                    self.assertTrue(measured['first'])
                    self.assertTrue(measured['end'])
                    self.assertEqual(measured['clipped'], [])
                    self.assertEqual(measured['headers'], [
                        'Link', 'Parent link', 'Joint type', 'Mass', 'Explorer visual',
                        'Collision shape',
                    ])

    def test_reset_restores_the_slider_wheels_first_step_and_empty_selection(self) -> None:
        """Turn both wheels in Frames and check the initial state after Reset."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        figure.locator('.ix-wheels').fill('90')
        self.assertEqual(
            page.evaluate(WHEELS),
            {'slider': '90', 'shown': '90°', 'aria': '90 degrees', 'joints': [90, 90]},
        )
        figure.locator('.ix-settings summary').click()
        figure.locator('.ix-reset').click()
        zero = {'slider': '0', 'shown': '0°', 'aria': '0 degrees', 'joints': [0, 0]}
        self.assertEqual(page.evaluate(WHEELS), zero)
        self.assertEqual(page.evaluate(X_AXIS, LEFT_WHEEL), [1, 0, 0])
        self.assertIsNone(figure.evaluate(LAYER_STATE)['selected'])
        self.assertEqual(figure.evaluate(LAYER_STATE)['checked'], ['visual'])
        self.assertEqual(figure.locator('[data-step][aria-pressed=true]').inner_text(),
                         PRESETS[0].label)

    def test_an_ordinary_wheel_scrolls_the_inline_page_without_zooming(self) -> None:
        """Observe real page movement and the camera distance over the canvas."""
        page = self.open_view().page
        page.locator(f'{FIGURE} .ix-canvas').hover()
        before = page.evaluate(WHEEL_STATE)
        page.mouse.wheel(0, WHEEL_DELTA)
        page.wait_for_function('previous => window.scrollY > previous', arg=before['page'])
        after = page.evaluate(WHEEL_STATE)
        self.assertAlmostEqual(after['distance'], before['distance'], places=6)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-zoom-hint'))

    def assert_wheel_zooms(self, page: Page, ctrl: bool) -> None:
        """Observe zoom without moving either the document or the dialog."""
        page.locator(f'{FIGURE} .ix-canvas').hover()
        before = page.evaluate(WHEEL_STATE)
        if ctrl:
            page.keyboard.down('Control')
        try:
            page.mouse.wheel(0, WHEEL_DELTA)
        finally:
            if ctrl:
                page.keyboard.up('Control')
        page.wait_for_function(
            f'previous => ({WHEEL_STATE})().distance > previous', arg=before['distance'],
        )
        after = page.evaluate(WHEEL_STATE)
        self.assertEqual(after['page'], before['page'])
        self.assertEqual(after['dialog'], before['dialog'])

    def test_ctrl_and_the_wheel_zoom_the_inline_view(self) -> None:
        """Hold Ctrl over the inline canvas."""
        self.assert_wheel_zooms(self.open_view().page, ctrl=True)

    def test_the_wheel_zooms_the_enlarged_view_with_and_without_ctrl(self) -> None:
        """Scroll over the canvas in the open dialog with both modifier states."""
        page = self.open_view().page
        page.click(f'{FIGURE} .ix-enlarge')
        page.wait_for_selector(f'{FIGURE} dialog[open]')
        for ctrl in (False, True):
            with self.subTest(ctrl=ctrl):
                self.assert_wheel_zooms(page, ctrl)

    def assert_enlarged_layout(self, page: Page, width: int) -> None:
        """Check the drawing and controls against the window and the first fold."""
        layout = page.locator(FIGURE).evaluate("""async root => {
            await new Promise(requestAnimationFrame);
            const box = selector => root.querySelector(selector).getBoundingClientRect();
            const drawing = box('.ix-drawing'), panel = box('.ix-explorer');
            const canvas = box('.ix-canvas'), close = box('.ix-enlarge');
            const dialog = root.querySelector('dialog');
            const sections = [...root.querySelector('.ix-explorer').children];
            return {
                side: drawing.right <= panel.left && canvas.bottom >= panel.bottom - 2,
                above: drawing.bottom <= panel.top,
                close: close.top < 24 && close.right > innerWidth - 24 && close.bottom < panel.top,
                fits: dialog.scrollHeight <= dialog.clientHeight &&
                    dialog.scrollWidth <= dialog.clientWidth &&
                    panel.bottom <= innerHeight && canvas.top >= 0 && canvas.height > 200,
                sections: sections.map(part => part.classList[0]),
                links: box('.ix-tree').bottom <= box('.ix-selection').top,
                selected: box('.ix-selection').bottom <= panel.bottom,
            };
        }""")
        self.assertTrue(layout['fits'] and layout['close'], layout)
        wide = page.evaluate("matchMedia('(min-width: 60em)').matches")
        self.assertEqual(layout['side'], wide)
        self.assertEqual(layout['above'], not wide)
        self.assertEqual(layout['sections'], [
            'ix-steps', 'ix-step-texts', 'ix-model-note', 'ix-settings', 'ix-control', 'ix-panels',
        ])
        self.assertTrue(layout['links'])
        if width >= DESKTOP_WIDTH:
            self.assertTrue(layout['selected'])

    def test_only_the_lesson_scrolls_while_the_enlarged_robot_stays_in_view(self) -> None:
        """Reach the end by keyboard without moving the canvas, Close or the page."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        canvas = figure.locator('.ix-canvas')
        tablet = {'width': 768, 'height': 1024}
        for size in [*WINDOWS, tablet, LARGE_WINDOW]:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                figure.locator('.ix-enlarge').click()
                self.assert_enlarged_layout(page, size['width'])
                self.assertTrue(figure.locator('.ix-settings[open]').is_visible())
                figure.locator('[data-step="inertia"]').click()
                before = canvas.bounding_box()
                close = figure.locator('.ix-enlarge').bounding_box()
                scroll = page.evaluate(WHEEL_STATE)
                canvas.focus()
                page.keyboard.press('Tab')
                self.assertTrue(figure.locator('.ix-explorer:focus-visible').is_visible())
                page.keyboard.press('End')
                page.wait_for_function("""() => {
                    const panel = document.querySelector('dialog .ix-explorer');
                    return panel.scrollTop > 0 &&
                        panel.scrollTop + panel.clientHeight >= panel.scrollHeight - 1;
                }""")
                self.assertEqual(canvas.bounding_box(), before)
                self.assertEqual(figure.locator('.ix-enlarge').bounding_box(), close)
                after = page.evaluate(WHEEL_STATE)
                self.assertEqual(after['page'], scroll['page'])
                self.assertEqual(after['dialog'], scroll['dialog'])
                figure.locator('.ix-focus').focus()
                self.assertTrue(figure.locator('.ix-focus').evaluate("""button => {
                    const box = button.getBoundingClientRect();
                    return document.elementFromPoint(box.x + box.width / 2,
                        box.y + box.height / 2) === button;
                }"""))
                figure.locator('.ix-reset').click()
                page.keyboard.press('Escape')
                self.assertFalse(figure.locator('.ix-settings').evaluate('node => node.open'))

    def camera_layout(self, page: Page) -> CameraLayout:
        """Measure the drawing and each target once after the fonts and camera settle."""
        return page.locator(FIGURE).evaluate("""async root => {
            const framing = """ + FRAMING + """;
            await document.fonts.ready;
            const drawing = root.querySelector('.ix-drawing');
            const dialog = root.querySelector('dialog');
            if (!dialog.open) drawing.scrollIntoView({block: 'center', behavior: 'instant'});
            await new Promise(requestAnimationFrame);
            const {robot} = await framing(root);
            const stage = root.querySelector('.ix-stage');
            const targets = [...stage.querySelectorAll(
                'button, summary, .ix-layers label, .ix-wheels')];
            const boxes = new Map(targets.map(target => [target, target.getBoundingClientRect()]));
            const buttons = selector => [...drawing.querySelectorAll(selector)]
                .map(button => boxes.get(button).toJSON());
            const cameraMinimumPx = 44, lessonMinimumPx = 24;
            const small = targets.filter(target => {
                const box = boxes.get(target);
                const camera = target.matches('.ix-camera button, .ix-focus');
                const minimum = camera ? cameraMinimumPx : lessonMinimumPx;
                return box.width && (box.width < minimum || box.height < minimum);
            });
            const frameButtons = [...stage.querySelectorAll('.ix-camera button')];
            const blocked = frameButtons.filter(button => {
                const box = boxes.get(button);
                const hit = document.elementFromPoint(
                    box.x + box.width / 2, box.y + box.height / 2);
                return hit !== button || button.scrollWidth > button.clientWidth ||
                    button.scrollHeight > button.clientHeight;
            });
            const help = document.createRange();
            help.selectNodeContents(drawing.querySelector('.ix-gestures'));
            const bounds = dialog.open ? dialog : document.documentElement;
            const style = getComputedStyle(drawing);
            return {
                frame: drawing.getBoundingClientRect().toJSON(),
                canvas: drawing.querySelector('.ix-canvas').getBoundingClientRect().toJSON(),
                views: buttons('[data-view]'), turns: buttons('[data-turn]'),
                zoom: buttons('.ix-zoom button'),
                toggle: boxes.get(drawing.querySelector('.ix-enlarge')).toJSON(),
                frame_buttons: frameButtons.map(button => boxes.get(button).toJSON()),
                lines: [...help.getClientRects()].map(line => line.toJSON()),
                framed: style.backgroundColor.startsWith('rgb(') && style.boxShadow !== 'none',
                fits: bounds.scrollWidth <= bounds.clientWidth &&
                    (!dialog.open || dialog.scrollHeight <= dialog.clientHeight),
                enlarged: dialog.open, robot,
                small: small.map(target => target.outerHTML),
                blocked: blocked.map(button => button.outerHTML),
            };
        }""")

    def assert_camera_targets(self, layout: CameraLayout) -> None:
        """Check target sizes, clipping and which element is at each frame button's center."""
        self.assertEqual(layout['small'], [])
        self.assertEqual(layout['blocked'], [])

    def assert_inside_frame(self, box: Bounds, frame: Bounds) -> None:
        """Check all four edges of a button or help line against the drawing."""
        self.assertGreaterEqual(box['left'], frame['left'])
        self.assertLessEqual(box['right'], frame['right'])
        self.assertGreaterEqual(box['top'], frame['top'])
        self.assertLessEqual(box['bottom'], frame['bottom'])

    def assert_camera_placement(self, layout: CameraLayout, *, wide: bool, smallest: bool) -> None:
        """Check the top rows and the position of the zoom controls beside or above the canvas."""
        max_toggle_drop_px = 4
        max_right_inset_px = 6
        frame, canvas, toggle = layout['frame'], layout['canvas'], layout['toggle']
        views, turns, zoom = layout['views'], layout['turns'], layout['zoom']
        self.assertTrue(layout['framed'])
        self.assertTrue(layout['fits'])
        for button in views + turns + zoom:
            self.assert_inside_frame(button, frame)
        for button in [*views, *turns, toggle]:
            self.assertLessEqual(button['bottom'], canvas['top'])
        self.assertLessEqual(toggle['top'] - views[0]['top'], max_toggle_drop_px)
        self.assertLessEqual(frame['right'] - toggle['right'], max_right_inset_px)
        self.assertEqual({button['top'] for button in turns}, {turns[0]['top']})
        if wide:
            self.assertEqual({button['top'] for button in views}, {turns[0]['top']})
            previous_bottom = canvas['top']
            for button in zoom:
                self.assertGreaterEqual(button['left'], canvas['right'])
                self.assertGreaterEqual(button['top'], previous_bottom)
                self.assertLessEqual(button['bottom'], canvas['bottom'])
                previous_bottom = button['bottom']
        else:
            expected_rows = 3 if smallest else 2
            self.assertGreaterEqual(turns[0]['top'], views[0]['bottom'])
            self.assertGreaterEqual(zoom[0]['top'], turns[0]['top'])
            self.assertEqual({button['top'] for button in zoom}, {zoom[0]['top']})
            for button in zoom:
                self.assertLessEqual(button['bottom'], canvas['top'])
            rows = {button['top'] for button in views + turns + zoom}
            self.assertEqual(len(rows), expected_rows)

    def assert_camera_help_bounds(self, layout: CameraLayout) -> None:
        """Check that the mouse instructions have lines and each line fits in the frame."""
        self.assertTrue(layout['lines'])
        for line in layout['lines']:
            self.assert_inside_frame(line, layout['frame'])

    def assert_opening_framing(self, layout: CameraLayout) -> None:
        """Check the inline poster height and the whole robot's projected bounds."""
        if not layout['enlarged']:
            poster_aspect_ratio = 3 / 2
            vertical_borders_px = 2
            rounding_px = 1
            height_px = layout['frame']['width'] / poster_aspect_ratio - vertical_borders_px
            self.assertAlmostEqual(layout['canvas']['height'], height_px, delta=rounding_px)
        self.assertLess(layout['robot'], CANVAS_EDGE)

    def assert_camera_layout(self, page: Page, *, wide: bool, smallest: bool) -> None:
        """Run the layout checks independently on the same measurement."""
        layout = self.camera_layout(page)
        with self.subTest(check='placement'):
            self.assert_camera_placement(layout, wide=wide, smallest=smallest)
        with self.subTest(check='help bounds'):
            self.assert_camera_help_bounds(layout)
        with self.subTest(check='opening framing'):
            self.assert_opening_framing(layout)
        with self.subTest(check='targets'):
            self.assert_camera_targets(layout)

    def test_the_camera_group_contains_the_view_turn_zoom_and_fit_buttons(self) -> None:
        """Check the controls in the Camera and Turn the view groups in both themes."""
        from build import VIEWS

        expected_turns = 4
        expected_zoom_buttons = 2
        for theme, scheme in THEMES.items():
            with self.subTest(theme=theme):
                page = self.open_view(color_scheme=theme).page
                page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
                bar = page.locator(FIGURE).get_by_role('group', name='Camera', exact=True)
                turns = bar.get_by_role('group', name='Turn the view', exact=True)
                self.assertEqual(bar.locator('[data-view]').count(), len(VIEWS))
                self.assertEqual(turns.locator('[data-turn]').count(), expected_turns)
                self.assertEqual(bar.locator('[data-zoom]').count(), expected_zoom_buttons)
                self.assertTrue(bar.get_by_role('button', name='Whole robot').is_visible())

    def camera_windows(self) -> Iterator[CameraWindow]:
        """Show each theme inline and enlarged at five widths, then in a short landscape dialog."""
        small = {'width': SMALL_PHONE_WIDTH, 'height': PHONE_HEIGHT}
        for theme, scheme in THEMES.items():
            page = self.open_view(color_scheme=theme).page
            page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
            toggle = page.locator(f'{FIGURE} .ix-enlarge')
            for size in [*WINDOWS, small, LARGE_WINDOW]:
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                yield CameraWindow(page, theme, size['width'], enlarged=False)
                toggle.click()
                yield CameraWindow(page, theme, size['width'], enlarged=True)
                toggle.click()
            page.set_viewport_size({'width': PHONE_HEIGHT, 'height': PHONE_WIDTH})
            toggle.click()
            yield CameraWindow(page, theme, PHONE_HEIGHT, enlarged=True)

    def test_the_mouse_help_explains_panning_turning_and_zooming_in_both_layouts(self) -> None:
        """Check drag and double-click instructions and require Ctrl for inline zoom only."""
        for case in self.camera_windows():
            with self.subTest(theme=case.theme, width=case.width, enlarged=case.enlarged):
                hint = case.page.locator(f'{FIGURE} .ix-view-hint').inner_text()
                self.assertIn('Right-drag or middle-drag to pan', hint)
                self.assertIn('Shift+middle-drag to turn', hint)
                self.assertIn('Double-click a part to zoom in', hint)
                self.assertIn('scroll to zoom', hint.lower())
                self.assertEqual('Ctrl' in hint, not case.enlarged)

    def test_camera_buttons_frame_the_drawing_inline_and_enlarged_in_both_themes(self) -> None:
        """Check the camera frame at five window widths and in a short landscape dialog."""
        for case in self.camera_windows():
            with self.subTest(theme=case.theme, width=case.width, enlarged=case.enlarged):
                self.assert_camera_layout(case.page, wide=case.width > PHONE_WIDTH,
                                          smallest=case.width == SMALL_PHONE_WIDTH)

    def test_a_narrow_drawing_on_a_desktop_keeps_all_camera_buttons_above_the_canvas(
        self,
    ) -> None:
        """Narrow just the drawing and check that larger text may use another row."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT).page
        drawing_width_px = 358
        text_size_percent = 150
        drawing = page.locator(f'{FIGURE} .ix-drawing')
        drawing.evaluate(f"node => node.style.width = '{drawing_width_px}px'")
        self.assert_camera_layout(page, wide=False, smallest=False)
        page.evaluate(f"document.documentElement.style.fontSize = '{text_size_percent}%'")
        layout = self.camera_layout(page)
        self.assert_camera_targets(layout)
        canvas = layout['canvas']
        for button in layout['frame_buttons']:
            self.assertGreaterEqual(button['left'], canvas['left'])
            self.assertLessEqual(button['right'], canvas['right'])
            self.assertLessEqual(button['bottom'], canvas['top'])

    def test_tabbing_back_from_the_canvas_outlines_each_camera_button_in_order(self) -> None:
        """Check focus and the ring on Close or Enlarge, zoom, arrows and named views."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        buttons = figure.locator('.ix-camera button')
        for size in WINDOWS:
            page.set_viewport_size({'width': size['width'], 'height': size['height']})
            for enlarged in (False, True):
                with self.subTest(size=size, enlarged=enlarged):
                    if enlarged:
                        figure.locator('.ix-enlarge').click()
                    figure.locator('.ix-canvas').focus()
                    for index in reversed(range(buttons.count())):
                        page.keyboard.press('Shift+Tab')
                        self.assertTrue(buttons.nth(index).evaluate("""button => {
                            const style = getComputedStyle(button);
                            return button.matches(':focus-visible') &&
                                style.outlineStyle !== 'none' &&
                                parseFloat(style.outlineWidth) > 0;
                        }"""), index)
                    if enlarged:
                        page.keyboard.press('Escape')

    def test_camera_presses_change_the_view_without_picking_through_the_frame(self) -> None:
        """Press controls on both edges while tracking canvas events and the wheel lesson."""
        page = self.open_view(width=DESKTOP_WIDTH, height=DESKTOP_HEIGHT,
                              reduced_motion='reduce').page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        quarter_turn_degrees = 90
        figure.locator('.ix-wheels').fill(str(quarter_turn_degrees))
        events = canvas_events(page)
        for enlarged in (False, True):
            with self.subTest(enlarged=enlarged):
                if enlarged:
                    figure.locator('.ix-enlarge').click()
                start = figure.evaluate(FRAMING)
                self.assert_preset(page, FRAMES)
                wheels = page.evaluate(WHEELS)
                self.assertEqual(wheels['slider'], str(quarter_turn_degrees))
                figure.locator('[data-view="side"]').click()
                side = figure.evaluate(FRAMING)
                self.assertNotEqual(side['direction'], start['direction'])
                figure.locator('[data-zoom="1"]').click()
                self.assertLess(figure.evaluate(FRAMING)['radius'], side['radius'])
                figure.locator('.ix-whole').click()
                whole = figure.evaluate(FRAMING)
                self.assert_vector(whole['direction'], side['direction'])
                self.assertLess(whole['robot'], CANVAS_EDGE)
                self.assert_frames_lesson(page, wheels)
                figure.locator('[data-view="3d"]').click()
                self.assert_camera_view(page, start, ['3D'])
                self.assertEqual(events.json_value(), [])
                self.assert_frames_lesson(page, wheels)

    def test_each_named_view_or_fit_updates_the_camera_status_once(self) -> None:
        """Count live region changes through each camera move, including a keyboard fit."""
        from build import VIEWS

        page = self.open_timed_view()
        figure = page.locator(FIGURE)
        figure.locator(f'[data-link="{LEFT_WHEEL}"]').click()
        messages = camera_messages(page)
        whole_robot = 'Fitting the whole robot.'
        commands = {view.label: f'{view.label} view.' for view in [*VIEWS[1:], VIEWS[0]]}
        commands['Whole robot'] = whole_robot
        commands['Zoom to link'] = f'Zoom to {LEFT_WHEEL}.'
        for button, expected in commands.items():
            with self.subTest(button=button):
                figure.get_by_role('button', name=button, exact=True).click()
                page.clock.run_for(AFTER_MOVE_MS)
                self.assertEqual(messages.evaluate('log => log.splice(0)'), [expected])
        figure.locator('.ix-canvas').press('0')
        page.clock.run_for(AFTER_MOVE_MS)
        self.assertEqual(messages.json_value(), [whole_robot])

    def test_page_shortcuts_leave_the_dialog_url_and_focus_unchanged(self) -> None:
        """Try the theme's navigation and search keys, then use search inline."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        url = page.url
        self.assertEqual(page.locator('link[rel=prev], link[rel=next]').count(), 2)
        figure.locator('.ix-enlarge').click()
        # A modal can block search focus even if the shortcut reaches the page.
        received = page.evaluate_handle("""() => {
            const keys = [];
            document.addEventListener('keydown', event => keys.push(event.key));
            return keys;
        }""")
        for selector in ('.ix-canvas', '.ix-enlarge', '.ix-explorer'):
            target = figure.locator(selector)
            target.focus()
            for key in ('f', 's', '/', 'p', ',', 'n', '.'):
                page.keyboard.press(key)
                self.assertEqual(page.url, url, key)
                self.assertTrue(target.evaluate('node => node === document.activeElement'), key)
                self.assertEqual(received.json_value(), [], key)
        figure.locator('.ix-canvas').press('Control+f')
        figure.locator('.ix-wheels').press('s')
        self.assertEqual(received.json_value(), ['Control', 'f', 's'])
        page.keyboard.press('Escape')
        self.assertIn('The table lists', figure.evaluate(LAYER_STATE)['canvas'])
        figure.locator('.ix-canvas').press('/')
        page.wait_for_selector('.md-search__input:focus')

    def assert_returned_focus_visible(self, page: Page, selector: str) -> None:
        """Check the focused control against the sticky header and viewport without scrolling."""
        control = page.locator(f'{FIGURE} > .ix-stage {selector}:focus')
        self.assertTrue(control.evaluate("""node => {
            const box = node.getBoundingClientRect();
            const header = document.querySelector('.md-header').getBoundingClientRect();
            const hit = document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2);
            return box.top >= header.bottom && box.bottom <= innerHeight &&
                box.left >= 0 && box.right <= innerWidth && node.contains(hit);
        }"""))

    def test_escape_returns_focus_to_the_same_control_on_the_page(self) -> None:
        """Check the slider, a hidden layer's summary and the fallback for the lesson pane."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        enlarge = figure.locator('.ix-enlarge')
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                enlarge.click()
                self.assertTrue(enlarge.evaluate('button => document.activeElement === button'))
                figure.locator('dialog[open] .ix-wheels').focus()
                page.keyboard.press('Escape')
                self.assert_returned_focus_visible(page, '.ix-wheels')
                self.assertFalse(figure.locator('dialog').is_visible())
                enlarge.click()
                figure.locator('[data-layer="visual"]').focus()
                page.keyboard.press('Escape')
                self.assert_returned_focus_visible(page, '.ix-settings summary')
                enlarge.click()
                figure.locator('.ix-explorer').focus()
                page.keyboard.press('Escape')
                self.assert_returned_focus_visible(page, '.ix-enlarge')

    def test_close_returns_focus_to_enlarge_on_the_page(self) -> None:
        """Restore the open layer disclosure even after collapsing it in the dialog."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        summary = figure.locator('.ix-settings summary')
        summary.click()
        for size in WINDOWS:
            with self.subTest(size=size):
                page.set_viewport_size({'width': size['width'], 'height': size['height']})
                figure.locator('.ix-enlarge').click()
                summary.click()
                self.assertFalse(figure.locator('.ix-reset').is_visible())
                figure.get_by_role('button', name='Close', exact=True).click()
                self.assert_returned_focus_visible(page, '.ix-enlarge')
                self.assertEqual(figure.locator('.ix-enlarge').inner_text(), 'Enlarge')
                self.assertTrue(figure.locator('.ix-reset').is_visible())

    def test_print_shows_the_labelled_diffbot_poster_instead_of_either_live_layout(self) -> None:
        """Check synchronous return, print styles and recovery of the Frames step."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        for enlarged in (False, True):
            with self.subTest(enlarged=enlarged):
                if enlarged:
                    figure.locator('.ix-enlarge').click()
                    page.wait_for_selector(f'{FIGURE} dialog[open]')
                returned = figure.evaluate("""root => {
                    window.dispatchEvent(new Event('beforeprint'));
                    return !root.querySelector('dialog').open &&
                        root.querySelector('.ix-stage').parentElement === root;
                }""")
                self.assertTrue(returned)
                page.emulate_media(media='print')
                poster = figure.locator('.ix-poster')
                self.assertTrue(poster.is_visible())
                self.assertTrue(poster.evaluate(
                    "image => image.src.endsWith('poster-diffbot.webp')"
                ))
                caption = figure.locator('figcaption .ix-static-only')
                self.assertTrue(caption.is_visible())
                self.assertIn('DiffBot', caption.inner_text())
                for selector in ('.ix-camera', '.ix-canvas', '.ix-explorer', '.ix-wheels',
                                 '.ix-view-hint',
                                 '.ix-frame-label', '.ix-axis-label', '.ix-status', '.ix-open'):
                    self.assertEqual(figure.locator(f'{selector}:visible').count(), 0, selector)
                page.emulate_media(media='screen')
                self.assertFalse(poster.is_visible())
                self.assertTrue(figure.locator('.ix-canvas').is_visible())
                self.assert_preset(page, FRAMES)

    def test_without_javascript_the_page_has_a_poster_and_one_collapsed_table(self) -> None:
        """Check static content and the absence of the interactive hints and button."""
        page = self.open_robot_description(javascript=False).page
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-open'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-camera'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-view-hint'))
        self.assertEqual(page.locator(CUBE).count(), 0)
        table = page.locator(f'{FIGURE} .ix-link-table table')
        self.assertEqual(table.count(), 1)
        self.assertFalse(table.is_visible())
        page.click(f'{FIGURE} .ix-link-table summary')
        self.assertTrue(table.is_visible())
        self.assertEqual(table.locator('tbody tr').count(), LINK_COUNT)

    def assert_failed_start(self, page: Page) -> None:
        """Try to open the view and check the poster, recovery message and button focus."""
        page.click(f'{FIGURE} .ix-open')
        page.wait_for_function(
            f"!document.querySelector('{FIGURE} .ix-open').disabled", timeout=FAILURE_TIMEOUT_MS,
        )
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-camera'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-explorer'))
        self.assertEqual(page.locator(CUBE).count(), 0)
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-status'))
        self.assertEqual(
            page.inner_text(f'{FIGURE} .ix-status'),
            "The 3D view couldn't start. "
            'Try again or open "All DiffBot links" below.',
        )
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-open:focus'))

    def assert_static_fallback(self, page: Page) -> None:
        """Check that the link table opens after the 3D view fails to start."""
        self.assert_failed_start(page)
        page.click(f'{FIGURE} .ix-link-table summary')
        captions = page.locator(f'{FIGURE} table:visible caption').all_text_contents()
        self.assertEqual(captions, [f'DiffBot: {LINK_COUNT} links'])

    def test_the_poster_and_table_remain_when_a_required_file_fails(self) -> None:
        """Block a script, a GLB, the plate and the URDF separately and verify each request."""
        files = ('three.module.min.js', 'tt_motor_wheel_65mm.glb', 'robot05.json', 'diffbot.urdf')
        for missing in files:
            with self.subTest(missing=missing):
                opened = self.open_robot_description(blocked=(missing,))
                self.assert_static_fallback(opened.page)
                self.assertEqual([Path(path).name for path in opened.log.blocked], [missing])

    def test_the_poster_and_table_remain_when_webgl_is_unavailable(self) -> None:
        """Deny only WebGL contexts and verify that the renderer tried to create one."""
        opened = self.open_robot_description()
        page = opened.page
        page.evaluate("""() => {
            const original = HTMLCanvasElement.prototype.getContext;
            const root = document.querySelector('figure[data-ix="urdf-explorer"]');
            HTMLCanvasElement.prototype.getContext = function(kind, ...args) {
                if (kind.includes('webgl')) {
                    root.dataset.contextRequested = kind;
                    return null;
                }
                return original.call(this, kind, ...args);
            };
        }""")
        self.assert_static_fallback(page)
        self.assertEqual(page.get_attribute(FIGURE, 'data-context-requested'), 'webgl2')
        self.assertEqual(opened.log.blocked, [])

    def test_the_message_offers_a_reload_and_the_table_after_webgl_context_loss(self) -> None:
        """Send the context loss event to the live canvas and read the recovery message."""
        figure = self.open_view().page.locator(FIGURE)
        figure.locator('.ix-canvas').dispatch_event('webglcontextlost')
        message = figure.locator('.ix-status')
        self.assertTrue(message.is_visible())
        self.assertEqual(
            message.inner_text(),
            'The 3D view stopped. Reload the page to try again or open "All DiffBot links".',
        )


class TestExplorerSetup(unittest.TestCase):
    """Class cleanup when Playwright setup raises."""

    def test_failed_playwright_setup_exits_the_site_context_once(self) -> None:
        """Let unittest handle the setup error and count exits from the mocked site context."""
        class ExplorerCase(TestUrdfExplorerPage):
            """Keep the failed setup and its cleanup list separate from the page tests."""

        with (
            mock.patch(f'{__name__}.served_site') as site,
            mock.patch('local_site.sync_playwright', side_effect=RuntimeError('start failed')),
        ):
            result = unittest.TestResult()
            unittest.TestSuite([ExplorerCase()]).run(result)

        self.assertEqual(len(result.errors), 1)
        self.assertIn('RuntimeError: start failed', result.errors[0][1])
        site.return_value.__enter__.assert_called_once()
        site.return_value.__exit__.assert_called_once()


if __name__ == '__main__':
    unittest.main()

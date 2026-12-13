"""Browser tests of the URDF explorer on the Robot Description page, in the built site.

Build the site first, then run from the repository root:

    mkdocs build --strict
    python -m unittest discover -s tests/browser -v
"""

from collections import Counter
from collections.abc import Callable
import contextlib
import json
import math
from pathlib import Path
import sys
from typing import Any
from typing import NamedTuple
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
from playwright.sync_api import Page
from playwright.sync_api import Request
from playwright.sync_api import Route

# The explorer's build script has the list of the files that are the 3D view's code
SCRIPTS = Path(__file__).resolve().parent.parent.parent / 'scripts'
sys.path.insert(0, str(SCRIPTS / 'urdf-explorer'))

PAGE = '/robot-description/'
FIGURE = 'figure[data-ix="urdf-explorer"]'
LOAD_TIMEOUT_MS = 120000
FAILURE_TIMEOUT_MS = 60000
BEFORE_OPEN_MS = 500
WHEEL_DELTA = 120
PHONE_WIDTH = 390
DESKTOP_WIDTH = 1440
WHEEL_STATE = f"""() => {{
    const root = document.querySelector('{FIGURE}');
    return {{
        distance: root.ixView.debug().camera.position.length(),
        page: window.scrollY,
        dialog: root.querySelector('dialog').scrollTop,
    }};
}}"""
# What the 3D view needs. None of it may be requested before the reader opens the view
VIEW_FILES = ('three-0.170.0', 'urdf-loader-0.13.1', 'urdf-explorer-view.js', '.urdf', '.glb')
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
TOP_DIRECTIONS = f"""async () => {{
    await new Promise(requestAnimationFrame);
    const {{ camera, model }} = document.querySelector('{FIGURE}').ixView.debug();
    const base = model.links.base_link;
    const project = (x, y) =>
        base.localToWorld(base.position.clone().set(x, y, 0)).project(camera);
    const origin = project(0, 0);
    const distance = 0.05;  // 50 mm along each axis of base_link
    return {{
        forwardY: project(distance, 0).y - origin.y,
        leftX: project(0, distance).x - origin.x,
    }};
}}"""
# A robot's entry in the figure's data
ROBOT_DATA = f"""(robot) => {{
    const data = JSON.parse(document.querySelector('{FIGURE} .ix-data').textContent);
    return data.robots[robot];
}}"""
# The robot that the open explorer shows, and what its controls and texts say about it
SHOWN = f"""() => {{
    const root = document.querySelector('{FIGURE}');
    const {{ model, robotKey }} = root.ixView.debug();
    const status = root.querySelector('.ix-status');
    return {{
        selected: root.querySelector('.ix-robot-select').value,
        state: robotKey,
        source: root.querySelector('.ix-robot-select').title,
        model: model.robotName,
        links: Object.keys(model.links).length,
        listed: root.querySelectorAll('.ix-tree button').length,
        label: root.querySelector('.ix-canvas').getAttribute('aria-label'),
        derived: root.querySelector('.ix-derived').textContent,
        status: status.hidden ? '' : status.textContent,
    }};
}}"""
MODEL_SHOWN = f"key => document.querySelector('{FIGURE}').ixView.debug().model.robotName === key"
REMO_SHOWN = f"({MODEL_SHOWN})('remo')"
SWITCH_FAILED = f"document.querySelector('{FIGURE} .ix-status').textContent.includes('couldn’t')"
STATUS_HIDDEN = f"document.querySelector('{FIGURE} .ix-status').hidden"
# The slider, its output and accessible text, and the two wheel joint angles in degrees
WHEELS = f"""() => {{
    const root = document.querySelector('{FIGURE}');
    const {{ model, robotKey }} = root.ixView.debug();
    const data = JSON.parse(root.querySelector('.ix-data').textContent);
    const slider = root.querySelector('.ix-wheels');
    return {{
        slider: slider.value,
        shown: slider.closest('.ix-control').querySelector('output').textContent,
        aria: slider.getAttribute('aria-valuetext'),
        joints: data.robots[robotKey].wheelJoints.map(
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


def wait_until(page: Page, condition: Callable[[], bool], timeout: int = 60000) -> None:
    """Wait until a condition on the test's side holds, while the page keeps working."""
    waited = 0
    while not condition():
        if waited >= timeout:
            raise TimeoutError('the condition did not hold in time')
        page.wait_for_timeout(50)
        waited += 50


class Preset(NamedTuple):
    """The expected button, visible layers and selection of one lesson step."""

    key: str
    label: str
    layers: set[str]
    selection: str | None


LEFT_WHEEL = 'front_left_wheel'
PRESETS = [
    Preset('visual', '1. What you see', {'visual'}, None),
    Preset('collision', '2. What collides', {'visual', 'collision'}, LEFT_WHEEL),
    Preset('inertia', '3. Where the mass is', {'visual', 'inertia', 'com'}, LEFT_WHEEL),
    Preset('frames', '4. Frames', {'visual', 'frames'}, LEFT_WHEEL),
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

    def test_the_built_site_keeps_each_urdf_and_its_notices_together(self) -> None:
        """Check that the build preserves the URDFs and their full notice texts."""
        from build import DATA_DIR

        built = SITE_DIR / 'resources' / 'urdf-explorer'
        source = (DATA_DIR / 'manifest.json').read_bytes()
        self.assertEqual((built / 'manifest.json').read_bytes(), source)
        for robot in json.loads(source)['robots'].values():
            for name in [robot['urdf'], *robot['notices']]:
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

    def choose_robot(self, page: Page, key: str) -> None:
        """Select a robot without waiting for its files to load."""
        page.select_option(f'{FIGURE} .ix-robot-select', key)

    def show_remo(self, page: Page) -> None:
        """Choose Remo and wait for its model to appear."""
        self.choose_robot(page, 'remo')
        page.wait_for_function(REMO_SHOWN, timeout=LOAD_TIMEOUT_MS)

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
        self.assertTrue(opened.page.is_visible(f'{FIGURE} .ix-open'))
        self.assertEqual(opened.log.errors, [])

    def test_opening_each_robot_requests_each_counted_local_file_once(self) -> None:
        """Compare the local requests from the click onwards with the build script's list."""
        from build import VIEWER_FILES

        for robot in ('diffbot', 'remo'):
            with self.subTest(robot=robot):
                page = self.open_robot_description().page
                self.choose_robot(page, robot)
                self.assertRegex(page.inner_text(f'{FIGURE} .ix-download'), r'^About \d\.\d MB$')
                data = page.evaluate(ROBOT_DATA, robot)
                fetched = self.view_requests(page)
                page.click(f'{FIGURE} .ix-open')
                page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=LOAD_TIMEOUT_MS)
                # What the build script adds up: the view's code, the URDF and the parts' models
                counted = {f'/js/{file}' for file in VIEWER_FILES}
                counted.add(f'/resources/urdf-explorer/{data["urdf"]}')
                models = {file for file in data['visuals'].values() if file}
                counted.update(f'/resources/urdf-explorer/meshes/{file}' for file in models)
                self.assertEqual(fetched, Counter(counted))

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

    def test_diffbot_base_chassis_and_wheels_are_at_their_footprint_positions(self) -> None:
        """Check frame positions in mm, rounded to the nearest 0.1 mm."""
        link_count = 11
        base_height_mm = 50.3
        chassis_x_mm = -18.5
        half_track_mm = 69
        hub_height_mm = 33.3
        page = self.open_view().page
        positions = page.evaluate(POSITIONS)
        self.assertEqual(len(positions), link_count)
        self.assertEqual(positions['base_footprint'], [0, 0, 0])
        self.assertEqual(positions['base_link'], [0, 0, base_height_mm])
        self.assertEqual(positions['front_left_wheel'], [0, half_track_mm, hub_height_mm])
        self.assertEqual(positions['front_right_wheel'], [0, -half_track_mm, hub_height_mm])
        self.assertEqual(positions['chassis_link'], [chassis_x_mm, 0, base_height_mm])
        self.assertEqual(page.evaluate(SHOWN)['source'], 'diffbot at f5f282e')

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
            'Select the left drive wheel. Move Turn the drive wheels from 0° to +90°. '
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
        phone_height_px = 844
        page = self.open_view(
            width=PHONE_WIDTH, height=phone_height_px, is_mobile=True, has_touch=True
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

        page = self.open_view().page
        figure = page.locator(FIGURE)
        buttons = figure.locator('[data-view]')
        self.assertEqual(buttons.all_text_contents(), ['3D', 'Front', 'Side', 'Top'])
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

    def assert_top_directions(self, page: Page) -> None:
        """Click Top and check the projected directions of the robot's forward and left axes."""
        page.click(f'{FIGURE} [data-view="top"]')
        directions = page.evaluate(TOP_DIRECTIONS)
        self.assertGreater(directions['forwardY'], 0)
        self.assertLess(directions['leftX'], 0)

    def test_top_shows_forward_up_and_left_to_the_left_before_and_after_a_drag(self) -> None:
        """Check both axes, drag the camera away from Top and select Top again."""
        page = self.open_view().page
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

    def assert_preset(self, page: Page, preset: Preset, link_count: int) -> None:
        """Check the drawn layers, controls, explanation and selection labels."""
        figure = page.locator(FIGURE)
        button = figure.locator(f'[data-step="{preset.key}"]')
        button.click()
        page.evaluate('() => new Promise(requestAnimationFrame)')
        self.assertEqual(button.text_content(), preset.label)
        pressed = figure.locator('[data-step][aria-pressed="true"]')
        self.assertEqual(pressed.all_text_contents(), [preset.label])
        explanation = figure.locator('.ix-step-texts p:visible:not(.ix-derived)')
        self.assertEqual(explanation.get_attribute('data-step-text'), preset.key)
        self.assertEqual(figure.locator('.ix-derived').is_visible(), preset.key == 'frames')
        shown = figure.evaluate(LAYER_STATE)
        # Two links have only frames. Every other link has one object in each layer.
        counts = dict.fromkeys(LAYER_LABELS, 0)
        for layer in preset.layers:
            counts[layer] = link_count if layer == 'frames' else link_count - 2
        self.assertEqual(shown['counts'], counts)
        self.assertCountEqual(shown['checked'], preset.layers)
        self.assertEqual(shown['labels'], LAYER_LABELS)
        for field in ('selected', 'label', 'info'):
            self.assertEqual(shown[field], preset.selection, field)
        self.assertEqual(shown['tree'], [preset.selection] if preset.selection else [])
        if preset.selection:
            self.assertIn(f'link {preset.selection} selected', shown['canvas'])
        else:
            self.assertNotIn('selected', shown['canvas'])

    def test_each_preset_shows_its_layers_and_labels_on_both_robots(self) -> None:
        """Return to the first step from a selection so clearing it is observable too."""
        page = self.open_view().page
        for key, link_count in [('diffbot', 11), ('remo', 25)]:
            if key == 'remo':
                self.show_remo(page)
            for preset in [*PRESETS, PRESETS[0]]:
                with self.subTest(robot=key, preset=preset.key):
                    self.assert_preset(page, preset, link_count)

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

    def test_remos_chassis_box_and_dot_are_15_mm_below_its_link_origin(self) -> None:
        """Check the offset center in the footprint frame and the box sides in metres."""
        page = self.open_view().page
        self.show_remo(page)
        page.click(f'{FIGURE} [data-step="inertia"]')
        chassis = page.evaluate(INERTIA, 'chassis_link')
        center = [-0.036, 0, 0.0666 - 0.015]
        self.assertTrue(chassis['visible'])
        self.assert_vector(chassis['size'], [0.14, 0.08, 0.03])
        self.assert_vector(chassis['box'], center)
        self.assert_vector(chassis['dot'], center)

    def test_remos_chassis_dot_alone_selects_the_chassis_and_bounds_its_center(self) -> None:
        """Click the projected center, then click empty space to clear the selection."""
        page = self.open_view().page
        self.show_remo(page)
        figure = page.locator(FIGURE)
        figure.locator('.ix-settings summary').click()
        figure.locator('[data-layer="com"]').check()
        figure.locator('[data-layer="visual"]').uncheck()
        self.assertEqual(figure.evaluate(LAYER_STATE)['checked'], ['com'])
        canvas = figure.locator('.ix-canvas')
        canvas.scroll_into_view_if_needed()
        center = [-0.036, 0, 0.0516]  # Metres from base_footprint, 15 mm below chassis_link
        point = figure.evaluate("""async (root, center) => {
            await new Promise(requestAnimationFrame);
            const {camera} = root.ixView.debug();
            const point = camera.position.clone().fromArray(center).project(camera);
            const canvas = root.querySelector('.ix-canvas');
            return {x: (1 + point.x) * canvas.clientWidth / 2,
                    y: (1 - point.y) * canvas.clientHeight / 2};
        }""", center)
        canvas.click(position=point)
        self.assertEqual(figure.evaluate(LAYER_STATE)['selected'], 'chassis_link')
        bounds = figure.evaluate("""root => {
            const {selectionBox} = root.ixView.debug();
            const {box, visible} = selectionBox;
            return {visible, center: box.getCenter(box.min.clone()).toArray(),
                    size: box.getSize(box.min.clone()).toArray()};
        }""")
        self.assertTrue(bounds['visible'])
        self.assert_vector(bounds['center'], center)
        dot_diameter = 0.008
        self.assert_vector(bounds['size'], [dot_diameter] * 3)
        canvas.click(position={'x': 10, 'y': 10})
        self.assertIsNone(figure.evaluate(LAYER_STATE)['selected'])
        self.assertFalse(figure.evaluate('root => root.ixView.debug().selectionBox.visible'))

    def test_a_custom_layer_hides_the_frames_explanation_until_the_preset_returns(self) -> None:
        """Check both the instruction and the robot-specific text after a custom choice."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        frames = next(preset for preset in PRESETS if preset.key == 'frames')
        self.assert_preset(page, frames, 11)
        figure.locator('.ix-settings summary').click()
        figure.locator('[data-layer="frames"]').uncheck()
        self.assertEqual(figure.locator('[data-step][aria-pressed=true]').count(), 0)
        self.assertEqual(figure.locator('[data-step-text]:visible').count(), 0)
        self.assertEqual(figure.locator('.ix-axis-label:visible').count(), 0)
        self.assert_preset(page, frames, 11)

    def draw_all_layers(self, page: Page) -> int:
        """Wait for each preset to draw before reading the registered geometry count."""
        figure = page.locator(FIGURE)
        info = f"document.querySelector('{FIGURE}').ixView.debug().renderer.info"
        for preset in PRESETS:
            before = page.evaluate(f'{info}.render.frame')
            figure.locator(f'[data-step="{preset.key}"]').click()
            page.wait_for_function(f'frame => {info}.render.frame > frame', arg=before)
        return int(page.evaluate(f'{info}.memory.geometries'))

    def test_geometry_count_levels_off_after_both_robots_have_drawn_every_layer(self) -> None:
        """Warm up both models, then check every switch for additional geometries."""
        page = self.open_view().page
        first = self.draw_all_layers(page)
        self.show_remo(page)
        warm = self.draw_all_layers(page)
        self.assertGreater(first, 0)
        self.assertGreater(warm, first)
        for key in ('diffbot', 'remo', 'diffbot', 'remo'):
            self.choose_robot(page, key)
            page.wait_for_function(MODEL_SHOWN, arg=key, timeout=LOAD_TIMEOUT_MS)
            self.assertEqual(self.draw_all_layers(page), warm, key)

    def test_enter_on_the_chassis_button_shows_its_visual_and_mass(self) -> None:
        """Select DiffBot's chassis from the tree without a pointer."""
        page = self.open_view().page
        page.focus(f'{FIGURE} .ix-tree button[data-link="chassis_link"]')
        page.keyboard.press('Enter')
        info = page.inner_text(f'{FIGURE} .ix-info')
        self.assertIn('chassis_link', info)
        self.assertIn('simple shape (the collision shape)', info)
        self.assertIn('771 g', info)

    def test_remo_base_chassis_wheels_and_camera_are_at_their_footprint_positions(self) -> None:
        """Check the second model's positions in mm after switching robots."""
        link_count = 25
        base_height_mm = 66.6
        chassis_x_mm = -36
        half_track_mm = 72
        hub_height_mm = 33
        camera_position_mm = [55.7, -0.4, 87.9]
        opened = self.open_view()
        page = opened.page
        self.show_remo(page)
        positions = page.evaluate(POSITIONS)
        self.assertEqual(len(positions), link_count)
        self.assertEqual(positions['base_footprint'], [0, 0, 0])
        self.assertEqual(positions['base_link'], [0, 0, base_height_mm])
        self.assertEqual(positions['chassis_link'], [chassis_x_mm, 0, base_height_mm])
        self.assertEqual(positions['front_left_wheel'], [0, half_track_mm, hub_height_mm])
        self.assertEqual(positions['front_right_wheel'], [0, -half_track_mm, hub_height_mm])
        self.assertEqual(positions['camera_link'], camera_position_mm)
        self.assertEqual(page.evaluate(SHOWN)['source'], 'remo_description at ab75923')
        self.assertEqual(opened.log.errors, [])

    def test_robot_chosen_last_is_shown_when_an_earlier_choice_arrives_later(self) -> None:
        """Release the first choice late and wait for its entire graph to be ready."""
        opened = self.open_view()
        page = opened.page
        held: list[Route] = []
        page.route('**/remo.urdf', lambda route: held.append(route))
        self.choose_robot(page, 'remo')
        wait_until(page, lambda: bool(held))
        self.choose_robot(page, 'diffbot')
        page.wait_for_function(STATUS_HIDDEN, timeout=LOAD_TIMEOUT_MS)
        # Remo's URDF arrives only now, after the reader has gone back to DiffBot
        held[0].continue_()
        page.unroute('**/remo.urdf')
        loaded = page.eval_on_selector(FIGURE, """async root => {
            const prepared = await root.ixView.debug().robots.get('remo');
            return prepared.model.robotName;
        }""")
        self.assertEqual(loaded, 'remo')
        shown = page.evaluate(SHOWN)
        self.assertEqual(
            (shown['selected'], shown['state'], shown['model']), ('diffbot', 'diffbot', 'diffbot')
        )
        self.assertEqual((shown['links'], shown['listed']), (11, 11))
        self.assertIn("In DiffBot's model", shown['derived'])
        self.assertEqual(shown['status'], '')
        self.assertEqual(opened.log.errors, [])
        # The reader can still choose Remo afterwards
        self.show_remo(page)
        shown = page.evaluate(SHOWN)
        self.assertEqual((shown['selected'], shown['state'], shown['links']), ('remo', 'remo', 25))

    def test_a_failed_remo_request_keeps_diffbot_selected_and_displayed(self) -> None:
        """Abort Remo's URDF request and compare the selector, model and link text."""
        page = self.open_view().page
        page.route('**/remo.urdf', lambda route: route.abort())
        self.choose_robot(page, 'remo')
        page.wait_for_function(SWITCH_FAILED, timeout=FAILURE_TIMEOUT_MS)
        # A step writes the canvas's description again, with the robot's name
        page.click(f'{FIGURE} [data-step="collision"]')
        shown = page.evaluate(SHOWN)
        self.assertEqual(
            (shown['selected'], shown['state'], shown['model']), ('diffbot', 'diffbot', 'diffbot')
        )
        self.assertIn("DiffBot's robot model", shown['label'])
        self.assertIn("In DiffBot's model", shown['derived'])

    def test_the_robot_selector_is_disabled_until_the_initial_urdf_loads(self) -> None:
        """Hold the URDF request and check the selector before and after releasing it."""
        page = self.open_robot_description().page
        held: list[Route] = []
        page.route('**/diffbot.urdf', lambda route: held.append(route))
        page.click(f'{FIGURE} .ix-open')
        wait_until(page, lambda: bool(held))
        self.assertTrue(page.is_disabled(f'{FIGURE} .ix-robot-select'))
        held[0].continue_()
        page.unroute('**/diffbot.urdf')
        page.wait_for_selector(f'{FIGURE}.ix-is-live', timeout=LOAD_TIMEOUT_MS)
        self.assertTrue(page.is_enabled(f'{FIGURE} .ix-robot-select'))
        shown = page.evaluate(SHOWN)
        self.assertEqual(
            (shown['selected'], shown['state'], shown['links']), ('diffbot', 'diffbot', 11)
        )

    def test_remo_loads_on_retry_after_the_pi_mesh_request_fails(self) -> None:
        """Let the second request for the Raspberry Pi model succeed."""
        page = self.open_view().page
        page.route('**/raspberry_pi_4b.glb', lambda route: route.abort())
        self.choose_robot(page, 'remo')
        page.wait_for_function(SWITCH_FAILED, timeout=FAILURE_TIMEOUT_MS)
        self.assertEqual(page.evaluate(SHOWN)['model'], 'diffbot')
        # The file can be loaded again, and the reader chooses Remo once more
        page.unroute('**/raspberry_pi_4b.glb')
        self.choose_robot(page, 'remo')
        page.wait_for_function(f'{REMO_SHOWN} || {SWITCH_FAILED}', timeout=LOAD_TIMEOUT_MS)
        shown = page.evaluate(SHOWN)
        self.assertEqual(
            (shown['selected'], shown['state'], shown['model'], shown['links']),
            ('remo', 'remo', 'remo', 25),
        )
        self.assertEqual(shown['status'], '')

    def test_remos_link_buttons_and_names_fit_the_panel_at_both_widths(self) -> None:
        """Measure the tree buttons and their overflow at desktop and small phone widths."""
        phone = {'height': 700, 'is_mobile': True, 'has_touch': True}
        for width, options in ((1280, {}), (320, phone)):
            with self.subTest(width=width):
                page = self.open_view(width=width, **options).page
                self.show_remo(page)
                tree = f'{FIGURE} .ix-tree'
                # Remo has the longest name, six levels deep in the tree
                longest = f'{tree} [data-link="slamtec_usb_to_serial_link"]'
                self.assertTrue(page.is_visible(longest))
                self.assertEqual(page.eval_on_selector(tree, BUTTONS_OUTSIDE_PANEL), [])

    def test_the_slider_output_aria_value_and_joints_start_at_zero(self) -> None:
        """Read the output and aria-valuetext alongside both joint angles."""
        page = self.open_view().page
        self.assertEqual(
            page.evaluate(WHEELS),
            {'slider': '0', 'shown': '0°', 'aria': '0 degrees', 'joints': [0, 0]},
        )

    def test_the_selected_wheel_and_slider_share_a_phone_screen_inline_and_enlarged(
        self,
    ) -> None:
        """Check the projected hub and the full slider in the same 390 px viewport."""
        page = self.open_view(width=PHONE_WIDTH, height=844, is_mobile=True, has_touch=True).page
        figure = page.locator(FIGURE)
        figure.locator('[data-step="frames"]').click()
        for enlarged in (False, True):
            with self.subTest(enlarged=enlarged):
                if enlarged:
                    figure.locator('.ix-enlarge').click()
                    page.wait_for_selector(f'{FIGURE} dialog[open]')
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
                    const slider = root.querySelector('.ix-wheels');
                    const range = slider.getBoundingClientRect();
                    return {
                        wheel: state.selected,
                        drawn: content.visual.some(part => part.parent === link && part.visible),
                        hub: document.elementFromPoint(x, y) === canvas,
                        slider: range.top > box.bottom && range.bottom <= innerHeight &&
                            range.left >= 0 && range.right <= innerWidth &&
                            document.elementFromPoint(range.left + range.width / 2,
                                range.top + range.height / 2) === slider,
                    };
                }""")
                self.assertEqual(shown, {
                    'wheel': LEFT_WHEEL, 'drawn': True, 'hub': True, 'slider': True,
                })

    def test_both_tables_fit_their_cells_and_scroll_to_the_last_column_in_each_theme(
        self,
    ) -> None:
        """Open both tables in each theme and scroll each one to its right edge."""
        for width in (PHONE_WIDTH, DESKTOP_WIDTH):
            for theme, scheme in [('light', 'default'), ('dark', 'slate')]:
                with self.subTest(width=width, theme=theme):
                    page = self.open_robot_description(width=width, color_scheme=theme).page
                    page.wait_for_selector(f'body[data-md-color-scheme="{scheme}"]')
                    page.click(f'{FIGURE} .ix-link-tables summary')
                    tables = page.locator(f'{FIGURE} .ix-table-scroll')
                    self.assertEqual(tables.count(), 2)
                    for table in tables.all():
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
                            'Link', 'Parent link', 'Joint', 'Mass', 'Explorer visual',
                            'Collision shape',
                        ])

    def test_switching_back_resets_the_cached_wheel_pose_and_slider(self) -> None:
        """Turn DiffBot's wheels, visit Remo and return to the prepared DiffBot graph."""
        page = self.open_view().page
        page.fill(f'{FIGURE} .ix-wheels', '90')
        self.assertEqual(
            page.evaluate(WHEELS),
            {'slider': '90', 'shown': '90°', 'aria': '90 degrees', 'joints': [90, 90]},
        )
        self.show_remo(page)
        zero = {'slider': '0', 'shown': '0°', 'aria': '0 degrees', 'joints': [0, 0]}
        self.assertEqual(page.evaluate(WHEELS), zero)
        self.choose_robot(page, 'diffbot')
        page.wait_for_function(MODEL_SHOWN, arg='diffbot', timeout=LOAD_TIMEOUT_MS)
        self.assertEqual(page.evaluate(WHEELS), zero)
        self.assertEqual(page.evaluate(X_AXIS, LEFT_WHEEL), [1, 0, 0])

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

    def test_escape_returns_focus_to_the_same_control_on_the_page(self) -> None:
        """Move focus to the wheel slider in the dialog before pressing Escape."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        enlarge = figure.locator('.ix-enlarge')
        enlarge.click()
        self.assertTrue(enlarge.evaluate('button => document.activeElement === button'))
        slider = figure.locator('dialog[open] .ix-wheels')
        slider.focus()
        page.keyboard.press('Escape')
        page.wait_for_selector(f'{FIGURE} > .ix-stage .ix-wheels:focus')
        self.assertFalse(figure.locator('dialog').is_visible())

    def test_close_returns_focus_to_enlarge_on_the_page(self) -> None:
        """Close the dialog with its button and check the reparented control."""
        page = self.open_view().page
        figure = page.locator(FIGURE)
        figure.locator('.ix-enlarge').click()
        figure.get_by_role('button', name='Close', exact=True).click()
        self.assertEqual(figure.locator(':scope > .ix-stage .ix-enlarge:focus').count(), 1)
        self.assertEqual(figure.locator('.ix-enlarge').inner_text(), 'Enlarge')

    def test_print_shows_the_labelled_diffbot_poster_instead_of_either_live_layout(self) -> None:
        """Check synchronous return, print styles and recovery with Remo selected."""
        page = self.open_view().page
        self.show_remo(page)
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
                for selector in ('.ix-canvas', '.ix-explorer', '.ix-wheels', '.ix-view-hint',
                                 '.ix-frame-label', '.ix-axis-label', '.ix-status', '.ix-open'):
                    self.assertEqual(figure.locator(f'{selector}:visible').count(), 0, selector)
                page.emulate_media(media='screen')
                self.assertFalse(poster.is_visible())
                self.assertTrue(figure.locator('.ix-canvas').is_visible())
                self.assertEqual(page.evaluate(SHOWN)['model'], 'remo')

    def test_without_javascript_the_page_has_a_poster_and_two_collapsed_tables(self) -> None:
        """Check static content and the absence of the interactive hints and button."""
        page = self.open_robot_description(javascript=False).page
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-open'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-view-hint'))
        tables = page.locator(f'{FIGURE} .ix-link-tables table')
        self.assertEqual(tables.count(), 2)
        self.assertFalse(tables.first.is_visible())
        page.click(f'{FIGURE} .ix-link-tables summary')
        self.assertEqual(page.locator(f'{FIGURE} table:visible').count(), 2)

    def assert_static_fallback(self, page: Page) -> None:
        """Try to open the view and check the failure message, poster and both tables."""
        page.click(f'{FIGURE} .ix-open')
        page.wait_for_selector(f'{FIGURE} .ix-status:visible', timeout=FAILURE_TIMEOUT_MS)
        page.wait_for_function(
            f"!document.querySelector('{FIGURE} .ix-open').disabled", timeout=FAILURE_TIMEOUT_MS,
        )
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-explorer'))
        message = page.inner_text(f'{FIGURE} .ix-status')
        self.assertIn('couldn’t start', message)
        self.assertIn('The picture shows DiffBot', message)
        self.assertIn('All links as tables', message)
        page.click(f'{FIGURE} .ix-link-tables summary')
        captions = page.locator(f'{FIGURE} table:visible caption').all_text_contents()
        self.assertEqual(captions, ['DiffBot: 11 links', 'Remo: 25 links'])

    def test_the_poster_and_tables_remain_when_a_required_file_fails(self) -> None:
        """Block a script, a part and the URDF separately and verify each blocked request."""
        for missing in ('three.module.min.js', 'tt_motor_wheel_65mm.glb', 'diffbot.urdf'):
            with self.subTest(missing=missing):
                opened = self.open_robot_description(blocked=(missing,))
                self.assert_static_fallback(opened.page)
                self.assertEqual([Path(path).name for path in opened.log.blocked], [missing])

    def test_the_poster_and_tables_remain_when_webgl_is_unavailable(self) -> None:
        """Deny only WebGL contexts and verify that the renderer tried to create one."""
        opened = self.open_robot_description()
        page = opened.page
        self.choose_robot(page, 'remo')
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

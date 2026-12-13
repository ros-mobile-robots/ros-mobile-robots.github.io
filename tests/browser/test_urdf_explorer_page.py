"""Browser tests of the URDF explorer on the Robot Description page, in the built site.

Build the site first, then run from the repository root:

    mkdocs build --strict
    python -m unittest discover -s tests/browser -v
"""

from collections.abc import Callable
import contextlib
import json
from pathlib import Path
import sys
from typing import Any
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
# What the 3D view needs. None of it may be requested before the reader opens the view
VIEW_FILES = ('three-0.170.0', 'urdf-loader-0.13.1', 'urdf-explorer-view.js', '.urdf', '.glb')
# Where the site keeps its own scripts and the explorer's data
VIEW_FOLDERS = ('/js/', '/resources/urdf-explorer/')

# The positions of a robot's link frames in its root frame, in mm
POSITIONS = f"""() => {{
    const robot = document.querySelector('{FIGURE}').ixView.debug().robot;
    const result = {{}};
    for (const link of Object.values(robot.links)) {{
        link.updateWorldMatrix(true, false);
        const m = link.matrixWorld.elements;
        result[link.name] = [m[12], m[13], m[14]].map((value) => Math.round(value * 1e4) / 10);
    }}
    return result;
}}"""
# The direction of a link's x axis in the root frame
X_AXIS = f"""(name) => {{
    const link = document.querySelector('{FIGURE}').ixView.debug().robot.links[name];
    link.updateWorldMatrix(true, false);
    const axis = [...link.matrixWorld.elements].slice(0, 3);
    return axis.map((value) => Math.round(value * 1e3) / 1e3);
}}"""
# In normalized device coordinates, positive y points up and negative x points left.
TOP_DIRECTIONS = f"""async () => {{
    await new Promise(requestAnimationFrame);
    const {{ camera, robot }} = document.querySelector('{FIGURE}').ixView.debug();
    const base = robot.links.base_link;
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
    const {{ robot, state }} = root.ixView.debug();
    const status = root.querySelector('.ix-status');
    return {{
        selected: root.querySelector('.ix-robot-select').value,
        state: state.robot,
        model: robot.robotName,
        links: Object.keys(robot.links).length,
        listed: root.querySelectorAll('.ix-tree button').length,
        label: root.querySelector('.ix-canvas').getAttribute('aria-label'),
        derived: root.querySelector('.ix-derived').textContent,
        status: status.hidden ? '' : status.textContent,
    }};
}}"""
REMO_SHOWN = f"document.querySelector('{FIGURE}').ixView.debug().robot.robotName === 'remo'"
SWITCH_FAILED = f"document.querySelector('{FIGURE} .ix-status').textContent.includes('couldn’t')"
STATUS_HIDDEN = f"document.querySelector('{FIGURE} .ix-status').hidden"
# The slider of the drive wheels: its value, the angle shown next to it, the angle that a screen
# reader speaks, and the angles of the two wheel joints in degrees
WHEELS = f"""() => {{
    const root = document.querySelector('{FIGURE}');
    const {{ robot, state }} = root.ixView.debug();
    const data = JSON.parse(root.querySelector('.ix-data').textContent);
    const slider = root.querySelector('.ix-wheels');
    return {{
        slider: slider.value,
        shown: slider.closest('.ix-control').querySelector('output').textContent,
        spoken: slider.getAttribute('aria-valuetext'),
        joints: data.robots[state.robot].wheelJoints.map(
            (name) => Math.round(robot.joints[name].angle * 180 / Math.PI)),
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


def requests_under_way(page: Page) -> set[Request]:
    """Return the set of the page's requests that haven't ended yet, kept current from now on."""
    under_way: set[Request] = set()
    page.on('request', lambda request: under_way.add(request))
    page.on('requestfinished', lambda request: under_way.discard(request))
    page.on('requestfailed', lambda request: under_way.discard(request))
    return under_way


def wait_for_quiet(
    page: Page, under_way: set[Request], quiet: int = 1000, timeout: int = 120000
) -> None:
    """Wait until no request has been under way for a while, so a load has run to its end."""
    still = waited = 0
    while still < quiet:
        if waited >= timeout:
            raise TimeoutError('requests were still under way')
        page.wait_for_timeout(50)
        waited += 50
        still = 0 if under_way else still + 50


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

    def view_requests(self, page: Page) -> set[str]:
        """Record the local scripts and robot files the page requests from now on."""
        files: set[str] = set()

        def record_file(request: Request) -> None:
            """Keep the path of a local file, excluding the poster."""
            if request.url.startswith(f'{self.base}/'):
                path = urlparse(request.url).path
                if path.startswith(VIEW_FOLDERS) and not path.endswith('.webp'):
                    files.add(path)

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

    def test_view_fetches_the_files_that_the_size_next_to_the_button_counts(self) -> None:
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
                self.assertEqual(fetched, counted)

    def test_view_opens_without_errors_and_adds_no_host(self) -> None:
        opened = self.open_view()
        page = opened.page
        self.assertEqual(opened.log.errors, [])
        self.assertLessEqual(set(opened.log.other_hosts), SITE_HOSTS)
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-canvas'))
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-view-hint'))

    def test_diffbot_frames_are_the_urdfs(self) -> None:
        page = self.open_view().page
        positions = page.evaluate(POSITIONS)
        self.assertEqual(len(positions), 11)
        # base_link above base_footprint at the wheel radius plus the wheel's z offset, and the
        # drive wheels 69 mm left and right of it at the wheel radius above the ground
        self.assertEqual(positions['base_footprint'], [0, 0, 0])
        self.assertEqual(positions['base_link'], [0, 0, 50.3])
        self.assertEqual(positions['front_left_wheel'], [0, 69, 33.3])
        self.assertEqual(positions['front_right_wheel'], [0, -69, 33.3])
        self.assertEqual(positions['chassis_link'], [-18.5, 0, 50.3])

    def test_wheel_frame_turns_with_the_wheel(self) -> None:
        page = self.open_view().page
        self.assertEqual(page.evaluate(X_AXIS, 'front_left_wheel'), [1, 0, 0])
        page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => { details.open = true; }')
        page.fill(f'{FIGURE} .ix-wheels', '90')
        page.dispatch_event(f'{FIGURE} .ix-wheels', 'input')
        # A quarter turn about the wheel's y axis points its x axis down
        self.assertEqual(page.evaluate(X_AXIS, 'front_left_wheel'), [0, 0, -1])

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

    def test_steps_show_their_layers_and_the_selected_link(self) -> None:
        page = self.open_view().page
        page.click(f'{FIGURE} [data-step="collision"]')
        info = page.inner_text(f'{FIGURE} .ix-info')
        self.assertIn('front_left_wheel', info)
        self.assertIn('sphere, radius 33.3 mm', info)
        self.assertIn('32 g', info)
        self.assertIn('model: 65 mm wheel', info)
        self.assertTrue(page.is_checked(f'{FIGURE} [data-layer="collision"]'))
        self.assertFalse(page.is_checked(f'{FIGURE} [data-layer="frames"]'))

    def test_link_list_selects_by_keyboard(self) -> None:
        page = self.open_view().page
        page.focus(f'{FIGURE} .ix-tree button[data-link="chassis_link"]')
        page.keyboard.press('Enter')
        info = page.inner_text(f'{FIGURE} .ix-info')
        self.assertIn('chassis_link', info)
        self.assertIn('simple shape (the collision shape)', info)
        self.assertIn('771 g', info)

    def test_remo_loads(self) -> None:
        opened = self.open_view()
        page = opened.page
        self.show_remo(page)
        positions = page.evaluate(POSITIONS)
        self.assertEqual(len(positions), 25)
        self.assertEqual(positions['front_left_wheel'], [0, 72, 33])
        self.assertEqual(opened.log.errors, [])

    def test_robot_chosen_last_is_shown_when_an_earlier_choice_arrives_later(self) -> None:
        opened = self.open_view()
        page = opened.page
        under_way = requests_under_way(page)
        held: list[Route] = []
        page.route('**/remo.urdf', lambda route: held.append(route))
        self.choose_robot(page, 'remo')
        wait_until(page, lambda: bool(held))
        self.choose_robot(page, 'diffbot')
        page.wait_for_function(STATUS_HIDDEN, timeout=LOAD_TIMEOUT_MS)
        # Remo's URDF arrives only now, after the reader has gone back to DiffBot
        held[0].continue_()
        page.unroute('**/remo.urdf')
        wait_for_quiet(page, under_way)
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

    def test_failed_robot_choice_keeps_the_shown_robot(self) -> None:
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

    def test_robot_choice_waits_while_the_view_opens(self) -> None:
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

    def test_robot_loads_when_chosen_again_after_a_file_failed(self) -> None:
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

    def test_link_names_stay_inside_the_links_panel(self) -> None:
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

    def test_wheel_angle_is_shown_and_spoken_when_the_view_opens(self) -> None:
        page = self.open_view().page
        self.assertEqual(
            page.evaluate(WHEELS),
            {'slider': '0', 'shown': '0°', 'spoken': '0 degrees', 'joints': [0, 0]},
        )

    def test_wheel_angle_starts_at_zero_again_for_another_robot(self) -> None:
        page = self.open_view().page
        page.eval_on_selector(f'{FIGURE} .ix-settings', 'details => { details.open = true; }')
        page.fill(f'{FIGURE} .ix-wheels', '90')
        page.dispatch_event(f'{FIGURE} .ix-wheels', 'input')
        self.assertEqual(
            page.evaluate(WHEELS),
            {'slider': '90', 'shown': '90°', 'spoken': '90 degrees', 'joints': [90, 90]},
        )
        self.show_remo(page)
        self.assertEqual(
            page.evaluate(WHEELS),
            {'slider': '0', 'shown': '0°', 'spoken': '0 degrees', 'joints': [0, 0]},
        )

    def test_mouse_wheel_scrolls_the_page_unless_ctrl_is_held(self) -> None:
        page = self.open_view().page
        distance = f"document.querySelector('{FIGURE}').ixView.debug().camera.position.length()"
        box = page.locator(f'{FIGURE} .ix-canvas').bounding_box()
        if box is None:
            self.fail('The 3D canvas is hidden')
        page.mouse.move(box['x'] + box['width'] / 2, box['y'] + box['height'] / 2)
        before, scrolled = page.evaluate(distance), page.evaluate('window.scrollY')
        page.mouse.wheel(0, 200)
        page.wait_for_timeout(300)
        self.assertGreater(page.evaluate('window.scrollY'), scrolled)
        self.assertAlmostEqual(page.evaluate(distance), before, places=6)

    def test_picture_and_tables_stay_without_javascript(self) -> None:
        page = self.open_robot_description(javascript=False).page
        self.assertTrue(page.is_visible(f'{FIGURE} .ix-poster'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-open'))
        self.assertFalse(page.is_visible(f'{FIGURE} .ix-view-hint'))
        tables = page.eval_on_selector_all(f'{FIGURE} .ix-link-tables table', 'all => all.length')
        self.assertEqual(tables, 2)

    def test_picture_stays_when_the_3d_files_fail_to_load(self) -> None:
        for missing in ('three.module.min.js', 'tt_motor_wheel_65mm.glb', 'diffbot.urdf'):
            page = self.open_robot_description(blocked=(missing,)).page
            enabled = f"!document.querySelector('{FIGURE} .ix-open').disabled"
            page.wait_for_selector(f'{FIGURE} .ix-open', state='visible')
            page.click(f'{FIGURE} .ix-open')
            page.wait_for_function(enabled, timeout=FAILURE_TIMEOUT_MS)
            self.assertTrue(page.is_visible(f'{FIGURE} .ix-poster'), missing)
            self.assertFalse(page.is_visible(f'{FIGURE} .ix-explorer'), missing)
            status = page.inner_text(f'{FIGURE} .ix-status')
            self.assertIn('couldn’t start', status, missing)


class TestExplorerSetup(unittest.TestCase):
    """Class cleanup when the explorer's browser cannot start."""

    def test_the_site_closes_when_chromium_fails_to_start(self) -> None:
        """Let unittest handle a failed setup and check that it exits the site context."""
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

"""Tests of the caster side view on the Component Models page."""

from pathlib import Path
import sys
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from board_drawings import Box  # noqa: E402
import component_models_figures as figures  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
import figure_styles  # noqa: E402

INCLUDE = Path('includes/component-models-caster.html')
# The assembled positions in provenance/swivel_caster_25mm.md, in the base frame.
FORK_X_MM = -1
WHEEL_X_MM = -15.3
WHEEL_Z_MM = -17.25
TREAD_DIAMETER_MM = 25.5
OVERALL_HEIGHT_MM = 45
POST_CENTRES_MM = [-12.75, 10.75]
STANDOFF_TOP_MM = 15
PLATE_TOP_MM = 5
WIDEST_PX = 480
THEME_SVG = '<style>.md-typeset svg{max-width:100%;height:auto}</style>'


def parsed_caster_figure() -> ElementTree.Element:
    """Parse the figure containing the caster side view."""
    return ElementTree.fromstring(figures.caster_figure())


def rectangle(element: ElementTree.Element) -> Box:
    """Read the bounds of an SVG rectangle."""
    return Box(float(element.attrib['x']), float(element.attrib['y']),
               float(element.attrib['width']), float(element.attrib['height']))


def base_marker(view: ElementTree.Element) -> Box:
    """Locate the square marking the base origin."""
    return rectangle(view.findall(".//g[@class='caster-base']/rect[@class='origin']")[0])


class CasterFigureTest(unittest.TestCase):
    """The projected origins and tread agree with the assembled caster."""

    def test_fork_origin_sits_behind_the_base_at_the_same_height(self) -> None:
        """Check the swivel axis against the base marker."""
        view = parsed_caster_figure()
        base = base_marker(view)
        fork = view.findall(".//g[@class='caster-fork']/circle[@class='origin']")[0]
        self.assertEqual((float(fork.attrib['cx']) - base.middle_x) / figures.PIXELS_PER_MM,
                         FORK_X_MM)
        self.assertEqual(float(fork.attrib['cy']), base.middle_y)

    def test_wheel_origin_matches_the_base_frame_position_with_the_fork_straight(self) -> None:
        """Measure the axle offsets from the base marker."""
        view = parsed_caster_figure()
        base = base_marker(view)
        wheel = view.findall(".//g[@class='caster-wheel']/circle[@class='origin']")[0]
        scale = figures.PIXELS_PER_MM
        self.assertEqual((float(wheel.attrib['cx']) - base.middle_x) / scale, WHEEL_X_MM)
        self.assertEqual((base.middle_y - float(wheel.attrib['cy'])) / scale, WHEEL_Z_MM)

    def test_both_posts_span_the_mount_and_plate_planes_at_the_screw_centres(self) -> None:
        """Check the two projected screw positions and both ends of each post."""
        view = parsed_caster_figure()
        base = base_marker(view)
        posts = [rectangle(post) for post in view.findall(".//g[@class='caster-posts']/rect")]
        scale = figures.PIXELS_PER_MM
        centres = sorted((post.middle_x - base.middle_x) / scale for post in posts)
        self.assertEqual(centres, POST_CENTRES_MM)
        for post in posts:
            self.assertEqual((base.middle_y - post.y) / scale, STANDOFF_TOP_MM)
            self.assertEqual((base.middle_y - post.bottom) / scale, PLATE_TOP_MM)

    def test_tread_reaches_the_measured_height_below_the_standoff_ends(self) -> None:
        """Measure from the mounting plane to the bottom of the tread."""
        view = parsed_caster_figure()
        top = rectangle(view.findall(".//g[@class='caster-posts']/rect")[0]).y
        rim = view.findall(".//circle[@class='rim']")[0]
        bottom = float(rim.attrib['cy']) + float(rim.attrib['r'])
        self.assertEqual((bottom - top) / figures.PIXELS_PER_MM, OVERALL_HEIGHT_MM)

    def test_tread_circle_has_the_measured_diameter(self) -> None:
        """Recover the wheel diameter from the drawn radius."""
        rim = parsed_caster_figure().findall(".//circle[@class='rim']")[0]
        self.assertEqual(2 * float(rim.attrib['r']) / figures.PIXELS_PER_MM, TREAD_DIAMETER_MM)

    def test_rim_and_wheel_marker_share_a_centre(self) -> None:
        """Compare both coordinates of the rim centre with the wheel marker."""
        view = parsed_caster_figure()
        rim = view.findall(".//circle[@class='rim']")[0]
        wheel = view.findall(".//g[@class='caster-wheel']/circle[@class='origin']")[0]
        self.assertEqual(float(rim.attrib['cx']), float(wheel.attrib['cx']))
        self.assertEqual(float(rim.attrib['cy']), float(wheel.attrib['cy']))

    def test_coordinate_labels_give_the_wheel_position_in_the_base_frame(self) -> None:
        """Read both signed coordinates beside the wheel marker."""
        view = parsed_caster_figure()
        labels = [label.text for label in view.findall(".//g[@class='caster-wheel']/text")]
        self.assertIn(f'x = {WHEEL_X_MM:g} mm'.replace('-', '−'), labels)
        self.assertIn(f'z = {WHEEL_Z_MM:g} mm'.replace('-', '−'), labels)

    def test_caster_width_limit_wins_over_the_theme_in_both_schemes(self) -> None:
        """Check the SVG width cap against the theme's typeset rule."""
        html = (ROOT / INCLUDE).read_text(encoding='utf-8')
        svg = figure_styles.elements_with_class(html, 'svg', 'caster-view')[0]
        rules = figure_styles.css_rules_in(THEME_SVG) + figure_styles.css_rules_in(html)
        for dark in (False, True):
            style = figure_styles.winning_declarations(rules, figure_styles.key_of(svg), dark)
            self.assertEqual(style['max-width'].value, 'var(--caster-max)')
        self.assertIn(f'--caster-max:{WIDEST_PX}px', parsed_caster_figure().attrib['style'])

    def test_script_writes_the_repository_include_with_an_ascii_locale(self) -> None:
        """Compare the complete output with the repository include."""
        written = run_with_an_ascii_locale('component_models_figures.py')
        self.assertEqual(written, {INCLUDE.name: (ROOT / INCLUDE).read_bytes()})

"""Tests of the caster figures on the Component Models pages."""

import math
from pathlib import Path
import re
import sys
from typing import Dict
from typing import List
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from board_drawings import Box  # noqa: E402
import component_models_figures as figures  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
import figure_styles  # noqa: E402

PAGE = ROOT / 'docs' / 'development' / 'component-models' / 'index.md'
INCLUDES = [f'component-models-{name}.html'
            for name in ('diffbot', 'gaps', 'joints', 'readings', 'wheel')]
# The assembled positions in provenance/swivel_caster_25mm.md, in the base frame.
WHEEL_X_MM = -15.3
AXLE_Z_MM = -17.25
TREAD_DIAMETER_MM = 25.5
OVERALL_HEIGHT_MM = 45
POST_CENTRES_MM = [-12.75, 10.75]
STANDOFF_TOP_MM = 15
PLATE_TOP_MM = 5
WIDEST_PX = 480
THEME_SVG = '<style>.md-typeset svg{max-width:100%;height:auto}</style>'


def rectangle(element: ElementTree.Element) -> Box:
    """Read the bounds of an SVG rectangle."""
    return Box(float(element.attrib['x']), float(element.attrib['y']),
               float(element.attrib['width']), float(element.attrib['height']))


def base_marker(view: ElementTree.Element) -> Box:
    """Locate the square marking the base origin."""
    return rectangle(view.findall(".//g[@class='caster-base']/rect[@class='origin']")[0])


def vertical_lengths(view: ElementTree.Element) -> List[float]:
    """Return the drawn lengths of the caliper readings, in millimetres."""
    paths = [path.attrib['d'] for path in view.findall(".//path[@class='reading']")]
    ends = [re.match(r'M[\d.]+ ([\d.]+) V([\d.]+)', path) for path in paths]
    return [(float(end[2]) - float(end[1])) / figures.PIXELS_PER_MM for end in ends if end]


def texts(figure: str) -> List[str]:
    """Return the texts of a figure's drawings."""
    return [''.join(text.itertext()) for text in ElementTree.fromstring(figure).iter('text')]


def joint_offsets_on_the_page() -> Dict[str, List[float]]:
    """Read each caster joint's offset in millimetres from the URDF example on the page."""
    example = re.search(r'```xml\n(<link name="caster_base_link">.*?)```',
                        PAGE.read_text(encoding='utf-8'), re.S)
    assert example is not None
    robot = ElementTree.fromstring(f'<robot>{example[1]}</robot>')
    return {joint.attrib['name']: [round(1000 * float(value), 6)
                                   for value in joint.findall('origin')[0].attrib['xyz'].split()]
            for joint in robot.iter('joint')}


class ReadingsFigureTest(unittest.TestCase):
    """The side view agrees with the caliper readings and the generator's frame."""

    def setUp(self) -> None:
        """Parse the figure."""
        self.view = ElementTree.fromstring(figures.readings_figure())

    def test_axle_lies_at_the_provenance_pages_position_in_the_base_frame(self) -> None:
        """Measure the axle's offsets from the base marker."""
        base = base_marker(self.view)
        axle = self.view.findall(".//g[@class='caster-wheel']/circle[@class='origin']")[0]
        scale = figures.PIXELS_PER_MM
        self.assertEqual((float(axle.attrib['cx']) - base.middle_x) / scale, WHEEL_X_MM)
        self.assertEqual((base.middle_y - float(axle.attrib['cy'])) / scale, AXLE_Z_MM)

    def test_both_posts_span_the_mount_and_plate_planes_at_the_screw_centres(self) -> None:
        """Check the two projected screw positions and both ends of each post."""
        base = base_marker(self.view)
        posts = [rectangle(post) for post in self.view.findall(".//g[@class='caster-posts']/rect")]
        scale = figures.PIXELS_PER_MM
        centres = sorted((post.middle_x - base.middle_x) / scale for post in posts)
        self.assertEqual(centres, POST_CENTRES_MM)
        for post in posts:
            self.assertEqual((base.middle_y - post.y) / scale, STANDOFF_TOP_MM)
            self.assertEqual((base.middle_y - post.bottom) / scale, PLATE_TOP_MM)

    def test_bold_lines_have_the_lengths_of_the_two_readings(self) -> None:
        """Recover the overall height and the wheel's diameter from the drawing."""
        self.assertEqual(vertical_lengths(self.view), [OVERALL_HEIGHT_MM, TREAD_DIAMETER_MM])

    def test_labels_give_the_readings_and_the_height_of_the_axle(self) -> None:
        """Look for the three numbers of the calculation on the page."""
        labels = texts(figures.readings_figure())
        for label in ('45 mm', '25.5 mm', 'z = −17.25 mm'):
            self.assertIn(label, labels)

    def test_width_limit_wins_over_the_theme_in_both_schemes(self) -> None:
        """Check the SVG width cap against the theme's typeset rule."""
        html = (ROOT / 'includes' / 'component-models-readings.html').read_text(encoding='utf-8')
        svg = figure_styles.elements_with_class(html, 'svg', 'caster-view')[0]
        rules = figure_styles.css_rules_in(THEME_SVG) + figure_styles.css_rules_in(html)
        for dark in (False, True):
            style = figure_styles.winning_declarations(rules, figure_styles.key_of(svg), dark)
            self.assertEqual(style['max-width'].value, 'var(--caster-max)')
        self.assertIn(f'--caster-max:{WIDEST_PX}px', self.view.attrib['style'])


class JointsFigureTest(unittest.TestCase):
    """The exploded view and the URDF example on the page give the same joints."""

    def test_joints_have_the_names_order_and_offsets_of_the_urdf_example(self) -> None:
        """Compare the figure's three offsets with the example's origins."""
        drawn = {joint.name: list(joint.offset) for joint in figures.JOINTS}
        self.assertEqual(drawn, joint_offsets_on_the_page())
        self.assertEqual(list(drawn), list(joint_offsets_on_the_page()))

    def test_each_joints_offset_is_written_beside_its_name(self) -> None:
        """Look for the wheel joint's offset in the order x, y, z."""
        self.assertIn('−14.3, 0, −17.25 mm', texts(figures.joints_figure()))


class DiffbotFigureTest(unittest.TestCase):
    """The close-up shows where DiffBot's wheel joint puts the package's wheel."""

    def test_axle_and_hole_dont_touch(self) -> None:
        """Compare the distance of the drawn circles with their radii."""
        circles = ElementTree.fromstring(figures.diffbot_figure()).findall('.//circle')
        hole, axle = (next(circle for circle in circles if circle.attrib['class'] == name)
                      for name in ('rim', 'moving solid'))
        distance = math.dist(*((float(circle.attrib['cx']), float(circle.attrib['cy']))
                               for circle in (hole, axle)))
        self.assertGreater(distance, float(hole.attrib['r']) + float(axle.attrib['r']))

    def test_labels_give_both_distances(self) -> None:
        """Look for the distances that the provenance page states."""
        labels = texts(figures.diffbot_figure())
        self.assertIn('1.7 mm', labels)
        self.assertIn('2.75 mm', labels)


class WheelAndGapsFiguresTest(unittest.TestCase):
    """The wheel's outline and the gaps follow the generator's parameters."""

    def test_outline_reaches_the_measured_radius_in_the_middle_of_the_tread(self) -> None:
        """Find the outline's highest point."""
        highest = max(figures.OUTLINE, key=lambda ring: ring.radius)
        self.assertEqual(highest, figures.Ring(0.0, TREAD_DIAMETER_MM / 2))

    def test_labels_give_the_three_gaps_that_the_package_tests(self) -> None:
        """Look for the clearances of tests/test_swivel_caster_25mm.py."""
        labels = texts(figures.gaps_figure())
        for gap in ('0.4 mm', '0.1 mm', '0.75 mm'):
            self.assertIn(gap, labels)


class CasterIncludesTest(unittest.TestCase):
    """The repository holds the script's present output."""

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        """Compare the complete output with the repository's includes."""
        written = run_with_an_ascii_locale('component_models_figures.py')
        self.assertEqual(written, {name: (ROOT / 'includes' / name).read_bytes()
                                   for name in INCLUDES})


if __name__ == '__main__':
    unittest.main()

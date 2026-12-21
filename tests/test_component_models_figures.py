"""Tests of the caster figures on the Component Models pages."""

import math
from pathlib import Path
import re
import sys
from typing import List
from typing import NamedTuple
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from board_drawings import Box  # noqa: E402
from board_drawings import Drawing  # noqa: E402
from board_drawings import Point  # noqa: E402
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
    lengths = []
    for path in view.findall(".//path[@class='reading']"):
        ends = re.match(r'M[\d.]+ ([\d.]+) V([\d.]+) ', path.attrib['d'])
        assert ends is not None, path.attrib['d']
        lengths.append((float(ends[2]) - float(ends[1])) / figures.PIXELS_PER_MM)
    return lengths


def texts(figure: str) -> List[str]:
    """Return the texts of a figure's drawings."""
    return [''.join(text.itertext()) for text in ElementTree.fromstring(figure).iter('text')]


class Joint(NamedTuple):
    """A joint of the caster: its name, its offset in millimetres and its kind of motion."""

    name: str
    offset: List[float]
    axis: str  # the letter of the axis it turns about, or nothing for a fixed joint


def joints_on_the_page() -> List[Joint]:
    """Read the caster's joints from the URDF example on the page, in order."""
    example = re.search(r'```xml\n(<link name="caster_base_link">.*?)```',
                        PAGE.read_text(encoding='utf-8'), re.S)
    assert example is not None
    robot = ElementTree.fromstring(f'<robot>{example[1]}</robot>')
    letters = {'0 0 1': 'z', '0 1 0': 'y'}
    return [Joint(joint.attrib['name'],
                  [round(1000 * float(value), 6)
                   for value in joint.findall('origin')[0].attrib['xyz'].split()],
                  ''.join(letters[axis.attrib['xyz']] for axis in joint.findall('axis')))
            for joint in robot.iter('joint')]


def joints_on_the_figure() -> List[Joint]:
    """Read the numbered joints from the exploded view, in the order of their numbers."""
    joints = {}
    view = ElementTree.fromstring(figures.joints_figure())
    for group in view.findall(".//g[@class='caster-joint']"):
        number, name, offset, motion = (text.text or '' for text in group.findall('text'))
        values = [float(value) for value in
                  offset.replace('−', '-').removesuffix(' mm').split(', ')]
        turns_about = re.search(r'about (\w)$', motion)
        joints[int(number)] = Joint(name, values, turns_about[1] if turns_about else '')
    return [joints[number] for number in sorted(joints)]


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

    def test_wheel_is_drawn_around_the_axle_with_the_measured_diameter(self) -> None:
        """Compare the drawn wheel's middle and size with the axle's dot and the reading."""
        rim = self.view.findall(".//circle[@class='rim']")[0]
        axle = self.view.findall(".//g[@class='caster-wheel']/circle[@class='origin']")[0]
        self.assertEqual((rim.attrib['cx'], rim.attrib['cy']),
                         (axle.attrib['cx'], axle.attrib['cy']))
        self.assertEqual(2 * float(rim.attrib['r']) / figures.PIXELS_PER_MM, TREAD_DIAMETER_MM)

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

    def test_drawing_names_the_joints_of_the_urdf_example_with_their_offsets_and_axes(
            self) -> None:
        """Compare what the drawing says about the three joints with the example."""
        self.assertEqual(joints_on_the_figure(), joints_on_the_page())
        self.assertEqual(len(joints_on_the_page()), 3)

    def test_arrows_are_numbered_from_top_to_bottom(self) -> None:
        """Read the number that follows each arrow, and compare the arrows' heights."""
        view = ElementTree.fromstring(figures.joints_figure()).findall('.//svg')[0]
        heights, numbers = [], []
        for arrow, _, number in zip(view, view[1:], view[2:]):
            if arrow.attrib.get('class') == 'arrow':
                heights.append(float(arrow.attrib['d'].split()[1]))
                numbers.append(number.text)
        self.assertEqual(numbers, ['1', '2', '3'])
        self.assertEqual(heights, sorted(heights))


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

    def test_hole_lies_behind_and_below_the_axle(self) -> None:
        """Compare the drawn middles. The front is on the right, and SVG counts downwards."""
        circles = ElementTree.fromstring(figures.diffbot_figure()).findall('.//circle')
        hole, axle = (next(circle for circle in circles if circle.attrib['class'] == name)
                      for name in ('rim', 'moving solid'))
        behind = float(axle.attrib['cx']) - float(hole.attrib['cx'])
        below = float(hole.attrib['cy']) - float(axle.attrib['cy'])
        self.assertAlmostEqual(below / behind, 2.75 / 1.7, places=3)
        self.assertGreater(behind, 0)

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

    def test_visible_triangles_show_the_side_that_faces_the_viewer(self) -> None:
        """Compare both corner orders of a triangle, and a triangle too small to see."""
        shown = [Point(0, 0), Point(9, 0), Point(9, 9)]
        self.assertTrue(figures.faces_viewer(shown))
        self.assertFalse(figures.faces_viewer(shown[::-1]))
        self.assertFalse(figures.faces_viewer([Point(0, 0), Point(0.1, 0), Point(0.1, 0.1)]))

    def test_nearer_triangles_are_drawn_later(self) -> None:
        """Check the order of the wheel's triangles by their depth."""
        depths = [triangle.depth for triangle in figures.surface_triangles(figures.WHEEL_VIEW, 24)]
        self.assertGreater(len(depths), 100)
        self.assertEqual(depths, sorted(depths))

    def test_arms_leave_a_hole_for_the_axle(self) -> None:
        """Look for a gap in both arms as wide as the wheel's hole."""
        drawing = Drawing()
        figures.draw_cut_fork(drawing, Point(0, 0), 1)
        upper, *lower = (ElementTree.fromstring(element) for element in drawing.elements)
        heights = [float(corner.split()[1]) for corner in upper.attrib['d'][1:-2].split(' L')]
        self.assertAlmostEqual(max(heights), -figures.BORE_RADIUS, places=1)
        self.assertEqual([float(arm.attrib['y']) for arm in lower], [figures.BORE_RADIUS] * 2)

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

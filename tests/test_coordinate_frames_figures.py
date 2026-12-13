"""Tests for the figure script of the page "Coordinate Frames and Rotation Matrices".

scripts/figures/coordinate_frames_figures.py writes the page's three includes.

Run from the repository root: python -m unittest discover -s tests
"""

import math
from pathlib import Path
import re
import sys
from typing import Callable
from typing import Dict
from typing import List
from typing import NamedTuple
import unittest
from unittest import mock
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from board_drawings import Point  # noqa: E402
from board_drawings import Vector3  # noqa: E402
import coordinate_frames_figures as figures  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
from figure_styles import dash_pattern  # noqa: E402
from figure_styles import drawn_styles  # noqa: E402
from figure_styles import elements_with_class  # noqa: E402
from figure_styles import Look  # noqa: E402
from figure_styles import LOOKS  # noqa: E402
from figure_styles import stroke_shows  # noqa: E402
import imu_sim_robot_figures  # noqa: E402

SCRIPT_NAME = 'coordinate_frames_figures.py'
# The includes that the script has to write. The list stands here on its own, so that a script
# that drops or renames an include fails a test
INCLUDE_NAMES = ['frames-one-arrow.html', 'frames-point.html', 'frames-yaw.html']
PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'coordinate-frames-and-rotation-matrices.md'
# The page's include lines, in the order of its sections
PAGE_INCLUDES = ['frames-one-arrow.html', 'frames-yaw.html', 'frames-point.html']
# The drawings write a line's points with two decimals and a circle's middle with one, in SVG
# units. Two places on a drawing that differ by less are the same place
SAME_PLACE = 0.1
# Two directions on a drawing that differ by less are the same direction, in degrees
SAME_DIRECTION = 0.1
# Two parallel axes at least this far apart show as two lines: twice a shaft's width, in SVG
# units
VISIBLE_GAP = 5.0
# The page's values, typed here a second time: the example yaw and the yaw of Remo's imu_joint
# in degrees, the arrow of the first figure and the point P in imu_link's components, and P
# and the offset t in chassis_link's components, in cm
EXAMPLE_YAW_DEGREES = 30.0
REMO_YAW_DEGREES = -90.0
EXPECTED_ARROW_IN_IMU = '(0, 1, 0)'
EXPECTED_ARROW_IN_CHASSIS = '(1, 0, 0)'
EXPECTED_POINT_IN_IMU = '(5, 2, 0)'
EXPECTED_POINT_TURNED = '(2, −5, 0)'
EXPECTED_POINT_IN_CHASSIS = '(−2.01, −2.66, 1.3)'
EXPECTED_OFFSET = '(−4.01, 2.34, 1.3)'
# Another point P for the third figure, in imu_link's components, and where the page's R and t
# put it in chassis_link's components: (4, −1, 0) cm plus the offset. Both in m
ANOTHER_POINT_IN_IMU = Vector3(0.01, 0.04, 0.0)
ANOTHER_POINT_IN_CHASSIS = Vector3(-0.0001, 0.0134, 0.013)
# The directions on a drawing from above, in degrees counterclockwise from the robot's front
FORWARD, LEFT, RIGHT = 0.0, 90.0, -90.0
# The words of the first figure's description and caption for where its arrow points, by the
# arrow's direction on the drawing
EXPECTED_ARROW_WORDS = {FORWARD: 'straight ahead', LEFT: 'to the left'}


class Arrow(NamedTuple):
    """A straight arrow of a drawing: where its shaft starts and where its head's tip lies."""

    start: Point
    tip: Point


def svg_root(figure: imu_sim_robot_figures.Figure) -> ElementTree.Element:
    """Return the SVG element that a figure writes, parsed as XML."""
    return ElementTree.fromstring(figure.svg())


def drawn_points(element: ElementTree.Element) -> List[Point]:
    """Return the points of a polyline or a polygon element, in their order."""
    return [Point(*(float(number) for number in pair.split(',')))
            for pair in element.attrib['points'].split()]


def with_classes(root: ElementTree.Element, tag: str, *classes: str) -> List[ElementTree.Element]:
    """Return the elements with a tag whose class tokens include every one of classes."""
    return [element for element in root.iter(tag)
            if set(classes) <= set(element.get('class', '').split())]


def arrows(root: ElementTree.Element, *classes: str) -> List[Arrow]:
    """Return the straight arrows whose shaft and head have the classes, in drawing order.

    A drawing adds an arrow's shaft and then its head, so the shafts and the heads pair up in
    their order. A ValueError says that they differ in number.
    """
    shafts = with_classes(root, 'polyline', 'shaft', *classes)
    heads = with_classes(root, 'polygon', 'head', *classes)
    return [Arrow(drawn_points(shaft)[0], drawn_points(head)[0])
            for shaft, head in zip(shafts, heads, strict=True)]


def one_arrow(root: ElementTree.Element, *classes: str) -> Arrow:
    """Return the straight arrow whose shaft and head have the classes.

    A ValueError says that the drawing has no such arrow, or several.
    """
    arrow, = arrows(root, *classes)
    return arrow


def heading(arrow: Arrow) -> float:
    """Return an arrow's direction from above, in degrees counterclockwise from the front.

    The drawings show the robot's front at the top, so forward is up the page and the robot's
    left is the page's left.
    """
    return math.degrees(math.atan2(arrow.start.x - arrow.tip.x, arrow.start.y - arrow.tip.y))


def drawn_length(arrow: Arrow) -> float:
    """Return an arrow's length on the drawing, in SVG units."""
    return math.dist(arrow.start, arrow.tip)


def circle_middles(root: ElementTree.Element, *classes: str) -> List[Point]:
    """Return the middles of the circles with the classes, in drawing order."""
    return [Point(float(circle.attrib['cx']), float(circle.attrib['cy']))
            for circle in with_classes(root, 'circle', *classes)]


def description_of(root: ElementTree.Element) -> str:
    """Return a drawing's accessible description, the text of its desc element."""
    return root.findtext('desc', default='')


def texts_of(root: ElementTree.Element) -> List[str]:
    """Return the text of each line on a drawing, without the width-less baseline character."""
    return [''.join(element.itertext()).replace('​', '') for element in root.iter('text')]


def include_text(include_name: str) -> str:
    """Return the text of one of the repository's includes."""
    return (ROOT / 'includes' / include_name).read_text(encoding='utf-8')


def written_caption(write: Callable[[], None]) -> str:
    """Return the caption that an include writer writes, without writing a file."""
    opener = mock.mock_open()
    with mock.patch.object(figures, 'open', opener, create=True):
        write()
    written = ''.join(call.args[0] for call in opener().write.call_args_list)
    caption = re.search(r'<figcaption[^>]*>(.*?)</figcaption>', written, re.DOTALL)
    if caption is None:
        raise ValueError('the writer wrote no figcaption')
    return caption.group(1)


def styles_by_look(include_name: str, tag: str,
                   css_class: str) -> List[Dict[Look, Dict[str, str]]]:
    """Return the styles of each element of an include with a tag and a class, by the look.

    The list has one entry per element, in the include's order, and none when the include has
    no such element. An entry lacks the looks that hide its element.
    """
    html = include_text(include_name)
    return [drawn_styles(html, element)
            for element in elements_with_class(html, tag, css_class)]


def in_a_formula(text: str) -> str:
    """Return a drawing's text as the page writes it inside a formula: with ASCII minus signs."""
    return text.replace(figures.MINUS, '-')


class TestIncludes(unittest.TestCase):
    """The script writes the repository's three includes, whatever the locale's encoding is."""

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        """Run the script in a new folder and compare its includes with the committed bytes."""
        written = run_with_an_ascii_locale(SCRIPT_NAME)
        self.assertEqual(sorted(written), INCLUDE_NAMES)
        for include_name in INCLUDE_NAMES:
            self.assertEqual(written[include_name],
                             (ROOT / 'includes' / include_name).read_bytes(), include_name)

    def test_each_include_starts_with_the_comment_that_names_the_script(self) -> None:
        """Read the first line of each include."""
        for include_name in INCLUDE_NAMES:
            self.assertTrue(include_text(include_name).startswith(
                f'<!-- Written by scripts/figures/{SCRIPT_NAME} -->\n'), include_name)

    def test_includes_have_no_id_in_common(self) -> None:
        """Compare the number of ids in the three includes with the number of different ones."""
        ids: List[str] = []
        for include_name in INCLUDE_NAMES:
            ids += re.findall(r' id="([^"]+)"', include_text(include_name))
        self.assertGreater(len(ids), 0)
        self.assertEqual(len(ids), len(set(ids)))

    def test_yaw_include_has_the_example_panel_before_remos(self) -> None:
        """Read the drawings of the include's panels in their order."""
        include = include_text('frames-yaw.html')
        self.assertEqual(include.count('<div class="imu-panel">'), 2)
        self.assertEqual(re.findall(r'<title id="([^"]+)-title">', include),
                         ['frames-yaw-example', 'frames-yaw-remo'])

    def test_each_caption_is_the_last_part_of_its_figure(self) -> None:
        """Count the caption of each include and check where it stands."""
        for include_name in INCLUDE_NAMES:
            include = include_text(include_name)
            self.assertEqual(include.count('<figcaption markdown="span">'), 1, include_name)
            self.assertTrue(include.endswith('</figcaption>\n</figure>\n'), include_name)


class TestTextsFromValues(unittest.TestCase):
    """The numbers on the drawings are written as the page writes them."""

    def test_format_component_drops_trailing_zeros_after_two_decimals(self) -> None:
        """Read the texts of a whole number, of one decimal and of a rounded number."""
        self.assertEqual([figures.format_component(value) for value in (2.0, 0.5, 0.8660254)],
                         ['2', '0.5', '0.87'])

    def test_format_component_writes_a_minus_sign_and_no_sign_at_zero(self) -> None:
        """Read the texts of a negative number and of numbers that round to zero."""
        self.assertEqual([figures.format_component(value) for value in (-2.66, -0.0, -1e-17)],
                         ['−2.66', '0', '0'])

    def test_components_text_writes_three_components_in_a_row(self) -> None:
        """Read a vector's text, as it is and with each component in cm."""
        vector = Vector3(-0.0401, 0.0234, 0.013)
        self.assertEqual(figures.components_text(vector), '(−0.04, 0.02, 0.01)')
        self.assertEqual(figures.components_text(vector, figures.CENTIMETERS_PER_METER),
                         EXPECTED_OFFSET)

    def test_relation_sign_is_approximate_only_for_a_rounded_value(self) -> None:
        """Read the sign for exact values and for values with more than two decimals."""
        self.assertEqual(figures.relation_sign([0.5, 1.0, -2.25]), '=')
        self.assertEqual(figures.relation_sign([0.5, math.cos(math.radians(30))]), '≈')
        self.assertEqual(figures.relation_sign([6e-17, -1.0, 0.0]), '=')

    def test_format_signed_degrees_writes_a_sign_except_for_zero(self) -> None:
        """Read the texts of a positive, a negative and a zero angle, given in rad."""
        angles = (math.radians(30), math.radians(-90), 0.0, math.radians(-0.2))
        self.assertEqual([figures.format_signed_degrees(angle) for angle in angles],
                         ['+30°', '−90°', '0°', '0°'])

    def test_trigonometric_text_writes_a_positive_angle_after_a_space(self) -> None:
        """Read the cosine and the sine of 30 degrees with their values."""
        angle = math.radians(30.0)
        self.assertEqual(figures.trigonometric_text('cos', angle, math.cos(angle)),
                         'cos 30° ≈ 0.87')
        self.assertEqual(figures.trigonometric_text('sin', angle, math.sin(angle)),
                         'sin 30° = 0.5')

    def test_trigonometric_text_keeps_a_negative_angles_sign_in_parentheses(self) -> None:
        """Read the cosine and the sine of −45 degrees with their values."""
        angle = math.radians(-45.0)
        self.assertEqual(figures.trigonometric_text('cos', angle, math.cos(angle)),
                         'cos(−45°) ≈ 0.71')
        self.assertEqual(figures.trigonometric_text('sin', angle, math.sin(angle)),
                         'sin(−45°) ≈ −0.71')

    def test_turn_note_names_the_direction_and_the_sign_of_a_yaw(self) -> None:
        """Read the note of a positive and of a negative yaw."""
        self.assertEqual(figures.turn_note(0.3), 'counterclockwise from above: a positive yaw')
        self.assertEqual(figures.turn_note(-0.3), 'clockwise from above: a negative yaw')


class TestFloorDirections(unittest.TestCase):
    """floor_direction() has the words for where a vector along the floor points."""

    # Forward, to the left, backward and to the right in chassis_link's components. The second
    # one is a little off, as a rounded quarter turn leaves it
    DIRECTIONS = (Vector3(1.0, 0.0, 0.0), Vector3(6e-17, 1.0, 0.0), Vector3(-1.0, 0.0, 0.0),
                  Vector3(0.0, -1.0, 0.0))

    def test_floor_direction_names_each_of_the_four_directions_for_an_axis(self) -> None:
        """Read the words for an axis that points forward, left, backward and right."""
        self.assertEqual([figures.floor_direction(direction).of_an_axis
                          for direction in self.DIRECTIONS],
                         ['forward', 'to the left', 'backward', 'to the right'])

    def test_floor_direction_names_each_of_the_four_directions_for_an_arrow(self) -> None:
        """Read the words for an arrow that points forward, left, backward and right."""
        self.assertEqual([figures.floor_direction(direction).of_an_arrow
                          for direction in self.DIRECTIONS],
                         ['straight ahead', 'to the left', 'straight back', 'to the right'])

    def test_floor_direction_rejects_a_vector_in_none_of_the_four_directions(self) -> None:
        """Expect a ValueError for an upward vector, a slanted one and a longer one."""
        for vector in (Vector3(0.0, 0.0, 1.0), Vector3(1.0, 1.0, 0.0), Vector3(2.0, 0.0, 0.0)):
            with self.assertRaises(ValueError, msg=str(vector)):
                figures.floor_direction(vector)

    def test_axes_in_words_names_where_a_frames_x_and_y_axes_point(self) -> None:
        """Read the words for the axes of Remo's imu_link and of chassis_link."""
        self.assertEqual(figures.axes_in_words(imu_sim_robot_figures.IMU_AXES),
                         'with its x axis to the right and its y axis forward')
        self.assertEqual(figures.axes_in_words(imu_sim_robot_figures.CHASSIS_AXES),
                         'with its x axis forward and its y axis to the left')


class TestConversion(unittest.TestCase):
    """in_parent() converts components as the page's rotation matrix does, column by column."""

    def assert_same_vector(self, found: Vector3, expected: Vector3) -> None:
        """Assert that two vectors agree in every component."""
        for found_component, expected_component in zip(found, expected):
            self.assertAlmostEqual(found_component, expected_component)

    def test_in_parent_weights_each_child_axis_with_its_component(self) -> None:
        """Convert the page's example arrow (2, 1, 0) with the axes of Remo's imu_link."""
        converted = figures.in_parent(imu_sim_robot_figures.IMU_AXES, Vector3(2.0, 1.0, 0.0))
        self.assert_same_vector(converted, Vector3(1.0, -2.0, 0.0))

    def test_in_parent_keeps_the_components_for_a_child_without_a_turn(self) -> None:
        """Convert a vector with the parent's own axes."""
        vector = Vector3(0.3, -1.5, 2.0)
        self.assert_same_vector(
            figures.in_parent(imu_sim_robot_figures.CHASSIS_AXES, vector), vector)

    def test_remos_yaw_turns_a_vector_by_a_quarter_turn_clockwise(self) -> None:
        """Convert a vector (a, b, c) of imu_link: chassis_link has (b, −a, c)."""
        a, b, c = 0.7, -0.2, 1.1
        self.assert_same_vector(
            figures.in_parent(imu_sim_robot_figures.IMU_AXES, Vector3(a, b, c)),
            Vector3(b, -a, c))

    def test_point_in_chassis_is_the_turned_arrow_plus_the_offset(self) -> None:
        """Compare P in chassis_link with the page's two steps, in m."""
        turned = Vector3(0.02, -0.05, 0.0)
        offset = imu_sim_robot_figures.IMU_POSITION
        self.assert_same_vector(figures.in_parent(imu_sim_robot_figures.IMU_AXES,
                                                  figures.POINT_IN_IMU), turned)
        self.assert_same_vector(figures.point_in_chassis(),
                                Vector3(turned.x + offset.x, turned.y + offset.y,
                                        turned.z + offset.z))

    def test_axis_along_names_each_positive_unit_axis(self) -> None:
        """Read the letters for the three axes, one of them a little off through rounding."""
        self.assertEqual([figures.axis_along(vector) for vector in (
            Vector3(1.0, 0.0, 0.0), Vector3(6e-17, 1.0, 0.0), Vector3(0.0, 0.0, 1.0))],
            ['x', 'y', 'z'])

    def test_axis_along_rejects_a_vector_that_is_no_positive_unit_axis(self) -> None:
        """Expect a ValueError for a vector against the x axis, a slanted one and a longer one."""
        for vector in (Vector3(-1.0, 0.0, 0.0), Vector3(1.0, 1.0, 0.0), Vector3(0.0, 2.0, 0.0)):
            with self.assertRaises(ValueError, msg=str(vector)):
                figures.axis_along(vector)


class TestOneArrowFigure(unittest.TestCase):
    """The first figure: one arrow in front of Remo, and its numbers in both frames."""

    def test_arrow_points_forward_from_its_tail_in_front_of_the_robot(self) -> None:
        """Compare the drawn arrow's start and direction, and its tail with the robot's deck."""
        root = svg_root(figures.one_arrow_figure())
        arrow = one_arrow(root, 'vector')
        self.assertEqual(arrow.start, figures.ARROW_TAIL)
        self.assertAlmostEqual(heading(arrow), FORWARD, delta=SAME_DIRECTION)
        deck_top = min(float(rectangle.attrib['y'])
                       for rectangle in with_classes(root, 'rect', 'body'))
        self.assertLess(arrow.start.y, deck_top)

    def test_arrow_is_as_long_as_the_drawn_axes_of_both_frames(self) -> None:
        """Compare the drawn lengths of the arrow and of the four axes along the drawing."""
        root = svg_root(figures.one_arrow_figure())
        self.assertAlmostEqual(drawn_length(one_arrow(root, 'vector')), figures.UNIT_LENGTH,
                               delta=SAME_PLACE)
        axes = arrows(root, 'x') + arrows(root, 'y')
        self.assertEqual(len(axes), 4)
        for axis in axes:
            self.assertAlmostEqual(drawn_length(axis), figures.UNIT_LENGTH, delta=SAME_PLACE)

    def test_arrow_runs_along_imu_links_y_axis_and_chassis_links_x_axis(self) -> None:
        """Compare the arrow's direction with the drawn axes: chassis_link's, then imu_link's."""
        root = svg_root(figures.one_arrow_figure())
        chassis_x, imu_x = arrows(root, 'x')
        chassis_y, imu_y = arrows(root, 'y')
        arrow = one_arrow(root, 'vector')
        self.assertAlmostEqual(heading(chassis_x), heading(arrow), delta=SAME_DIRECTION)
        self.assertAlmostEqual(heading(imu_y), heading(arrow), delta=SAME_DIRECTION)
        self.assertAlmostEqual(heading(chassis_y), LEFT, delta=SAME_DIRECTION)
        self.assertAlmostEqual(heading(imu_x), RIGHT, delta=SAME_DIRECTION)

    def test_drawing_writes_the_arrows_numbers_in_each_frame(self) -> None:
        """Look for the two lines beside the arrow and for the arrow's name."""
        texts = texts_of(svg_root(figures.one_arrow_figure()))
        self.assertIn(f'{EXPECTED_ARROW_IN_IMU} in imu_link', texts)
        self.assertIn(f'{EXPECTED_ARROW_IN_CHASSIS} in chassis_link', texts)
        self.assertEqual(texts.count('v'), 1)

    def test_drawing_names_the_axis_of_each_frame_along_which_the_arrow_runs(self) -> None:
        """Look for the two lines under the robot."""
        texts = texts_of(svg_root(figures.one_arrow_figure()))
        self.assertIn('v runs along the y axis of imu_link', texts)
        self.assertIn('and along the x axis of chassis_link', texts)

    def test_arrow_and_its_numbers_follow_another_mounting_yaw(self) -> None:
        """Draw the figure with imu_link's axes along chassis_link's: the arrow points left."""
        with mock.patch.object(figures, 'IMU_AXES', imu_sim_robot_figures.CHASSIS_AXES):
            root = svg_root(figures.one_arrow_figure())
        self.assertAlmostEqual(heading(one_arrow(root, 'vector')), LEFT, delta=SAME_DIRECTION)
        texts = texts_of(root)
        self.assertIn('(0, 1, 0) in chassis_link', texts)
        self.assertIn('and along the y axis of chassis_link', texts)

    def test_description_and_caption_say_where_the_drawn_arrow_points(self) -> None:
        """Compare the description's and the written caption's words with the drawn arrow."""
        mountings = {FORWARD: imu_sim_robot_figures.IMU_AXES,
                     LEFT: imu_sim_robot_figures.CHASSIS_AXES}
        for expected_heading, imu_axes in mountings.items():
            with mock.patch.object(figures, 'IMU_AXES', imu_axes):
                root = svg_root(figures.one_arrow_figure())
                caption = written_caption(figures.write_one_arrow)
            words = EXPECTED_ARROW_WORDS[expected_heading]
            with self.subTest(words=words):
                self.assertAlmostEqual(heading(one_arrow(root, 'vector')), expected_heading,
                                       delta=SAME_DIRECTION)
                self.assertIn(f'one arrow of length 1 points {words}. Its numbers are',
                              description_of(root))
                self.assertIn(f'has the length 1 and points {words}. The drawn axes', caption)

    def test_description_gives_the_axes_and_the_numbers_of_another_mounting_yaw(self) -> None:
        """Read the description of the drawing with imu_link's axes along chassis_link's."""
        with mock.patch.object(figures, 'IMU_AXES', imu_sim_robot_figures.CHASSIS_AXES):
            description = description_of(svg_root(figures.one_arrow_figure()))
        self.assertIn('imu_link is at the IMU board on the breadboard, with its x axis forward '
                      'and its y axis to the left.', description)
        self.assertIn('Its numbers are (0, 1, 0) in imu_link and (0, 1, 0) in chassis_link.',
                      description)
        self.assertNotIn(EXPECTED_ARROW_WORDS[FORWARD], description)

    def test_caption_of_another_mounting_yaw_no_longer_says_straight_ahead(self) -> None:
        """Read the caption for imu_link's axes along chassis_link's."""
        with mock.patch.object(figures, 'IMU_AXES', imu_sim_robot_figures.CHASSIS_AXES):
            caption = figures.one_arrow_caption()
        self.assertNotIn(EXPECTED_ARROW_WORDS[FORWARD], caption)
        self.assertIn(EXPECTED_ARROW_WORDS[LEFT], caption)

    def test_include_shows_the_caption_that_the_script_builds(self) -> None:
        """Look for the built caption between the tags of the committed include's caption."""
        self.assertIn(f'<figcaption markdown="span">{figures.one_arrow_caption()}</figcaption>',
                      include_text('frames-one-arrow.html'))

    def test_arrow_has_the_same_color_in_its_shaft_its_head_and_its_name(self) -> None:
        """Read the three styles in every look: one paint, apart from the page's background."""
        shaft, = styles_by_look('frames-one-arrow.html', 'polyline', 'vector')
        head, = styles_by_look('frames-one-arrow.html', 'polygon', 'vector')
        name, = styles_by_look('frames-one-arrow.html', 'text', 'vector')
        for look in LOOKS:
            self.assertTrue(stroke_shows(shaft[look]), look)
            self.assertEqual(shaft[look]['stroke'], head[look]['fill'], look)
            self.assertEqual(shaft[look]['stroke'], name[look]['fill'], look)


class TestTurns(unittest.TestCase):
    """The curved arrows of the figure of the yaw, for a positive and a negative yaw."""

    ORIGIN = Point(100.0, 100.0)
    YAWS = (math.radians(EXAMPLE_YAW_DEGREES), math.radians(REMO_YAW_DEGREES))
    SIZES = (figures.X_TURN_SIZE, figures.Y_TURN_SIZE)

    def assert_same_point(self, found: Point, expected: Point) -> None:
        """Assert that two points of a drawing agree."""
        self.assertAlmostEqual(found.x, expected.x)
        self.assertAlmostEqual(found.y, expected.y)

    def on_the_circle(self, axis: Vector3, size: figures.TurnSize) -> Point:
        """Return where an axis from the origin crosses the circle of a turn."""
        view = imu_sim_robot_figures.view_from_above(1.0, self.ORIGIN)
        return figures.tip_of(view, self.ORIGIN, axis, size.radius)

    def test_turn_of_the_x_axes_starts_on_the_parents_x_axis_and_ends_on_the_childs(self) -> None:
        """Compare the first point and the head's tip with the two x axes, for both signs."""
        view = imu_sim_robot_figures.view_from_above(1.0, self.ORIGIN)
        for yaw in self.YAWS:
            for size in self.SIZES:
                with self.subTest(yaw=yaw, size=size):
                    points = figures.turn_points(view, self.ORIGIN, figures.Turn(0.0, yaw, size))
                    child_x, _, _ = imu_sim_robot_figures.yawed_axes(yaw)
                    self.assert_same_point(
                        points[0], self.on_the_circle(imu_sim_robot_figures.FORWARD, size))
                    self.assert_same_point(points[-1], self.on_the_circle(child_x, size))

    def test_turn_of_the_y_axes_starts_on_the_parents_y_axis_and_ends_on_the_childs(self) -> None:
        """Compare the first point and the head's tip with the two y axes, for both signs."""
        view = imu_sim_robot_figures.view_from_above(1.0, self.ORIGIN)
        for yaw in self.YAWS:
            for size in self.SIZES:
                with self.subTest(yaw=yaw, size=size):
                    turn = figures.Turn(figures.QUARTER_TURN, yaw, size)
                    points = figures.turn_points(view, self.ORIGIN, turn)
                    _, child_y, _ = imu_sim_robot_figures.yawed_axes(yaw)
                    self.assert_same_point(
                        points[0], self.on_the_circle(imu_sim_robot_figures.LEFT, size))
                    self.assert_same_point(points[-1], self.on_the_circle(child_y, size))

    def test_turns_shaft_keeps_its_radius_and_stops_before_the_heads_tip(self) -> None:
        """Measure each shaft point's distance from the origin and the shaft's last angle."""
        view = imu_sim_robot_figures.view_from_above(1.0, self.ORIGIN)
        for yaw in self.YAWS:
            with self.subTest(yaw=yaw):
                turn = figures.Turn(0.0, yaw, figures.X_TURN_SIZE)
                *shaft, tip = figures.turn_points(view, self.ORIGIN, turn)
                for point in shaft:
                    self.assertAlmostEqual(math.dist(point, self.ORIGIN), turn.size.radius)
                turned = abs(heading(Arrow(self.ORIGIN, shaft[-1])))
                self.assertLess(turned, abs(math.degrees(yaw)))
                self.assertGreater(turned, abs(math.degrees(yaw)) / 2)
                self.assertAlmostEqual(math.dist(tip, self.ORIGIN), turn.size.radius)

    def test_turn_direction_has_the_length_1(self) -> None:
        """Measure the direction at five angles, some of them beyond a half turn."""
        for degrees in (-200.0, -90.0, 0.0, 30.0, 135.0):
            with self.subTest(degrees=degrees):
                direction = figures.turn_direction(math.radians(degrees))
                self.assertAlmostEqual(math.hypot(*direction), 1.0)

    def test_outer_turn_lies_clear_of_the_inner_turns_head(self) -> None:
        """Compare the two radii and the inner head's length."""
        self.assertGreater(figures.Y_TURN_SIZE.radius,
                           figures.X_TURN_SIZE.radius + figures.X_TURN_SIZE.head)
        self.assertLess(figures.Y_TURN_SIZE.radius, figures.YAW_AXIS_LENGTH)


class TestYawFigure(unittest.TestCase):
    """The figure of the yaw: the example panel and the panel of Remo's imu_joint."""

    def panels(self) -> Dict[float, ElementTree.Element]:
        """Return the two panels' drawings by their yaw in degrees."""
        return {EXAMPLE_YAW_DEGREES: svg_root(figures.example_yaw_figure()),
                REMO_YAW_DEGREES: svg_root(figures.remo_yaw_figure())}

    def test_scripts_yaws_are_the_pages_example_and_remos_mounting(self) -> None:
        """Compare the script's two yaws, in degrees, with the values typed in this module."""
        self.assertAlmostEqual(math.degrees(figures.EXAMPLE_YAW), EXAMPLE_YAW_DEGREES)
        self.assertAlmostEqual(math.degrees(figures.IMU_YAW), REMO_YAW_DEGREES)

    def test_each_panel_draws_the_parents_x_axis_forward_and_its_y_axis_to_the_left(self) -> None:
        """Measure the directions of the two solid arrows from the panel's origin."""
        for yaw, root in self.panels().items():
            with self.subTest(yaw=yaw):
                origin, = circle_middles(root, 'ring')
                parent_x, parent_y = one_arrow(root, 'x', 'parent'), one_arrow(root, 'y', 'parent')
                self.assertEqual((parent_x.start, parent_y.start), (origin, origin))
                self.assertAlmostEqual(heading(parent_x), FORWARD, delta=SAME_DIRECTION)
                self.assertAlmostEqual(heading(parent_y), LEFT, delta=SAME_DIRECTION)

    def test_each_panel_turns_both_child_axes_by_its_yaw_from_the_parents(self) -> None:
        """Measure the directions of the two dashed arrows against the parent's two axes."""
        for yaw, root in self.panels().items():
            with self.subTest(yaw=yaw):
                child_x, child_y = one_arrow(root, 'x', 'child'), one_arrow(root, 'y', 'child')
                self.assertAlmostEqual(heading(child_x), FORWARD + yaw, delta=SAME_DIRECTION)
                self.assertAlmostEqual(heading(child_y), LEFT + yaw, delta=SAME_DIRECTION)

    def test_example_panel_turns_counterclockwise_and_remos_clockwise(self) -> None:
        """Compare on which side of the parent's x axis each panel's child x axis ends."""
        panels = self.panels()
        example_x = one_arrow(panels[EXAMPLE_YAW_DEGREES], 'x', 'child')
        remo_x = one_arrow(panels[REMO_YAW_DEGREES], 'x', 'child')
        # From above, counterclockwise from forward leads to the left of the page
        self.assertLess(example_x.tip.x, example_x.start.x)
        self.assertGreater(remo_x.tip.x, remo_x.start.x)
        self.assertAlmostEqual(heading(remo_x), RIGHT, delta=SAME_DIRECTION)

    def test_all_axes_of_a_panel_have_one_drawn_length(self) -> None:
        """Measure the four arrows of each panel."""
        for yaw, root in self.panels().items():
            for axis in arrows(root, 'parent') + arrows(root, 'child'):
                self.assertAlmostEqual(drawn_length(axis), figures.YAW_AXIS_LENGTH,
                                       delta=SAME_PLACE, msg=str(yaw))

    def test_remos_panel_draws_the_imus_y_axis_beside_the_chassiss_x_axis(self) -> None:
        """Compare the two arrows: parallel, at one height and far enough apart to see both."""
        root = self.panels()[REMO_YAW_DEGREES]
        chassis_x, imu_y = one_arrow(root, 'x', 'parent'), one_arrow(root, 'y', 'child')
        self.assertAlmostEqual(heading(imu_y), heading(chassis_x), delta=SAME_DIRECTION)
        self.assertGreater(imu_y.start.x - chassis_x.start.x, VISIBLE_GAP)
        self.assertAlmostEqual(imu_y.start.y, chassis_x.start.y, delta=SAME_PLACE)

    def test_child_axes_are_dashed_and_parent_axes_solid_in_every_look(self) -> None:
        """Read the dash pattern with which the include draws the shafts of both kinds."""
        child_shafts = styles_by_look('frames-yaw.html', 'polyline', 'child')
        parent_shafts = styles_by_look('frames-yaw.html', 'polyline', 'parent')
        # Two axes along the drawing in each of the two panels
        self.assertEqual((len(child_shafts), len(parent_shafts)), (4, 4))
        for style in child_shafts:
            for look in LOOKS:
                self.assertNotEqual(dash_pattern(style[look]), (), look)
                self.assertTrue(stroke_shows(style[look]), look)
        for style in parent_shafts:
            for look in LOOKS:
                self.assertEqual(dash_pattern(style[look]), (), look)
                self.assertTrue(stroke_shows(style[look]), look)

    def test_each_panels_inner_turn_leads_from_the_parents_x_axis_to_the_childs(self) -> None:
        """Measure the inner curved arrow's start, its head's tip and its radius."""
        for yaw, root in self.panels().items():
            with self.subTest(yaw=yaw):
                origin, = circle_middles(root, 'ring')
                shaft, = with_classes(root, 'polyline', 'x-turn')
                head, = with_classes(root, 'polygon', 'x-turn')
                start, tip = drawn_points(shaft)[0], drawn_points(head)[0]
                self.assertAlmostEqual(heading(Arrow(origin, start)), FORWARD,
                                       delta=SAME_DIRECTION)
                self.assertAlmostEqual(heading(Arrow(origin, tip)), FORWARD + yaw,
                                       delta=SAME_DIRECTION)
                self.assertAlmostEqual(math.dist(origin, tip), figures.X_TURN_SIZE.radius,
                                       delta=SAME_PLACE)

    def test_each_panels_outer_turn_leads_from_the_parents_y_axis_to_the_childs(self) -> None:
        """Measure the outer curved arrow's start, its head's tip and its radius."""
        for yaw, root in self.panels().items():
            with self.subTest(yaw=yaw):
                origin, = circle_middles(root, 'ring')
                shaft, = with_classes(root, 'polyline', 'y-turn')
                head, = with_classes(root, 'polygon', 'y-turn')
                start, tip = drawn_points(shaft)[0], drawn_points(head)[0]
                self.assertAlmostEqual(heading(Arrow(origin, start)), LEFT, delta=SAME_DIRECTION)
                self.assertAlmostEqual(heading(Arrow(origin, tip)), LEFT + yaw,
                                       delta=SAME_DIRECTION)
                self.assertAlmostEqual(math.dist(origin, tip), figures.Y_TURN_SIZE.radius,
                                       delta=SAME_PLACE)

    def test_curved_arrows_have_no_fill_in_their_shafts(self) -> None:
        """Read the fill with which the include draws each curved shaft, in every look."""
        styles = styles_by_look('frames-yaw.html', 'polyline', 'turn')
        self.assertEqual(len(styles), 4)
        for style in styles:
            for look in LOOKS:
                self.assertEqual(style[look]['fill'], 'none', look)
                self.assertTrue(stroke_shows(style[look]), look)

    def test_example_panels_dotted_lines_lead_from_the_childs_x_tip_to_each_parent_axis(
            self) -> None:
        """Compare both dotted lines' ends with the tip and with its foot on each parent axis."""
        root = self.panels()[EXAMPLE_YAW_DEGREES]
        origin, = circle_middles(root, 'ring')
        guides = [drawn_points(line) for line in with_classes(root, 'polyline', 'guide')]
        self.assertEqual(len(guides), 2)
        yaw = math.radians(EXAMPLE_YAW_DEGREES)
        # Forward is up the page and left is the page's left
        tip = Point(origin.x - figures.YAW_AXIS_LENGTH * math.sin(yaw),
                    origin.y - figures.YAW_AXIS_LENGTH * math.cos(yaw))
        (to_x_start, to_x_end), (to_y_start, to_y_end) = guides
        for start in (to_x_start, to_y_start):
            self.assertLess(math.dist(start, tip), SAME_PLACE)
        self.assertLess(math.dist(to_x_end, Point(origin.x, tip.y)), SAME_PLACE)
        self.assertLess(math.dist(to_y_end, Point(tip.x, origin.y)), SAME_PLACE)

    def test_remos_panel_has_no_dotted_lines(self) -> None:
        """Count the dotted lines of the panel of Remo's joint."""
        self.assertEqual(with_classes(self.panels()[REMO_YAW_DEGREES], 'polyline', 'guide'), [])

    def test_example_panel_writes_its_yaw_its_reaches_and_the_childs_rounded_axes(self) -> None:
        """Look for the panel's texts, with ≈ before each rounded value."""
        texts = texts_of(self.panels()[EXAMPLE_YAW_DEGREES])
        for text in ('An example: a yaw of +30°', '+30°', 'parent x', 'parent y', 'child x',
                     'child y', 'cos 30° ≈ 0.87', 'sin 30° = 0.5', '≈ (0.87, 0.5, 0)',
                     '≈ (−0.5, 0.87, 0)', 'counterclockwise from above: a positive yaw'):
            self.assertEqual(texts.count(text), 1, text)

    def test_remos_panel_writes_its_yaw_and_the_imus_exact_axes(self) -> None:
        """Look for the panel's texts, with = before each exact triple."""
        texts = texts_of(self.panels()[REMO_YAW_DEGREES])
        for text in ('Remo’s imu_joint: a yaw of −90°', '−90°', 'chassis x', 'chassis y',
                     'IMU x', 'IMU y', '= (0, −1, 0)', '= (1, 0, 0)',
                     'clockwise from above: a negative yaw'):
            self.assertEqual(texts.count(text), 1, text)

    def test_example_panel_follows_another_example_yaw(self) -> None:
        """Draw the example panel with a yaw of −45 degrees and read its axes and texts."""
        with mock.patch.object(figures, 'EXAMPLE_YAW', math.radians(-45.0)):
            root = svg_root(figures.example_yaw_figure())
        self.assertAlmostEqual(heading(one_arrow(root, 'x', 'child')), -45.0,
                               delta=SAME_DIRECTION)
        texts = texts_of(root)
        for text in ('An example: a yaw of −45°', '≈ (0.71, −0.71, 0)', 'cos(−45°) ≈ 0.71',
                     'sin(−45°) ≈ −0.71', 'clockwise from above: a negative yaw'):
            self.assertIn(text, texts)

    def test_both_panels_are_as_large_as_each_other(self) -> None:
        """Compare the two drawings' sizes, which stand side by side on a wide screen."""
        example, remo = figures.example_yaw_figure(), figures.remo_yaw_figure()
        self.assertEqual((example.width, example.height), (remo.width, remo.height))


class TestPointFigure(unittest.TestCase):
    """The third figure: the point P, the offset t and the arrows from the two origins."""

    def test_point_lies_at_the_imus_height_just_above_the_breadboard(self) -> None:
        """Compare P in chassis_link with the breadboard's edges and with imu_link's height."""
        point = figures.point_in_chassis()
        breadboard = imu_sim_robot_figures.BREADBOARD
        self.assertTrue(breadboard.x_min < point.x < breadboard.x_max)
        self.assertTrue(breadboard.y_min < point.y < breadboard.y_max)
        self.assertGreater(point.z, breadboard.z_max)
        self.assertAlmostEqual(point.z, imu_sim_robot_figures.IMU_POSITION.z)

    def test_three_arrows_join_the_two_origins_and_the_point(self) -> None:
        """Compare each arrow's two ends with the two frames' rings and with P's dot."""
        root = svg_root(figures.point_figure())
        chassis, imu = circle_middles(root, 'ring', 'z')
        point, = circle_middles(root, 'dot')
        expected = {'offset': (chassis, imu), 'from-imu': (imu, point),
                    'vector': (chassis, point)}
        for css_class, (start, tip) in expected.items():
            with self.subTest(css_class=css_class):
                arrow = one_arrow(root, css_class)
                self.assertLess(math.dist(arrow.start, start), SAME_PLACE)
                self.assertLess(math.dist(arrow.tip, tip), SAME_PLACE)

    def test_offset_and_point_are_drawn_to_one_scale_from_above(self) -> None:
        """Compare the two arrows from chassis_link's origin with t and with P, in m."""
        root = svg_root(figures.point_figure())
        offset_arrow, to_point = one_arrow(root, 'offset'), one_arrow(root, 'vector')
        offset, point = imu_sim_robot_figures.IMU_POSITION, figures.point_in_chassis()
        scale = drawn_length(offset_arrow) / math.hypot(offset.x, offset.y)
        self.assertAlmostEqual(drawn_length(to_point), scale * math.hypot(point.x, point.y),
                               delta=2 * SAME_PLACE)
        for arrow, position in ((offset_arrow, offset), (to_point, point)):
            # Forward is up the page and left is the page's left
            self.assertAlmostEqual(heading(arrow),
                                   math.degrees(math.atan2(position.y, position.x)),
                                   delta=SAME_DIRECTION)

    def test_drawing_names_each_arrow_and_the_point(self) -> None:
        """Look for the names beside the three arrows and beside the dot."""
        texts = texts_of(svg_root(figures.point_figure()))
        for name in ('t', 'pimu', 'pchassis', 'P'):
            self.assertEqual(texts.count(name), 1, name)

    def test_drawing_writes_the_offset_the_point_in_each_frame_and_the_sum(self) -> None:
        """Look for the four lines under the robot, with the values typed in this module."""
        texts = texts_of(svg_root(figures.point_figure()))
        for line in (f't = {EXPECTED_OFFSET} cm, in chassis_link',
                     f'pimu = {EXPECTED_POINT_IN_IMU} cm, in imu_link',
                     f'R pimu = {EXPECTED_POINT_TURNED} cm: the same arrow, in chassis_link',
                     f'pchassis = R pimu + t = {EXPECTED_POINT_IN_CHASSIS} cm'):
            self.assertEqual(texts.count(line), 1, line)

    def test_dot_of_another_point_lands_at_its_place_in_chassis_link(self) -> None:
        """Draw the figure with P at (1, 4, 0) cm in imu_link and measure where its dot lies.

        The drawing's scale is the drawn length of the arrow t over the offset's length along
        the floor. From chassis_link's ring, the dot has to lie at the point's place in
        chassis_link, which stands in this module.
        """
        with mock.patch.object(figures, 'POINT_IN_IMU', ANOTHER_POINT_IN_IMU):
            root = svg_root(figures.point_figure())
        chassis, _ = circle_middles(root, 'ring', 'z')
        dot, = circle_middles(root, 'dot')
        offset = imu_sim_robot_figures.IMU_POSITION
        scale = drawn_length(one_arrow(root, 'offset')) / math.hypot(offset.x, offset.y)
        # Forward is up the page and left is the page's left
        expected = Point(chassis.x - scale * ANOTHER_POINT_IN_CHASSIS.y,
                         chassis.y - scale * ANOTHER_POINT_IN_CHASSIS.x)
        self.assertLess(math.dist(dot, expected), 2 * SAME_PLACE)

    def test_both_arrows_to_another_point_end_on_its_dot(self) -> None:
        """Draw the figure with P at (1, 4, 0) cm in imu_link and compare the arrows' tips."""
        with mock.patch.object(figures, 'POINT_IN_IMU', ANOTHER_POINT_IN_IMU):
            root = svg_root(figures.point_figure())
        dot, = circle_middles(root, 'dot')
        for css_class in ('from-imu', 'vector'):
            self.assertLess(math.dist(one_arrow(root, css_class).tip, dot), SAME_PLACE,
                            css_class)

    def test_numbers_follow_another_point(self) -> None:
        """Draw the figure with P at (1, 4, 0) cm in imu_link and read its lines."""
        with mock.patch.object(figures, 'POINT_IN_IMU', ANOTHER_POINT_IN_IMU):
            texts = texts_of(svg_root(figures.point_figure()))
        self.assertIn('pimu = (1, 4, 0) cm, in imu_link', texts)
        self.assertIn('R pimu = (4, −1, 0) cm: the same arrow, in chassis_link', texts)
        self.assertIn('pchassis = R pimu + t = (−0.01, 1.34, 1.3) cm', texts)

    def test_three_arrows_differ_in_color_and_each_name_has_its_arrows_color(self) -> None:
        """Read the shafts' strokes and the names' fills in every look."""
        include_name = 'frames-point.html'
        for look in LOOKS:
            strokes = []
            for css_class in ('offset', 'from-imu', 'vector'):
                shaft, = styles_by_look(include_name, 'polyline', css_class)
                name, = styles_by_look(include_name, 'text', css_class)
                self.assertTrue(stroke_shows(shaft[look]), css_class)
                self.assertEqual(name[look]['fill'], shaft[look]['stroke'], css_class)
                strokes.append(shaft[look]['stroke'])
            self.assertEqual(len(set(strokes)), 3, look)


class TestPageNumbers(unittest.TestCase):
    """The page's text gives the values that the figures draw."""

    def page(self) -> str:
        """Return the page's text."""
        return PAGE.read_text(encoding='utf-8')

    def test_page_shows_the_three_figures_in_the_order_of_its_sections(self) -> None:
        """Read the page's include lines of this script's figures."""
        self.assertEqual(re.findall(r'^--8<-- "includes/(frames-[a-z-]+\.html)"$', self.page(),
                                    re.MULTILINE), PAGE_INCLUDES)

    def test_page_gives_the_first_figures_arrow_in_both_frames(self) -> None:
        """Look for the arrow's two triples in the sentence under the figure."""
        self.assertIn(f'so its numbers in `imu_link` are 0 along x, 1 along y and 0 along z: '
                      f'${EXPECTED_ARROW_IN_IMU}$. The same arrow points along the x axis of '
                      f'`chassis_link`, so its numbers in `chassis_link` are '
                      f'${EXPECTED_ARROW_IN_CHASSIS}$.', self.page())

    def test_pages_matrix_has_the_axes_of_imu_link_as_its_columns(self) -> None:
        """Build the matrix's rows from the script's three axes and look for them on the page."""
        rows = [' & '.join(in_a_formula(figures.format_component(axis[row]))
                           for axis in imu_sim_robot_figures.IMU_AXES) for row in range(3)]
        self.assertIn('R = \\begin{pmatrix} ' + ' \\\\ '.join(rows) + ' \\end{pmatrix}',
                      self.page())

    def test_page_gives_the_stored_yaw_of_imu_joint_by_which_the_drawings_turn(self) -> None:
        """Compare the yaw that the page quotes from the URDF model with the script's yaw."""
        stored_yaw = re.search(r'the yaw \$\\psi\$ about z at (−[\d.]+) rad', self.page())
        self.assertIsNotNone(stored_yaw)
        assert stored_yaw is not None
        self.assertAlmostEqual(float(in_a_formula(stored_yaw.group(1))), figures.IMU_YAW,
                               places=7)

    def test_page_gives_the_position_of_imu_link_that_the_drawings_use(self) -> None:
        """Look for the script's position of imu_joint, in m, in the page's sentence."""
        position = ', '.join(f'{value:g}' for value in imu_sim_robot_figures.IMU_POSITION)
        self.assertIn(f'puts the origin of `imu_link` at $({position})$ m in `chassis_link`',
                      self.page())

    def test_page_names_the_yaw_figures_panels_by_their_yaws(self) -> None:
        """Look for the bold labels of the two panels' list entries."""
        example = figures.format_signed_degrees(figures.EXAMPLE_YAW)
        remo = figures.format_signed_degrees(figures.IMU_YAW)
        page = self.page()
        self.assertIn(f'- **The {example} panel, an example:**', page)
        self.assertIn(f"- **The {remo} panel, Remo's `imu_joint`:**", page)
        self.assertIn(f'In the {example} panel, the dotted lines show', page)

    def test_page_gives_the_example_panels_axes_as_the_drawing_does(self) -> None:
        """Look for the child's two axes, rounded as on the drawing, in the panel's entry."""
        child_x, child_y, _ = imu_sim_robot_figures.yawed_axes(figures.EXAMPLE_YAW)
        self.assertIn(f"the child's x axis is $(\\cos 30°, \\sin 30°, 0)$ ≈ "
                      f'{figures.components_text(child_x)}, and its y axis '
                      f'$(-\\sin 30°, \\cos 30°, 0)$ ≈ {figures.components_text(child_y)}.',
                      self.page())

    def test_page_gives_the_offset_and_the_point_in_imu_link(self) -> None:
        """Look for t and for P in imu_link, in cm, in the section of the point."""
        page = self.page()
        self.assertIn(f'the **offset** $\\mathbf t$ = ${in_a_formula(EXPECTED_OFFSET)}$ cm', page)
        self.assertIn(f'$\\mathbf p_\\text{{imu}}$ = ${EXPECTED_POINT_IN_IMU}$ cm.', page)

    def test_page_adds_the_turned_arrow_and_the_offset_to_the_point_of_the_drawing(self) -> None:
        """Build the sum's three columns from the script's values and look for its two lines."""
        in_centimeters = figures.CENTIMETERS_PER_METER
        turned = figures.in_parent(imu_sim_robot_figures.IMU_AXES, figures.POINT_IN_IMU)
        columns = []
        for vector in (turned, imu_sim_robot_figures.IMU_POSITION, figures.point_in_chassis()):
            numbers = ' \\\\ '.join(in_a_formula(figures.format_component(in_centimeters * value))
                                    for value in vector)
            columns.append('\\begin{pmatrix} ' + numbers + ' \\end{pmatrix}')
        self.assertIn(f'&= {columns[0]} + {columns[1]} \\\\\n'
                      f'&= {columns[2]}\\ \\text{{cm}}', self.page())

    def test_page_tells_the_reader_to_trace_the_arrows_by_the_drawings_colors(self) -> None:
        """Compare the colors that the page names with the color variables of the arrows."""
        page = self.page()
        self.assertIn('then the purple arrow $\\mathbf p_\\text{imu}$ to P. The orange arrow '
                      '$\\mathbf p_\\text{chassis}$ leads', page)
        rules = dict(figures.FRAMES_RULES)
        # The robot's drawings name the purple and the orange after what they first showed
        self.assertEqual(rules['.imu-fig .shaft.from-imu'], 'stroke:var(--imu-reading)')
        self.assertEqual(rules['.imu-fig .shaft.vector'], 'stroke:var(--imu-acceleration)')


if __name__ == '__main__':
    unittest.main()

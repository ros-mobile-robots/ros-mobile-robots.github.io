"""Tests for scripts/figures/board_drawings.py, the parts that several figures draw.

Run from the repository root: python -m unittest discover -s tests
"""

import math
from pathlib import Path
import re
import statistics
import sys
from typing import Callable
from typing import Set
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))

import board_drawings  # noqa: E402

DRAWINGS = (
    lambda drawing: board_drawings.draw_raspberry_pi(drawing, 0, 0),
    lambda drawing: board_drawings.draw_teensy(drawing, 0, 0),
    lambda drawing: board_drawings.draw_motor_driver_board(drawing, 0, 0),
    lambda drawing: board_drawings.draw_gear_motor_with_wheel(drawing, 0, 0),
    lambda drawing: board_drawings.draw_encoder_disc(drawing, 30, 30),
    lambda drawing: board_drawings.draw_bno055_breakout(drawing, 0, 0),
    lambda drawing: board_drawings.draw_power_bank(drawing, 0, 0),
    lambda drawing: board_drawings.draw_battery_holder(drawing, 0, 0),
    lambda drawing: board_drawings.draw_lidar(drawing, 0, 0),
    lambda drawing: board_drawings.draw_camera(drawing, 0, 0),
    lambda drawing: board_drawings.draw_grove_motor_driver(drawing, 0, 0),
)


# The first two values between 0 and 1 that Python's generator gives for the seed 1, from which
# normal_values() makes its first value
SEED = 1
FIRST_UNIFORM_VALUE = 0.13436424411240122
SECOND_UNIFORM_VALUE = 0.8474337369372327
# The mean and the variance of MANY_VALUES standard normal values lie this close to 0 and to 1:
# three and a half times the standard error of the variance, about 0.01
MANY_VALUES = 20000
MOMENT_TOLERANCE = 0.035


def classes_drawn(draw: Callable[[board_drawings.Drawing], None]) -> Set[str]:
    """Return the CSS classes of the elements that draw adds to an empty drawing."""
    drawing = board_drawings.Drawing()
    draw(drawing)
    return set(re.findall(r'class="([^"]+)"', ''.join(drawing.elements)))


class TestBoardRules(unittest.TestCase):
    """Every part keeps its colors: each class a drawing uses has a rule in the figure's scope."""

    def test_every_class_that_a_drawing_uses_has_a_color_rule(self) -> None:
        rules = (board_drawings.board_rules('.some-figure')
                 + board_drawings.supply_part_rules('.some-figure'))
        selectors = {selector for selector, _ in rules}
        for draw in DRAWINGS:
            for css_class in classes_drawn(draw):
                with self.subTest(css_class=css_class):
                    self.assertIn(f'.some-figure .{css_class}', selectors)

    def test_every_rule_applies_only_inside_the_figure(self) -> None:
        rules = (board_drawings.board_rules('.some-figure')
                 + board_drawings.supply_part_rules('.some-figure'))
        for selector, _ in rules:
            with self.subTest(selector=selector):
                self.assertRegex(selector, r'(^|\] )\.some-figure \.[a-z-]+$')


class TestSvgElement(unittest.TestCase):
    """svg_element() names the SVG and gives its arrows an arrowhead with the element's own ID."""

    def setUp(self) -> None:
        self.svg = board_drawings.svg_element('some-layout', 'some-figure some-layout', (340, 120),
                                              'A & B', ['<path class="arrow"/>'])

    def test_svg_element_is_an_image_named_by_its_title_alone(self) -> None:
        root = ElementTree.fromstring(self.svg)
        titles = root.findall('title')
        self.assertEqual(len(titles), 1)
        title = titles[0]
        self.assertEqual(root.get('role'), 'img')
        self.assertEqual(title.get('id'), 'some-layout-title')
        self.assertEqual(root.get('aria-labelledby'), title.get('id'))
        self.assertEqual(title.text, 'A & B')
        self.assertIsNone(root.get('aria-describedby'))
        self.assertEqual(root.findall('desc'), [])

    def test_svg_element_defines_the_arrowhead_with_its_own_id(self) -> None:
        self.assertIn('<defs><marker id="some-layout-head"', self.svg)

    def test_svg_element_holds_its_size_and_elements(self) -> None:
        self.assertTrue(self.svg.startswith('<svg class="some-figure some-layout" '
                                            'viewBox="0 0 340 120"'))
        self.assertTrue(self.svg.endswith('\n<path class="arrow"/>\n</svg>'))

    def test_svg_element_uses_the_figures_own_markers_instead_of_the_arrowhead(self) -> None:
        svg = board_drawings.svg_element('some-layout', 'some-figure', (340, 120), 'A', [],
                                         markers=['<marker id="one"/>', '<marker id="two"/>'])
        self.assertIn('<defs><marker id="one"/><marker id="two"/></defs>', svg)
        self.assertNotIn('some-layout-head', svg)


class TestSvgElementWithADescription(unittest.TestCase):
    """svg_element() describes the SVG with its description and takes the drawing's markers."""

    def test_svg_element_is_named_by_its_title_and_described_by_its_description(self) -> None:
        root = ElementTree.fromstring(board_drawings.svg_element(
            'some-layout', 'some-figure', (340, 120), 'A & B', [], description='C < D'))
        titles = root.findall('title')
        descriptions = root.findall('desc')
        self.assertEqual((len(titles), len(descriptions)), (1, 1))
        title, description = titles[0], descriptions[0]
        self.assertEqual(title.get('id'), 'some-layout-title')
        self.assertEqual(description.get('id'), 'some-layout-description')
        self.assertEqual(root.get('aria-labelledby'), title.get('id'))
        self.assertEqual(root.get('aria-describedby'), description.get('id'))
        self.assertEqual((title.text, description.text), ('A & B', 'C < D'))

    def test_svg_element_has_no_definitions_without_markers(self) -> None:
        svg = board_drawings.svg_element('some-layout', 'some-figure', (340, 120), 'A', [],
                                         markers=())
        self.assertNotIn('<defs>', svg)
        self.assertNotIn('<marker', svg)

    def test_svg_element_defines_exactly_the_given_markers(self) -> None:
        markers = [board_drawings.arrowhead_marker('some-layout-flow', 'flow-head',
                                                   'auto-start-reverse'),
                   board_drawings.arrowhead_marker('some-layout-request', 'request-head')]
        svg = board_drawings.svg_element('some-layout', 'some-figure', (340, 120), 'A', [],
                                         markers=markers)
        self.assertEqual(re.findall(r'<marker id="([^"]+)"[^>]* orient="([^"]+)">'
                                    r'<path class="([^"]+)"', svg),
                         [('some-layout-flow', 'auto-start-reverse', 'flow-head'),
                          ('some-layout-request', 'auto', 'request-head')])


class TestSvgSubscript(unittest.TestCase):
    """svg_subscript() lowers the index and, on request, lifts the text after it again."""

    def test_svg_subscript_lowers_the_index_at_the_end_of_a_line(self) -> None:
        self.assertEqual(board_drawings.svg_subscript('f', 'z'),
                         'f<tspan class="sub" dy="3">z</tspan>')

    def test_svg_subscript_restores_the_baseline_for_the_text_after_it(self) -> None:
        self.assertEqual(board_drawings.svg_subscript('f', 'z', restore_baseline=True),
                         'f<tspan class="sub" dy="3">z</tspan><tspan dy="-3">\u200b</tspan>')

    def test_svg_subscript_escapes_its_symbol_and_its_index(self) -> None:
        markup = board_drawings.svg_subscript('I & Q', 'x<y')
        text = ElementTree.fromstring(f'<text>{markup}</text>')
        self.assertEqual(text.text, 'I & Q')
        self.assertEqual([(span.get('class'), span.text) for span in text], [('sub', 'x<y')])


class TestText(unittest.TestCase):
    """Drawing.text() escapes its text, and Drawing.text_markup() keeps its markup."""

    def test_text_escapes_the_characters_with_a_meaning_in_svg(self) -> None:
        drawing = board_drawings.Drawing()
        drawing.text(4, 12.5, 'a < b', 'note', 'end')
        self.assertEqual(drawing.elements,
                         ['<text class="note" x="4" y="12.5" text-anchor="end">a &lt; b</text>'])

    def test_text_markup_keeps_the_markup_as_it_is(self) -> None:
        drawing = board_drawings.Drawing()
        drawing.text_markup(4, 12.5, board_drawings.svg_subscript('f', 'z'))
        self.assertEqual(drawing.elements,
                         ['<text x="4" y="12.5" text-anchor="start">f<tspan class="sub" dy="3">z'
                          '</tspan></text>'])


class TestFigureElement(unittest.TestCase):
    """figure_element() puts the panels and the caption into one figure, sized by its widths."""

    PANELS = '<svg class="some-fig"></svg>'
    WIDTHS = board_drawings.PanelWidths(basis=280, widest=400)

    def test_figure_element_lets_markdown_read_only_the_caption(self) -> None:
        figure = board_drawings.figure_element('some', self.PANELS, 'A `caption`', self.WIDTHS)
        self.assertEqual(
            figure,
            '<figure class="some-figure" markdown="block" '
            'style="--some-basis:280px;--some-max:400px">\n'
            '<div class="some-panels">\n<svg class="some-fig"></svg>\n</div>\n'
            '<figcaption markdown="span">A `caption`</figcaption>\n</figure>')

    def test_figure_element_has_no_markdown_attribute_for_a_caption_in_html(self) -> None:
        figure = board_drawings.figure_element('some', self.PANELS, 'A <code>caption</code>',
                                               self.WIDTHS, caption_is_markdown=False)
        self.assertNotIn('markdown=', figure)
        self.assertIn('<figcaption>A <code>caption</code></figcaption>', figure)


class TestTabSet(unittest.TestCase):
    """tab_set() builds each tab's radio input, label and block from one Tab."""

    TABS = (board_drawings.Tab('First & only', '<p>one</p>'),
            board_drawings.Tab('Second', '<p>two</p>'),
            board_drawings.Tab('Third', '<p>three</p>'))

    def setUp(self) -> None:
        self.tab_set = board_drawings.tab_set('some', 'some-tabs', self.TABS)

    def test_tab_set_has_one_radio_input_per_tab_and_selects_the_first(self) -> None:
        inputs = re.findall(r'<input( checked)? id="([^"]+)" name="([^"]+)" type="radio">',
                            self.tab_set)
        self.assertEqual(inputs, [(' checked', '__tabbed_some_1', '__tabbed_some'),
                                  ('', '__tabbed_some_2', '__tabbed_some'),
                                  ('', '__tabbed_some_3', '__tabbed_some')])

    def test_tab_set_labels_each_input_with_its_tabs_escaped_label(self) -> None:
        labels = re.findall(r'<label for="([^"]+)">([^<]*)</label>', self.tab_set)
        self.assertEqual(labels, [('__tabbed_some_1', 'First &amp; only'),
                                  ('__tabbed_some_2', 'Second'), ('__tabbed_some_3', 'Third')])

    def test_tab_set_holds_the_tabs_contents_in_the_order_of_their_labels(self) -> None:
        blocks = re.findall(r'<div class="tabbed-block">\n(.*)\n</div>', self.tab_set)
        self.assertEqual(blocks, ['<p>one</p>', '<p>two</p>', '<p>three</p>'])

    def test_tab_set_names_its_class_and_its_number_of_tabs(self) -> None:
        self.assertTrue(self.tab_set.startswith(
            '<div class="tabbed-set tabbed-alternate some-tabs" data-tabs="some:3">'))


class TestBox(unittest.TestCase):
    """Box gives a rectangle's far edges and its middle from its corner and its size."""

    def setUp(self) -> None:
        """Create an offset, non-square rectangle."""
        self.box = board_drawings.Box(x=10, y=20, width=60, height=30)

    def test_box_right_and_bottom_are_the_corner_plus_the_size(self) -> None:
        """Check the right and bottom edges."""
        expected_right, expected_bottom = 70, 50
        self.assertEqual((self.box.right, self.box.bottom), (expected_right, expected_bottom))

    def test_box_middle_is_half_the_size_from_the_corner(self) -> None:
        """Check the horizontal and vertical midpoints."""
        expected_middle_x, expected_middle_y = 40, 35
        self.assertEqual((self.box.middle_x, self.box.middle_y),
                         (expected_middle_x, expected_middle_y))


class TestHatchPattern(unittest.TestCase):
    """hatch_pattern() defines a drawing's pattern under the ID that hatch_pattern_id() gives."""

    def test_hatch_pattern_has_the_id_that_starts_with_the_drawings_name(self) -> None:
        """Read the pattern element's id and compare it with hatch_pattern_id()."""
        pattern = ElementTree.fromstring(board_drawings.hatch_pattern('some-drawing', 'area'))
        self.assertEqual([element.attrib['id'] for element in pattern.iter('pattern')],
                         [board_drawings.hatch_pattern_id('some-drawing')])
        self.assertTrue(board_drawings.hatch_pattern_id('some-drawing').startswith(
            'some-drawing'))

    def test_hatch_pattern_gives_its_ground_and_its_stroke_the_classes_of_the_prefix(
            self) -> None:
        """Read the classes of the pattern's rectangle and of its path."""
        pattern = ElementTree.fromstring(board_drawings.hatch_pattern('some-drawing', 'area'))
        self.assertEqual([(element.tag, element.get('class')) for element in pattern.iter()
                          if element.get('class')],
                         [('rect', 'area-ground'), ('path', 'area-stroke')])

    def test_hatch_pattern_is_slanted(self) -> None:
        """Look for the pattern's turn by 45 degrees."""
        self.assertIn('patternTransform="rotate(45)"',
                      board_drawings.hatch_pattern('some-drawing', 'area'))


class TestNumberDisc(unittest.TestCase):
    """Drawing.number_disc() centers the number in its disc."""

    def test_number_disc_draws_the_disc_and_its_number_around_the_point(self) -> None:
        drawing = board_drawings.Drawing()
        drawing.number_disc(16, 20, 3, 'disc', 'number')
        self.assertEqual(drawing.elements,
                         ['<circle class="disc" cx="16" cy="20" r="8"/>',
                          '<text class="number" x="16" y="23.8" text-anchor="middle">3</text>'])


class TestDirectionAcross(unittest.TestCase):
    """The unit vectors at a right angle to an axis, also for an axis along or near z."""

    AXES = (board_drawings.Vector3(0.0, 0.0, 1.0), board_drawings.Vector3(0.0, 0.0, -1.0),
            board_drawings.Vector3(1.0, 0.0, 0.0), board_drawings.Vector3(0.0, 0.6, 0.8),
            board_drawings.Vector3(0.28, 0.0, 0.96))
    ANGLES = (0, 75, 200)  # degrees

    def test_direction_across_is_a_unit_vector_at_a_right_angle_to_its_axis(self) -> None:
        for axis in self.AXES:
            for degrees in self.ANGLES:
                with self.subTest(axis=axis, degrees=degrees):
                    direction = board_drawings.direction_across(axis, degrees)
                    self.assertAlmostEqual(board_drawings.dot(direction, direction), 1)
                    self.assertAlmostEqual(board_drawings.dot(direction, axis), 0)

    def test_direction_across_turns_by_its_angle_about_the_axis_by_the_right_hand_rule(
            self) -> None:
        start, turn = 20, 75  # degrees
        for axis in self.AXES:
            with self.subTest(axis=axis):
                first = board_drawings.direction_across(axis, start)
                second = board_drawings.direction_across(axis, start + turn)
                sine = board_drawings.dot(board_drawings.cross(first, second), axis)
                cosine = board_drawings.dot(first, second)
                self.assertAlmostEqual(math.degrees(math.atan2(sine, cosine)), turn)


class TestPointBeyond(unittest.TestCase):
    """The point beyond an arrow's end, where its name stands."""

    def test_point_beyond_lies_on_the_line_at_its_distance_from_the_end(self) -> None:
        # The line from start to end has the direction (3, 4) / 5
        start, end = board_drawings.Point(10, 20), board_drawings.Point(40, 60)
        distance = 10
        expected = board_drawings.Point(46, 68)
        beyond = board_drawings.point_beyond(start, end, distance)
        self.assertAlmostEqual(beyond.x, expected.x)
        self.assertAlmostEqual(beyond.y, expected.y)


class TestNormalValues(unittest.TestCase):
    """normal_values() gives the same standard normal values for the same seed."""

    def test_normal_values_gives_as_many_values_as_asked_for(self) -> None:
        self.assertEqual(len(board_drawings.normal_values(SEED, 5)), 5)

    def test_normal_values_are_the_same_for_the_same_seed(self) -> None:
        self.assertEqual(board_drawings.normal_values(SEED, 50),
                         board_drawings.normal_values(SEED, 50))

    def test_normal_values_differ_for_another_seed(self) -> None:
        self.assertNotEqual(board_drawings.normal_values(SEED, 50),
                            board_drawings.normal_values(SEED + 1, 50))

    def test_normal_values_start_with_box_and_mullers_value_of_the_seeds_first_two(self) -> None:
        radius = math.sqrt(-2 * math.log(1 - FIRST_UNIFORM_VALUE))
        expected = radius * math.cos(2 * math.pi * SECOND_UNIFORM_VALUE)
        self.assertAlmostEqual(board_drawings.normal_values(SEED, 1)[0], expected, places=12)

    def test_normal_values_have_the_mean_0_and_the_variance_1(self) -> None:
        values = board_drawings.normal_values(SEED, MANY_VALUES)
        self.assertAlmostEqual(statistics.fmean(values), 0, delta=MOMENT_TOLERANCE)
        self.assertAlmostEqual(statistics.variance(values), 1, delta=MOMENT_TOLERANCE)


class TestConvexHull(unittest.TestCase):
    """convex_hull() gives the corners of the outline around points, without the inner ones."""

    def test_closed_path_goes_through_the_corners_and_back(self) -> None:
        """Check the path of a triangle."""
        corners = [board_drawings.Point(0, 0), board_drawings.Point(4, 0),
                   board_drawings.Point(4, 3.25)]
        self.assertEqual(board_drawings.closed_path(corners), 'M0.0 0.0 L4.0 0.0 L4.0 3.2 Z')

    def test_pointer_ends_in_the_arrowhead_of_its_name(self) -> None:
        """Read the line's three attributes."""
        drawing = board_drawings.Drawing()
        drawing.pointer('M0 0 H9', 'arrow', 'my-head')
        self.assertEqual(drawing.elements,
                         ['<path class="arrow" d="M0 0 H9" marker-end="url(#my-head)"/>'])

    def test_convex_hull_leaves_out_the_points_inside_and_on_an_edge(self) -> None:
        """Compare the hull of a rectangle's corners and of points inside it with the corners."""
        point = board_drawings.Point
        corners = [point(0, 0), point(4, 0), point(4, 3), point(0, 3)]
        inside_and_on_edges = [point(2, 1), point(1, 2), point(2, 0), point(4, 1.5)]
        hull = board_drawings.convex_hull(inside_and_on_edges + corners + [corners[0]])
        self.assertEqual(sorted(hull), sorted(corners))

    def test_convex_hull_of_one_point_is_that_point(self) -> None:
        """Check that one point comes back as a list of that one point."""
        point = board_drawings.Point(2, 3)
        self.assertEqual(board_drawings.convex_hull([point]), [point])

    def test_convex_hull_of_copies_of_one_point_is_that_point_once(self) -> None:
        """Check that three copies of one point come back as that point, once."""
        point = board_drawings.Point(2, 3)
        self.assertEqual(board_drawings.convex_hull([point, point, point]), [point])

    def test_convex_hull_of_no_point_is_empty(self) -> None:
        """Check that no points give an empty hull."""
        self.assertEqual(board_drawings.convex_hull([]), [])

    def test_convex_hull_runs_around_its_corners_without_a_turn_back(self) -> None:
        """Check the turn at each corner of a triangle's hull: all to the same side."""
        point = board_drawings.Point
        hull = board_drawings.convex_hull([point(0, 0), point(3, 1), point(1, 4), point(1, 1)])
        turns = [(middle.x - start.x) * (end.y - start.y)
                 - (middle.y - start.y) * (end.x - start.x)
                 for start, middle, end in zip(hull, hull[1:] + hull[:1], hull[2:] + hull[:2])]
        self.assertEqual(len(hull), 3)
        self.assertTrue(all(turn > 0 for turn in turns), turns)


if __name__ == '__main__':
    unittest.main()

"""Tests for tests/figure_styles.py, which finds the CSS declarations of an include's elements.

Run from the repository root: python -m unittest discover -s tests
"""

from pathlib import Path
import sys
from typing import Dict
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from figure_styles import dash_pattern  # noqa: E402
from figure_styles import drawn_styles  # noqa: E402
from figure_styles import elements_with_class  # noqa: E402
from figure_styles import Look  # noqa: E402
from figure_styles import LOOKS  # noqa: E402
from figure_styles import PAGE_BACKGROUND  # noqa: E402
from figure_styles import stroke_shows  # noqa: E402

# An include with a narrow and a wide drawing. Its rules: one for an element that has no
# enclosing element of the class lv-absent, an earlier rule with more classes before a later one
# with fewer, one for the dark color scheme, a group's stroke, and the layouts' blocks
INCLUDE = ('<!-- A figure -->\n<style>\n'
           '.lv-math .lv-fig .dot{fill:red;stroke:none}\n'
           '.lv-absent .lv-fig .dot{stroke:green}\n'
           '.lv-math .lv-fig .dot.open{stroke:blue}\n'
           '.lv-fig .open{stroke:orange}\n'
           '[data-md-color-scheme=slate] .lv-math .lv-fig .dot{fill:pink}\n'
           '.lv-math .lv-fig .group{stroke:gray;stroke-width:2px}\n'
           '.lv-fig.lv-wide{display:none}\n'
           '@container (min-width:33.5rem){.lv-math .lv-fig.lv-narrow{display:none}'
           '.lv-math .lv-fig.lv-wide{display:inline}.lv-math .lv-fig .dot{fill:blue}}\n'
           '</style>\n<figure class="lv-math">\n<svg class="lv-fig lv-narrow">'
           '<circle class="dot"/><circle class="dot open"/><g class="group"><path class="line"/>'
           '</g></svg>\n<svg class="lv-fig lv-wide"><circle class="dot"/></svg>\n</figure>\n')
LIGHT_NARROW = Look(wide=False, dark=False)
DARK_NARROW = Look(wide=False, dark=True)
LIGHT_WIDE = Look(wide=True, dark=False)


def element_styles(css_class: str, position: int = 0) -> Dict[Look, Dict[str, str]]:
    """Return the drawn styles of the include's element of a class, the first one by default."""
    elements = [element for name in ('circle', 'path')
                for element in elements_with_class(INCLUDE, name, css_class)]
    return drawn_styles(INCLUDE, elements[position])


class TestDrawnStyles(unittest.TestCase):
    """drawn_styles() gives an element's declarations where it shows, as a browser's cascade."""

    def test_rule_for_an_enclosing_class_that_the_element_lacks_does_not_apply(self) -> None:
        """Read the dot's stroke, which only the rule under the absent class would set."""
        self.assertEqual(element_styles('dot')[LIGHT_NARROW]['stroke'], 'none')

    def test_earlier_rule_with_more_classes_wins_over_a_later_one_with_fewer(self) -> None:
        """Read the open dot's stroke, which two rules of different specificity set."""
        self.assertEqual(element_styles('open')[LIGHT_NARROW]['stroke'], 'blue')

    def test_dark_schemes_rule_applies_only_in_the_dark_scheme(self) -> None:
        """Compare the dot's fill in the light and in the dark scheme."""
        styles = element_styles('dot')
        self.assertEqual(styles[LIGHT_NARROW]['fill'], 'red')
        self.assertEqual(styles[DARK_NARROW]['fill'], 'pink')

    def test_each_layouts_element_shows_only_in_its_block_with_that_blocks_rules(self) -> None:
        """Check in which looks each layout's dot shows, and the wide dot's fill."""
        self.assertEqual(set(element_styles('dot')), {LIGHT_NARROW, DARK_NARROW})
        wide = element_styles('dot', position=2)
        self.assertEqual(set(wide), set(LOOKS) - {LIGHT_NARROW, DARK_NARROW})
        self.assertEqual(wide[LIGHT_WIDE]['fill'], 'blue')

    def test_element_inherits_the_stroke_of_its_group_and_has_the_initial_fill(self) -> None:
        """Read the line's stroke from its group, and its fill and dashes from CSS's defaults."""
        style = element_styles('line')[LIGHT_NARROW]
        self.assertEqual((style['stroke'], style['stroke-width']), ('gray', '2px'))
        self.assertEqual((style['fill'], style['stroke-dasharray']), ('black', 'none'))

    def test_block_other_than_the_layouts_container_is_rejected(self) -> None:
        """Expect a ValueError for an include whose block is a media query."""
        include = INCLUDE.replace('@container', '@media screen and')
        with self.assertRaises(ValueError):
            drawn_styles(include, elements_with_class(include, 'circle', 'dot')[0])


class TestStrokeShows(unittest.TestCase):
    """stroke_shows() tells a stroke that a reader sees from one that doesn't show."""

    STROKE = {'stroke': 'var(--md-default-fg-color)', 'stroke-width': '1.5',
              'stroke-opacity': '1'}

    def test_stroke_of_the_texts_color_shows(self) -> None:
        """Check a stroke in the text's color with a width and the full opacity."""
        self.assertTrue(stroke_shows(self.STROKE))

    def test_stroke_without_paint_or_in_the_pages_background_does_not_show(self) -> None:
        """Check the strokes none, transparent and the page's background color."""
        for paint in ('none', 'transparent', PAGE_BACKGROUND):
            self.assertFalse(stroke_shows({**self.STROKE, 'stroke': paint}), paint)

    def test_stroke_without_width_or_opacity_does_not_show(self) -> None:
        """Check a stroke of the width 0 and a stroke of the opacity 0."""
        self.assertFalse(stroke_shows({**self.STROKE, 'stroke-width': '0'}))
        self.assertFalse(stroke_shows({**self.STROKE, 'stroke-opacity': '0'}))


class TestDashPattern(unittest.TestCase):
    """dash_pattern() gives a stroke's dashes and gaps, and none for a solid stroke."""

    def test_dashes_and_gaps_come_in_their_order(self) -> None:
        """Read two dash arrays, one with spaces and one with a comma."""
        self.assertEqual(dash_pattern({'stroke-dasharray': '4 3'}), (4, 3))
        self.assertEqual(dash_pattern({'stroke-dasharray': '0,5.5'}), (0, 5.5))

    def test_none_and_lengths_that_add_up_to_zero_are_solid(self) -> None:
        """Expect no pattern for the dash arrays none and 0 0."""
        self.assertEqual(dash_pattern({'stroke-dasharray': 'none'}), ())
        self.assertEqual(dash_pattern({'stroke-dasharray': '0 0'}), ())


if __name__ == '__main__':
    unittest.main()

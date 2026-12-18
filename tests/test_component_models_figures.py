"""Tests of the caster side view on the Component Models page."""

from pathlib import Path
import sys
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

import component_models_figures as figures  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402

INCLUDE = Path('includes/component-models-caster.html')
# The assembled positions in provenance/swivel_caster_25mm.md, in the base frame.
FORK_X_MM = -1
WHEEL_X_MM = -17
WHEEL_Z_MM = -17.25
TREAD_DIAMETER_MM = 25.5
OVERALL_HEIGHT_MM = 45


def side_view() -> ElementTree.Element:
    """Read the actual SVG elements, including the coordinates sent to the browser."""
    return ElementTree.fromstring(figures.caster_figure())


class CasterFigureTest(unittest.TestCase):
    """The projected origins and tread agree with the assembled caster."""

    def test_origins_place_the_wheel_relative_to_the_base_with_the_fork_straight(self) -> None:
        view = side_view()
        base = view.findall(".//rect[@class='origin']")[0]
        base_x = float(base.attrib['x']) + float(base.attrib['width']) / 2
        base_y = float(base.attrib['y']) + float(base.attrib['height']) / 2
        fork, wheel = view.findall(".//circle[@class='origin']")
        scale = figures.PIXELS_PER_MM
        self.assertEqual((float(fork.attrib['cx']) - base_x) / scale, FORK_X_MM)
        self.assertEqual(float(fork.attrib['cy']), base_y)
        self.assertEqual((float(wheel.attrib['cx']) - base_x) / scale, WHEEL_X_MM)
        self.assertEqual((base_y - float(wheel.attrib['cy'])) / scale, WHEEL_Z_MM)

    def test_tread_reaches_the_measured_height_below_the_standoff_ends(self) -> None:
        view = side_view()
        top = min(float(post.attrib['y']) for post in view.findall(".//rect[@class='fixed']"))
        rim = view.findall(".//circle[@class='rim']")[0]
        bottom = float(rim.attrib['cy']) + float(rim.attrib['r'])
        self.assertEqual((bottom - top) / figures.PIXELS_PER_MM, OVERALL_HEIGHT_MM)

    def test_tread_circle_has_the_measured_diameter(self) -> None:
        rim = side_view().findall(".//circle[@class='rim']")[0]
        self.assertEqual(2 * float(rim.attrib['r']) / figures.PIXELS_PER_MM, TREAD_DIAMETER_MM)

    def test_coordinate_labels_give_the_wheel_position_in_the_base_frame(self) -> None:
        labels = [label.text for label in side_view().iter('text')]
        self.assertIn('x = −17 mm', labels)
        self.assertIn('z = −17.25 mm', labels)

    def test_script_writes_the_repository_include_with_an_ascii_locale(self) -> None:
        written = run_with_an_ascii_locale('component_models_figures.py')
        self.assertEqual(written, {INCLUDE.name: (ROOT / INCLUDE).read_bytes()})

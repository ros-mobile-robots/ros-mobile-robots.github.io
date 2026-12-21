"""Tests of the mesh, origin and winding figures on the Component Models pages."""

from collections import Counter
import json
from pathlib import Path
import re
import struct
import sys
import tempfile
from typing import List
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from board_drawings import Point  # noqa: E402
from board_drawings import Vector3  # noqa: E402
from board_drawings import view_from_behind  # noqa: E402
import extract_standoff_mesh as extraction  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
import mesh_figures as figures  # noqa: E402

INCLUDES = [f'component-models-{name}.html' for name in ('mesh', 'origin', 'winding')]
FAR_AWAY = extraction.Face(extraction.Corner(90.0, 0.0, 6.0), extraction.Corner(91.0, 0.0, 6.0),
                           extraction.Corner(90.0, 1.0, 6.0))
UNDER_THE_STANDOFF = extraction.Face(*(corner._replace(x=10.0 + index, y=-14.0, z=4.0)
                                       for index, corner in enumerate(FAR_AWAY)))
STANDOFF_TRIANGLES = 212  # counted in the package's STL file
SCANNER_ORIGIN_HEIGHT_MM = 29.85  # provenance/rplidar_a2.md, Frame


def binary_stl(faces: List[extraction.Face]) -> bytes:
    """Return a binary STL file in metres with faces given in millimetres."""
    records = [struct.pack('<12fH', 0, 0, 0,
                           *(value / 1000 for corner in face for value in corner), 0)
               for face in faces]
    return bytes(80) + struct.pack('<I', len(faces)) + b''.join(records)


def checkout_in(folder: Path, stl: bytes, version: str) -> Path:
    """Write a checkout of the package with one STL file and a version element."""
    path = folder / 'checkout' / extraction.STL_FILE
    path.parent.mkdir(parents=True)
    path.write_bytes(stl)
    (folder / 'checkout' / 'package.xml').write_text(f'<package>{version}</package>')
    return folder / 'checkout'


def panels(figure: str) -> List[ElementTree.Element]:
    """Return a figure's drawings from left to right."""
    return list(ElementTree.fromstring(figure).iter('svg'))


def depth_below_the_plates_upper_face(drawing: ElementTree.Element) -> float:
    """Return how far the drawn scanner reaches below the plate's upper face, in SVG units."""
    plate = drawing.findall(".//rect[@class='plate']")[0]
    parts = drawing.findall(".//rect[@class='part']")
    bottom = max(float(part.attrib['y']) + float(part.attrib['height']) for part in parts)
    return bottom - float(plate.attrib['y'])


class StandoffTest(unittest.TestCase):
    """The drawn triangles are one closed standoff from the package's file."""

    def test_surface_is_closed_and_has_the_triangles_of_the_file(self) -> None:
        """Count the triangles and look for the reverse of each edge."""
        self.assertEqual(len(figures.standoff_faces()), STANDOFF_TRIANGLES)
        edges: Counter = Counter()
        for face in figures.standoff_faces():
            edges.update(zip(face, face[1:] + face[:1]))
        self.assertTrue(all(edges[(end, start)] == count
                            for (start, end), count in edges.items()))

    def test_flat_side_has_two_triangles(self) -> None:
        """Count the triangles in the plane of the marked one, between the chamfers."""
        plane_y = figures.MARKED_FACE.first.y
        side = [face for face in figures.standoff_faces()
                if all(corner.y == plane_y for corner in face)]
        self.assertEqual(len(side), 2)

    def test_marked_triangle_is_one_of_the_file(self) -> None:
        """Compare corners and winding with the data."""
        first, second, third = figures.MARKED_FACE
        turns = {(first, second, third), (second, third, first), (third, first, second)}
        self.assertEqual(len(turns & {tuple(face) for face in figures.standoff_faces()}), 1)

    def test_caption_gives_the_number_of_triangles(self) -> None:
        """Compare the caption with the data."""
        caption = ElementTree.fromstring(figures.mesh_figure()).findall('figcaption')[0]
        self.assertIn(f'the {STANDOFF_TRIANGLES} triangles', ''.join(caption.itertext()))

    def test_marked_triangle_is_drawn_once_in_each_view_that_shows_it(self) -> None:
        """Count the marked triangle from the side and from above."""
        side, above = panels(figures.mesh_figure())
        self.assertEqual(len(side.findall("path[@class='marked']")), 1)
        self.assertEqual(len(above.findall("path[@class='marked']")), 0)

    def test_outside_is_drawn_over_the_inside_of_the_hole(self) -> None:
        """Check the order of the visible triangles from above."""
        view = view_from_behind(1, Point(0, 0), azimuth=90, elevation=90)
        layers = [figures.layer_of(face) for face in figures.visible_faces(view)]
        self.assertEqual(layers, sorted(layers))
        self.assertEqual(set(layers), {figures.Layer.HOLE_BOTTOM, figures.Layer.OUTSIDE})


class ExtractionTest(unittest.TestCase):
    """The extraction keeps the standoff's triangles as the file has them."""

    def setUp(self) -> None:
        """Take the standoff's triangles from the data."""
        self.faces = [extraction.Face(*(extraction.Corner(*corner) for corner in face))
                      for face in figures.standoff_faces()]

    def test_only_the_standoff_is_taken_from_a_file(self) -> None:
        """Extract from a file with a triangle elsewhere and one under the standoff."""
        with tempfile.TemporaryDirectory() as folder:
            stl = Path(folder) / 'base.stl'
            stl.write_bytes(binary_stl([FAR_AWAY, *self.faces, UNDER_THE_STANDOFF]))
            self.assertEqual(extraction.standoff_faces(extraction.read_stl(stl)), self.faces)

    def test_data_names_the_version_of_the_checkout(self) -> None:
        """Write the data from a checkout with another version and look at its source."""
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / 'standoff.json'
            count = extraction.write_standoff(
                checkout_in(Path(folder), binary_stl(self.faces), '<version>9.8.7</version>'),
                target)
            self.assertEqual(count, STANDOFF_TRIANGLES)
            source = json.loads(target.read_text())['source']
            self.assertIn('robot_component_models 9.8.7,', source)

    def test_unusable_checkout_raises_a_value_error_and_keeps_the_old_data(self) -> None:
        """Try an empty, a cut off and a foreign STL file, and a package without a version."""
        whole, version = binary_stl(self.faces), '<version>1.1.0</version>'
        for name, stl, package in (('empty file', b'', version), ('no header', whole[:3], version),
                                   ('cut off', whole[:-5], version),
                                   ('no standoff', binary_stl([FAR_AWAY]), version),
                                   ('no version', whole, '<!-- <version>1.1.0</version> -->')):
            with self.subTest(name), tempfile.TemporaryDirectory() as folder:
                target = Path(folder) / 'standoff.json'
                target.write_text('old data')
                with self.assertRaises(ValueError):
                    extraction.write_standoff(checkout_in(Path(folder), stl, package), target)
                self.assertEqual(target.read_text(), 'old data')

    def test_indexed_triangles_give_the_same_corners_in_the_same_order(self) -> None:
        """Put the triangles together again from the list of corners."""
        mesh = extraction.indexed(self.faces)
        restored = [extraction.Face(*(mesh.corners[index] for index in face))
                    for face in mesh.faces]
        self.assertEqual(restored, self.faces)


class OriginFigureTest(unittest.TestCase):
    """The scanner stands on its plate only with the visual's origin."""

    def test_scanner_sinks_in_by_the_height_of_its_origin_without_an_offset(self) -> None:
        """Measure the scanner's bottom below the plate's upper face."""
        depth = depth_below_the_plates_upper_face(panels(figures.origin_figure())[0])
        self.assertAlmostEqual(depth, figures.SCANNER_SCALE * SCANNER_ORIGIN_HEIGHT_MM)

    def test_scanner_stands_on_the_plate_with_the_offset(self) -> None:
        """Measure the scanner's bottom at the plate's upper face."""
        depth = depth_below_the_plates_upper_face(panels(figures.origin_figure())[1])
        self.assertAlmostEqual(depth, 0.0)

    def test_raised_scanner_has_the_offset_of_the_readmes_example_in_metres(self) -> None:
        """Look for the origin element under the second drawing only."""
        sunk, raised = ([text.text for text in panel.iter('text')]
                        for panel in panels(figures.origin_figure()))
        self.assertIn('<origin xyz="0 0 0.02985"/>', raised)
        self.assertIn('no <origin> in the visual', sunk)


class WindingFigureTest(unittest.TestCase):
    """The arrows turn the way that the corners run."""

    def test_front_runs_counterclockwise_and_the_back_clockwise(self) -> None:
        """Compare each arrow's direction in SVG with the label below it."""
        for panel, side, sweep in zip(
                panels(figures.winding_figure()), ('front', 'back'), '01', strict=True):
            with self.subTest(side=side):
                arrow = panel.findall("path[@class='arrow']")[0].attrib['d']
                turn = re.search(r'A26 26 0 1 (\d) ', arrow)
                assert turn is not None
                self.assertEqual(turn[1], sweep)
                self.assertTrue(any((text.text or '').endswith(f': the {side}')
                                    for text in panel.iter('text')))

    def test_corners_in_reverse_order_run_the_other_way(self) -> None:
        """Compare a triangle with itself read backwards."""
        corners = [Point(0, 9), Point(9, 9), Point(0, 0)]
        self.assertTrue(figures.runs_counterclockwise(corners))
        self.assertFalse(figures.runs_counterclockwise(corners[::-1]))


class CentredViewTest(unittest.TestCase):
    """A view can be moved to put a position in the middle."""

    def test_position_is_drawn_where_the_views_origin_was(self) -> None:
        """Project the position with the moved view."""
        middle, position = Point(84, 150), Vector3(1, 2, 3)
        view = figures.centred(view_from_behind(21, middle, azimuth=105, elevation=35), position)
        drawn = view.project(position)
        self.assertAlmostEqual(drawn.x, middle.x)
        self.assertAlmostEqual(drawn.y, middle.y)


class MeshIncludesTest(unittest.TestCase):
    """The repository holds the script's present output."""

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        """Compare the complete output with the repository's includes."""
        written = run_with_an_ascii_locale('mesh_figures.py')
        self.assertEqual(written, {name: (ROOT / 'includes' / name).read_bytes()
                                   for name in INCLUDES})


if __name__ == '__main__':
    unittest.main()

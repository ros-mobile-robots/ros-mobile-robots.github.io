"""Tests of the mesh, origin and winding figures on the Component Models pages."""

from collections import Counter
from pathlib import Path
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
import extract_standoff_mesh as extraction  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
import mesh_figures as figures  # noqa: E402

INCLUDES = [f'component-models-{name}.html' for name in ('mesh', 'origin', 'winding')]
FAR_AWAY = ((90.0, 0.0, 6.0), (91.0, 0.0, 6.0), (90.0, 1.0, 6.0))
SCANNER_ORIGIN_HEIGHT_MM = 29.85  # provenance/rplidar_a2.md, Frame


def binary_stl(faces: List[extraction.Face]) -> bytes:
    """Return a binary STL file in metres with faces given in millimetres."""
    records = [struct.pack('<12fH', 0, 0, 0,
                           *(value / 1000 for corner in face for value in corner), 0)
               for face in faces]
    return bytes(80) + struct.pack('<I', len(faces)) + b''.join(records)


def lowest_edge(panel: str) -> float:
    """Return how far below the plate's upper face the drawn scanner reaches, in SVG units."""
    drawing = ElementTree.fromstring(panel)
    plate = drawing.findall(".//rect[@class='plate']")[0]
    parts = drawing.findall(".//rect[@class='part']")
    bottom = max(float(part.attrib['y']) + float(part.attrib['height']) for part in parts)
    return bottom - float(plate.attrib['y'])


class StandoffTest(unittest.TestCase):
    """The drawn triangles are one closed standoff from the package's file."""

    def test_surface_is_closed(self) -> None:
        """Look for the reverse of each edge."""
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
        self.assertIn(f'the {len(figures.standoff_faces())} triangles', figures.mesh_figure())

    def test_extraction_takes_only_the_standoff_from_a_file(self) -> None:
        """Extract from a file that holds the standoff and a triangle elsewhere."""
        faces = [tuple(tuple(corner) for corner in face) for face in figures.standoff_faces()]
        with tempfile.TemporaryDirectory() as folder:
            stl = Path(folder) / 'base.stl'
            stl.write_bytes(binary_stl([FAR_AWAY, *faces]))
            self.assertEqual(extraction.standoff_faces(extraction.read_stl(stl)), faces)


class OriginFigureTest(unittest.TestCase):
    """The scanner stands on its plate only with the visual's origin."""

    def test_scanner_sinks_in_by_the_height_of_its_origin_without_an_offset(self) -> None:
        """Measure the scanner's bottom below the plate's upper face."""
        depth = lowest_edge(figures.origin_panel('sunk', '', 0.0, ''))
        self.assertAlmostEqual(depth, figures.SCANNER_SCALE * SCANNER_ORIGIN_HEIGHT_MM)

    def test_scanner_stands_on_the_plate_with_the_offset(self) -> None:
        """Measure the scanner's bottom at the plate's upper face."""
        depth = lowest_edge(figures.origin_panel('raised', '', SCANNER_ORIGIN_HEIGHT_MM, ''))
        self.assertAlmostEqual(depth, 0.0)

    def test_offset_is_written_in_metres(self) -> None:
        """Look for the origin element of the README's example."""
        figure = ElementTree.fromstring(figures.origin_figure())
        texts = [''.join(text.itertext()) for text in figure.iter('text')]
        self.assertIn('<origin xyz="0 0 0.02985"/>', texts)


class ViewTest(unittest.TestCase):
    """The views of the standoff show the direction that they name."""

    def test_view_from_above_shows_faces_that_point_up(self) -> None:
        """Compare up and down as seen from above."""
        view = figures.view_from(-90, 90, 1, Point(0, 0))
        self.assertGreater(view.toward_viewer(Vector3(0, 0, 1)), 0.99)

    def test_centred_puts_a_position_where_the_origin_was(self) -> None:
        """Project the position with the moved view."""
        view = figures.centred(figures.view_from(-75, 35, 21, Point(84, 150)), Vector3(1, 2, 3))
        drawn = view.project(Vector3(1, 2, 3))
        self.assertAlmostEqual(drawn.x, 84)
        self.assertAlmostEqual(drawn.y, 150)


class MeshIncludesTest(unittest.TestCase):
    """The repository holds the script's present output."""

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        """Compare the complete output with the repository's includes."""
        written = run_with_an_ascii_locale('mesh_figures.py')
        self.assertEqual(written, {name: (ROOT / 'includes' / name).read_bytes()
                                   for name in INCLUDES})


if __name__ == '__main__':
    unittest.main()

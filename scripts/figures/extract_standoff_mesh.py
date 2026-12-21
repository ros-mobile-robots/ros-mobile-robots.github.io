"""Write one brass standoff of the 25 mm caster's STL file as data for mesh_figures.py.

Usage, from the repository root, with a checkout of robot_component_models at the version that
component_models_src_url in mkdocs.yml names:

    python3 scripts/figures/extract_standoff_mesh.py CHECKOUT
"""

import json
from pathlib import Path
import struct
import sys
from typing import List
from typing import NamedTuple
from xml.etree import ElementTree


class Corner(NamedTuple):
    """A corner of a triangle, in millimetres."""

    x: float
    y: float
    z: float


class Face(NamedTuple):
    """A triangle with its corners in the order of the file."""

    first: Corner
    second: Corner
    third: Corner


STL_FILE = 'meshes/swivel_caster_25mm/swivel_caster_25mm_base.stl'
DATA_FILE = Path('scripts/figures/data/caster-standoff-mesh.json')
STL_COUNT_OFFSET = 80
STL_FACE = struct.Struct('<12fH')
STANDOFF = Corner(10.75, -14.75, 5.0)  # the middle of its lower end, at the caster's front right
REACH = 3.0  # farther than the standoff's edges, nearer than its neighbours
ROUNDING = 0.001


def read_stl(path: Path) -> List[Face]:
    """Return the triangles of a binary STL file in metres, with corners in millimetres."""
    data = path.read_bytes()
    records = data[STL_COUNT_OFFSET + 4:]
    count = int.from_bytes(data[STL_COUNT_OFFSET:STL_COUNT_OFFSET + 4], 'little')
    if not records or len(records) != count * STL_FACE.size:
        raise ValueError(f'{path} is no binary STL file with {count} triangles')
    return [Face(*(Corner(*(round(1000 * value, 4) for value in values[start:start + 3]))
                   for start in (3, 6, 9)))
            for values in STL_FACE.iter_unpack(records)]


def is_near_standoff(corner: Corner) -> bool:
    """Return whether a corner lies around the standoff and not below its lower end."""
    return (abs(corner.x - STANDOFF.x) < REACH and abs(corner.y - STANDOFF.y) < REACH
            and corner.z > STANDOFF.z - ROUNDING)


def standoff_faces(faces: List[Face]) -> List[Face]:
    """Return the standoff's triangles, all of whose corners lie around it."""
    found = [face for face in faces if all(map(is_near_standoff, face))]
    if not found:
        raise ValueError(f'no triangle lies around the standoff at {STANDOFF}')
    return found


class IndexedMesh(NamedTuple):
    """The corners once, and each triangle as three positions in their list."""

    corners: List[Corner]
    faces: List[List[int]]


def indexed(faces: List[Face]) -> IndexedMesh:
    """Return triangles as a list of corners and positions in it."""
    corners = sorted({corner for face in faces for corner in face})
    position = {corner: index for index, corner in enumerate(corners)}
    return IndexedMesh(corners, [[position[corner] for corner in face] for face in faces])


def package_version(checkout: Path) -> str:
    """Return the version in the checkout's package.xml."""
    version = ElementTree.parse(checkout / 'package.xml').getroot().findtext('version')
    if not version:
        raise ValueError(f'{checkout}/package.xml has no version')
    return version


def write_standoff(checkout: Path, target: Path) -> int:
    """Write the standoff of a checkout's STL file, and return its number of triangles."""
    mesh = indexed(standoff_faces(read_stl(checkout / STL_FILE)))
    data = {'source': f'robot_component_models {package_version(checkout)}, {STL_FILE}, the '
                      f'standoff at x = {STANDOFF.x} mm, y = {STANDOFF.y} mm',
            'license': 'BSD-3-Clause, SPDX-FileCopyrightText: 2026 ROS Mobile Robots',
            'corners_mm': mesh.corners, 'faces': mesh.faces}
    target.write_text(json.dumps(data, separators=(',', ':')) + '\n', encoding='utf-8')
    return len(mesh.faces)


def main() -> None:
    """Write the data file from the checkout named on the command line."""
    print(write_standoff(Path(sys.argv[1]), DATA_FILE), 'faces')


if __name__ == '__main__':
    main()

"""Write one brass standoff of the 25 mm caster's STL file as data for mesh_figures.py.

Usage, from the repository root, with a checkout of robot_component_models at the version that
component_models_src_url in mkdocs.yml names:

    python3 scripts/figures/extract_standoff_mesh.py CHECKOUT
"""

import json
from pathlib import Path
import struct
import sys
from typing import Dict
from typing import List
from typing import Set
from typing import Tuple

Corner = Tuple[float, ...]  # x, y and z in millimetres
Face = Tuple[Corner, ...]

STL_FILE = 'meshes/swivel_caster_25mm/swivel_caster_25mm_base.stl'
DATA_FILE = Path('scripts/figures/data/caster-standoff-mesh.json')
STL_HEADER_BYTES = 84
STL_FACE = struct.Struct('<12fH')
MIDDLE = (10.75, -14.75)  # of the standoff at the front right of the caster, x and y
PLATE_TOP = 4.999  # just below the plate's upper face at z = 5 mm
REACH = 3.0  # farther than the standoff's corners, nearer than its neighbours


def read_stl(path: Path) -> List[Face]:
    """Return the faces of a binary STL file in metres, with corners in millimetres."""
    faces = []
    for values in STL_FACE.iter_unpack(path.read_bytes()[STL_HEADER_BYTES:]):
        corners = [values[start:start + 3] for start in (3, 6, 9)]
        faces.append(tuple(tuple(round(1000 * value, 4) for value in corner)
                           for corner in corners))
    return faces


def standoff_faces(faces: List[Face]) -> List[Face]:
    """Return the faces of the standoff around MIDDLE that lie above the plate."""
    def belongs(corner: Corner) -> bool:
        return (abs(corner[0] - MIDDLE[0]) < REACH
                and abs(corner[1] - MIDDLE[1]) < REACH and corner[2] > PLATE_TOP)
    near = [face for face in faces if all(belongs(corner) for corner in face)]
    shell = upper_shell(near)
    return [face for face in near if shell & set(face)]


def upper_shell(faces: List[Face]) -> Set[Corner]:
    """Return the corners that connect to the highest corner through shared corners."""
    reached = {max((corner for face in faces for corner in face), key=lambda corner: corner[2])}
    grown = True
    while grown:
        found = {corner for face in faces if reached & set(face) for corner in face}
        grown = not found <= reached
        reached |= found
    return reached


def indexed(faces: List[Face]) -> Dict[str, List]:
    """Return the corners once and each face as three positions in the list of corners."""
    corners = sorted({corner for face in faces for corner in face})
    position = {corner: index for index, corner in enumerate(corners)}
    return {'corners_mm': [list(corner) for corner in corners],
            'faces': [[position[corner] for corner in face] for face in faces]}


def main() -> None:
    """Read the checkout's STL file and write the standoff."""
    faces = standoff_faces(read_stl(Path(sys.argv[1]) / STL_FILE))
    data = {'source': f'robot_component_models 1.1.0, {STL_FILE}, the standoff at '
                      f'x = {MIDDLE[0]} mm, y = {MIDDLE[1]} mm',
            'license': 'BSD-3-Clause, SPDX-FileCopyrightText: 2026 ROS Mobile Robots',
            **indexed(faces)}
    DATA_FILE.write_text(json.dumps(data, separators=(',', ':')) + '\n', encoding='utf-8')
    print(len(faces), 'faces')


if __name__ == '__main__':
    main()

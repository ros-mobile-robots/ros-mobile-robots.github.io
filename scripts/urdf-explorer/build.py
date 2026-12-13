"""Build the data of the URDF explorer on docs/robot-description.md.

The explorer shows DiffBot's and Remo's frames and compares the appearance, collision shapes
and mass distribution of their parts. This script collects what the page needs from pinned
commits of the robots' repositories:

- docs/resources/urdf-explorer/<robot>.urdf: the robot's xacro file, expanded;
- docs/resources/urdf-explorer/notices/<robot>/: the package notices;
- docs/resources/urdf-explorer/meshes/: the glTF files of the parts that have a model in
  robot_component_models, with the notice files that accompany them there;
- docs/resources/urdf-explorer/manifest.json: where each file comes from, with checksums;
- includes/urdf-explorer.html: the figure's markup, its data, and the tables of all links,
  which are also what the page shows without JavaScript.

The URDF stays the source for links, joints, frames, collision shapes and inertias. Only the
visual meshes are exchanged: VISUALS maps each mesh that a URDF names to the part's glTF file,
which has the same frame. A mesh without an entry is drawn as the link's collision shape.

Run from the repository root, with clones of the three repositories that contain the pinned
commits (pip install -r scripts/urdf-explorer/requirements.txt):

    python3 scripts/urdf-explorer/build.py --diffbot ~/dev/diffbot \
        --remo ~/dev/remo_description --models ~/dev/robot_component_models

The picture that the page shows before the 3D view opens, poster-diffbot.webp in the data
folder, is a screenshot of the explorer's first step and isn't written by this script.

tests/test_urdf_explorer.py checks the generated files against this script's tables.
"""

import argparse
from enum import StrEnum
import gzip
import hashlib
import html
import io
import json
import math
from pathlib import Path
import posixpath
import re
import subprocess
import tarfile
import tempfile
from typing import Dict, List, NamedTuple, Optional, Tuple
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent.parent
DATA_DIR = ROOT / 'docs' / 'resources' / 'urdf-explorer'
INCLUDE = ROOT / 'includes' / 'urdf-explorer.html'
DATA_URL = '/resources/urdf-explorer'
GITHUB = 'https://github.com/ros-mobile-robots'
# The code of the 3D view: its script and the files that the script imports, in VIEWER_DIR. The
# browser fetches them when the reader opens the view, together with the robot's model files.
# The size next to the button counts both. A browser test checks that the view fetches exactly
# these files (tests/browser/test_urdf_explorer_page.py)
VIEWER_DIR = ROOT / 'docs' / 'custom_theme' / 'js'
VIEWER_FILES = (
    'interactive/urdf-explorer-view.js',
    'three-0.170.0/build/three.module.min.js',
    'three-0.170.0/examples/jsm/controls/OrbitControls.js',
    'three-0.170.0/examples/jsm/loaders/GLTFLoader.js',
    'three-0.170.0/examples/jsm/utils/BufferGeometryUtils.js',
    'urdf-loader-0.13.1/URDFLoader.js',
    'urdf-loader-0.13.1/URDFClasses.js',
    'three-0.170.0/examples/jsm/loaders/STLLoader.js',
    'three-0.170.0/examples/jsm/loaders/ColladaLoader.js',
    'three-0.170.0/examples/jsm/loaders/TGALoader.js',
)


class Robot(NamedTuple):
    """Where a robot's model comes from, and the joints of its two drive wheels.

    package_dir is the folder of the description package in the repository, with a slash at
    its end, or empty if the repository is the package.
    """

    name: str
    repository: str
    commit: str
    package_dir: str
    xacro: str
    wheel_joints: Tuple[str, str]


ROBOTS = {
    'diffbot': Robot(
        name='DiffBot',
        repository='diffbot',
        commit='f5f282eed7b6a2b146d40c7d5fd641b8a339a77d',
        package_dir='diffbot_description/',
        xacro='urdf/diffbot.urdf.xacro',
        wheel_joints=('front_left_wheel_joint', 'front_right_wheel_joint'),
    ),
    'remo': Robot(
        name='Remo',
        repository='remo_description',
        commit='0f25d6d2e33ad587e476adfa8139b8cabef38413',  # Version 2.5.0
        package_dir='',
        xacro='urdf/remo.urdf.xacro',
        wheel_joints=('front_left_wheel_joint', 'front_right_wheel_joint'),
    ),
}

# robot_component_models 1.0.0
MODELS_REPOSITORY = 'robot_component_models'
MODELS_COMMIT = 'ab4c05f36979a23eb2be384674333d534634dd8c'
NOMINAL_WHEEL_SIZE = '65 mm'
TIRE_RADIUS = 0.0333  # Metres, from provenance/tt_motor_wheel_65mm.md at MODELS_COMMIT

# The visual meshes that the URDFs name, and the part's glTF file that the explorer draws in
# their place. The glTF files are in metres and in the frame of the mesh they stand for, so the
# explorer applies the visual's origin from the URDF and no scale
DIFFBOT_MESHES = 'package://diffbot_description/meshes'
REMO_MESHES = 'package://remo_description/meshes'
CASTER = 'swivel_caster_30mm/swivel_caster_30mm'
VISUALS = {
    f'{DIFFBOT_MESHES}/components/wheel.stl': 'tt_motor_wheel_65mm/tt_motor_wheel_65mm.glb',
    f'{DIFFBOT_MESHES}/diffbot/caster_base.stl': f'{CASTER}_base.glb',
    f'{DIFFBOT_MESHES}/diffbot/caster_wheel_support.stl': f'{CASTER}_wheel_support.glb',
    f'{DIFFBOT_MESHES}/diffbot/caster_wheel.stl': f'{CASTER}_wheel.glb',
    f'{DIFFBOT_MESHES}/sensors/rplidar-a2.stl': 'rplidar_a2/rplidar_a2.glb',
    f'{REMO_MESHES}/components/wheel.stl': 'tt_motor_wheel_65mm/tt_motor_wheel_65mm.glb',
    f'{REMO_MESHES}/sensors/rplidar-a2.stl': 'rplidar_a2/rplidar_a2.glb',
    f'{REMO_MESHES}/components/raspberry_pi_4B.stl': 'raspberry_pi_4b/raspberry_pi_4b.glb',
    f'{REMO_MESHES}/components/breadboard_400_point.stl': (
        'breadboard_400_point/breadboard_400_point.glb'
    ),
    f'{REMO_MESHES}/components/teensy_4-0.stl': 'teensy_4_0/teensy_4_0.glb',
    f'{REMO_MESHES}/sensors/raspi_cam_v2_IMX219.stl': (
        'raspberry_pi_camera_v2/raspberry_pi_camera_v2.glb'
    ),
}
# The parts' names for the tables, by glTF file
PART_NAMES = {
    'tt_motor_wheel_65mm/tt_motor_wheel_65mm.glb': f'{NOMINAL_WHEEL_SIZE} wheel',
    f'{CASTER}_base.glb': 'swivel caster, base',
    f'{CASTER}_wheel_support.glb': 'swivel caster, fork',
    f'{CASTER}_wheel.glb': 'swivel caster, wheel',
    'rplidar_a2/rplidar_a2.glb': 'laser scanner',
    'raspberry_pi_4b/raspberry_pi_4b.glb': 'Raspberry Pi 4 B',
    'breadboard_400_point/breadboard_400_point.glb': 'breadboard',
    'teensy_4_0/teensy_4_0.glb': 'Teensy 4.0',
    'raspberry_pi_camera_v2/raspberry_pi_camera_v2.glb': 'camera module',
}

STAND_IN = 'simple shape (the collision shape)'
SELECTED_WHEEL = 'front_left_wheel'
WHEEL_CONTROL = 'Turn the drive wheels'
COLLISION_TITLE = 'What collides'
LINK_LABELS = {
    'frame': 'Frame',
    'axes': 'Link axes',
    'joint': 'Joint',
    'visual': 'Explorer visual',
    'collision': 'Collision shape',
    'mass': 'Mass',
    'center': 'Center of mass',
    'inertia': 'Inertia',
    'moments': 'Moments about inertial x, y, z (ixx, iyy, izz) in kg m²',
    'sides': 'Box sides along inertial x × y × z',
}


class Layer(StrEnum):
    """The layers the explorer draws, also used to identify each step by its main layer."""

    VISUAL = 'visual'
    COLLISION = 'collision'
    INERTIA = 'inertia'
    COM = 'com'
    FRAMES = 'frames'


class LayerControl(NamedTuple):
    """A layer and the label of its checkbox."""

    layer: Layer
    label: str


LAYERS = [
    LayerControl(Layer.VISUAL, 'Visual shapes'),
    LayerControl(Layer.COLLISION, 'Collision shapes'),
    LayerControl(Layer.INERTIA, 'Inertia boxes'),
    LayerControl(Layer.COM, 'Centers of mass'),
    LayerControl(Layer.FRAMES, 'Frames'),
]


class Step(NamedTuple):
    """A step's button, explanation, visible layers and initial selection."""

    layer: Layer
    title: str
    text: str
    layers: Tuple[Layer, ...]
    select: Optional[str]


STEPS = [
    Step(
        Layer.VISUAL,
        'What you see',
        'Select the left drive wheel and look at the raised blocks on the tire. '
        'RViz would draw the mesh named in the URDF. The explorer uses a replacement mesh '
        'for the wheel.',
        (Layer.VISUAL,), None,
    ),
    Step(
        Layer.COLLISION,
        COLLISION_TITLE,
        'Compare the treaded tire with the orange <b>collision sphere</b>. The simulator checks '
        'the sphere for contact. On flat ground the sphere touches at one point directly '
        'below the hub, in the center plane of the upright wheel.',
        (Layer.VISUAL, Layer.COLLISION), SELECTED_WHEEL,
    ),
    Step(
        Layer.INERTIA,
        'Where the mass is',
        f'Compare the uniform box with the sphere you saw in <b>{COLLISION_TITLE}</b>. '
        'The box has the same mass and inertia as the wheel. The dot marks the center of mass. '
        'The box sides follow the axes of the inertial frame, the coordinate system for '
        'the moments of inertia. '
        'Each moment describes how strongly the wheel resists a change in rotation. '
        'A 90° rotation about wheel x puts inertial z along negative wheel y. '
        'The wheel turns about y, so the axle moment is '
        f'<a href="{GITHUB}/diffbot/blob/{ROBOTS["diffbot"].commit}/diffbot_description/'
        'urdf/include/common_macros.urdf.xacro#L285-L292"><code>izz</code> on DiffBot</a> '
        f'and <a href="{GITHUB}/remo_description/blob/{ROBOTS["remo"].commit}/urdf/include/'
        'common_macros.urdf.xacro#L263-L270"><code>izz</code> on Remo</a>.',
        (Layer.VISUAL, Layer.INERTIA, Layer.COM), SELECTED_WHEEL,
    ),
    Step(
        Layer.FRAMES,
        'Frames',
        f'Select the left drive wheel. Move <b>{WHEEL_CONTROL}</b> from 0° to +90°. '
        "The wheel's x axis turns from forward to down. "
        'The base frames stay fixed with x forward, y left and z up.',
        (Layer.VISUAL, Layer.FRAMES), SELECTED_WHEEL,
    ),
]


class Vector(NamedTuple):
    """Three components in x, y, z order in a frame."""

    x: float
    y: float
    z: float


class CameraView(NamedTuple):
    """A camera button and its position in the footprint frame, in metres."""

    label: str
    view_id: str
    position: Vector


CAMERA_TARGET = Vector(-0.02, 0, 0.065)
# The first view opens with the poster's front-left perspective. Side looks from the right.
# Top sits just behind the target so forward points up and left stays left on screen.
VIEWS = [
    CameraView('3D', '3d', Vector(0.26, 0.28, 0.21)),
    CameraView('Front', 'front', Vector(0.46, 0, 0.09)),
    CameraView('Side', 'side', Vector(0, -0.46, 0.09)),
    CameraView('Top', 'top', Vector(CAMERA_TARGET.x - 0.0001, CAMERA_TARGET.y, 0.52)),
]


class Link(NamedTuple):
    """A link's table cells and the dimensions used to draw its inertia."""

    name: str
    parent: str
    joint: str
    mass: str
    visual: str
    collision: str
    box: Optional[Vector]


class PreparedRobot(NamedTuple):
    """The expanded robot and values shared by the manifest, tables and view."""

    urdf: str
    visuals: Dict[str, Optional[str]]
    links: List[Link]
    axle_midpoint: Vector
    base_height: float

    @property
    def meshes(self) -> set[str]:
        """Return the distinct model paths that this robot needs."""
        return {file for file in self.visuals.values() if file}


def git_bytes(repository: Path, spec: str) -> bytes:
    """Return a file's content at a commit (spec is commit:path)."""
    command = ['git', '-C', str(repository), 'show', spec]
    return subprocess.run(command, check=True, capture_output=True).stdout


def git_commit(repository: Path, ref: str) -> str:
    """Return the full commit ID, peeling an annotated tag if necessary."""
    command = ['git', '-C', str(repository), 'rev-parse', '--verify', f'{ref}^{{commit}}']
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout.strip()


def copy_robot_notices(repository: Path, key: str, robot: Robot) -> List[str]:
    """Copy the package notices and return their paths relative to the manifest."""
    sources = {'LICENSE': 'LICENSE'}
    if key == 'remo':
        sources['acknowledgements.txt'] = (
            'open-source-license-acknowledgements-and-third-party-copyrights.md'
        )
    folder = DATA_DIR / 'notices' / key
    folder.mkdir(parents=True, exist_ok=True)
    for name, source in sources.items():
        data = git_bytes(repository, f'{robot.commit}:{robot.package_dir}{source}')
        (folder / name).write_bytes(data)
    return [(folder / name).relative_to(DATA_DIR).as_posix() for name in sources]


def expand_xacro(repository: Path, robot: Robot) -> str:
    """Return the robot's URDF: its xacro file at the pinned commit, expanded."""
    import xacro  # Imported here, so the tests can use this module's tables without xacro

    prefix = robot.package_dir
    command = ['git', '-C', str(repository), 'archive', robot.commit]
    command += [f'{prefix}urdf', f'{prefix}config']
    archive = subprocess.run(command, check=True, capture_output=True).stdout
    with tempfile.TemporaryDirectory() as folder:
        tarfile.open(fileobj=io.BytesIO(archive)).extractall(folder, filter='data')
        package = Path(folder) / prefix
        # The xacro files find their package with $(find ...), which needs a ROS installation.
        # The package is this folder
        for path in (package / 'urdf').rglob('*.xacro'):
            text = path.read_text(encoding='utf-8')
            text = text.replace('$(find ${package_name})', str(package))
            path.write_text(text, encoding='utf-8')
        document = xacro.process_file(str(package / robot.xacro))
    # Without the XML comments: the explorer reads elements only, and xacro's own header comment
    # names the temporary folder, which changes from run to run
    urdf = re.sub(r'<!--.*?-->', '', document.toprettyxml(indent='  '), flags=re.DOTALL)
    return '\n'.join(line for line in urdf.splitlines() if line.strip()) + '\n'


def mesh_uri(filename: str) -> str:
    """Return a mesh's package:// URI without . and .. segments."""
    scheme, rest = filename.split('://', 1)
    return f'{scheme}://{posixpath.normpath(rest)}'


def child(element: ET.Element, tag: str) -> ET.Element:
    """Return an element's child with this tag, which the URDF must have."""
    found = element.find(tag)
    if found is None:
        raise ValueError(f'<{element.tag}> without <{tag}>')
    return found


def attribute(element: ET.Element, name: str) -> str:
    """Return an element's attribute, which the URDF must have."""
    value = element.get(name)
    if value is None:
        raise ValueError(f'<{element.tag}> without {name}')
    return value


def millimetres(metres: float) -> str:
    """Return a length in mm, without trailing zeros."""
    return f'{metres * 1000:g}'


def shape_text(element: ET.Element) -> str:
    """Describe the geometry of a visual or collision element in words, with sizes in mm."""
    shape = child(element, 'geometry')[0]
    if shape.tag == 'box':
        sides = [millimetres(float(side)) for side in attribute(shape, 'size').split()]
        return 'box ' + ' × '.join(sides) + ' mm'
    if shape.tag == 'sphere':
        radius = millimetres(float(attribute(shape, 'radius')))
        return f'sphere, radius {radius} mm'
    if shape.tag == 'cylinder':
        radius = millimetres(float(attribute(shape, 'radius')))
        length = millimetres(float(attribute(shape, 'length')))
        return f'cylinder, radius {radius} mm, length {length} mm'
    return 'mesh'


def visual_text(visual: Optional[ET.Element]) -> str:
    """Say what the explorer draws for a link's visual: a part's model or a shape.

    A mesh without a model is drawn as the link's collision shape, which STAND_IN says.
    """
    if visual is None:
        return 'none'
    shape = child(visual, 'geometry')[0]
    if shape.tag != 'mesh':
        return shape_text(visual)
    model = VISUALS.get(mesh_uri(attribute(shape, 'filename')))
    return f'model: {PART_NAMES[model]}' if model else STAND_IN


def check_mass(where: str, mass: float) -> None:
    """Require a positive finite mass in kg for a physical link."""
    if not math.isfinite(mass) or mass <= 0:
        raise ValueError(f'{where}: expected a positive finite mass, got {mass} kg')


def check_products(where: str, tensor: ET.Element) -> None:
    """Require products of inertia strictly below the threshold in absolute value."""
    for name in ('ixy', 'ixz', 'iyz'):
        product = float(tensor.get(name, '0'))
        if not abs(product) < 1e-12:
            raise ValueError(f'{where}: |{name}| must be below 1e-12 kg m², got {product}')


def check_moments(where: str, moments: Vector) -> None:
    """Require positive principal moments that satisfy the triangle inequality."""
    if not all(math.isfinite(moment) and moment > 0 for moment in moments):
        raise ValueError(f'{where}: expected positive finite moments, got {moments} kg m²')
    small, middle, large = sorted(moments)
    if large > (small + middle) * (1 + 1e-9):
        raise ValueError(f'{where}: moments violate the triangle inequality: {moments} kg m²')


def inertia_box(where: str, mass: float, tensor: ET.Element) -> Vector:
    """Invert Ixx = m (y² + z²) / 12 and its permutations for a uniform box."""
    moments = Vector(*(float(attribute(tensor, name)) for name in ('ixx', 'iyy', 'izz')))
    check_mass(where, mass)
    check_products(where, tensor)
    check_moments(where, moments)

    def side(first: float, second: float, opposite: float) -> float:
        """Clamp roundoff at the triangle boundary before taking the square root."""
        return math.sqrt(max(6 * (first + second - opposite) / mass, 0))

    ixx, iyy, izz = moments
    return Vector(side(iyy, izz, ixx), side(ixx, izz, iyy), side(ixx, iyy, izz))


def link_row(robot: str, link: ET.Element, joint: Optional[ET.Element]) -> Link:
    """Describe one link for the table and the selected link panel."""
    name = attribute(link, 'name')
    parent = 'none: the root' if joint is None else attribute(child(joint, 'parent'), 'link')
    collision = link.find('collision')
    inertial = link.find('inertial')
    mass = 'none'
    box = None
    if inertial is not None:
        kilograms = float(attribute(child(inertial, 'mass'), 'value'))
        mass = f'{kilograms * 1000:g} g'
        box = inertia_box(f'{robot}, {name}', kilograms, child(inertial, 'inertia'))
    return Link(
        name=name,
        parent=parent,
        joint='' if joint is None else attribute(joint, 'type'),
        mass=mass,
        visual=visual_text(link.find('visual')),
        collision='none' if collision is None else shape_text(collision),
        box=box,
    )


def footprint_position(name: str, joints: Dict[str, ET.Element]) -> Vector:
    """Follow an aligned chain from a drive hub or base_link to base_footprint at rest."""
    position = Vector(0, 0, 0)
    visited = set()
    while name != 'base_footprint':
        if name in visited or name not in joints:
            raise ValueError(f'{name}: no path to base_footprint')
        visited.add(name)
        joint = joints[name]
        origin = child(joint, 'origin')
        # Both robots have aligned axes on these paths. A rotated parent would require
        # rotating the child offset before adding the translation.
        if any(float(angle) != 0 for angle in origin.get('rpy', '0 0 0').split()):
            raise ValueError(f'{name}: expected axes aligned with base_footprint at rest')
        offset = Vector(*(float(value) for value in attribute(origin, 'xyz').split()))
        position = Vector(position.x + offset.x, position.y + offset.y, position.z + offset.z)
        name = attribute(child(joint, 'parent'), 'link')
    return position


def axle_midpoint(robot: Robot, joints: Dict[str, ET.Element]) -> Vector:
    """Find the point halfway between the drive hubs in the footprint frame."""
    children = {attribute(joint, 'name'): name for name, joint in joints.items()}
    left, right = (footprint_position(children[name], joints) for name in robot.wheel_joints)
    return Vector((left.x + right.x) / 2, (left.y + right.y) / 2, (left.z + right.z) / 2)


def axle_text(robot: Robot, prepared: PreparedRobot) -> str:
    """Describe the axle midpoint and base height in the footprint frame."""
    midpoint = prepared.axle_midpoint
    return (
        f"In {robot.name}'s model, the midpoint between the two drive wheels is "
        f'{millimetres(midpoint.x)} mm ahead of base_footprint, '
        f'{millimetres(midpoint.y)} mm to its left and '
        f'{millimetres(midpoint.z)} mm above the ground. '
        f'base_link is {millimetres(prepared.base_height)} mm above the ground.'
    )


def prepare_robot(robot: Robot, urdf: str) -> PreparedRobot:
    """Collect the lesson values and mesh paths from one expanded URDF."""
    root = ET.fromstring(urdf)
    joints = {attribute(child(joint, 'child'), 'link'): joint for joint in root.findall('joint')}
    links = [
        link_row(robot.name, link, joints.get(attribute(link, 'name')))
        for link in root.findall('link')
    ]
    uris = {mesh_uri(attribute(mesh, 'filename')) for mesh in root.iter('mesh')}
    visuals = {uri: VISUALS.get(uri) for uri in sorted(uris)}
    base = footprint_position('base_link', joints)
    return PreparedRobot(urdf, visuals, links, axle_midpoint(robot, joints), base.z)


def transfer_bytes(data: bytes) -> int:
    """Return about how many bytes the site sends for a file.

    The site's host, GitHub Pages, sends the scripts, the URDF files and the glTF files
    compressed with gzip. Its sizes are within 2 % of this function's for the explorer's files
    (compared with curl on a pull request's preview).
    """
    return len(gzip.compress(data, compresslevel=6, mtime=0))


def viewer_bytes() -> int:
    """Return about how many bytes the site sends for the 3D view's code."""
    return sum(transfer_bytes((VIEWER_DIR / file).read_bytes()) for file in VIEWER_FILES)


def megabytes(size: int) -> str:
    """Return a size in MB with one decimal."""
    return f'{size / 1e6:.1f} MB'


def sha256(data: bytes) -> str:
    """Return the SHA-256 checksum of some bytes."""
    return hashlib.sha256(data).hexdigest()


def table(name: str, rows: List[Link]) -> str:
    """Return the HTML table of a robot's links."""
    columns = ['Link', 'Parent link']
    columns.extend(LINK_LABELS[key] for key in ('joint', 'mass', 'visual', 'collision'))
    head = ''.join(f'<th scope="col">{column}</th>' for column in columns)
    body = ''
    for row in rows:
        cells = (row.parent, row.joint, row.mass, row.visual, row.collision)
        body += f'<tr><th scope="row"><code>{html.escape(row.name)}</code></th>'
        body += ''.join(f'<td>{html.escape(cell)}</td>' for cell in cells) + '</tr>'
    return (
        f'<div class="ix-table-scroll" tabindex="0" role="region" aria-label="{name} links">'
        f'<table class="ix-table"><caption>{name}: {len(rows)} links</caption>'
        f'<thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'
    )


def view_buttons() -> str:
    """Return the camera buttons: four views, turning, zooming and enlarging."""
    buttons = ''.join(
        f'<button type="button" data-view="{view.view_id}" '
        f'aria-pressed="{str(index == 0).lower()}">'
        f'{view.label}</button>'
        for index, view in enumerate(VIEWS)
    )
    return (
        f'<div class="ix-viewbar" role="group" aria-label="Camera">{buttons}'
        '<button type="button" data-turn="-1" aria-label="Turn the view to the left">⟲</button>'
        '<button type="button" data-turn="1" aria-label="Turn the view to the right">⟳</button>'
        '<button type="button" data-zoom="1" aria-label="Zoom in">+</button>'
        '<button type="button" data-zoom="-1" aria-label="Zoom out">−</button>'
        '<button type="button" class="ix-enlarge">Enlarge</button></div>'
    )


def robot_data(key: str, prepared: PreparedRobot) -> dict[str, object]:
    """Return one robot's fixed lesson data for the browser."""
    robot = ROBOTS[key]
    return {
        'name': robot.name,
        'urdf': f'{key}.urdf',
        'wheelJoints': robot.wheel_joints,
        'visuals': {
            uri: posixpath.basename(file) if file else None
            for uri, file in prepared.visuals.items()
        },
        'source': f'{robot.repository} at {robot.commit[:7]}',
        'derived': axle_text(robot, prepared),
        'links': {
            link.name: {
                'visual': link.visual, 'collision': link.collision,
                'mass': link.mass, 'box': link.box,
            }
            for link in prepared.links
        },
    }


def model_notes(robots: Dict[str, PreparedRobot], models_commit: str) -> str:
    """Identify the snapshots, the visual replacements and the drive wheels' ground clearance."""
    sources = ' and '.join(
        f'<a href="{GITHUB}/{robot.repository}/tree/{robot.commit}">{robot.name} at '
        f'<code>{robot.commit[:7]}</code></a>'
        for robot in ROBOTS.values()
    )
    models = f'{GITHUB}/{MODELS_REPOSITORY}'
    tire = f'{models}/blob/{models_commit}/provenance/tt_motor_wheel_65mm.md#frame'
    diffbot_height = robots['diffbot'].axle_midpoint.z
    remo_height = robots['remo'].axle_midpoint.z
    caster = next(link for link in robots['remo'].links if link.name == 'rear_caster_wheel_link')
    return (
        f'<p class="ix-model-note"><b>URDF snapshots:</b> {sources} supply the frames, joints, '
        'collision shapes, masses, centers of mass and moments of inertia. The explorer '
        'moves joints without simulating forces.</p>\n'
        '<p class="ix-model-note"><b>Explorer visuals:</b> The explorer replaces each URDF '
        f'mesh with a part from <a href="{models}/tree/{models_commit}">'
        f'<code>{MODELS_REPOSITORY}</code></a> when available. These parts use binary glTF '
        'files (GLB). For other meshes the explorer draws the collision shape in gray. '
        'Remo’s rear caster wheel uses its URDF visual '
        f'directly ({caster.visual}).</p>\n'
        f'<p class="ix-model-note"><b>Drive wheels:</b> The {NOMINAL_WHEEL_SIZE} name is nominal. '
        f'The <a href="{tire}">displayed tire</a> is {millimetres(2 * TIRE_RADIUS)} mm across. '
        'The hub height equals the collision radius on each robot. On DiffBot both are '
        f'{diffbot_height * 1000:.1f} mm, so the tire meets the ground. On Remo both are '
        f'{remo_height * 1000:.1f} mm, so the tire extends about '
        f'{millimetres(TIRE_RADIUS - remo_height)} mm below the ground.</p>'
    )


def wheel_control() -> str:
    """Return the labelled slider and its angle readout next to the canvas."""
    return (
        '<div class="ix-control">'
        f'<label for="urdf-explorer-wheels">{WHEEL_CONTROL}</label>'
        '<output for="urdf-explorer-wheels">0°</output><input type="range" '
        'id="urdf-explorer-wheels" class="ix-wheels" min="-180" max="180" step="5" value="0" '
        'aria-describedby="urdf-explorer-wheels-help"><small id="urdf-explorer-wheels-help">'
        'Both wheels turn in place. The robot stays still.</small></div>'
    )


def explorer_figure(
    robots: Dict[str, PreparedRobot], sizes: Dict[str, int], models_commit: str,
) -> str:
    """Return the figure, its lesson data and the tables of all links."""
    data = {
        'robots': {key: robot_data(key, robot) for key, robot in robots.items()},
        'cameraTarget': CAMERA_TARGET,
        'views': [
            {'id': view.view_id, 'label': view.label, 'position': view.position}
            for view in VIEWS
        ],
        'axes': [
            {'name': 'x', 'positive': 'forward', 'negative': 'backward'},
            {'name': 'y', 'positive': 'left', 'negative': 'right'},
            {'name': 'z', 'positive': 'up', 'negative': 'down'},
        ],
        'linkLabels': LINK_LABELS,
        'layers': [{'id': control.layer, 'label': control.label} for control in LAYERS],
        'steps': [
            {'id': step.layer, 'title': step.title, 'layers': step.layers, 'select': step.select}
            for step in STEPS
        ],
    }
    shown_sizes = {key: megabytes(size) for key, size in sizes.items()}
    options = ''.join(
        f'<option value="{key}">{robot.name}</option>' for key, robot in ROBOTS.items()
    )
    steps = ''.join(
        f'<button type="button" data-step="{step.layer}" aria-pressed="{str(index == 0).lower()}">'
        f'{index + 1}. {step.title}</button>'
        for index, step in enumerate(STEPS)
    )
    texts = ''.join(
        f'<p data-step-text="{step.layer}"{"" if index == 0 else " hidden"}>{step.text}</p>'
        for index, step in enumerate(STEPS)
    )
    layers = ''.join(
        f'<label><input type="checkbox" data-layer="{control.layer}"> {control.label}</label>'
        for control in LAYERS
    )
    lines = [
        '<!-- Generated by scripts/urdf-explorer/build.py -->',
        '<figure class="ix ix-urdf" data-ix="urdf-explorer">',
        '<script type="application/json" class="ix-data">'
        f'{json.dumps(data, separators=(",", ":"))}</script>',
        '<div class="ix-stage">',
        '<div class="ix-view3d">',
        f'<img class="ix-poster ix-static off-glb" src="{DATA_URL}/poster-diffbot.webp" '
        'width="1200" height="800" alt="DiffBot from the front left with two drive wheels, a '
        'small caster wheel at the back and the laser scanner on top" loading="lazy">',
        '<div class="ix-view3d-start" data-live hidden>'
        f'<label>Robot <select class="ix-robot-select">{options}</select></label>'
        '<button type="button" class="ix-open">Open the 3D view</button>'
        f'<small class="ix-download" data-sizes="{html.escape(json.dumps(shown_sizes))}" '
        'title="Estimated download for the viewer scripts and the chosen robot’s files '
        'with gzip compression"></small>'
        '</div>',
        '<p class="ix-status" role="status" data-live hidden></p>',
        '<div class="ix-render" data-live></div>',
        '</div>',
        '<div class="ix-explorer" data-live hidden>',
        view_buttons(),
        wheel_control(),
        f'<div class="ix-steps" role="group" aria-label="Four steps">{steps}</div>',
        f'<div class="ix-step-texts">{texts}'
        f'<p class="ix-derived" data-step-text="{Layer.FRAMES}" hidden></p></div>',
        '<div class="ix-panels">',
        '<div class="ix-panel"><p class="ix-group">Links</p><div class="ix-tree"></div></div>',
        '<div class="ix-panel"><p class="ix-group">Selected link</p>'
        '<div class="ix-info" aria-live="polite"></div></div>',
        '</div>',
        '<details class="ix-settings"><summary>Choose the layers yourself</summary>'
        '<div class="ix-controls">',
        f'<div class="ix-layers">{layers}</div>',
        '<div><button type="button" class="ix-reset">Reset</button></div>',
        '</div></details>',
        '</div>',
        '</div>',
        '<figcaption><span class="ix-static-only">The fixed picture shows DiffBot from the '
        'front left.</span><span class="ix-view-hint" data-live hidden>Drag sideways to turn '
        'the view. Pinch or hold Ctrl and scroll to zoom.</span></figcaption>',
        model_notes(robots, models_commit),
        '<details class="ix-link-tables"><summary>All links as tables</summary>',
        *(table(ROBOTS[key].name, robots[key].links) for key in ROBOTS),
        '</details>',
        '</figure>',
    ]
    return '\n'.join(lines) + '\n'


def parse_arguments() -> argparse.Namespace:
    """Read the three clone paths."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--diffbot', type=Path, required=True, help='a clone of diffbot')
    parser.add_argument('--remo', type=Path, required=True, help='a clone of remo_description')
    parser.add_argument(
        '--models', type=Path, required=True, help='a clone of robot_component_models'
    )
    return parser.parse_args()


def copy_meshes(repository: Path, commit: str) -> None:
    """Copy the released meshes and their notices at the same commit."""
    folder = DATA_DIR / 'meshes'
    folder.mkdir(parents=True, exist_ok=True)
    for file in sorted(PART_NAMES):
        for suffix in ('', '.license'):
            path = folder / (posixpath.basename(file) + suffix)
            path.write_bytes(git_bytes(repository, f'{commit}:meshes/{file}{suffix}'))
    (folder / 'LICENSE').write_bytes(git_bytes(repository, f'{commit}:LICENSE'))


def check_meshes(robots: Dict[str, PreparedRobot]) -> None:
    """Require the named parts, replacement paths and parts used by the robots to agree."""
    used = {file for robot in robots.values() for file in robot.meshes}
    for source, files in [('URDFs', used), ('VISUALS', set(VISUALS.values()))]:
        difference = files ^ set(PART_NAMES)
        if difference:
            raise ValueError(f'{source} and PART_NAMES disagree on {sorted(difference)}')


def check_selections(robots: Dict[str, PreparedRobot]) -> None:
    """Require every preset's selected link in both trees."""
    for key, robot in robots.items():
        names = {link.name for link in robot.links}
        for step in STEPS:
            if step.select and step.select not in names:
                raise ValueError(f'{key}: {step.layer} selects missing link {step.select}')


def check_include(output: str) -> None:
    """Reject blank lines that end a Markdown HTML block and template expressions."""
    if '\n\n' in output:
        raise ValueError('Blank line in the explorer HTML block')
    for pair in ('{{', '{#', '{%'):
        if pair in output:
            raise ValueError(f'Template marker {pair} in the explorer HTML block')


def transfer_sizes(robots: Dict[str, PreparedRobot]) -> Dict[str, int]:
    """Count the viewer scripts, each URDF and one transfer per distinct model."""
    code = viewer_bytes()
    sizes = {}
    for key, robot in robots.items():
        folder = DATA_DIR / 'meshes'
        meshes = sum(
            transfer_bytes((folder / posixpath.basename(file)).read_bytes())
            for file in robot.meshes
        )
        sizes[key] = code + transfer_bytes(robot.urdf.encode('utf-8')) + meshes
    return sizes


def write_robot(key: str, prepared: PreparedRobot, repository: Path) -> dict[str, object]:
    """Write a robot's URDF and notices and return their manifest entry."""
    robot = ROBOTS[key]
    filename = f'{key}.urdf'
    data = prepared.urdf.encode('utf-8')
    (DATA_DIR / filename).write_bytes(data)
    return {
        'urdf': filename,
        'sha256': sha256(data),
        'notices': copy_robot_notices(repository, key, robot),
        'source': {
            'repository': f'{GITHUB}/{robot.repository}',
            'commit': robot.commit,
            'file': robot.package_dir + robot.xacro,
        },
        'visuals': prepared.visuals,
    }


def mesh_entry(file: str, commit: str) -> dict[str, object]:
    """Describe a distributed model file or its common license in the manifest."""
    data = (DATA_DIR / 'meshes' / posixpath.basename(file)).read_bytes()
    entry: dict[str, object] = {
        'source': {
            'repository': f'{GITHUB}/{MODELS_REPOSITORY}',
            'commit': commit,
            'file': file,
        },
    }
    if file != 'LICENSE':
        entry['bytes'] = len(data)
    entry['sha256'] = sha256(data)
    return entry


def write_files(
    robots: Dict[str, PreparedRobot], clones: Dict[str, Path], commit: str, output: str,
) -> None:
    """Write the robots and their notices, the manifest and the validated include."""
    manifest = {
        'robots': {
            key: write_robot(key, robot, clones[key]) for key, robot in robots.items()
        },
        'meshes': {
            posixpath.basename(file): mesh_entry(f'meshes/{file}', commit)
            for file in sorted(PART_NAMES)
        },
        'mesh_license': mesh_entry('LICENSE', commit),
    }
    text = json.dumps(manifest, indent=1) + '\n'
    (DATA_DIR / 'manifest.json').write_text(text, encoding='utf-8')
    INCLUDE.write_text(output, encoding='utf-8')


def report(robots: Dict[str, PreparedRobot], sizes: Dict[str, int]) -> None:
    """Report mesh coverage and the estimated download per robot."""
    code = viewer_bytes()
    for key, robot in robots.items():
        with_model = sum(1 for file in robot.visuals.values() if file)
        print(
            f'{ROBOTS[key].name}: {len(robot.links)} links, {with_model} of '
            f'{len(robot.visuals)} visual meshes have a model, the view fetches about '
            f'{megabytes(sizes[key])} compressed ({(sizes[key] - code) / 1e6:.2f} MB of '
            f'model files and {code / 1e6:.2f} MB of code)'
        )
    print(f'wrote {DATA_DIR.relative_to(ROOT)} and {INCLUDE.relative_to(ROOT)}')


def main() -> None:
    """Build the explorer from the pinned descriptions and model files."""
    arguments = parse_arguments()
    clones = {'diffbot': arguments.diffbot, 'remo': arguments.remo}
    robots = {
        key: prepare_robot(robot, expand_xacro(clones[key], robot))
        for key, robot in ROBOTS.items()
    }
    commit = git_commit(arguments.models, MODELS_COMMIT)
    copy_meshes(arguments.models, commit)
    check_meshes(robots)
    check_selections(robots)
    sizes = transfer_sizes(robots)
    output = explorer_figure(robots, sizes, commit)
    check_include(output)
    write_files(robots, clones, commit, output)
    report(robots, sizes)


if __name__ == '__main__':
    main()

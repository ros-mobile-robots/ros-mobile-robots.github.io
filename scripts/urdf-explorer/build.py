"""Build the data of the URDF explorer on docs/robot-description.md.

The explorer takes DiffBot's links, joints, collisions and inertias from the expanded
URDF. It displays the plate drawn by robot05.py and six glTF parts. The explorer
aligns the motor shafts with the drive hubs and the caster with the plate's rear
holes by shifting only the visual shapes.

Run from the repository root with two local clones containing the pinned commits
(pip install -r scripts/urdf-explorer/requirements.txt):

    python3 scripts/urdf-explorer/build.py --diffbot ~/dev/diffbot \
        --models ~/dev/robot_component_models

This writes includes/urdf-explorer.html and the files in docs/resources/urdf-explorer:
diffbot.urdf, its notice, the part files and notices, and manifest.json with their sources.
The picture that the page shows before the 3D view opens, poster-diffbot.webp in the data
folder, is a screenshot of the explorer's first step and isn't written by this script.

tests/test_urdf_explorer.py checks the generated files against the pinned inputs.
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

import robot05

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


DIFFBOT_COMMIT = 'f5f282eed7b6a2b146d40c7d5fd641b8a339a77d'
PACKAGE = 'diffbot_description'
XACRO = 'urdf/diffbot.urdf.xacro'
URDF = 'diffbot.urdf'
WHEEL_JOINTS = ('front_left_wheel_joint', 'front_right_wheel_joint')
CASTER_PIVOT = 'rear_caster_rotation_link'
CASTER_LINKS = ('rear_caster_base_link', CASTER_PIVOT, 'rear_caster_wheel_link')
MODELS_REPOSITORY = 'robot_component_models'
MODELS_COMMIT = 'ac25dce362923c3929c814120a4122fcad6a13a4'
PACKAGE_VERSION = '1.1.0'
NOMINAL_WHEEL_SIZE = '65 mm'
TIRE_RADIUS = 0.0333  # Metres, from provenance/tt_motor_wheel_65mm.md at MODELS_COMMIT

DIFFBOT_MESHES = f'package://{PACKAGE}/meshes'
PLATE = 'robot05.json'
MOTOR = 'dg01d_e_gearmotor/dg01d_e_gearmotor.glb'
CASTER = 'swivel_caster_30mm/swivel_caster_30mm'
VISUALS = {
    f'{DIFFBOT_MESHES}/components/wheel.stl': 'tt_motor_wheel_65mm/tt_motor_wheel_65mm.glb',
    f'{DIFFBOT_MESHES}/diffbot/caster_base.stl': f'{CASTER}_base.glb',
    f'{DIFFBOT_MESHES}/diffbot/caster_wheel_support.stl': f'{CASTER}_wheel_support.glb',
    f'{DIFFBOT_MESHES}/diffbot/caster_wheel.stl': f'{CASTER}_wheel.glb',
    f'{DIFFBOT_MESHES}/sensors/rplidar-a2.stl': 'rplidar_a2/rplidar_a2.glb',
    f'{DIFFBOT_MESHES}/diffbot/chassis.stl': PLATE,
    f'{DIFFBOT_MESHES}/diffbot/motor.stl': MOTOR,
}
# Part names for the link table and the selected link panel.
PART_NAMES = {
    'tt_motor_wheel_65mm/tt_motor_wheel_65mm.glb': f'{NOMINAL_WHEEL_SIZE} wheel',
    f'{CASTER}_base.glb': 'swivel caster, base',
    f'{CASTER}_wheel_support.glb': 'swivel caster, fork',
    f'{CASTER}_wheel.glb': 'swivel caster, wheel',
    'rplidar_a2/rplidar_a2.glb': 'laser scanner',
    MOTOR: 'DG01D-E gear motor',
    PLATE: 'acrylic plate and motor brackets',
}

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
        'RViz draws the mesh named in the URDF. The explorer shows a replacement '
        f'{NOMINAL_WHEEL_SIZE} wheel mesh. Choose <b>Top</b> and look through the clear plate '
        'for the blue DG01D-E motor beside the left wheel.',
        (Layer.VISUAL,), None,
    ),
    Step(
        Layer.COLLISION,
        COLLISION_TITLE,
        "Compare the left wheel's treaded tire with the orange <b>collision sphere</b> "
        'around its hub. The simulator checks the sphere for contact. On flat ground the '
        'sphere touches at one point directly below the hub, in the center plane of the '
        'upright wheel.',
        (Layer.VISUAL, Layer.COLLISION), SELECTED_WHEEL,
    ),
    Step(
        Layer.INERTIA,
        'Where the mass is',
        f'Compare the uniform box with the sphere you saw in <b>{COLLISION_TITLE}</b>. '
        'The box has the same mass and inertia as the wheel. '
        "The dot inside the left wheel's box marks the wheel's center of mass. "
        'The box sides follow the axes of the inertial frame, the coordinate system for '
        'the moments of inertia. '
        'Each moment describes resistance to a change in rotation about one axis. '
        "A 90° rotation about the wheel's x axis points the inertial z axis along the "
        "wheel's negative y axis. The wheel turns about its y axis, so the moment "
        'about the axle is '
        f'<a href="{GITHUB}/diffbot/blob/{DIFFBOT_COMMIT}/{PACKAGE}/'
        'urdf/include/common_macros.urdf.xacro#L285-L292"><code>izz</code></a>.',
        (Layer.VISUAL, Layer.INERTIA, Layer.COM), SELECTED_WHEEL,
    ),
    Step(
        Layer.FRAMES,
        'Frames',
        f'Select the left drive wheel. Set <b>{WHEEL_CONTROL}</b> to 0°, then slide to +90°. '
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
FRONT = CameraView('Front', 'front', Vector(0.46, 0, 0.09))
TOP = CameraView('Top', 'top', Vector(CAMERA_TARGET.x - 0.0001, CAMERA_TARGET.y, 0.52))
BELOW = CameraView('Below', 'below', Vector(CAMERA_TARGET.x + 0.0001, CAMERA_TARGET.y, -0.48))
# The first view opens with the poster's front-left perspective. Side looks from the right.
# Top sits just behind the target so forward points up and left stays left on screen.
VIEWS = [
    CameraView('3D', '3d', Vector(0.26, 0.28, 0.21)),
    FRONT,
    CameraView('Side', 'side', Vector(0, -0.46, 0.09)),
    TOP,
    BELOW,
]
# The cube faces point along the footprint axes, even for slightly oblique camera views.
CUBE_NORMALS = {
    FRONT.label: Vector(1, 0, 0), 'Back': Vector(-1, 0, 0),
    'Left': Vector(0, 1, 0), 'Right': Vector(0, -1, 0),
    TOP.label: Vector(0, 0, 1), BELOW.label: Vector(0, 0, -1),
}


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
    """The expanded robot and values shared by the manifest, table and view."""

    urdf: str
    visuals: Dict[str, str]
    links: List[Link]
    axle_midpoint: Vector
    base_height: float
    motor_inset_mm: float
    visual_offsets: Dict[str, float]
    plate: dict[str, object]

    @property
    def caster_shift_mm(self) -> int:
        """Round the rearward shift to 5 mm because the drawing estimates the axle position."""
        return 5 * round(-self.visual_offsets[CASTER_PIVOT] * 1000 / 5)


def git_bytes(repository: Path, spec: str) -> bytes:
    """Return a file's content at a commit (spec is commit:path)."""
    command = ['git', '-C', str(repository), 'show', spec]
    return subprocess.run(command, check=True, capture_output=True).stdout


def expand_xacro(repository: Path) -> str:
    """Expand DiffBot's xacro file at the pinned commit."""
    import xacro  # Unit tests read the expanded URDF without installing xacro.

    command = ['git', '-C', str(repository), 'archive', DIFFBOT_COMMIT]
    command += [f'{PACKAGE}/urdf', f'{PACKAGE}/config']
    archive = subprocess.run(command, check=True, capture_output=True).stdout
    with tempfile.TemporaryDirectory() as folder:
        tarfile.open(fileobj=io.BytesIO(archive)).extractall(folder, filter='data')
        package = Path(folder) / PACKAGE
        # The xacro files find their package with $(find ...), which needs a ROS installation.
        # The package is this folder
        for path in (package / 'urdf').rglob('*.xacro'):
            text = path.read_text(encoding='utf-8')
            text = text.replace('$(find ${package_name})', str(package))
            path.write_text(text, encoding='utf-8')
        document = xacro.process_file(str(package / XACRO))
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


def replacement_file(mesh: ET.Element) -> str:
    """Require a display model for every visual mesh in the description."""
    uri = mesh_uri(attribute(mesh, 'filename'))
    if uri not in VISUALS:
        raise ValueError(f'Unmapped visual mesh: {uri}')
    return VISUALS[uri]


def visual_text(visual: Optional[ET.Element]) -> str:
    """Name the part shown for a physical link."""
    if visual is None:
        return 'none'
    mesh = child(child(visual, 'geometry'), 'mesh')
    return f'model: {PART_NAMES[replacement_file(mesh)]}'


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


def link_row(link: ET.Element, joint: Optional[ET.Element]) -> Link:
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
        box = inertia_box(name, kilograms, child(inertial, 'inertia'))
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
        # DiffBot has aligned axes on these paths. A rotated parent would require
        # rotating the child offset before adding the translation.
        if any(float(angle) != 0 for angle in origin.get('rpy', '0 0 0').split()):
            raise ValueError(f'{name}: expected axes aligned with base_footprint at rest')
        offset = origin_xyz(joint)
        position = Vector(position.x + offset.x, position.y + offset.y, position.z + offset.z)
        name = attribute(child(joint, 'parent'), 'link')
    return position


def axle_midpoint(joints: Dict[str, ET.Element]) -> Vector:
    """Find the point halfway between the drive hubs in the footprint frame."""
    children = {attribute(joint, 'name'): name for name, joint in joints.items()}
    left, right = (footprint_position(children[name], joints) for name in WHEEL_JOINTS)
    return Vector((left.x + right.x) / 2, (left.y + right.y) / 2, (left.z + right.z) / 2)


def axle_text(prepared: PreparedRobot) -> str:
    """Describe the axle midpoint and base height in the footprint frame."""
    midpoint = prepared.axle_midpoint
    if midpoint.x != 0 or midpoint.y != 0:
        raise ValueError('The axle midpoint must lie directly above base_footprint')
    return (
        "In DiffBot's URDF the axle midpoint is "
        f'{millimetres(midpoint.z)} mm directly above <code>base_footprint</code>. '
        f'<code>base_link</code> is {millimetres(prepared.base_height)} mm above the ground.'
    )


def origin_xyz(element: ET.Element) -> Vector:
    """Read the translation in the parent link, in metres."""
    xyz = attribute(child(element, 'origin'), 'xyz')
    return Vector(*map(float, xyz.split()))


def visual_offsets(joints: Dict[str, ET.Element], axle_x: float) -> Dict[str, float]:
    """Align the caster and motors in metres along each link's local x axis."""
    # The four spacers center on the swivel axis, 1 mm behind the base mesh origin
    # (provenance/swivel_caster_30mm.md). All three caster links face forward at rest.
    hole_center_mm = robot05.CASTER_REAR + robot05.CASTER_PITCH / 2
    target_x = axle_x - (robot05.AXLE - hole_center_mm) / 1000
    pivot_x = origin_xyz(joints[CASTER_PIVOT]).x
    offsets = {name: target_x - pivot_x for name in CASTER_LINKS}
    # On the right the joint's pitch reverses link x. The visual's yaw reverses
    # mesh x again, so the shaft is forward of the mesh origin on both sides.
    for side, direction in [('left', 1), ('right', -1)]:
        motor = f'{side}_motor'
        joint_x = origin_xyz(joints[motor]).x
        hub_x = origin_xyz(joints[f'front_{side}_wheel']).x
        offsets[motor] = direction * (hub_x - joint_x - robot05.SHAFT_X / 1000)
    return offsets


def prepare_robot(urdf: str) -> PreparedRobot:
    """Collect DiffBot's lesson values and display parts from the expanded URDF."""
    root = ET.fromstring(urdf)
    joints = {attribute(child(joint, 'child'), 'link'): joint for joint in root.findall('joint')}
    visuals = {
        mesh_uri(attribute(mesh, 'filename')): replacement_file(mesh)
        for mesh in root.findall('link/visual/geometry/mesh')
    }
    links = [link_row(link, joints.get(attribute(link, 'name'))) for link in root.findall('link')]
    base = footprint_position('base_link', joints)
    chassis = child(root, 'link[@name="chassis_link"]/collision')
    box = child(chassis, 'geometry/box')
    height = Vector(*map(float, attribute(box, 'size').split())).z
    top_z = origin_xyz(chassis).z + height / 2
    axle_x = origin_xyz(joints[SELECTED_WHEEL]).x
    plate = robot05.plate(axle_x * 1000, top_z * 1000)
    # Use the midpoint of the gap as a reference, assuming equal bracket thicknesses.
    # Only the face spacings were measured. The motor joint comes from the URDF.
    bracket_midpoint_mm = (robot05.INNER_FACE + robot05.OUTER_FACE) / 2
    motor_y_mm = origin_xyz(joints['left_motor']).y * 1000
    return PreparedRobot(
        urdf=urdf, visuals=visuals, links=links, axle_midpoint=axle_midpoint(joints),
        base_height=base.z, motor_inset_mm=bracket_midpoint_mm - motor_y_mm,
        visual_offsets=visual_offsets(joints, axle_x), plate=plate,
    )


def transfer_bytes(data: bytes) -> int:
    """Return about how many bytes the site sends for a file.

    Estimate the compressed transfer locally. The server's gzip settings can differ.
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


def table(rows: List[Link]) -> str:
    """Return the HTML table of a robot's links."""
    columns = ['Link', 'Parent link', 'Joint type']
    columns.extend(LINK_LABELS[key] for key in ('mass', 'visual', 'collision'))
    head = ''.join(f'<th scope="col">{column}</th>' for column in columns)
    body = ''
    for row in rows:
        cells = (row.parent, row.joint, row.mass, row.visual, row.collision)
        body += f'<tr><th scope="row"><code>{html.escape(row.name)}</code></th>'
        body += ''.join(f'<td>{html.escape(cell)}</td>' for cell in cells) + '</tr>'
    return (
        '<div class="ix-table-scroll" tabindex="0" role="region" aria-label="DiffBot links">'
        f'<table class="ix-table"><caption>DiffBot: {len(rows)} links</caption>'
        f'<thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'
    )


def view_buttons() -> str:
    """Group the named views, turns and zoom controls beside the drawing."""
    buttons = ''.join(
        f'<button type="button" data-view="{view.view_id}" '
        f'aria-pressed="{str(index == 0).lower()}">'
        f'{view.label}</button>'
        for index, view in enumerate(VIEWS)
    )
    return (
        '<div class="ix-camera" data-live hidden>'
        '<div class="ix-viewbar" role="group" aria-label="Camera">'
        f'<div class="ix-views">{buttons}</div>'
        '<div class="ix-turns" role="group" aria-label="Turn the view">'
        '<button type="button" data-turn="ArrowLeft" aria-label="Turn left">←</button>'
        '<button type="button" data-turn="ArrowUp" aria-label="Tilt up">↑</button>'
        '<button type="button" data-turn="ArrowDown" aria-label="Tilt down">↓</button>'
        '<button type="button" data-turn="ArrowRight" aria-label="Turn right">→</button></div>'
        '<div class="ix-zoom">'
        '<button type="button" data-zoom="1" aria-label="Zoom in">+</button>'
        '<button type="button" data-zoom="-1" aria-label="Zoom out">−</button>'
        '<button type="button" class="ix-whole">Whole robot</button></div>'
        '<button type="button" class="ix-enlarge">Enlarge</button></div>'
        '<p class="ix-view-hint" id="urdf-camera-help">'
        '<span class="ix-gestures"></span>'
        '<span class="ix-keys">Arrows turn, + and − zoom, 0 shows the whole robot.</span></p>'
        '<span class="ix-announce" role="status"></span></div>'
    )


def link_data(links: List[Link]) -> dict[str, object]:
    """Collect the fixed values in the selected link panel."""
    return {
        link.name: {
            'visual': link.visual, 'collision': link.collision,
            'mass': link.mass, 'box': link.box,
        }
        for link in links
    }


def model_notes(prepared: PreparedRobot) -> str:
    """Identify the description, display models and visible differences on the robot."""
    models = f'{GITHUB}/{MODELS_REPOSITORY}'
    provenance = f'{models}/blob/{MODELS_COMMIT}/provenance'
    package = f'{GITHUB}/diffbot/blob/{DIFFBOT_COMMIT}/{PACKAGE}'
    caster = f'{package}/config/diffbot/caster_wheel.yaml'
    motor = f'{package}/urdf/include/common_macros.urdf.xacro#L126-L127'
    height = millimetres(prepared.axle_midpoint.z)
    return (
        '<p class="ix-model-note"><b>Robot description:</b> '
        f'<a href="{GITHUB}/diffbot/tree/{DIFFBOT_COMMIT}">DiffBot at '
        f'<code>{DIFFBOT_COMMIT[:7]}</code></a> supplies the frames, joints, collision shapes, '
        'masses, centers of mass and moments of inertia. The explorer turns the drive wheels '
        'without simulating forces.</p>\n'
        '<p class="ix-model-note"><b>Display models:</b> The wheels, swivel caster, laser '
        f'scanner and <a href="{provenance}/dg01d_e_gearmotor.md#the-robots-motor-joints">'
        'DG01D-E motors</a> come from '
        f'<a href="{models}/tree/{MODELS_COMMIT}"><code>{MODELS_REPOSITORY}</code> '
        f'at <code>{MODELS_COMMIT[:7]}</code></a> (package version {PACKAGE_VERSION}). '
        "The explorer shifts each motor mesh along the robot's length to put the shaft on "
        'the wheel axis. The joint positions stay as the URDF defines them. '
        f'The view leaves a gap beneath the <a href="{provenance}/rplidar_a2.md#frame">'
        'laser scanner</a>.</p>\n'
        '<p class="ix-model-note"><b>Acrylic plate:</b> The plate and motor brackets follow '
        'dimensions measured on the robot and the '
        '<a href="../components/#robot-base">Joy-IT robot05 kit photo</a>. '
        'The drawing estimates the front curve, obscured holes and parts of the brackets. '
        f'The view lines up the <a href="{provenance}/swivel_caster_30mm.md#frames">'
        'caster’s four spacers</a> with the holes at the rear of the plate. '
        f'The URDF places the <a href="{caster}">caster pivot</a> about '
        f'{prepared.caster_shift_mm} mm ahead of the center of those four holes. '
        f'In the explorer, each <a href="{motor}">motor</a> sits about '
        f'{round(prepared.motor_inset_mm)} mm inward from the midpoint between its brackets '
        'and overlaps its inner bracket.</p>\n'
        '<p class="ix-model-note"><b>Drive wheels:</b> '
        f"{NOMINAL_WHEEL_SIZE} is the wheel's nominal size. "
        f'The <a href="{provenance}/tt_motor_wheel_65mm.md#frame">displayed tire</a> '
        f'is {millimetres(2 * TIRE_RADIUS)} mm across. The hub height and the collision '
        f'radius are both {height} mm, so the tire meets the ground.</p>'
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


def explorer_figure(prepared: PreparedRobot, size: int) -> str:
    """Return the figure, its lesson data and the table of all links."""
    data = {
        'urdf': URDF,
        'wheelJoints': WHEEL_JOINTS,
        'visuals': {uri: posixpath.basename(file) for uri, file in prepared.visuals.items()},
        'visualOffsets': prepared.visual_offsets,
        'casterLinks': CASTER_LINKS,
        'links': link_data(prepared.links),
        'cameraTarget': CAMERA_TARGET,
        'cubeNormals': CUBE_NORMALS,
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
        '<figcaption><span class="ix-static-only">The fixed picture shows DiffBot from the '
        'front left, with the caster under the rear mounting holes.</span></figcaption>',
        '<script type="application/json" class="ix-data">'
        f'{json.dumps(data, separators=(",", ":"))}</script>',
        '<div class="ix-stage">',
        '<div class="ix-drawing">',
        view_buttons(),
        '<div class="ix-view3d">',
        f'<img class="ix-poster ix-static off-glb" src="{DATA_URL}/poster-diffbot.webp" '
        'width="1200" height="800" alt="DiffBot from the front left with a laser scanner '
        'above a clear plate, blue motors, two drive wheels and a rear caster" loading="lazy">',
        '<div class="ix-view3d-start" data-live hidden>'
        '<button type="button" class="ix-open">Open the 3D view</button>'
        '<small class="ix-download" title="Estimated download for the viewer scripts '
        f'and DiffBot\'s files with gzip compression">About {megabytes(size)}</small>'
        '</div>',
        '<p class="ix-status" role="status" data-live hidden></p>',
        '<div class="ix-render" data-live></div>',
        '</div></div>',
        '<div class="ix-explorer" data-live hidden>',
        f'<div class="ix-steps" role="group" aria-label="Four steps">{steps}</div>',
        f'<div class="ix-step-texts">{texts}'
        f'<p class="ix-derived" data-step-text="{Layer.FRAMES}" hidden>'
        f'{axle_text(prepared)}</p></div>',
        '<p class="ix-model-note ix-caster-note" hidden>The explorer shifts the caster meshes '
        f'back about {prepared.caster_shift_mm} mm to line up the spacers with the rear holes. '
        'The other caster layers keep their URDF positions.</p>',
        '<details class="ix-settings"><summary>Choose the layers yourself</summary>'
        '<div class="ix-controls">',
        f'<div class="ix-layers">{layers}</div>',
        '<button type="button" class="ix-reset">Reset</button>',
        '</div></details>',
        wheel_control(),
        '<div class="ix-panels">',
        '<div class="ix-panel"><p class="ix-group">Links</p><div class="ix-tree"></div></div>',
        '<div class="ix-panel"><div class="ix-selection">'
        '<p class="ix-group">Selected link</p>'
        '<button type="button" class="ix-focus" disabled>Zoom to link</button></div>'
        '<div class="ix-info" aria-live="polite"></div></div>',
        '</div>',
        '</div>',
        '</div>',
        model_notes(prepared),
        '<details class="ix-link-table"><summary>All DiffBot links</summary>',
        table(prepared.links),
        '</details>',
        '</figure>',
    ]
    return '\n'.join(lines) + '\n'


def parse_arguments() -> argparse.Namespace:
    """Read the two clone paths."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--diffbot', type=Path, required=True, help='a clone of diffbot')
    parser.add_argument(
        '--models', type=Path, required=True, help='a clone of robot_component_models'
    )
    return parser.parse_args()


def copy_meshes(repository: Path) -> None:
    """Copy the six glTF parts and their notices from the same commit."""
    folder = DATA_DIR / 'meshes'
    folder.mkdir(parents=True, exist_ok=True)
    for file in sorted(PART_NAMES.keys() - {PLATE}):
        for suffix in ('', '.license'):
            path = folder / (posixpath.basename(file) + suffix)
            path.write_bytes(git_bytes(repository, f'{MODELS_COMMIT}:meshes/{file}{suffix}'))
    (folder / 'LICENSE').write_bytes(git_bytes(repository, f'{MODELS_COMMIT}:LICENSE'))


def check_meshes(prepared: PreparedRobot) -> None:
    """Require the named parts, replacement paths and parts used by DiffBot to agree."""
    for source, files in [('URDF', prepared.visuals), ('VISUALS', VISUALS)]:
        difference = set(files.values()) ^ PART_NAMES.keys()
        if difference:
            raise ValueError(f'{source} and PART_NAMES disagree on {sorted(difference)}')


def check_selections(prepared: PreparedRobot) -> None:
    """Require every preset's selected link in the tree."""
    names = {link.name for link in prepared.links}
    for step in STEPS:
        if step.select and step.select not in names:
            raise ValueError(f'{step.layer} selects missing link {step.select}')


def check_blank_lines(output: str) -> None:
    """Reject blank lines that end a Markdown HTML block."""
    if '\n\n' in output:
        raise ValueError('Blank line in the explorer HTML block')


def check_template_markers(output: str) -> None:
    """Reject expressions that the template engine would interpret."""
    for pair in ('{{', '{#', '{%'):
        if pair in output:
            raise ValueError(f'Template marker {pair} in the explorer HTML block')


def check_include(output: str) -> None:
    """Check the HTML before MkDocs inserts the figure."""
    check_blank_lines(output)
    check_template_markers(output)


def opening_bytes(prepared: PreparedRobot) -> int:
    """Count the viewer scripts, the URDF and one transfer per distinct model."""
    folder = DATA_DIR / 'meshes'
    meshes = sum(
        transfer_bytes((folder / posixpath.basename(file)).read_bytes())
        for file in set(prepared.visuals.values())
    )
    return viewer_bytes() + transfer_bytes(prepared.urdf.encode('utf-8')) + meshes


def write_robot(prepared: PreparedRobot, repository: Path) -> dict[str, object]:
    """Write DiffBot's URDF and package notice and return their manifest entry."""
    data = prepared.urdf.encode('utf-8')
    (DATA_DIR / URDF).write_bytes(data)
    notice = 'notices/diffbot/LICENSE'
    (DATA_DIR / notice).parent.mkdir(parents=True, exist_ok=True)
    (DATA_DIR / notice).write_bytes(git_bytes(repository, f'{DIFFBOT_COMMIT}:{PACKAGE}/LICENSE'))
    return {
        'urdf': URDF,
        'sha256': sha256(data),
        'notices': [notice],
        'source': {
            'repository': f'{GITHUB}/diffbot',
            'commit': DIFFBOT_COMMIT,
            'file': f'{PACKAGE}/{XACRO}',
        },
        'visuals': prepared.visuals,
    }


def mesh_entry(file: str) -> dict[str, object]:
    """Describe a distributed model file or its common license in the manifest."""
    data = (DATA_DIR / 'meshes' / posixpath.basename(file)).read_bytes()
    entry: dict[str, object] = {
        'source': {
            'repository': f'{GITHUB}/{MODELS_REPOSITORY}',
            'commit': MODELS_COMMIT,
            'file': file,
        },
    }
    if file != 'LICENSE':
        entry['bytes'] = len(data)
    entry['sha256'] = sha256(data)
    return entry


def plate_json(prepared: PreparedRobot) -> str:
    """Serialize the dimensions that three.js extrudes when the reader opens the view."""
    return json.dumps(prepared.plate, separators=(',', ':'), allow_nan=False) + '\n'


def write_manifest(robot: dict[str, object]) -> None:
    """Record the description, the original plate illustration and the pinned part files."""
    plate = (DATA_DIR / 'meshes' / PLATE).read_bytes()
    manifest = {
        **robot,
        'plate': {
            'file': PLATE,
            'source': 'scripts/urdf-explorer/robot05.py',
            'photo': 'docs/resources/components/car-kit05.jpg',
            'license': 'CC-BY-NC-SA-4.0',
            'bytes': len(plate),
            'sha256': sha256(plate),
        },
        'meshes': {
            posixpath.basename(file): mesh_entry(f'meshes/{file}')
            for file in sorted(PART_NAMES.keys() - {PLATE})
        },
        'mesh_license': mesh_entry('LICENSE'),
    }
    text = json.dumps(manifest, indent=1) + '\n'
    (DATA_DIR / 'manifest.json').write_text(text, encoding='utf-8')


def main() -> None:
    """Build the explorer from DiffBot's pinned description and the display models."""
    arguments = parse_arguments()
    prepared = prepare_robot(expand_xacro(arguments.diffbot))
    check_meshes(prepared)
    check_selections(prepared)
    copy_meshes(arguments.models)
    (DATA_DIR / 'meshes' / PLATE).write_text(plate_json(prepared), encoding='utf-8')
    size = opening_bytes(prepared)
    output = explorer_figure(prepared, size)
    check_include(output)
    robot = write_robot(prepared, arguments.diffbot)
    write_manifest(robot)
    INCLUDE.write_text(output, encoding='utf-8')
    print(f'DiffBot: {len(prepared.links)} links, {len(prepared.visuals)} visual meshes, '
          f'about {megabytes(size)} compressed')
    print(f'wrote {DATA_DIR.relative_to(ROOT)} and {INCLUDE.relative_to(ROOT)}')


if __name__ == '__main__':
    main()

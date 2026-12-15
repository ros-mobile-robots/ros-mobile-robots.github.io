"""Tests for scripts/urdf-explorer/build.py and the files that it wrote for the URDF explorer.

Run from the repository root: python -m unittest discover -s tests
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import tempfile
from typing import TypedDict
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'urdf-explorer'))

import build  # noqa: E402
from figure_styles import elements_in  # noqa: E402

MANIFEST = json.loads((build.DATA_DIR / 'manifest.json').read_text(encoding='utf-8'))
FIXTURES = ROOT / 'tests' / 'fixtures' / 'urdf-explorer'
MODELS_COMMIT = 'ac25dce362923c3929c814120a4122fcad6a13a4'
GITHUB = 'https://github.com/ros-mobile-robots'
MODELS_REPOSITORY = f'{GITHUB}/robot_component_models'
LINK_COUNT = 11
PLATE_BODY_WIDTH_MM = 109.73
CASTER_SPAN_MM = 29.6
CROSS_CORNERS = 12


class LinkData(TypedDict):
    """Fixed quantities for a selected link."""

    visual: str
    collision: str
    mass: str
    box: list[float] | None


class IncludeData(TypedDict):
    """The part of the explorer's JSON that these tests read."""

    visuals: dict[str, str]
    links: dict[str, LinkData]
    visualOffsets: dict[str, float]
    cameraTarget: list[float]
    cubeNormals: dict[str, list[int]]
    views: list[dict[str, object]]


def include_data(text: str | None = None) -> IncludeData:
    """Return the data that the include gives the explorer's script."""
    if text is None:
        text = build.INCLUDE.read_text(encoding='utf-8')
    start = text.index('class="ix-data">') + len('class="ix-data">')
    return json.loads(text[start:text.index('</script>', start)])


URDF = (build.DATA_DIR / 'diffbot.urdf').read_text(encoding='utf-8')
PLATE = build.DATA_DIR / 'meshes' / 'robot05.json'


def pinned_meshes() -> dict[str, dict[str, str]]:
    """Read the six GLB records taken from meshes/manifest.yaml at the component pin."""
    with (FIXTURES / 'release.csv').open(encoding='utf-8') as source:
        return {Path(row['file']).name: row for row in csv.DictReader(source)}


def model_note_text(label: str) -> str:
    """Read one labelled paragraph without the markup of its source links."""
    text = build.INCLUDE.read_text(encoding='utf-8')
    for markup in re.findall(r'<p class="ix-model-note">.*?</p>', text):
        paragraph = ET.fromstring(markup)
        if paragraph.findtext('b') == label:
            return ''.join(paragraph.itertext())
    raise AssertionError(f'Missing model note {label}')


class TestRobotFiles(unittest.TestCase):
    """The expanded description, its source and its frame positions."""

    def test_the_manifest_identifies_the_pinned_xacro_and_expanded_urdf(self) -> None:
        """Check the package source and the original expansion independently."""
        expected = {
            'repository': f'{GITHUB}/diffbot',
            'commit': 'f5f282eed7b6a2b146d40c7d5fd641b8a339a77d',
            'file': 'diffbot_description/urdf/diffbot.urdf.xacro',
        }
        self.assertEqual(MANIFEST['source'], expected)
        self.assertEqual(MANIFEST['urdf'], 'diffbot.urdf')
        digest = '3e0fdc32a182326c3d7536787d0ae4e20b7a6a62cd4c2d9b8171530cf2cf3322'
        self.assertEqual(MANIFEST['sha256'], digest)
        self.assertEqual(hashlib.sha256(URDF.encode('utf-8')).hexdigest(), digest)

    def test_the_explorer_distributes_one_description_with_eleven_links(self) -> None:
        """Check the exact top-level resources and link count."""
        expected = {'poster-diffbot.webp', 'diffbot.urdf', 'notices', 'meshes', 'manifest.json'}
        self.assertEqual({path.name for path in build.DATA_DIR.iterdir()}, expected)
        self.assertEqual(len(ET.fromstring(URDF).findall('link')), LINK_COUNT)

    def test_diffbots_notice_matches_the_package_license(self) -> None:
        """Check the complete notice set and the digest from the pinned package."""
        notices = build.DATA_DIR / 'notices'
        self.assertEqual([path.name for path in notices.iterdir()], ['diffbot'])
        self.assertEqual(MANIFEST['notices'], ['notices/diffbot/LICENSE'])
        license_file = notices / 'diffbot' / 'LICENSE'
        self.assertEqual(list(license_file.parent.iterdir()), [license_file])
        digest = 'b0d605f73ba32bf2af14f3df6747d1685b57139fc085001891474d39f1dbf97b'
        self.assertEqual(hashlib.sha256(license_file.read_bytes()).hexdigest(), digest)

    def test_the_generator_copies_the_pinned_notice_to_its_manifest_path(self) -> None:
        """Supply local notice bytes at the pinned path without using Git or xacro."""
        repository = Path('diffbot')
        source = MANIFEST['source']
        notice = 'notices/diffbot/LICENSE'
        contents = (build.DATA_DIR / notice).read_bytes()
        with (
            tempfile.TemporaryDirectory() as folder,
            mock.patch.object(build, 'DATA_DIR', Path(folder)),
            mock.patch.object(build, 'git_bytes', return_value=contents) as read,
        ):
            entry = build.write_robot(build.prepare_robot(URDF), repository)
            spec = f"{source['commit']}:diffbot_description/LICENSE"
            read.assert_called_once_with(repository, spec)
            self.assertEqual(entry, {key: MANIFEST[key] for key in entry})
            self.assertEqual((Path(folder) / 'diffbot.urdf').read_bytes(), URDF.encode('utf-8'))
            self.assertEqual((Path(folder) / notice).read_bytes(), contents)

    def test_both_wheel_hubs_are_one_collision_radius_above_the_footprint(self) -> None:
        """Check the complete chains, signed half tracks and heights in metres."""
        base_height_m = 0.0503
        half_track_m = 0.069
        radius_m = 0.0333
        root = ET.fromstring(URDF)
        joints = {
            build.child(joint, 'child').attrib['link']: joint for joint in root.findall('joint')
        }
        base = build.footprint_position('base_link', joints)
        self.assertEqual((base.x, base.y), (0, 0))
        self.assertAlmostEqual(base.z, base_height_m)
        for side, sign in [('left', 1), ('right', -1)]:
            name = f'front_{side}_wheel'
            hub = build.footprint_position(name, joints)
            self.assertAlmostEqual(hub.x, 0)
            self.assertAlmostEqual(hub.y, sign * half_track_m)
            sphere = build.child(root, f'link[@name="{name}"]/collision/geometry/sphere')
            self.assertEqual(float(sphere.attrib['radius']), radius_m)
            self.assertAlmostEqual(hub.z, radius_m)
        midpoint = build.axle_midpoint(joints)
        self.assertEqual((midpoint.x, midpoint.y), (0, 0))
        self.assertAlmostEqual(midpoint.z, radius_m)

    def test_both_motor_shafts_point_outward_on_their_wheel_axes(self) -> None:
        """Transform the shaft axis from the component drawing through both URDF rotations."""
        root = ET.fromstring(URDF)
        offsets = include_data()['visualOffsets']
        shaft_x_m = 0.023765
        for side, outward in [('left', 1), ('right', -1)]:
            with self.subTest(side=side):
                name = f'{side}_motor'
                motor = build.child(root, f'joint[@name="{name}_joint"]')
                wheel = build.child(root, f'joint[@name="front_{side}_wheel_joint"]')
                self.assertEqual(build.child(wheel, 'axis').attrib['xyz'], '0 1 0')
                hub = build.origin_xyz(wheel)
                joint = build.origin_xyz(motor)
                visual = build.child(root, f'link[@name="{name}"]/visual/origin')
                yaw = float(visual.attrib['rpy'].split()[2])
                pitch = float(build.child(motor, 'origin').attrib['rpy'].split()[1])
                # The mesh's +y is the outward direction. The pitch leaves y unchanged.
                self.assertAlmostEqual(math.cos(yaw), outward)
                self.assertGreater((hub.y - joint.y) * outward, 0)
                shaft_link_x = offsets[name] + shaft_x_m * math.cos(yaw)
                self.assertAlmostEqual(joint.x + shaft_link_x * math.cos(pitch), hub.x)
                self.assertAlmostEqual(joint.z - shaft_link_x * math.sin(pitch), hub.z)

    def test_the_footprint_calculation_rejects_a_rotated_joint(self) -> None:
        """Reject rotation on a path that requires aligned axes."""
        joint = ET.fromstring('<joint><origin xyz="0 0 1" rpy="1 0 0"/></joint>')
        with self.assertRaisesRegex(ValueError, 'base_link.*aligned'):
            build.footprint_position('base_link', {'base_link': joint})


class TestInertia(unittest.TestCase):
    """The validated inertia dimensions supplied to the renderer."""

    def test_three_distinct_principal_moments_recover_the_box_in_axis_order(self) -> None:
        """Use moments calculated from the sides of a 12 kg uniform box."""
        mass = 12.0
        width, depth, height = 0.2, 0.3, 0.4
        tensor = ET.Element('inertia', {
            'ixx': str(mass * (depth ** 2 + height ** 2) / 12),
            'iyy': str(mass * (width ** 2 + height ** 2) / 12),
            'izz': str(mass * (width ** 2 + depth ** 2) / 12),
        })
        size = build.inertia_box('fixture', mass, tensor)
        self.assertAlmostEqual(size.x, width)
        self.assertAlmostEqual(size.y, depth)
        self.assertAlmostEqual(size.z, height)

    def test_the_box_rejects_nonpositive_mass(self) -> None:
        """Check the diagnostic for a mass of zero or less."""
        tensor = ET.Element('inertia', ixx='1', iyy='1', izz='1')
        for mass in (0, -1):
            with self.subTest(mass=mass), self.assertRaisesRegex(ValueError, 'fixture.*mass'):
                build.inertia_box('fixture', mass, tensor)

    def test_the_box_rejects_nonpositive_principal_moments(self) -> None:
        """Keep two equal positive moments and vary the third."""
        mass = 1
        for moment in ('0', '-1'):
            tensor = ET.Element('inertia', ixx='1', iyy='1', izz=moment)
            with self.subTest(izz=moment), self.assertRaisesRegex(ValueError, 'fixture.*moments'):
                build.inertia_box('fixture', mass, tensor)

    def test_the_box_rejects_a_moment_larger_than_the_sum_of_the_others(self) -> None:
        """Require a triangle diagnostic even though every moment is positive."""
        mass = 1
        tensor = ET.Element('inertia', ixx='1', iyy='1', izz='3')
        with self.assertRaisesRegex(ValueError, 'fixture.*triangle'):
            build.inertia_box('fixture', mass, tensor)

    def test_products_must_be_strictly_below_the_threshold_in_magnitude(self) -> None:
        """Test both signs of the boundary for all three products in kg m²."""
        for product in ('ixy', 'ixz', 'iyz'):
            tensor = ET.Element('inertia', ixx='1', iyy='1', izz='1')
            tensor.set(product, str(math.nextafter(1e-12, 0)))
            self.assertAlmostEqual(build.inertia_box('fixture', 6, tensor).x, 1)
            for value in ('1e-12', '-1e-12', '1e-6'):
                tensor.set(product, value)
                with self.assertRaisesRegex(ValueError, f'fixture.*{product}'):
                    build.inertia_box('fixture', 6, tensor)

    def test_the_include_gives_the_wheel_box_sides_and_omits_a_frame_only_box(self) -> None:
        """Compare with the equivalent box of a uniform cylinder of length 25 mm."""
        wheel_width_m = 0.025
        radius_m = 0.0333
        links = include_data()['links']
        self.assertIsNone(links['base_link']['box'])
        size = links['front_left_wheel']['box']
        if size is None:
            self.fail('Missing left wheel box')
        width, depth, height = size
        self.assertAlmostEqual(width, math.sqrt(3) * radius_m)
        self.assertAlmostEqual(depth, math.sqrt(3) * radius_m)
        self.assertAlmostEqual(height, wheel_width_m)


class TestPlate(unittest.TestCase):
    """Dimensions of the geometry supplied to three.js in millimetres."""

    def test_the_plate_file_matches_its_generator_and_manifest(self) -> None:
        """Check the distributed data against a fresh drawing and the recorded checksum."""
        data = PLATE.read_bytes()
        self.assertEqual(data, build.plate_json(build.prepare_robot(URDF)).encode('utf-8'))
        entry = MANIFEST['plate']
        self.assertEqual(entry['file'], PLATE.name)
        self.assertEqual(entry['bytes'], len(data))
        self.assertEqual(entry['sha256'], hashlib.sha256(data).hexdigest())
        self.assertEqual(entry['license'], 'CC-BY-NC-SA-4.0')
        for key in ('source', 'photo'):
            self.assertTrue((ROOT / entry[key]).is_file())

    def test_the_outline_has_the_measured_span_and_reaches_both_tips(self) -> None:
        """Measure the plan view in the drive axle frame."""
        plate = json.loads(PLATE.read_bytes())
        axle_x_mm = 18.5
        length_mm = 220
        ear_span_mm = 149.25
        step_x_mm = 40
        front_x_mm = step_x_mm + 35
        step_radius_mm = 5
        along = [x + plate['rearX'] - axle_x_mm for x, _ in plate['outline']]
        across = [y for _, y in plate['outline']]
        self.assertEqual(max(along) - min(along), length_mm)
        self.assertEqual(min(along), front_x_mm - length_mm)
        self.assertEqual(max(along), front_x_mm)
        self.assertEqual(max(across) - min(across), ear_span_mm)
        for sign in (-1, 1):
            self.assertIn(sign * PLATE_BODY_WIDTH_MM / 2, across)
            step_y_mm = sign * (PLATE_BODY_WIDTH_MM / 2 + step_radius_mm)
            self.assertIn((step_x_mm, step_y_mm), zip(along, across))

    def test_the_plate_meets_the_spacers_and_reaches_the_chassis_box_top(self) -> None:
        """Compare both faces with the heights from the caster and chassis drawings."""
        plate = json.loads(PLATE.read_bytes())
        caster_joint_z_mm = 4.5
        caster_visual_z_mm = -20
        spacer_height_above_origin_mm = 15
        spacer_top_mm = caster_joint_z_mm + caster_visual_z_mm + spacer_height_above_origin_mm
        thickness_mm = 3
        box_top_mm = 2.5
        self.assertEqual(plate['bottomZ'], spacer_top_mm)
        self.assertEqual(plate['thickness'], thickness_mm)
        self.assertEqual(plate['bottomZ'] + plate['thickness'], box_top_mm)

    def test_the_four_caster_holes_keep_the_measured_spacing_from_the_rear(self) -> None:
        """Check the measured pattern independently of the caster mesh and joint."""
        plate = json.loads(PLATE.read_bytes())
        pitch_mm = 24.5
        half_span_mm = CASTER_SPAN_MM / 2
        rear_mm = 7.10
        holes = [(x, y) for x, y, _ in plate['holes'] if abs(y) == half_span_mm]
        expected = [(x, y) for x in (rear_mm, rear_mm + pitch_mm)
                    for y in (-half_span_mm, half_span_mm)]
        self.assertCountEqual(holes, expected)

    def test_each_caster_standoff_lines_up_with_its_mounting_hole(self) -> None:
        """Fit each M3 screw through the drawing at the bore center in the base mesh."""
        plate = json.loads(PLATE.read_bytes())
        root = ET.fromstring(URDF)
        base = build.child(root, 'joint[@name="rear_caster_base_joint"]')
        visual = build.child(root, 'link[@name="rear_caster_base_link"]/visual')
        offset = include_data()['visualOffsets']['rear_caster_base_link']
        origin = build.origin_xyz(base)
        mesh = build.origin_xyz(visual)
        base_x_mm = (origin.x + mesh.x + offset) * 1000 - plate['rearX']
        base_y_mm = (origin.y + mesh.y) * 1000
        # Bore centers in the base frame, from provenance/swivel_caster_30mm.md
        # (Frames at MODELS_COMMIT). The M3 screws pass through the acrylic.
        screw_diameter_mm = 3
        holes = sorted(hole for hole in plate['holes'] if abs(hole[1]) == CASTER_SPAN_MM / 2)
        bores = [(x, y) for x in (-13, 11) for y in (-15, 15)]
        for (x, y), (hole_x, hole_y, diameter) in zip(bores, holes, strict=True):
            with self.subTest(x=x, y=y):
                error = math.hypot(base_x_mm + x - hole_x, base_y_mm + y - hole_y)
                self.assertLessEqual(error, (diameter - screw_diameter_mm) / 2)

    def test_the_three_caster_meshes_move_together_while_the_urdf_pivot_stays_put(self) -> None:
        """Compare the displayed swivel axis and the URDF pivot relative to the drive axle."""
        root = ET.fromstring(URDF)
        pivot = build.child(root, 'joint[@name="rear_caster_rotation_joint"]')
        hub = build.child(root, 'joint[@name="front_left_wheel_joint"]')
        pivot_x = build.origin_xyz(pivot).x - build.origin_xyz(hub).x
        urdf_x_m = -0.0955
        hole_center_m = -0.12565
        self.assertAlmostEqual(pivot_x, urdf_x_m)
        offsets = include_data()['visualOffsets']
        for part in ('base', 'rotation', 'wheel'):
            name = f'rear_caster_{part}_link'
            self.assertAlmostEqual(pivot_x + offsets[name], hole_center_m, msg=name)

    def test_the_plate_has_the_expected_number_of_each_kind_of_opening(self) -> None:
        """Count the interior openings separately from the outer notches."""
        plate = json.loads(PLATE.read_bytes())
        round_openings = 77
        rectangular_openings = 18
        crosses = 2
        ear_slots = 2
        self.assertEqual(len(plate['holes']), round_openings)
        corners = [len(path) for path in plate['cutouts']]
        self.assertCountEqual(corners, [4] * rectangular_openings + [CROSS_CORNERS] * crosses)
        self.assertEqual(len(plate['slots']), ear_slots)

    def test_the_center_bore_and_an_asymmetric_bore_keep_their_centers_and_diameters(self) -> None:
        """Identify two round openings by independent photo readings."""
        holes = json.loads(PLATE.read_bytes())['holes']
        center_bore_mm = [104.3, 0, 20.4]
        rear_bore_mm = [17.3, -26, 3.8]
        self.assertIn(center_bore_mm, holes)
        self.assertIn(rear_bore_mm, holes)

    def test_both_crosses_have_the_photo_centers_spans_and_arm_widths(self) -> None:
        """Check the four inner corners and the two ends of each arm."""
        cutouts = json.loads(PLATE.read_bytes())['cutouts']
        crosses = [path for path in cutouts if len(path) == CROSS_CORNERS]
        center_x_mm = 146.4
        center_y_mm = 26.4
        length_mm, span_mm, arm_mm = 21, 17, 5
        # Each quadrant contains one inner corner and one corner on each arm tip.
        offsets = [(arm_mm, arm_mm), (length_mm, arm_mm), (arm_mm, span_mm)]
        for side in (-1, 1):
            expected = [(center_x_mm + along * width / 2, side * center_y_mm + across * height / 2)
                        for width, height in offsets for along in (-1, 1) for across in (-1, 1)]
            paths = [path for path in crosses if all(side * y > 0 for _, y in path)]
            self.assertEqual(len(paths), 1)
            self.assertCountEqual([(x, y) for x, y in paths[0]], expected)

    def test_the_rows_of_three_slots_mirror_each_other_across_the_plate(self) -> None:
        """Measure the rear and front groups against the photo on both sides."""
        cutouts = json.loads(PLATE.read_bytes())['cutouts']
        rectangles = [set(map(tuple, path)) for path in cutouts if len(path) == 4]
        rear_rows_mm = (37.7, 48.4, 59)
        front_columns_mm = (27, 35, 43)
        rear_column_mm, front_row_mm = 42.8, 184
        rear_length_mm, rear_width_mm = 7, 8.3
        front_length_mm, front_width_mm = 9, 4
        for side in (-1, 1):
            for row in rear_rows_mm:
                corners = {(row + along * rear_length_mm / 2,
                            side * rear_column_mm + across * rear_width_mm / 2)
                           for along in (-1, 1) for across in (-1, 1)}
                self.assertIn(corners, rectangles)
            for column in front_columns_mm:
                corners = {(front_row_mm + along * front_length_mm / 2,
                            side * column + across * front_width_mm / 2)
                           for along in (-1, 1) for across in (-1, 1)}
                self.assertIn(corners, rectangles)

    def test_each_ear_slot_has_both_end_centers_and_the_width_from_the_photo(self) -> None:
        """Check the slope as well as the width on each ear."""
        slots = json.loads(PLATE.read_bytes())['slots']
        width_mm = 4
        for side in (-1, 1):
            outer_end_mm = [196.5, side * 60]
            inner_end_mm = [209, side * 33.2]
            self.assertIn([outer_end_mm, inner_end_mm, width_mm], slots)

    def test_the_four_brackets_match_the_motor_mounts_and_measured_face_spacings(self) -> None:
        """Compare the bracket centers with the mounting bores and measured spans."""
        plate = json.loads(PLATE.read_bytes())
        bracket = plate['bracket']
        axle_x_mm = 18.5
        mount_offset_mm = 20
        self.assertEqual(plate['rearX'] + bracket['x'], axle_x_mm - mount_offset_mm)
        outer_span_mm = 112
        inner_gap_mm = 62.13
        inner = (inner_gap_mm + plate['thickness']) / 2
        outer = (outer_span_mm - plate['thickness']) / 2
        self.assertCountEqual(bracket['centers'], [-outer, -inner, inner, outer])

    def test_the_bracket_profile_has_the_expected_size_and_screw_heights(self) -> None:
        """Measure the portion beneath the plate independently of its placement."""
        bracket = json.loads(PLATE.read_bytes())['bracket']
        depth_mm = 25
        width_mm = 11.5
        lower_screw_mm = -20
        upper_screw_mm = -2.5
        self.assertEqual(min(y for _, y in bracket['outline']), -depth_mm)
        body = [x for x, y in bracket['outline'] if y < 0]
        self.assertEqual(max(body) - min(body), width_mm)
        self.assertEqual(bracket['holes'][0][1], lower_screw_mm)
        start, end, _ = bracket['slots'][0]
        self.assertEqual((start[1] + end[1]) / 2, upper_screw_mm)

    def test_the_inner_seats_and_outer_notches_fit_all_four_bracket_footprints(self) -> None:
        """Match closed seats and open notches to the upright bracket bodies."""
        plate = json.loads(PLATE.read_bytes())
        bracket = plate['bracket']
        body = [x for x, height in bracket['outline'] if height < 0]
        ends = [bracket['x'] + offset for offset in (min(body), max(body))]
        half_thickness = plate['thickness'] / 2
        edge_mm = PLATE_BODY_WIDTH_MM / 2
        rectangles = [set(map(tuple, path)) for path in plate['cutouts'] if len(path) == 4]
        for center in bracket['centers']:
            with self.subTest(center=center):
                faces = (center - half_thickness, center + half_thickness)
                if abs(center) + half_thickness < edge_mm:
                    self.assertIn({(x, y) for x in ends for y in faces}, rectangles)
                else:
                    # The outside face projects past the edge, so the notch stops there.
                    inset = min(faces, key=abs)
                    edge = math.copysign(edge_mm, center)
                    notch = [(x, y) for x, y in plate['outline']
                             if ends[0] <= x <= ends[1] and center * y > 0]
                    expected = [(ends[0], edge), (ends[0], inset),
                                (ends[1], inset), (ends[1], edge)]
                    self.assertIn(notch, [expected, expected[::-1]])


class TestMeshes(unittest.TestCase):
    """The pinned parts and the mappings for all seven mesh paths."""

    def test_only_the_listed_files_are_in_the_mesh_folder(self) -> None:
        """Check the set of model files and their notices."""
        names = {Path(file).name for file in pinned_meshes()}
        expected = names | {f'{name}.license' for name in names} | {'LICENSE', PLATE.name}
        self.assertEqual({path.name for path in (build.DATA_DIR / 'meshes').iterdir()}, expected)

    def test_each_glb_and_sidecar_matches_the_pinned_commit(self) -> None:
        """Check source paths, lengths, checksums and the full license sidecars."""
        expected = pinned_meshes()
        self.assertEqual(MANIFEST['meshes'].keys(), expected.keys())
        self.assertEqual(build.MODELS_COMMIT, MODELS_COMMIT)
        paths = {row['file'] for row in expected.values()}
        self.assertEqual(build.PART_NAMES.keys() - {PLATE.name}, paths)
        sidecar = (
            b'SPDX-FileCopyrightText: 2026 ROS Mobile Robots\n'
            b'SPDX-License-Identifier: BSD-3-Clause\n'
        )
        for name, row in expected.items():
            source = {
                'repository': MODELS_REPOSITORY,
                'commit': MODELS_COMMIT,
                'file': f"meshes/{row['file']}",
            }
            mesh = MANIFEST['meshes'][name]
            self.assertEqual(mesh['source'], source)
            self.assertEqual(build.mesh_entry(source['file']), mesh)
            self.assertEqual(mesh['bytes'], int(row['bytes']))
            self.assertEqual(mesh['sha256'], row['sha256'])
            folder = build.DATA_DIR / 'meshes'
            data = (folder / name).read_bytes()
            self.assertEqual(data[:4], b'glTF', name)
            self.assertEqual(len(data), int(row['bytes']), name)
            self.assertEqual(hashlib.sha256(data).hexdigest(), row['sha256'], name)
            self.assertEqual((folder / f'{name}.license').read_bytes(), sidecar, name)

    def test_the_common_mesh_notice_matches_the_pinned_commit(self) -> None:
        """Check the notice's commit and the full text against the pinned checksum."""
        notice = MANIFEST['mesh_license']
        self.assertEqual(build.mesh_entry('LICENSE'), notice)
        self.assertEqual(notice['source'], {
            'repository': MODELS_REPOSITORY, 'commit': MODELS_COMMIT, 'file': 'LICENSE',
        })
        digest = '9c5eb23482ed878672ff8677d4ffd9b0c604d29338b7707edc6e9a9bb5543768'
        self.assertEqual(notice['sha256'], digest)
        data = (build.DATA_DIR / 'meshes' / 'LICENSE').read_bytes()
        self.assertEqual(hashlib.sha256(data).hexdigest(), digest)

    def test_the_manifest_and_include_map_all_seven_mesh_paths(self) -> None:
        """Compare every URI and replacement with the pin and the local plate file."""
        models = pinned_meshes()
        with (FIXTURES / 'visuals.csv').open(encoding='utf-8') as source:
            expected = {
                f"package://diffbot_description/meshes/{row['path']}": row['model']
                for row in csv.DictReader(source)
            }
        paths = {uri: name if name == PLATE.name else models[name]['file']
                 for uri, name in expected.items()}
        self.assertEqual(include_data()['visuals'], expected)
        self.assertEqual(MANIFEST['visuals'], paths)
        self.assertEqual(build.prepare_robot(URDF).visuals, paths)

    def test_the_generator_copies_the_pinned_part_and_both_notices_byte_for_byte(self) -> None:
        """Substitute three local blobs for the model clone and inspect the output."""
        repository = Path('models')
        path = 'rplidar_a2/rplidar_a2.glb'
        blobs = {
            f'{MODELS_COMMIT}:meshes/{path}': b'glTF\x00\xff',
            f'{MODELS_COMMIT}:meshes/{path}.license': b'part notice\n',
            f'{MODELS_COMMIT}:LICENSE': b'common notice\n',
        }

        def read_blob(clone: Path, spec: str) -> bytes:
            """Serve only the fixture's three pinned paths."""
            if clone != repository:
                raise FileNotFoundError(clone)
            return blobs[spec]

        with (
            tempfile.TemporaryDirectory() as folder,
            mock.patch.object(build, 'DATA_DIR', Path(folder)),
            mock.patch.dict(build.PART_NAMES, {path: 'laser scanner'}, clear=True),
            mock.patch.object(build, 'git_bytes', side_effect=read_blob),
        ):
            build.copy_meshes(repository)
            for spec, expected in blobs.items():
                target = Path(folder) / 'meshes' / Path(spec.split(':')[1]).name
                self.assertEqual(target.read_bytes(), expected)
            entry = build.mesh_entry(f'meshes/{path}')
            self.assertEqual(entry['bytes'], len(b'glTF\x00\xff'))
            self.assertEqual(entry['sha256'], hashlib.sha256(b'glTF\x00\xff').hexdigest())


class TestBuildInputs(unittest.TestCase):
    """Invalid lesson data must stop the build even under python -O."""

    def test_an_unmapped_visual_mesh_stops_the_build(self) -> None:
        """Reject an unknown mesh even on a link with a collision shape."""
        with self.assertRaisesRegex(ValueError, 'Unmapped visual mesh.*unknown.stl'):
            build.prepare_robot(URDF.replace('motor.stl', 'unknown.stl'))

    def test_an_unused_mesh_stops_the_build(self) -> None:
        """Require a diagnostic naming the unmatched model."""
        with mock.patch.dict(build.PART_NAMES, {'missing.glb': 'missing'}):
            with self.assertRaisesRegex(ValueError, 'missing.glb'):
                build.check_meshes(build.prepare_robot(URDF))

    def test_a_preset_cannot_select_a_missing_link(self) -> None:
        """Reject a missing link before the view tries to select it."""
        step = build.STEPS[0]._replace(select='missing_link')
        with mock.patch.object(build, 'STEPS', [step]):
            with self.assertRaisesRegex(ValueError, 'missing_link'):
                build.check_selections(build.prepare_robot(URDF))

    def test_a_displaced_axle_stops_the_directly_above_claim(self) -> None:
        """Check each horizontal component independently."""
        prepared = build.prepare_robot(URDF)
        offset_m = 0.001
        for axis in ('x', 'y'):
            midpoint = prepared.axle_midpoint._replace(**{axis: offset_m})
            with self.subTest(axis=axis), self.assertRaisesRegex(ValueError, 'base_footprint'):
                build.axle_text(prepared._replace(axle_midpoint=midpoint))

    def test_a_blank_line_stops_the_build(self) -> None:
        """Reject an interruption of the HTML block."""
        with self.assertRaisesRegex(ValueError, 'Blank line'):
            build.check_include('<figure>\n\n</figure>')

    def test_a_template_marker_stops_the_build(self) -> None:
        """Reject Jinja expressions, statements and comments."""
        for marker in ('{{', '{%', '{#'):
            with self.subTest(marker=marker), self.assertRaisesRegex(ValueError, 'Template'):
                build.check_include(f'<p>{marker}</p>')


class TestInclude(unittest.TestCase):
    """MkDocs can insert the include, and its table lists every link."""

    def test_the_caption_precedes_all_other_children_of_the_figure(self) -> None:
        """Keep the caption first even when the viewer appends its dialog."""
        elements = elements_in(build.INCLUDE.read_text(encoding='utf-8'))
        children = [element.name for element in elements if len(element.enclosing) == 1
                    and element.enclosing[0].name == 'figure']
        self.assertEqual(children[0], 'figcaption')
        self.assertEqual(children.count('figcaption'), 1)

    def test_the_include_has_no_blank_line_or_template_marker(self) -> None:
        """Check that the HTML stays in one block without template expressions."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        self.assertNotIn('\n\n', text)
        for pair in ('{{', '{#', '{%'):
            self.assertNotIn(pair, text)

    def test_the_download_label_is_within_tolerance_of_the_local_gzip_estimate(self) -> None:
        """Compare the displayed estimate with the compressed size of the requested files."""
        tolerance_mb = 0.07
        text = build.INCLUDE.read_text(encoding='utf-8')
        shown = re.findall(r'>About ([0-9.]+) MB</small>', text)
        self.assertEqual(len(shown), 1)
        files = [build.DATA_DIR / MANIFEST['urdf'], PLATE]
        files += [build.DATA_DIR / 'meshes' / file for file in pinned_meshes()]
        size = build.viewer_bytes()
        size += sum(build.transfer_bytes(file.read_bytes()) for file in files)
        self.assertAlmostEqual(float(shown[0]), size / 1e6, delta=tolerance_mb)

    def test_gzip_reduces_the_repeated_link_text_to_under_100_bytes(self) -> None:
        """Check that the estimate accounts for compression."""
        repetitions = 1000
        limit_bytes = 100
        self.assertLess(build.transfer_bytes(b'link ' * repetitions), limit_bytes)

    def test_the_model_notes_cite_the_description_parts_and_plate_sources(self) -> None:
        """Check the source of each model and the links beside each comparison."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        notes = re.findall(r'<p class="ix-model-note">(.*?)</p>', text)
        description, visuals, plate, wheels = notes
        source = MANIFEST['source']
        package = f'{source["repository"]}/blob/{source["commit"]}/diffbot_description'
        provenance = f'{MODELS_REPOSITORY}/blob/{MODELS_COMMIT}/provenance'
        self.assertIn(f'href="{source["repository"]}/tree/{source["commit"]}"', description)
        self.assertIn(f'href="{MODELS_REPOSITORY}/tree/{MODELS_COMMIT}"', visuals)
        self.assertIn('package version 1.1.0', visuals)
        self.assertIn('DG01D-E', visuals)
        self.assertIn(f'href="{provenance}/dg01d_e_gearmotor.md#the-robots-motor-joints"', visuals)
        self.assertIn(f'href="{provenance}/rplidar_a2.md#frame"', visuals)
        self.assertIn('measured on the robot', plate)
        self.assertIn('estimates the front curve, obscured holes and parts of the brackets', plate)
        self.assertIn('href="../components/#robot-base"', plate)
        self.assertIn(f'href="{provenance}/swivel_caster_30mm.md#frames"', plate)
        self.assertIn(f'href="{package}/config/diffbot/caster_wheel.yaml"', plate)
        self.assertIn(f'href="{package}/urdf/include/common_macros.urdf.xacro#L126-L127"', plate)
        self.assertIn(f'href="{provenance}/tt_motor_wheel_65mm.md#frame"', wheels)

    def test_the_plate_and_layer_notes_explain_the_caster_position(self) -> None:
        """Check where the meshes sit and which way the URDF layers differ."""
        self.assertIn(
            'The view lines up the caster’s four spacers with the holes at the rear of the '
            'plate. The URDF places the caster pivot about 30 mm ahead of the center of '
            'those four holes.',
            model_note_text('Acrylic plate:'),
        )
        text = build.INCLUDE.read_text(encoding='utf-8')
        self.assertEqual(
            re.findall(r'<p class="ix-model-note ix-caster-note" hidden>(.*?)</p>', text),
            ['The explorer shifts the caster meshes back about 30 mm to line up the spacers '
             'with the rear holes. The other caster layers keep their URDF positions.'],
        )

    def test_the_motor_note_explains_the_overlap_in_the_explorer(self) -> None:
        """Distinguish the lengthwise mesh shift from the lateral joint position."""
        self.assertIn(
            "The explorer shifts each motor mesh along the robot's length to put the shaft on "
            'the wheel axis. The joint positions stay as the URDF defines them.',
            model_note_text('Display models:'),
        )
        self.assertIn(
            'In the explorer, each motor sits about 6 mm inward from the midpoint between its '
            'brackets and overlaps its inner bracket.', model_note_text('Acrylic plate:'),
        )

    def test_the_wheel_note_distinguishes_nominal_size_from_drawn_diameter(self) -> None:
        """Check the two sizes and the ground contact explanation."""
        text = model_note_text('Drive wheels:')
        self.assertIn("65 mm is the wheel's nominal size.", text)
        self.assertIn('66.6 mm across', text)
        self.assertIn('both 33.3 mm, so the tire meets the ground', text)

    def test_frames_gives_the_axle_and_base_heights_above_the_footprint(self) -> None:
        """Check the two heights in the explanation derived from the joint chain."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        self.assertIn(
            "In DiffBot's URDF the axle midpoint is 33.3 mm directly above "
            '<code>base_footprint</code>. <code>base_link</code> is 50.3 mm above the ground.',
            text,
        )

    def test_frames_names_the_wheel_slider_between_the_view_and_the_panels(self) -> None:
        """Check the instruction against the label of the always available control."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        control = text.index('class="ix-wheels"')
        self.assertLess(text.index('class="ix-view3d"'), control)
        self.assertLess(control, text.index('class="ix-panels"'))
        self.assertLess(text.index('class="ix-settings"'), control)
        label = 'Turn the drive wheels'
        self.assertIn(f'<label for="urdf-explorer-wheels">{label}</label>', text)
        frames = re.search(r'<p data-step-text="frames".*?</p>', text)
        if frames is None:
            self.fail('Missing Frames instruction')
        self.assertIn(
            f'Select the left drive wheel. Set <b>{label}</b> to 0°, then slide to +90°.',
            frames.group(),
        )

    def test_the_mass_step_refers_back_to_the_sphere_in_what_collides(self) -> None:
        """Check that the box comparison points to the step that shows the sphere."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        mass = re.search(r'<p data-step-text="inertia".*?</p>', text)
        if mass is None:
            self.fail('Missing mass instruction')
        self.assertIn(
            'Compare the uniform box with the sphere you saw in <b>What collides</b>.',
            mass.group(),
        )

    def test_one_set_of_camera_buttons_precedes_the_canvas_and_starts_hidden(self) -> None:
        """Check the live group, ARIA labels and tab order in the generated include."""
        elements = elements_in(build.INCLUDE.read_text(encoding='utf-8'))
        camera, = [item for item in elements if item.attributes.get('class') == 'ix-camera']
        self.assertIn('hidden', camera.attributes)
        self.assertIn('data-live', camera.attributes)
        controls = [item for item in elements
                    if any(parent.classes == 'ix-camera' for parent in item.enclosing)]
        groups = [item.attributes['aria-label'] for item in controls
                  if item.attributes.get('role') == 'group']
        self.assertEqual(groups, ['Camera', 'Turn the view'])
        buttons = [item for item in controls if item.name == 'button']
        expected_labels = [
            'Turn left', 'Tilt up', 'Tilt down', 'Turn right', 'Zoom in', 'Zoom out',
        ]
        final_classes = ['ix-whole', 'ix-enlarge']
        expected_count = len(build.VIEWS) + len(expected_labels) + len(final_classes)
        self.assertEqual(len(buttons), expected_count)
        labels = [item.attributes['aria-label'] for item in buttons
                  if 'aria-label' in item.attributes]
        self.assertEqual(labels, expected_labels)
        final_buttons = buttons[-len(final_classes):]
        self.assertEqual([item.attributes['class'] for item in final_buttons], final_classes)
        render, = [item for item in elements if item.attributes.get('class') == 'ix-render']
        self.assertLess(elements.index(buttons[-1]), elements.index(render))

    def test_the_include_pairs_each_cube_face_with_its_outward_footprint_axis(self) -> None:
        """Check the six names and signs independently of the camera positions."""
        expected = {
            'Front': [1, 0, 0], 'Back': [-1, 0, 0],
            'Left': [0, 1, 0], 'Right': [0, -1, 0],
            'Top': [0, 0, 1], 'Below': [0, 0, -1],
        }
        self.assertEqual(include_data()['cubeNormals'], expected)

    def test_reordering_the_views_keeps_the_first_camera_button_pressed(self) -> None:
        """Match every button to the camera data after reversing the views."""
        views = list(reversed(build.VIEWS))
        prepared = build.prepare_robot(URDF)
        size = build.opening_bytes(prepared)
        with mock.patch.object(build, 'VIEWS', views):
            text = build.explorer_figure(prepared, size)
        data = include_data(text)
        self.assertEqual(data['cameraTarget'], list(build.CAMERA_TARGET))
        buttons = re.findall(r'<button [^>]*data-view=".*?</button>', text)
        self.assertEqual(len(buttons), len(views))
        controls = zip(views, buttons, data['views'], strict=True)
        for index, (view, markup, camera) in enumerate(controls):
            button = ET.fromstring(markup)
            self.assertEqual(button.get('data-view'), view.view_id)
            self.assertEqual(button.text, view.label)
            self.assertEqual(button.get('aria-pressed'), 'true' if index == 0 else 'false')
            self.assertEqual(camera['id'], view.view_id)
            self.assertEqual(camera['label'], view.label)
            self.assertEqual(camera['position'], list(view.position))

    def test_the_single_table_matches_diffbots_link_records_without_a_selector(self) -> None:
        """Compare the table and panel with the fixture in URDF link order."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        self.assertNotIn('<select', text)
        self.assertIn('<summary>All DiffBot links</summary>', text)
        markup = re.findall(r'<table\b.*?</table>', text, re.DOTALL)
        self.assertEqual(len(markup), 1)
        table = ET.fromstring(markup[0])
        self.assertEqual(table.findtext('caption'), f'DiffBot: {LINK_COUNT} links')
        with (FIXTURES / 'diffbot.csv').open(encoding='utf-8') as source:
            expected = list(csv.reader(source))
        rows = table.findall('thead/tr') + table.findall('tbody/tr')
        actual = [[''.join(cell.itertext()) for cell in row] for row in rows]
        self.assertEqual(actual, expected)
        links = include_data()['links']
        for name, _, _, mass, visual, collision in expected[1:]:
            details = links[name]
            self.assertEqual(details['mass'], mass, name)
            self.assertEqual(details['visual'], visual, name)
            self.assertEqual(details['collision'], collision, name)

    def test_the_committed_include_matches_a_fresh_render(self) -> None:
        """Regenerate from the distributed inputs without xacro or any repository clones."""
        prepared = build.prepare_robot(URDF)
        size = build.opening_bytes(prepared)
        rendered = build.explorer_figure(prepared, size)
        comment = '<!-- Generated by scripts/urdf-explorer/build.py -->'
        self.assertTrue(rendered.startswith(comment))
        self.assertEqual(build.INCLUDE.read_bytes(), rendered.encode('utf-8'))


if __name__ == '__main__':
    unittest.main()

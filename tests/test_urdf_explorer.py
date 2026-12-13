"""Tests for scripts/urdf-explorer/build.py and the files that it wrote for the URDF explorer.

Run from the repository root: python -m unittest discover -s tests
"""
import csv
import hashlib
import html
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

MANIFEST = json.loads((build.DATA_DIR / 'manifest.json').read_text(encoding='utf-8'))
FIXTURES = ROOT / 'tests' / 'fixtures' / 'urdf-explorer'
MODELS_COMMIT = 'ab4c05f36979a23eb2be384674333d534634dd8c'
GITHUB = 'https://github.com/ros-mobile-robots'
MODELS_REPOSITORY = f'{GITHUB}/robot_component_models'


class LinkData(TypedDict):
    """Fixed quantities for a selected link."""

    visual: str
    collision: str
    mass: str
    box: list[float] | None


class RobotData(TypedDict):
    """The filenames or missing models for the robot's visual meshes."""

    visuals: dict[str, str | None]
    links: dict[str, LinkData]
    derived: str
    source: str


class IncludeData(TypedDict):
    """The part of the explorer's JSON that these tests read."""

    robots: dict[str, RobotData]
    cameraTarget: list[float]
    views: list[dict[str, object]]


def include_data(text: str | None = None) -> IncludeData:
    """Return the data that the include gives the explorer's script."""
    if text is None:
        text = build.INCLUDE.read_text(encoding='utf-8')
    start = text.index('class="ix-data">') + len('class="ix-data">')
    return json.loads(text[start:text.index('</script>', start)])


def prepared_robots() -> dict[str, build.PreparedRobot]:
    """Run the generator on the expanded URDFs available in CI."""
    return {
        key: build.prepare_robot(robot, (build.DATA_DIR / f'{key}.urdf').read_text('utf-8'))
        for key, robot in build.ROBOTS.items()
    }


def released_meshes() -> dict[str, dict[str, str]]:
    """Read the nine GLB records from the 1.0.0 meshes/manifest.yaml fixture."""
    with (FIXTURES / 'release.csv').open(encoding='utf-8') as source:
        return {Path(row['file']).name: row for row in csv.DictReader(source)}


class TestRobotFiles(unittest.TestCase):
    """The URDF files are the ones that the manifest describes."""

    def test_the_manifest_identifies_both_pinned_xacro_files_and_expanded_urdfs(self) -> None:
        """Check package sources independently of the generator's constants."""
        expected = {
            'diffbot': {
                'repository': f'{GITHUB}/diffbot',
                'commit': 'f5f282eed7b6a2b146d40c7d5fd641b8a339a77d',
                'file': 'diffbot_description/urdf/diffbot.urdf.xacro',
            },
            'remo': {
                'repository': f'{GITHUB}/remo_description',
                'commit': 'ab75923ddcffd4c7f9bc68ba662ffd2713599d9e',
                'file': 'urdf/remo.urdf.xacro',
            },
        }
        self.assertEqual(MANIFEST['robots'].keys(), expected.keys())
        for key, source in expected.items():
            robot = MANIFEST['robots'][key]
            self.assertEqual(robot['source'], source)
            spec = build.ROBOTS[key]
            self.assertEqual(f'{GITHUB}/{spec.repository}', source['repository'])
            self.assertEqual(spec.commit, source['commit'])
            self.assertEqual(spec.package_dir + spec.xacro, source['file'])
            data = (build.DATA_DIR / f'{key}.urdf').read_bytes()
            self.assertEqual(hashlib.sha256(data).hexdigest(), robot['sha256'], key)
            label = f"{spec.repository} at {source['commit'][:7]}"
            self.assertEqual(include_data()['robots'][key]['source'], label)

    def test_each_urdf_has_the_expected_number_of_links(self) -> None:
        """Count links in each expanded robot description."""
        counts = {key: len(ET.parse(build.DATA_DIR / robot['urdf']).getroot().findall('link'))
                  for key, robot in MANIFEST['robots'].items()}
        self.assertEqual(counts, {'diffbot': 11, 'remo': 25})

    def test_each_urdf_lists_the_notices_from_its_package(self) -> None:
        """Compare the notices with the SHA-256 digests of the pinned source files."""
        expected = {
            'diffbot': {
                'LICENSE': 'b0d605f73ba32bf2af14f3df6747d1685b57139fc085001891474d39f1dbf97b',
            },
            'remo': {
                'LICENSE': 'b25ae17f4f2b46294c81831b7b31c3460ec67f5f0166a80b55bf75aa791c5712',
                'acknowledgements.txt': (
                    '738990b4f2d5aec8f0c77691c9ffce00c4aaaa4dc5f0581b6a1f0eddc5eb13dc'
                ),
            },
        }
        for key, notices in expected.items():
            robot = MANIFEST['robots'][key]
            self.assertEqual(robot['urdf'], f'{key}.urdf')
            self.assertCountEqual(robot['notices'], [f'notices/{key}/{name}' for name in notices])
            for name, digest in notices.items():
                path = build.DATA_DIR / 'notices' / key / name
                self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), digest, path)

    def test_the_generator_copies_each_pinned_notice_to_its_manifest_path(self) -> None:
        """Supply local notice bytes at the pinned paths without using Git or xacro."""
        robots = prepared_robots()
        packages = {
            'diffbot': {'diffbot_description/LICENSE': 'LICENSE'},
            'remo': {
                'LICENSE': 'LICENSE',
                'open-source-license-acknowledgements-and-third-party-copyrights.md':
                    'acknowledgements.txt',
            },
        }
        for key, sources in packages.items():
            commit = MANIFEST['robots'][key]['source']['commit']
            notices = build.DATA_DIR / 'notices' / key
            blobs = {
                (Path(key), f'{commit}:{path}'): (notices / name).read_bytes()
                for path, name in sources.items()
            }

            def read_notice(repository: Path, spec: str) -> bytes:
                """Read only this package's pinned source paths."""
                return blobs[repository, spec]

            with (
                tempfile.TemporaryDirectory() as folder,
                mock.patch.object(build, 'DATA_DIR', Path(folder)),
                mock.patch.object(build, 'git_bytes', side_effect=read_notice),
            ):
                entry = build.write_robot(key, robots[key], Path(key))
                self.assertEqual(entry, MANIFEST['robots'][key])
                output = Path(folder) / f'{key}.urdf'
                self.assertEqual(output.read_bytes(), robots[key].urdf.encode('utf-8'))
                for name in sources.values():
                    copied = Path(folder) / 'notices' / key / name
                    self.assertEqual(copied.read_bytes(), (notices / name).read_bytes())

    def test_both_wheel_hubs_are_one_collision_radius_above_the_footprint(self) -> None:
        """Check the complete chains, signed half tracks and heights in metres."""
        expected = {
            'diffbot': {'base': 0.0503, 'half_track': 0.069, 'radius': 0.0333},
            'remo': {'base': 0.0666, 'half_track': 0.072, 'radius': 0.033},
        }
        for key, distances in expected.items():
            root = ET.parse(build.DATA_DIR / f'{key}.urdf').getroot()
            joints = {
                joint.findall('child')[0].attrib['link']: joint for joint in root.findall('joint')
            }
            base = build.footprint_position('base_link', joints)
            self.assertEqual((base.x, base.y), (0, 0))
            self.assertAlmostEqual(base.z, distances['base'])
            for side, sign in [('left', 1), ('right', -1)]:
                name = f'front_{side}_wheel'
                hub = build.footprint_position(name, joints)
                self.assertAlmostEqual(hub.x, 0)
                self.assertAlmostEqual(hub.y, sign * distances['half_track'])
                sphere = root.findall(f'link[@name="{name}"]/collision/geometry/sphere')[0]
                self.assertEqual(float(sphere.attrib['radius']), distances['radius'])
                self.assertAlmostEqual(hub.z, distances['radius'])
            text = include_data()['robots'][key]['derived']
            self.assertIn('0 mm ahead of base_footprint, 0 mm to its left', text)
            self.assertIn(f"{distances['radius'] * 1000:g} mm above the ground", text)
            self.assertIn(f"base_link is {distances['base'] * 1000:g} mm", text)

    def test_remos_camera_has_the_expected_footprint_position_and_joint_pitch(self) -> None:
        """Check the camera origin to 0.1 mm and the pitch in radians in the expanded URDF."""
        expected_position_mm = build.Vector(x=55.7, y=-0.4, z=87.9)
        expected_pitch_rad = math.pi / 9
        root = ET.parse(build.DATA_DIR / 'remo.urdf').getroot()
        joints = {
            build.child(joint, 'child').attrib['link']: joint for joint in root.findall('joint')
        }
        camera_joint = joints['camera_link']
        origin = build.child(camera_joint, 'origin')
        # The holder's axes align with base_footprint. The pitch rotates the camera about
        # its own origin, so the offset is still in the holder's axes.
        holder = build.child(camera_joint, 'parent').attrib['link']
        holder_m = build.footprint_position(holder, joints)
        offset_m = build.Vector(*map(float, origin.attrib['xyz'].split()))
        position_mm = build.Vector(*(
            round((base_m + delta_m) * 1000, 1)
            for base_m, delta_m in zip(holder_m, offset_m)
        ))
        _, pitch_rad, _ = map(float, origin.attrib['rpy'].split())
        with self.subTest('camera_link relative to base_footprint'):
            self.assertEqual(position_mm, expected_position_mm)
        with self.subTest('camera_joint pitch'):
            self.assertAlmostEqual(pitch_rad, expected_pitch_rad)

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

    def test_nonpositive_mass_or_moment_and_impossible_triangles_are_rejected(self) -> None:
        """Check the reason and the link name for each bad input."""
        for mass, largest, reason in [
            (0, 1, 'mass'), (-1, 1, 'mass'), (1, 0, 'moments'), (1, 3, 'triangle'),
        ]:
            with self.subTest(mass=mass, izz=largest):
                tensor = ET.Element('inertia', ixx='1', iyy='1', izz=str(largest))
                with self.assertRaisesRegex(ValueError, f'fixture.*{reason}'):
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
        radii_m = {'diffbot': 0.0333, 'remo': 0.033}
        for key, radius_m in radii_m.items():
            links = include_data()['robots'][key]['links']
            self.assertIsNone(links['base_link']['box'])
            size = links['front_left_wheel']['box']
            if size is None:
                self.fail(f'{key} has no left wheel box')
            width, depth, height = size
            self.assertAlmostEqual(width, math.sqrt(3) * radius_m)
            self.assertAlmostEqual(depth, math.sqrt(3) * radius_m)
            self.assertAlmostEqual(height, wheel_width_m)


class TestMeshes(unittest.TestCase):
    """The mesh folder holds exactly the parts' glTF files of the script's table."""

    def test_only_the_listed_files_are_in_the_mesh_folder(self) -> None:
        """Check the set of model files and their notices."""
        names = {Path(file).name for file in build.PART_NAMES}
        expected = names | {f'{name}.license' for name in names} | {'LICENSE'}
        self.assertEqual({path.name for path in (build.DATA_DIR / 'meshes').iterdir()}, expected)

    def test_each_glb_and_sidecar_matches_the_pinned_release(self) -> None:
        """Check release paths, lengths, checksums and the full license sidecars."""
        expected = released_meshes()
        self.assertEqual(MANIFEST['meshes'].keys(), expected.keys())
        self.assertEqual(build.MODELS_COMMIT, MODELS_COMMIT)
        self.assertEqual(set(build.PART_NAMES), {row['file'] for row in expected.values()})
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
            self.assertEqual(build.mesh_entry(source['file'], MODELS_COMMIT), mesh)
            self.assertEqual(mesh['bytes'], int(row['bytes']))
            self.assertEqual(mesh['sha256'], row['sha256'])
            folder = build.DATA_DIR / 'meshes'
            data = (folder / name).read_bytes()
            self.assertEqual(data[:4], b'glTF', name)
            self.assertEqual(len(data), int(row['bytes']), name)
            self.assertEqual(hashlib.sha256(data).hexdigest(), row['sha256'], name)
            self.assertEqual((folder / f'{name}.license').read_bytes(), sidecar, name)

    def test_the_common_mesh_notice_matches_the_pinned_release(self) -> None:
        """Check the notice's commit and the full text against the release checksum."""
        notice = MANIFEST['mesh_license']
        self.assertEqual(build.mesh_entry('LICENSE', MODELS_COMMIT), notice)
        self.assertEqual(notice['source'], {
            'repository': MODELS_REPOSITORY, 'commit': MODELS_COMMIT, 'file': 'LICENSE',
        })
        digest = '9c5eb23482ed878672ff8677d4ffd9b0c604d29338b7707edc6e9a9bb5543768'
        self.assertEqual(notice['sha256'], digest)
        data = (build.DATA_DIR / 'meshes' / 'LICENSE').read_bytes()
        self.assertEqual(hashlib.sha256(data).hexdigest(), digest)

    def test_the_manifest_and_include_map_every_visual_to_its_model_or_null(self) -> None:
        """Compare every URI and replacement, including the unmapped meshes."""
        models = released_meshes()
        robots = prepared_robots()
        data = include_data()
        with (FIXTURES / 'visuals.csv').open(encoding='utf-8') as source:
            mappings = list(csv.DictReader(source))
        for key in ('diffbot', 'remo'):
            expected = {
                f"package://{key}_description/meshes/{row['path']}": row['model'] or None
                for row in mappings if row['robot'] == key
            }
            paths = {uri: models[name]['file'] if name else None
                     for uri, name in expected.items()}
            self.assertEqual(data['robots'][key]['visuals'], expected)
            self.assertEqual(MANIFEST['robots'][key]['visuals'], paths)
            self.assertEqual(robots[key].visuals, paths)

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
            build.copy_meshes(repository, MODELS_COMMIT)
            for spec, expected in blobs.items():
                target = Path(folder) / 'meshes' / Path(spec.split(':')[1]).name
                self.assertEqual(target.read_bytes(), expected)
            entry = build.mesh_entry(f'meshes/{path}', MODELS_COMMIT)
            self.assertEqual(entry['bytes'], len(b'glTF\x00\xff'))
            self.assertEqual(entry['sha256'], hashlib.sha256(b'glTF\x00\xff').hexdigest())


class TestBuildInputs(unittest.TestCase):
    """Invalid lesson data must stop the build even under python -O."""

    def test_an_unused_mesh_stops_the_build(self) -> None:
        """Require a diagnostic naming the unmatched model."""
        with mock.patch.dict(build.PART_NAMES, {'missing.glb': 'missing'}):
            with self.assertRaisesRegex(ValueError, 'missing.glb'):
                build.check_meshes(prepared_robots())

    def test_a_preset_cannot_select_a_missing_link(self) -> None:
        """Reject a missing link before the view tries to select it."""
        step = build.STEPS[0]._replace(select='missing_link')
        with mock.patch.object(build, 'STEPS', [step]):
            with self.assertRaisesRegex(ValueError, 'missing_link'):
                build.check_selections(prepared_robots())

    def test_blank_lines_and_template_markers_are_rejected(self) -> None:
        """Reject each input that would break the MkDocs block."""
        for marker in ('\n\n', '{{', '{%', '{#'):
            with self.subTest(marker=marker), self.assertRaises(ValueError):
                build.check_include(f'<p>{marker}</p>')


class TestInclude(unittest.TestCase):
    """MkDocs can insert the include, and its tables list every link."""

    def test_the_include_has_no_blank_line_or_template_marker(self) -> None:
        """Check that the HTML stays in one block without template expressions."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        self.assertNotIn('\n\n', text)
        for pair in ('{{', '{#', '{%'):
            self.assertNotIn(pair, text)

    def test_each_download_label_is_within_tolerance_of_the_local_gzip_estimate(self) -> None:
        """Compare the displayed estimate with the compressed size of the requested files."""
        tolerance_mb = 0.07
        data = include_data()
        text = build.INCLUDE.read_text(encoding='utf-8')
        start = text.index('data-sizes="') + len('data-sizes="')
        shown = json.loads(html.unescape(text[start:text.index('"', start)]))
        for key, robot in MANIFEST['robots'].items():
            models = {file for file in data['robots'][key]['visuals'].values() if file}
            files = [build.DATA_DIR / robot['urdf']]
            files += [build.DATA_DIR / 'meshes' / file for file in models]
            size = build.viewer_bytes()
            size += sum(build.transfer_bytes(file.read_bytes()) for file in files)
            # Allow for rounding to tenths of a MB and differences between gzip versions.
            megabytes = float(shown[key].split()[0])
            message = f'{key}: run scripts/urdf-explorer/build.py'
            self.assertAlmostEqual(megabytes, size / 1e6, delta=tolerance_mb, msg=message)

    def test_gzip_reduces_the_repeated_link_text_to_under_100_bytes(self) -> None:
        """Check that the estimate accounts for compression."""
        self.assertLess(build.transfer_bytes(b'link ' * 1000), 100)

    def test_the_figure_cites_both_snapshots_and_the_display_wheels_dimensions(self) -> None:
        """Check the visible source labels and the two different heights above the ground."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        notes = re.findall(r'<p class="ix-model-note">(.*?)</p>', text)
        snapshots, visuals, wheels = notes
        for robot in MANIFEST['robots'].values():
            source = robot['source']
            pin = source['commit']
            self.assertIn(f'href="{source["repository"]}/tree/{pin}"', snapshots)
            self.assertIn(f'<code>{pin[:7]}</code>', snapshots)
        self.assertIn(f'href="{MODELS_REPOSITORY}/tree/{MODELS_COMMIT}"', visuals)
        self.assertIn('sphere, radius 12 mm', visuals)
        path = 'provenance/tt_motor_wheel_65mm.md#frame'
        self.assertIn(f'href="{MODELS_REPOSITORY}/blob/{MODELS_COMMIT}/{path}"', wheels)
        self.assertIn('The 65 mm name is nominal.', wheels)
        self.assertIn('66.6 mm across', wheels)
        self.assertIn('DiffBot both are 33.3 mm, so the tire meets the ground', wheels)
        self.assertIn('Remo both are 33.0 mm, so the tire extends about 0.3 mm below', wheels)

    def test_frames_names_the_wheel_slider_between_the_view_and_the_panels(self) -> None:
        """Check the instruction against the label of the always available control."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        control = text.index('class="ix-wheels"')
        self.assertLess(text.index('class="ix-view3d"'), control)
        self.assertLess(control, text.index('class="ix-panels"'))
        self.assertLess(control, text.index('class="ix-settings"'))
        label = 'Turn the drive wheels'
        self.assertIn(f'<label for="urdf-explorer-wheels">{label}</label>', text)
        frames = re.search(r'<p data-step-text="frames".*?</p>', text)
        if frames is None:
            self.fail('Missing Frames instruction')
        self.assertIn(
            f'Select the left drive wheel. Move <b>{label}</b> from 0° to +90°.', frames.group()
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

    def test_reordering_the_views_keeps_the_first_camera_button_pressed(self) -> None:
        """Match every button to the camera data after moving Top to the first position."""
        views = list(reversed(build.VIEWS))
        robots = prepared_robots()
        sizes = build.transfer_sizes(robots)
        with mock.patch.object(build, 'VIEWS', views):
            text = build.explorer_figure(robots, sizes, build.MODELS_COMMIT)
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

    def test_each_captioned_table_matches_its_robots_link_records(self) -> None:
        """Compare all cells with the two independent fixtures in URDF link order."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        markup = re.findall(r'<table\b.*?</table>', text, re.DOTALL)
        tables = [ET.fromstring(block) for block in markup]
        captions = {'DiffBot: 11 links': 'diffbot', 'Remo: 25 links': 'remo'}
        self.assertCountEqual([table.findtext('caption') for table in tables], captions)
        for table in tables:
            key = captions[table.findtext('caption') or '']
            with (FIXTURES / f'{key}.csv').open(encoding='utf-8') as source:
                expected = list(csv.reader(source))
            rows = table.findall('thead/tr') + table.findall('tbody/tr')
            actual = [[''.join(cell.itertext()) for cell in row] for row in rows]
            self.assertEqual(actual, expected, key)
            links = include_data()['robots'][key]['links']
            for name, _, _, mass, visual, collision in expected[1:]:
                details = links[name]
                self.assertEqual(details['mass'], mass, name)
                self.assertEqual(details['visual'], visual, name)
                self.assertEqual(details['collision'], collision, name)

    def test_the_committed_include_matches_a_fresh_render(self) -> None:
        """Regenerate from the distributed inputs without xacro or any repository clones."""
        robots = prepared_robots()
        sizes = build.transfer_sizes(robots)
        rendered = build.explorer_figure(robots, sizes, build.MODELS_COMMIT)
        comment = '<!-- Generated by scripts/urdf-explorer/build.py -->'
        self.assertTrue(rendered.startswith(comment))
        self.assertEqual(build.INCLUDE.read_bytes(), rendered.encode('utf-8'))


if __name__ == '__main__':
    unittest.main()

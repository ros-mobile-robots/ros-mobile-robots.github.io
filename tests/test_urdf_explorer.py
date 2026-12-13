"""Tests for scripts/urdf-explorer/build.py and the files that it wrote for the URDF explorer.

Run from the repository root: python -m unittest discover -s tests
"""
import hashlib
import html
import json
from pathlib import Path
import sys
from typing import TypedDict
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'urdf-explorer'))

import build  # noqa: E402

MANIFEST = json.loads((build.DATA_DIR / 'manifest.json').read_text(encoding='utf-8'))


class RobotData(TypedDict):
    """The filenames or missing models for the robot's visual meshes."""

    visuals: dict[str, str | None]


class IncludeData(TypedDict):
    """The part of the explorer's JSON that these tests read."""

    robots: dict[str, RobotData]


def include_data() -> IncludeData:
    """Return the data that the include gives the explorer's script."""
    text = build.INCLUDE.read_text(encoding='utf-8')
    start = text.index('class="ix-data">') + len('class="ix-data">')
    return json.loads(text[start:text.index('</script>', start)])


class TestRobotFiles(unittest.TestCase):
    """The URDF files are the ones that the manifest describes."""

    def test_urdf_files_match_the_manifest(self) -> None:
        """Check each expanded file's checksum and the commit of its package."""
        for key, robot in MANIFEST['robots'].items():
            data = (build.DATA_DIR / robot['urdf']).read_bytes()
            self.assertEqual(hashlib.sha256(data).hexdigest(), robot['sha256'], key)
            self.assertEqual(robot['source']['commit'], build.ROBOTS[key].commit, key)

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

    def test_base_footprint_lies_under_the_axle_midpoint(self) -> None:
        """Check that the wheel midpoint and the footprint share x and y coordinates."""
        # The explorer's fourth step says so: the two drive wheels' joints are equally far left
        # and right of the chassis frame, and the chassis joint moves them back onto base_link
        for key, robot in MANIFEST['robots'].items():
            root = ET.parse(build.DATA_DIR / robot['urdf']).getroot()
            origins = {}
            for joint in root.findall('joint'):
                xyz = build.child(joint, 'origin').attrib['xyz'].split()
                origins[joint.attrib['name']] = [float(value) for value in xyz]
            left, right = (origins[name] for name in build.ROBOTS[key].wheel_joints)
            chassis = origins['chassis_joint']
            self.assertAlmostEqual(chassis[0] + (left[0] + right[0]) / 2, 0.0, places=9, msg=key)
            self.assertAlmostEqual(chassis[1] + (left[1] + right[1]) / 2, 0.0, places=9, msg=key)

    def test_inertias_can_be_drawn_as_boxes(self) -> None:
        """Check the inertia constraints for both robots."""
        for key, robot in MANIFEST['robots'].items():
            build.check_inertias(key, (build.DATA_DIR / robot['urdf']).read_text(encoding='utf-8'))


class TestMeshes(unittest.TestCase):
    """The mesh folder holds exactly the parts' glTF files of the script's table."""

    def test_only_the_listed_files_are_in_the_mesh_folder(self) -> None:
        """Check the set of model files and their notices."""
        names = {Path(file).name for file in build.PART_NAMES}
        expected = names | {f'{name}.license' for name in names} | {'LICENSE'}
        self.assertEqual({path.name for path in (build.DATA_DIR / 'meshes').iterdir()}, expected)

    def test_mesh_files_match_the_manifest(self) -> None:
        """Check the file signatures, checksums and release commit."""
        self.assertEqual(set(MANIFEST['meshes']), {Path(file).name for file in build.PART_NAMES})
        for name, mesh in MANIFEST['meshes'].items():
            data = (build.DATA_DIR / 'meshes' / name).read_bytes()
            self.assertEqual(len(data), mesh['bytes'], name)
            self.assertEqual(hashlib.sha256(data).hexdigest(), mesh['sha256'], name)
            self.assertEqual(data[:4], b'glTF', name)
            self.assertTrue(mesh['source']['repository'].endswith('/robot_component_models'), name)
            self.assertEqual(mesh['source']['commit'], build.MODELS_COMMIT, name)

    def test_the_common_mesh_notice_matches_the_pinned_release(self) -> None:
        """Check the notice's commit and the full text against the release checksum."""
        notice = MANIFEST['mesh_license']
        self.assertEqual(notice['source']['commit'], build.MODELS_COMMIT)
        digest = '9c5eb23482ed878672ff8677d4ffd9b0c604d29338b7707edc6e9a9bb5543768'
        self.assertEqual(notice['sha256'], digest)
        data = (build.DATA_DIR / 'meshes' / 'LICENSE').read_bytes()
        self.assertEqual(hashlib.sha256(data).hexdigest(), digest)

    def test_every_visual_mesh_of_the_urdfs_is_in_the_table_or_drawn_as_a_shape(self) -> None:
        """Check the mapping from URDF mesh addresses to distributed files."""
        data = include_data()
        for key, robot in MANIFEST['robots'].items():
            root = ET.parse(build.DATA_DIR / robot['urdf']).getroot()
            uris = {build.mesh_uri(mesh.attrib['filename']) for mesh in root.iter('mesh')}
            self.assertEqual(set(data['robots'][key]['visuals']), uris, key)
            for uri, file in data['robots'][key]['visuals'].items():
                if file is not None:
                    self.assertTrue((build.DATA_DIR / 'meshes' / file).is_file(), uri)
                    self.assertEqual(Path(build.VISUALS[uri]).name, file, uri)


class TestInclude(unittest.TestCase):
    """MkDocs can insert the include, and its tables list every link."""

    def test_include_has_no_blank_line_or_template_marker(self) -> None:
        """Check that the HTML stays in one block without template expressions."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        self.assertNotIn('\n\n', text)
        for pair in ('{{', '{#', '{%'):
            self.assertNotIn(pair, text)

    def test_size_next_to_the_button_counts_the_views_code_and_the_model_files(self) -> None:
        """Compare the displayed estimate with the compressed size of the requested files."""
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
            # Versions of the compression library differ by a few kB, so the text may be off by
            # one in its last digit
            megabytes = float(shown[key].split()[0])
            message = f'{key}: run scripts/urdf-explorer/build.py'
            self.assertAlmostEqual(megabytes, size / 1e6, delta=0.07, msg=message)

    def test_compressed_size_is_smaller_for_text_that_repeats(self) -> None:
        """Check that the estimate accounts for compression."""
        self.assertLess(build.transfer_bytes(b'link ' * 1000), 100)

    def test_tables_list_every_link(self) -> None:
        """Look for every URDF link name in the include."""
        text = build.INCLUDE.read_text(encoding='utf-8')
        for robot in MANIFEST['robots'].values():
            for link in ET.parse(build.DATA_DIR / robot['urdf']).getroot().findall('link'):
                self.assertIn(f'<code>{link.get("name")}</code>', text)


if __name__ == '__main__':
    unittest.main()

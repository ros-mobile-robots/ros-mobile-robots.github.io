"""Tests for scripts/figures/interactive_figures_figures.py and the page that shows its figure.

The script writes the flow figure of docs/development/interactive-figures.md. The figure names
files of this repository and says what each one does, and the page counts the tests of the
interactive figure. The tests compare both with the repository's files.

Run from the repository root: python -m unittest discover -s tests
"""

import ast
from pathlib import Path
import re
import sys
from typing import Dict
from typing import List
from typing import NamedTuple
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
import interactive_figures_figures as figures  # noqa: E402
import motion_lab_figures  # noqa: E402

MARKER = 'data-ix="motion-lab"'
SCRIPT_NAME = 'interactive_figures_figures.py'
INCLUDE_NAME = 'interactive-figures-flow.html'
PAGE = ROOT / 'docs' / 'development' / 'interactive-figures.md'
# The page names the two suites in the same order as the commands.
TEST_FILES = {
    'Unit tests': ROOT / 'tests' / 'test_motion_lab_figures.py',
    'Browser tests': ROOT / 'tests' / 'browser' / 'test_motion_lab_page.py',
    'Explorer unit tests': ROOT / 'tests' / 'test_urdf_explorer.py',
    'Explorer browser tests': ROOT / 'tests' / 'browser' / 'test_urdf_explorer_page.py',
}
TEST_TOTALS = re.compile(r'The figure has (\d+) tests across both suites\. '
                         r'There are (\d+) unit tests and (\d+) browser tests\.')


class Arrow(NamedTuple):
    """The vertical endpoints of an arrow in the flow."""

    start_y: float
    end_y: float


class TableRow(NamedTuple):
    """A test group, its test classes and the count printed on the page."""

    group: str
    classes: List[str]
    test_count: int


class SuiteTable(NamedTuple):
    """A table's accessible name and its groups in order."""

    name: str
    rows: List[TableRow]


def flow_text(*css_classes: str) -> List[str]:
    """Read the selected SVG text elements in order of their baselines."""
    svg = ElementTree.fromstring(figures.flow_svg())
    labels = [label for label in svg.iter('text') if label.get('class') in css_classes]
    labels.sort(key=lambda label: float(label.attrib['y']))
    return [''.join(label.itertext()) for label in labels]


def drawn_arrow(path: ElementTree.Element) -> Arrow:
    """Read the vertical endpoints of a downward arrow in the SVG."""
    endpoints = re.fullmatch(r'M[^,]+,([^ ]+) V(.+)', path.attrib['d'])
    if endpoints is None:
        raise AssertionError(f'expected a vertical arrow, got {path.attrib["d"]}')
    return Arrow(start_y=float(endpoints[1]), end_y=float(endpoints[2]))


def tests_per_class(test_file: Path) -> Dict[str, int]:
    """Return the number of tests of each test class of a file that has tests."""
    module = ast.parse(test_file.read_text(encoding='utf-8'))
    counts = {}
    for node in module.body:
        if isinstance(node, ast.ClassDef):
            tests = [member for member in node.body
                     if isinstance(member, ast.FunctionDef) and member.name.startswith('test_')]
            if tests:
                counts[node.name] = len(tests)
    return counts


def group_row(row: ElementTree.Element) -> TableRow:
    """Read all three cells of a group, including classes named in the description."""
    group, description, count = row
    name = ''.join(group.itertext()).strip()
    classes = [''.join(code.itertext()).strip() for code in description.iter('code')]
    # For the page tests the class name follows the group, e.g. TestLoadingAndFallback.
    if not classes:
        classes = ['Test' + ''.join(name.title().split())]
    return TableRow(name, classes, int(''.join(count.itertext())))


def page_tables(page: str) -> List[SuiteTable]:
    """Read the complete HTML tables, including rows that span more than one line."""
    tables = []
    for markup in re.findall(r'<table\b.*?</table>', page, re.DOTALL):
        table = ElementTree.fromstring(markup)
        rows = [group_row(row) for row in table.findall('tbody/tr')]
        tables.append(SuiteTable(table.attrib['aria-label'], rows))
    return tables


class TestInclude(unittest.TestCase):
    """The include in the repository is what the script writes, and MkDocs can insert it."""

    def setUp(self) -> None:
        self.include = (ROOT / 'includes' / INCLUDE_NAME).read_text(encoding='utf-8')

    def test_script_writes_the_repository_include_with_an_ascii_locale(self) -> None:
        written = run_with_an_ascii_locale(SCRIPT_NAME)
        self.assertEqual(sorted(written), [INCLUDE_NAME])
        self.assertEqual(written[INCLUDE_NAME], self.include.encode('utf-8'),
                         f'{INCLUDE_NAME} is not what {SCRIPT_NAME} writes')

    def test_include_names_its_script_on_its_first_line(self) -> None:
        self.assertEqual(self.include.splitlines()[0],
                         f'<!-- Written by scripts/figures/{SCRIPT_NAME} -->')

    def test_include_has_no_blank_line_which_would_end_its_html_block(self) -> None:
        self.assertEqual([line for line in self.include.splitlines() if not line.strip()], [])


class TestFlow(unittest.TestCase):
    """The drawing shows the parts and the steps in their order, each part in its stage's band."""

    def test_roles_and_step_labels_alternate_from_the_top_down(self) -> None:
        # Written out: the flow that the page's list describes
        expected = [
            'Generator script', 'The script writes the include',
            'Include', 'MkDocs inserts the include',
            'Page', 'The theme checks for the figure',
            'Theme template', 'The browser loads the module',
            "Figure's module", 'The module draws the drive',
            'Live figure',
        ]
        self.assertEqual(flow_text('role', 'step-label'), expected)

    def test_the_steps_are_numbered_from_one_in_their_order(self) -> None:
        self.assertEqual(flow_text('step-number'), ['1', '2', '3', '4', '5'])

    def test_each_arrow_leads_from_the_part_above_to_the_part_of_its_step(self) -> None:
        boxes = [placed.box for stage in figures.placed_stages() for placed in stage.parts]
        svg = ElementTree.fromstring(figures.flow_svg())
        arrows = [drawn_arrow(path) for path in svg.findall('.//path[@class="arrow"]')]
        self.assertEqual(arrows, [Arrow(start_y=above.bottom, end_y=below.y)
                                  for above, below in zip(boxes, boxes[1:])])

    def test_each_part_lies_inside_the_band_of_its_stage(self) -> None:
        for stage in figures.placed_stages():
            for placed in stage.parts:
                with self.subTest(stage=stage.name, part=placed.part.role):
                    self.assertGreater(placed.box.x, stage.band.x)
                    self.assertGreater(placed.box.y, stage.band.y)
                    self.assertLess(placed.box.x + placed.box.width,
                                    stage.band.x + stage.band.width)
                    self.assertLess(placed.box.bottom, stage.band.bottom)

    def test_the_bands_follow_each_other_within_the_drawing(self) -> None:
        bands = [stage.band for stage in figures.placed_stages()]
        height = figures.flow_drawing().height
        for above, below in zip(bands, bands[1:]):
            self.assertGreater(below.y, above.bottom)
        self.assertLess(bands[-1].bottom, height)


class TestNamedFiles(unittest.TestCase):
    """Each file that the figure names exists and does what the figure says of it."""

    def read_part_source(self, part: figures.Part) -> str:
        """Return the text of a part's file."""
        return (ROOT / part.path).read_text(encoding='utf-8')

    def test_every_named_file_exists_in_the_repository(self) -> None:
        for part in figures.parts():
            if part.path:
                with self.subTest(path=part.path):
                    self.assertTrue((ROOT / part.path).is_file())

    def test_the_live_figure_is_the_only_part_without_a_file(self) -> None:
        self.assertEqual([part for part in figures.parts() if not part.path],
                         [figures.LIVE_FIGURE])

    def test_the_include_path_and_script_credit_match_the_flow(self) -> None:
        self.assertEqual(motion_lab_figures.INCLUDE, ROOT / figures.FIGURE_INCLUDE.path)
        self.assertEqual(self.read_part_source(figures.FIGURE_INCLUDE).splitlines()[0],
                         f'<!-- Written by {figures.GENERATOR_SCRIPT.path} -->')

    def test_the_page_names_the_include_in_a_snippet_line(self) -> None:
        self.assertIn(f'--8<-- "{figures.FIGURE_INCLUDE.path}"',
                      self.read_part_source(figures.PAGE).splitlines())

    def test_the_include_has_the_marker_that_the_template_looks_for(self) -> None:
        self.assertIn(MARKER, self.read_part_source(figures.FIGURE_INCLUDE))
        self.assertIn(f"'{MARKER}' in page.content", self.read_part_source(figures.THEME_TEMPLATE))

    def test_the_template_adds_the_figures_module(self) -> None:
        # The template names the module from the theme's folder, which the site serves as its root
        theme_folder = Path(figures.THEME_TEMPLATE.path).parent
        module = Path(figures.FIGURE_MODULE.path).relative_to(theme_folder)
        source = "{{ '" + module.as_posix() + "' | url }}"
        self.assertIn(f'<script type="module" src="{source}">',
                      self.read_part_source(figures.THEME_TEMPLATE))

    def test_the_module_imports_the_model_from_its_own_folder(self) -> None:
        self.assertIn("from './diffdrive.js';", self.read_part_source(figures.FIGURE_MODULE))
        self.assertTrue((ROOT / figures.FIGURE_MODULE.path).with_name('diffdrive.js').is_file())


class TestPage(unittest.TestCase):
    """The page shows the figure, lists its steps, and counts the interactive figure's tests."""

    def setUp(self) -> None:
        self.page = PAGE.read_text(encoding='utf-8')

    def test_the_guide_and_flow_omit_the_interactive_figures_marker(self) -> None:
        flow = (ROOT / 'includes' / INCLUDE_NAME).read_text(encoding='utf-8')
        self.assertNotIn(MARKER, self.page)
        self.assertNotIn(MARKER, flow)

    def test_the_page_includes_the_figure(self) -> None:
        self.assertIn(f'--8<-- "includes/{INCLUDE_NAME}"', self.page.splitlines())

    def test_the_numbered_list_has_the_steps_labels_in_their_order(self) -> None:
        items = re.findall(r'^[ \t]*\d+\. .*', self.page, re.MULTILINE)
        expected = [f'{number}. **{step.label}:** '
                    for number, step in enumerate(figures.steps(), start=1)]
        self.assertEqual(len(items), len(expected))
        for item, label in zip(items, expected, strict=True):
            self.assertTrue(item.lstrip().startswith(label), f'expected {label}in {item}')

    def test_each_figure_has_a_table_for_each_test_suite(self) -> None:
        """Check the four table names in page order."""
        self.assertEqual([table.name for table in page_tables(self.page)], list(TEST_FILES))

    def test_each_group_counts_the_tests_of_its_classes(self) -> None:
        for table in page_tables(self.page):
            counts = tests_per_class(TEST_FILES[table.name])
            for row in table.rows:
                with self.subTest(suite=table.name, group=row.group):
                    self.assertEqual(row.test_count, sum(counts[name] for name in row.classes))

    def test_each_class_contributes_to_exactly_one_group(self) -> None:
        for table in page_tables(self.page):
            named = [name for row in table.rows for name in row.classes]
            with self.subTest(suite=table.name):
                self.assertCountEqual(named, tests_per_class(TEST_FILES[table.name]).keys())

    def test_each_group_name_appears_once_in_its_table(self) -> None:
        for table in page_tables(self.page):
            groups = [row.group for row in table.rows]
            with self.subTest(suite=table.name):
                self.assertEqual(len(groups), len(set(groups)), groups)

    def test_each_figure_states_its_total_and_the_counts_for_both_suites(self) -> None:
        """Match each section's count sentence to its two test files."""
        for heading in ('Motion Lab', 'URDF explorer'):
            with self.subTest(figure=heading):
                section = self.page.split(f'### {heading}\n', 1)[1].split('\n### ', 1)[0]
                unit_table, browser_table = page_tables(section)
                unit = sum(tests_per_class(TEST_FILES[unit_table.name]).values())
                browser = sum(tests_per_class(TEST_FILES[browser_table.name]).values())
                self.assertEqual(TEST_TOTALS.findall(section),
                                 [(str(unit + browser), str(unit), str(browser))])


if __name__ == '__main__':
    unittest.main()

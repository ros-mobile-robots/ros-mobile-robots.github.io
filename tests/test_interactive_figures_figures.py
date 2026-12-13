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
from typing import FrozenSet
from typing import List
from typing import NamedTuple
import unittest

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
# The files with the interactive figure's tests, in the order of the page's tables that count
# them: the unit tests, then the browser tests
TEST_FILES = (
    ROOT / 'tests' / 'test_motion_lab_figures.py',
    ROOT / 'tests' / 'browser' / 'test_motion_lab_page.py',
)
# A text of the drawing with its CSS class and its baseline
DRAWN_TEXT = re.compile(r'<text class="([^"]*)" x="[^"]+" y="([^"]+)"[^>]*>([^<]*)</text>')
# An arrow of the drawing: a line straight down from one y to another
DRAWN_ARROW = re.compile(r'<path class="arrow" d="M[^,]+,([^ ]+) V([^"]+)"')
# A row of one of the page's tables of tests, which are HTML: its cells, a test class that a cell
# names, and the last cell with the number of tests
TABLE_ROW = re.compile(r'<tr><td>.*</td><td>(\d+)</td></tr>')
CLASS_NAME = re.compile(r'<code>(Test\w+)</code>')
# The page's sentence with the numbers of the figure's tests
TEST_TOTALS = re.compile(r'The figure has (\d+) tests across both suites\. '
                         r'There are (\d+) unit tests and (\d+) browser tests\.')


class TableRow(NamedTuple):
    """A row of one of the page's tables of tests: its test classes and its number of tests.

    A row that names no class is a group of the tests of its file's other classes.
    """

    classes: FrozenSet[str]
    test_count: int


def unescaped(text: str) -> str:
    """Return a text of the drawing as a reader sees it."""
    return text.replace('&lt;', '<').replace('&gt;', '>').replace('&amp;', '&')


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


def page_tables() -> List[List[TableRow]]:
    """Return the page's tables of tests in their order, each as the rows of its body."""
    tables: List[List[TableRow]] = []
    for line in PAGE.read_text(encoding='utf-8').splitlines():
        if line == '<table>':
            tables.append([])
        row = TABLE_ROW.fullmatch(line)
        if row:
            tables[-1].append(TableRow(frozenset(CLASS_NAME.findall(line)), int(row.group(1))))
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
        drawing, _ = figures.flow_drawing()
        placed = sorted(
            (float(baseline), unescaped(text))
            for css_class, baseline, text in DRAWN_TEXT.findall(''.join(drawing.elements))
            if css_class in ('role', 'step-label')
        )
        self.assertEqual([text for _, text in placed], expected)

    def test_the_steps_are_numbered_from_one_in_their_order(self) -> None:
        numbers = [placed.step_number for stage in figures.placed_stages()
                   for placed in stage.parts]
        self.assertEqual(numbers, list(range(len(figures.steps()) + 1)))

    def test_each_arrow_leads_from_the_part_above_to_the_part_of_its_step(self) -> None:
        boxes = [placed.box for stage in figures.placed_stages() for placed in stage.parts]
        drawing, _ = figures.flow_drawing()
        arrows = [(float(start), float(end))
                  for start, end in DRAWN_ARROW.findall(''.join(drawing.elements))]
        self.assertEqual(arrows, [(above.bottom, below.y)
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
        _, height = figures.flow_drawing()
        for above, below in zip(bands, bands[1:]):
            self.assertGreater(below.y, above.bottom)
        self.assertLess(bands[-1].bottom, height)


class TestNamedFiles(unittest.TestCase):
    """Each file that the figure names exists and does what the figure says of it."""

    def read(self, part: figures.Part) -> str:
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

    def test_the_generator_script_writes_the_named_include(self) -> None:
        self.assertEqual(motion_lab_figures.INCLUDE, ROOT / figures.FIGURE_INCLUDE.path)
        self.assertEqual(self.read(figures.FIGURE_INCLUDE).splitlines()[0],
                         f'<!-- Written by {figures.GENERATOR_SCRIPT.path} -->')

    def test_the_page_names_the_include_in_a_snippet_line(self) -> None:
        self.assertIn(f'--8<-- "{figures.FIGURE_INCLUDE.path}"',
                      self.read(figures.PAGE).splitlines())

    def test_the_include_has_the_marker_that_the_template_looks_for(self) -> None:
        self.assertIn(MARKER, self.read(figures.FIGURE_INCLUDE))
        self.assertIn(f"'{MARKER}' in page.content", self.read(figures.THEME_TEMPLATE))

    def test_the_template_adds_the_figures_module(self) -> None:
        # The template names the module from the theme's folder, which the site serves as its root
        theme_folder = Path(figures.THEME_TEMPLATE.path).parent
        module = Path(figures.FIGURE_MODULE.path).relative_to(theme_folder)
        source = "{{ '" + module.as_posix() + "' | url }}"
        self.assertIn(f'<script type="module" src="{source}">',
                      self.read(figures.THEME_TEMPLATE))

    def test_the_module_imports_the_model_from_its_own_folder(self) -> None:
        self.assertIn("from './diffdrive.js';", self.read(figures.FIGURE_MODULE))
        self.assertTrue((ROOT / figures.FIGURE_MODULE.path).with_name('diffdrive.js').is_file())


class TestPage(unittest.TestCase):
    """The page shows the figure, lists its steps, and counts the interactive figure's tests."""

    def setUp(self) -> None:
        self.page = PAGE.read_text(encoding='utf-8')

    def test_the_flow_does_not_trigger_the_interactive_figures_loader(self) -> None:
        flow = (ROOT / 'includes' / INCLUDE_NAME).read_text(encoding='utf-8')
        self.assertNotIn(MARKER, self.page)
        self.assertNotIn(MARKER, flow)

    def test_the_page_includes_the_figure(self) -> None:
        self.assertIn(f'--8<-- "includes/{INCLUDE_NAME}"', self.page.splitlines())

    def test_the_numbered_list_has_the_steps_labels_in_their_order(self) -> None:
        for number, step in enumerate(figures.steps(), start=1):
            with self.subTest(step=number):
                self.assertIn(f'\n{number}. **{step.label}:** ', self.page)

    def test_the_page_has_a_table_for_the_unit_tests_and_one_for_the_browser_tests(self) -> None:
        self.assertEqual(len(page_tables()), len(TEST_FILES))

    def test_a_row_that_names_classes_counts_the_tests_of_those_classes(self) -> None:
        for rows, test_file in zip(page_tables(), TEST_FILES, strict=True):
            counts = tests_per_class(test_file)
            for row in rows:
                if row.classes:
                    with self.subTest(classes=sorted(row.classes)):
                        self.assertEqual(row.test_count,
                                         sum(counts[name] for name in row.classes))

    def test_the_rows_that_name_no_class_count_the_tests_of_the_other_classes(self) -> None:
        for rows, test_file in zip(page_tables(), TEST_FILES, strict=True):
            counts = tests_per_class(test_file)
            named = {name for row in rows for name in row.classes}
            other_tests = sum(count for name, count in counts.items() if name not in named)
            with self.subTest(test_file=test_file.name):
                self.assertEqual(sum(row.test_count for row in rows if not row.classes),
                                 other_tests)

    def test_no_test_class_stands_in_two_rows(self) -> None:
        for rows in page_tables():
            named = [name for row in rows for name in row.classes]
            self.assertEqual(len(named), len(set(named)), named)

    def test_the_page_states_the_numbers_of_unit_and_browser_tests(self) -> None:
        totals = TEST_TOTALS.search(self.page)
        if totals is None:
            raise AssertionError('the page has no sentence with the numbers of tests')
        unit, browser = (sum(tests_per_class(test_file).values()) for test_file in TEST_FILES)
        self.assertEqual([int(number) for number in totals.groups()],
                         [unit + browser, unit, browser])


if __name__ == '__main__':
    unittest.main()

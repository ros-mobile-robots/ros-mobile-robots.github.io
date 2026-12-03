"""Tests for scripts/figures/imu_noise_figures.py.

The script writes the figures about the IMU's bias and noise at rest as eight includes.

Run from the repository root: python -m unittest discover -s tests
"""

import importlib.util
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from types import ModuleType
from typing import Any
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Sequence
from typing import Tuple
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
FIGURES = ROOT / 'scripts' / 'figures'
SCRIPT = FIGURES / 'imu_noise_figures.py'
TESTS_PAGE = ROOT / 'docs' / 'packages' / 'imu' / 'noise-at-rest-tests.md'
# An entry of the page's list "The test classes": the names of its classes, in a link or as
# inline code, then their numbers of tests, such as "2 + 2 tests:"
CLASS_LIST_ENTRY = re.compile(
    r'- \*\*(?:\[(?P<names>[^\]]+)\]\([^)]*\)|(?P<plain>`Test[^*]*?)), '
    r'(?P<counts>[\d +]+) tests:\*\*')
# The includes whose figure has a narrow and a wide layout
TWO_LAYOUT_INCLUDES = ['imu-noise-test-flow.html', 'imu-noise-test-intervals.html',
                       'imu-noise-test-stamps-back.html', 'imu-noise-trace.html',
                       'imu-noise-turn.html']
INCLUDE_NAMES = ['imu-noise-test-flow.html', 'imu-noise-test-gravity.html',
                 'imu-noise-test-intervals.html', 'imu-noise-test-measured.html',
                 'imu-noise-test-stamps-back.html', 'imu-noise-test-variance.html',
                 'imu-noise-three-readings.html', 'imu-noise-trace.html', 'imu-noise-turn.html']
# With these variables, Python's default encoding for a text file is ASCII: the C locale, without
# Python's own switch to UTF-8 for that locale
ASCII_LOCALE = {'LC_ALL': 'C', 'LANG': 'C', 'PYTHONCOERCECLOCALE': '0', 'PYTHONUTF8': '0'}
# The drawings write their coordinates with one decimal
SVG_COORDINATE_TOLERANCE = 0.1
# The text that a label with the mean's symbol starts with: the ω and its index z. The bar
# over the ω is a path of its own
MEAN_SYMBOL_TEXT = 'ωz'
# The bar must lie over the ω: within this distance right of the text's start and this height
# range above its baseline
MEAN_BAR_REACH = 12
MEAN_BAR_HEIGHTS = (10, 14)
MEAN_BAR_SHORTEST = 5  # a bar shorter than this doesn't span the ω visibly
ROOM_UNDER_A_LINE = 5  # px, below a line's baseline, for its descenders and some air
# The bar's path: a move and a horizontal line, nothing else
MEAN_BAR_PATH = re.compile(r'M(-?[\d.]+),(-?[\d.]+) H(-?[\d.]+)')
# A tilde's path: its start, the first half wave's control point and end, and the second half
# wave's end. SVG mirrors the control point for the second one
TILDE_PATH = re.compile(r'M(-?[\d.]+),(-?[\d.]+) q(-?[\d.]+),(-?[\d.]+) (-?[\d.]+),0 '
                        r't(-?[\d.]+),0')
TILDE_HEIGHTS = (6, 10)  # px, how far above its symbol's baseline a tilde starts
VISIBLE_WAVE = 0.7  # px, how far a tilde rises and falls at least
VISIBLE_TILDE_WIDTH = 4  # px
# The three-readings label stands over the mean's line: the line runs through the symbol
MEAN_SYMBOL_REACH = 16
# The trace's legend as a reader sees it, one entry for each kind of mark
EXPECTED_LEGEND = ['reading, one every 20 ms', 'ωz estimates the bias b',
                   'ωz ± s: one sample standard deviation', 'output steps, 1/900 rad/s apart']
# The turn figure's legend as a reader sees it, and the labels of its two arrows
EXPECTED_TURN_LEGEND = ['ωz(t): the true yaw rate', 'ωz(t) + b: shifted by the bias',
                        'ωz,i: a reading, one every 20 ms']
TURN_ARROW_LABELS = ['b', 'ni']
# The turn's true yaw rate may change by at most this much between two points 10 ms apart: a
# smooth start and end, not a jump
TURN_LARGEST_STEP = 0.03  # rad/s
# A vertical line with an arrowhead: the line's start and end, and the head's tip
VERTICAL_LINE = re.compile(r'M(-?[\d.]+),(-?[\d.]+) V(-?[\d.]+)')
HEAD_TIP = re.compile(r'M(-?[\d.]+),(-?[\d.]+) L')
# An arrowhead: its tip, then the two corners of its base
HEAD = re.compile(r'M(-?[\d.]+),(-?[\d.]+) L(-?[\d.]+),(-?[\d.]+) L(-?[\d.]+),(-?[\d.]+) z')
# The example's three yaw rates at the marked reading, in rad/s: the true yaw rate, the true yaw
# rate plus the bias, and the reading
EXPECTED_MARKED_RATES = (0.50, 0.60, 0.54)
EXPECTED_MARKED_SECONDS = 0.90
# On the ramp up at 0.40 s: the true yaw rate and the true yaw rate plus the bias, in rad/s
EXPECTED_RAMP_SECONDS = 0.40
EXPECTED_RAMP_RATES = (0.125, 0.225)
# A reading on the ramp up, which lies on neither curve
RAMP_READING_INDEX = 20
# A point of a curve's path or a dot
PATH_POINT = re.compile(r'(-?[\d.]+),(-?[\d.]+)')
# The synthetic recording that the trace figure's caption describes
EXPECTED_DURATION_SECONDS = 180
EXPECTED_SAMPLE_RATE_HZ = 50


def run_with_an_ascii_locale() -> Dict[str, bytes]:
    """Run the script with an ASCII locale and return the includes it writes, by file name.

    The script runs in an empty folder, so the repository's includes stay as they are.
    """
    with tempfile.TemporaryDirectory() as folder:
        includes = Path(folder) / 'includes'
        includes.mkdir()
        run = subprocess.run([sys.executable, str(SCRIPT)], cwd=folder,
                             env={**os.environ, **ASCII_LOCALE}, capture_output=True, text=True)
        if run.returncode != 0:
            raise RuntimeError(f'{SCRIPT.name} failed: {run.stderr.strip()}')
        return {include.name: include.read_bytes() for include in includes.iterdir()}


def load_script() -> ModuleType:
    """Return the script as a module, without running its main part.

    The script imports localization_figures.py from its own folder, which Python finds for a
    script that it runs, and which this function adds for the import.
    """
    sys.path.insert(0, str(FIGURES))
    try:
        specification = importlib.util.spec_from_file_location(SCRIPT.stem, SCRIPT)
        assert specification is not None and specification.loader is not None
        module = importlib.util.module_from_spec(specification)
        specification.loader.exec_module(module)
    finally:
        sys.path.remove(str(FIGURES))
    return module


def two_steps(figures: ModuleType) -> Sequence[Any]:
    """Return a read step with nine tests in three classes and a print step with five in one."""
    return (figures.ToolStep('Read', 'read()', (figures.ClassOfTests('TestOpen', 2),
                                                figures.ClassOfTests('TestParse', 3),
                                                figures.ClassOfTests('TestCheck', 4))),
            figures.ToolStep('Print', 'show()', (figures.ClassOfTests('TestShow', 5),)))


def page_test_counts() -> List[Tuple[str, int]]:
    """Return each test class and its number of tests, in the order of the tests page's list."""
    counts: List[Tuple[str, int]] = []
    for line in TESTS_PAGE.read_text(encoding='utf-8').splitlines():
        entry = CLASS_LIST_ENTRY.match(line)
        if entry:
            names = re.findall(r'`(Test\w+)`', entry['names'] or entry['plain'])
            test_counts = (int(count) for count in entry['counts'].split('+'))
            counts.extend(zip(names, test_counts, strict=True))
    return counts


class TestIncludes(unittest.TestCase):
    """The script writes the repository's includes, whatever the locale's encoding is.

    The includes have characters outside ASCII, such as the minus sign and the Greek delta.
    """

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        written = run_with_an_ascii_locale()
        self.assertEqual(sorted(written), INCLUDE_NAMES)
        for include_name in INCLUDE_NAMES:
            committed = (ROOT / 'includes' / include_name).read_bytes()
            self.assertEqual(written[include_name], committed,
                             f'{include_name} is not what {SCRIPT.name} writes')


class TestSyntheticTrace(unittest.TestCase):
    """The trace figure's readings are a synthetic recording: 180 s at 50 Hz on output steps.

    The page's caption gives the recording's mean and standard deviation, so the recording has
    to be the same in every run.
    """

    def test_synthetic_trace_has_180_s_of_readings_at_50_hz(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        self.assertEqual(len(trace.readings), EXPECTED_DURATION_SECONDS * EXPECTED_SAMPLE_RATE_HZ)

    def test_synthetic_trace_readings_are_whole_gyroscope_output_steps(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        for reading in trace.readings:
            steps = reading / figures.GYROSCOPE_STEP
            self.assertAlmostEqual(steps, round(steps))

    def test_synthetic_trace_is_the_same_in_every_run(self) -> None:
        figures = load_script()
        self.assertEqual(figures.synthetic_trace(), figures.synthetic_trace())


class TestIncludeComment(unittest.TestCase):
    """Each include starts with the comment that names the script."""

    def test_each_include_starts_with_the_comment_that_names_the_script(self) -> None:
        for include_name in INCLUDE_NAMES:
            text = (ROOT / 'includes' / include_name).read_text(encoding='utf-8')
            self.assertTrue(text.startswith(
                '<!-- Written by scripts/figures/imu_noise_figures.py -->\n'), include_name)


class TestTexts(unittest.TestCase):
    """The figures' texts are built from the script's values."""

    def test_listed_joins_the_last_value_with_and(self) -> None:
        self.assertEqual(load_script().listed(['1', '2', '3', '4']), '1, 2, 3 and 4')

    def test_listed_gives_a_single_value_alone(self) -> None:
        self.assertEqual(load_script().listed(['1']), '1')

    def test_steps_in_words_names_zero_one_step_and_more_steps(self) -> None:
        figures = load_script()
        self.assertEqual([figures.steps_in_words(steps) for steps in (0, 1, 2)],
                         ['zero', 'one output step', 'two output steps'])

    def test_signed_value_with_decimals_gives_the_sign_a_minus_sign_and_the_decimals(
            self) -> None:
        figures = load_script()
        self.assertEqual(figures.signed_value_with_decimals(0.0014, 5), '+0.00140')
        self.assertEqual(figures.signed_value_with_decimals(-0.00148, 4), '−0.0015')

    def test_stamps_back_title_describes_the_repeat_the_step_back_and_the_last_stamp(
            self) -> None:
        figures = load_script()
        self.assertEqual(
            figures.stamps_back_title(figures.STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK),
            'Five messages in the order of the recording, each at its header stamp. The third '
            'message repeats the stamp of the second, 20 ms. The fourth is stamped 10 ms, '
            'earlier than the third. The fifth is stamped 80 ms')


class TestTraceLayouts(unittest.TestCase):
    """The trace figure has a narrow and a wide layout, each with the readings and a legend."""

    def test_trace_legend_pairs_the_mean_label_with_the_solid_mean_line(self) -> None:
        """Check the mark a reader sees beside the mean in each layout."""
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            elements = list(ElementTree.fromstring(figures.trace_figure(trace, layout).svg()))
            mean_label_index = next(
                index for index, element in enumerate(elements)
                if element.tag == 'text'
                and ''.join(element.itertext()).startswith(f'{MEAN_SYMBOL_TEXT} estimates'))
            self.assertEqual(elements[mean_label_index - 1].get('class'), 'mean-line',
                             layout.name)

    def test_each_trace_layout_draws_the_solid_mean_line_between_the_dashed_spread_lines(
            self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            # The plot's lines start at its left edge. The legend's marks start elsewhere
            lines = list(re.finditer(
                r'<path class="(?P<kind>mean-line|spread-line)" '
                rf'd="M{figures.TRACE_PLOT_LEFT},(?P<y>[\d.]+) ',
                figures.trace_figure(trace, layout).svg()))
            self.assertEqual([line['kind'] for line in lines],
                             ['spread-line', 'mean-line', 'spread-line'], layout.name)
            upper_y, mean_y, lower_y = (float(line['y']) for line in lines)
            self.assertLess(upper_y, mean_y, layout.name)
            self.assertAlmostEqual(mean_y, figures.trace_y(trace.mean),
                                   delta=SVG_COORDINATE_TOLERANCE, msg=layout.name)
            self.assertLess(mean_y, lower_y, layout.name)

    def test_each_trace_layout_draws_the_first_seconds_readings_and_the_legends_dot(
            self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        shown = figures.TRACE_SHOWN_DURATION * figures.SAMPLE_RATE
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            self.assertEqual(svg.count('class="reading"'), shown + 1, layout.name)

    def test_each_trace_layout_uses_its_configured_viewbox_width(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            self.assertIn(f'viewBox="0 0 {layout.width} ', svg)

    def test_trace_x_spans_the_plot_of_each_layout(self) -> None:
        figures = load_script()
        for layout in figures.TRACE_LAYOUTS:
            self.assertEqual(figures.trace_x(0, layout), figures.TRACE_PLOT_LEFT, layout.name)
            self.assertEqual(figures.trace_x(figures.TRACE_SHOWN_DURATION, layout),
                             layout.plot_right, layout.name)

    def test_each_trace_layout_has_its_expected_time_tick_count(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        # A tick every 0.5 s in the narrow layout and every 0.2 s in the wide one, over 1 s
        tick_counts = {'imu-noise-trace': 3, 'imu-noise-trace-wide': 6}
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            self.assertEqual(svg.count('class="tick"'), tick_counts[layout.name], layout.name)

    def test_each_trace_layout_shows_the_four_legend_entries_once(self) -> None:
        """Check the legend's texts: the reading, the mean, the band and the output steps."""
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            svg = figures.trace_figure(trace, layout).svg()
            texts = [''.join(element.itertext())
                     for element in ElementTree.fromstring(svg).iter('text')]
            for label in EXPECTED_LEGEND:
                self.assertEqual(texts.count(label), 1, f'{label} in {layout.name}')

    def test_trace_lines_are_labeled_with_the_mean_and_s_from_top_to_bottom(self) -> None:
        """Check the labels beside the three lines and zero, from the top of the plot down."""
        figures = load_script()
        trace = figures.synthetic_trace()
        for layout in figures.TRACE_LAYOUTS:
            svg = ElementTree.fromstring(figures.trace_figure(trace, layout).svg())
            beside = sorted((float(element.attrib['y']), ''.join(element.itertext()))
                            for element in svg.iter('text')
                            if float(element.attrib['x']) == layout.plot_right + 5)
            self.assertEqual([label for _, label in beside],
                             ['ωz + s', 'ωz', 'ωz − s', 'zero'], layout.name)

    def test_trace_legend_has_two_rows_fewer_in_two_columns_than_in_one(self) -> None:
        figures = load_script()
        trace = figures.synthetic_trace()
        narrow, wide = (figures.trace_figure(trace, layout) for layout in figures.TRACE_LAYOUTS)
        self.assertEqual(narrow.height - wide.height, 2 * figures.TRACE_LEGEND_ROW_HEIGHT)

    def test_each_two_layout_include_holds_both_in_the_block_that_chooses_one(self) -> None:
        for include_name in TWO_LAYOUT_INCLUDES:
            text = (ROOT / 'includes' / include_name).read_text(encoding='utf-8')
            root = ElementTree.fromstring(f'<root>{text}</root>')
            wrapped_figures = root.findall("./div[@class='lv-space']/figure")
            self.assertEqual(len(wrapped_figures), 1, include_name)
            drawings = wrapped_figures[0].findall('svg')
            self.assertEqual([drawing.get('class') for drawing in drawings],
                             ['lv-fig lv-layout-narrow', 'lv-fig lv-layout-wide'], include_name)


class Tilde(NamedTuple):
    """A drawn tilde: where it starts, how wide it is, and how far it rises and falls, in px."""

    x: float
    y: float
    width: float
    rise: float
    fall: float


def drawn_tildes(svg: ElementTree.Element) -> List[Tilde]:
    """Return the drawn tildes, and fail when an accent isn't one."""
    tildes = []
    for element in svg.iter('path'):
        if element.get('class') != 'accent':
            continue
        path = TILDE_PATH.fullmatch(element.attrib['d'])
        if path is None:
            raise AssertionError(f'{element.attrib["d"]} is no tilde')
        # A quadratic curve reaches half of its control point's height
        x, y, _, control_height, first_width, second_width = (float(value)
                                                              for value in path.groups())
        tildes.append(Tilde(x, y, first_width + second_width, -control_height / 2,
                            -control_height / 2))
    return tildes


def is_over(tilde: Tilde, x: float, y: float) -> bool:
    """Return whether a tilde lies over the ω whose text starts at x, y."""
    return (x < tilde.x < x + MEAN_BAR_SHORTEST
            and TILDE_HEIGHTS[0] < y - tilde.y < TILDE_HEIGHTS[1])


class TestMeanSymbol(unittest.TestCase):
    """Each label with the mean's symbol has the bar over its ω, in the trace and the readings."""

    def test_every_mean_symbol_has_one_bar_over_its_omega(self) -> None:
        """Check that each symbol has one horizontal bar, wide enough, just above its ω."""
        figures = load_script()
        trace = figures.synthetic_trace()
        drawings = [figures.trace_figure(trace, layout) for layout in figures.TRACE_LAYOUTS]
        drawings.append(figures.three_readings_figure())
        for drawing in drawings:
            svg = ElementTree.fromstring(drawing.svg())
            starts = [(float(element.attrib['x']), float(element.attrib['y']))
                      for element in svg.iter('text')
                      if ''.join(element.itertext()).startswith(MEAN_SYMBOL_TEXT)]
            paths = [MEAN_BAR_PATH.fullmatch(element.attrib['d'])
                     for element in svg.iter('path') if element.get('class') == 'mean-bar']
            bars = [tuple(float(value) for value in path.groups()) for path in paths if path]
            self.assertEqual(len(bars), len(paths), f"{drawing.name}: a bar that isn't horizontal")
            self.assertTrue(starts, drawing.name)
            self.assertEqual(len(bars), len(starts), drawing.name)
            for x, y in starts:
                over = [(start, bar_y, end) for start, bar_y, end in bars
                        if x < start and start + MEAN_BAR_SHORTEST <= end < x + MEAN_BAR_REACH
                        and MEAN_BAR_HEIGHTS[0] < y - bar_y < MEAN_BAR_HEIGHTS[1]]
                self.assertEqual(len(over), 1, f'{drawing.name} at {x}, {y}')

    def test_every_mean_symbol_has_one_tilde_between_its_omega_and_its_bar(self) -> None:
        """Check the tildes' number and places in the trace's layouts and the three readings."""
        figures = load_script()
        trace = figures.synthetic_trace()
        drawings = [figures.trace_figure(trace, layout) for layout in figures.TRACE_LAYOUTS]
        drawings.append(figures.three_readings_figure())
        for drawing in drawings:
            svg = ElementTree.fromstring(drawing.svg())
            starts = [(float(element.attrib['x']), float(element.attrib['y']))
                      for element in svg.iter('text')
                      if ''.join(element.itertext()).startswith(MEAN_SYMBOL_TEXT)]
            self.assertTrue(starts, drawing.name)
            tildes = drawn_tildes(svg)
            self.assertEqual(len(tildes), len(starts), drawing.name)
            for x, y in starts:
                over = [tilde for tilde in tildes if is_over(tilde, x, y)]
                self.assertEqual(len(over), 1, f'{drawing.name} at {x}, {y}')

    def test_every_drawn_tilde_visibly_rises_and_falls_across_its_width(self) -> None:
        """Check each tilde's wave, which tells it from a bar or a stroke, in every layout."""
        figures = load_script()
        trace = figures.synthetic_trace()
        drawings = [figures.trace_figure(trace, layout) for layout in figures.TRACE_LAYOUTS]
        drawings += [figures.turn_figure(layout) for layout in figures.TURN_LAYOUTS]
        drawings.append(figures.three_readings_figure())
        for drawing in drawings:
            tildes = drawn_tildes(ElementTree.fromstring(drawing.svg()))
            self.assertTrue(tildes, drawing.name)
            for tilde in tildes:
                self.assertGreater(tilde.width, VISIBLE_TILDE_WIDTH, drawing.name)
                self.assertGreater(tilde.rise, VISIBLE_WAVE, drawing.name)
                self.assertGreater(tilde.fall, VISIBLE_WAVE, drawing.name)

    def test_three_readings_figure_leaves_room_between_its_unit_and_the_means_bar(self) -> None:
        """Check the distance from the unit's baseline to the bar below it."""
        figures = load_script()
        svg = ElementTree.fromstring(figures.three_readings_figure().svg())
        units = [element for element in svg.iter('text')
                 if ''.join(element.itertext()) == 'angular_velocity.z in rad/s']
        bars = [MEAN_BAR_PATH.fullmatch(element.attrib['d'])
                for element in svg.iter('path') if element.get('class') == 'mean-bar']
        self.assertEqual((len(units), len(bars)), (1, 1))
        bar = bars[0]
        assert bar is not None
        self.assertGreater(float(bar.group(2)) - float(units[0].attrib['y']), ROOM_UNDER_A_LINE)

    def test_three_readings_figure_labels_the_mean_line_with_the_symbol_above_it(self) -> None:
        """Check that the symbol stands above the mean's line, with the line through it."""
        figures = load_script()
        svg = ElementTree.fromstring(figures.three_readings_figure().svg())
        texts = [''.join(element.itertext()) for element in svg.iter('text')]
        self.assertNotIn('mean', texts)
        labels = [element for element in svg.iter('text')
                  if ''.join(element.itertext()) == MEAN_SYMBOL_TEXT]
        lines = [re.fullmatch(r'M(-?[\d.]+),(-?[\d.]+) V(-?[\d.]+)', element.attrib['d'])
                 for element in svg.iter('path') if element.get('class') == 'mean-line']
        self.assertEqual(len(labels), 1)
        self.assertEqual(len(lines), 1)
        line = lines[0]
        assert line is not None
        line_x, line_top = float(line.group(1)), float(line.group(2))
        label_x, label_y = float(labels[0].attrib['x']), float(labels[0].attrib['y'])
        self.assertLess(label_x, line_x)
        self.assertLess(line_x, label_x + MEAN_SYMBOL_REACH)
        self.assertLess(label_y, line_top)


class TestTurnFigure(unittest.TestCase):
    """The turn figure shows the model: the true yaw rate, plus the bias, plus the noise."""

    def test_turn_rests_then_turns_then_rests_with_a_smooth_start_and_end(self) -> None:
        """Check the true yaw rate: 0 at both ends, the peak in the middle, no jump."""
        figures = load_script()
        duration = sum(figures.TURN_PHASES)
        self.assertEqual(figures.turn_true_rate(0), 0)
        self.assertEqual(figures.turn_true_rate(duration), 0)
        self.assertAlmostEqual(figures.turn_true_rate(duration / 2), figures.TURN_PEAK)
        rates = [figures.turn_true_rate(step / 100) for step in range(round(duration * 100) + 1)]
        self.assertLessEqual(max(abs(after - before) for before, after in zip(rates, rates[1:])),
                             TURN_LARGEST_STEP)

    def test_turn_readings_are_20_ms_apart_and_add_up_the_model(self) -> None:
        """Check each reading against the true yaw rate plus the bias plus its noise."""
        figures = load_script()
        samples = figures.turn_samples()
        self.assertEqual(samples[0].seconds, 0)
        self.assertAlmostEqual(samples[-1].seconds, sum(figures.TURN_PHASES))
        for before, after in zip(samples, samples[1:]):
            self.assertAlmostEqual(after.seconds - before.seconds, 1 / EXPECTED_SAMPLE_RATE_HZ)
        for sample in samples:
            self.assertAlmostEqual(sample.true_rate, figures.turn_true_rate(sample.seconds))
            self.assertAlmostEqual(sample.reading,
                                   sample.true_rate + figures.TURN_BIAS + sample.noise)

    def test_marked_reading_lies_between_the_true_and_the_shifted_curve(self) -> None:
        """Check that the marked noise is negative and smaller than the bias, so arrows part."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        self.assertLess(marked.noise, 0)
        self.assertLess(marked.true_rate, marked.reading)
        self.assertLess(marked.reading, marked.true_rate + figures.TURN_BIAS)

    def test_each_turn_layout_draws_the_bias_up_and_the_noise_down_at_the_marked_reading(
            self) -> None:
        """Check where each arrow starts and where its head's tip ends, in both layouts."""
        figures = load_script()
        marked = figures.turn_samples()[figures.TURN_MARKED_INDEX]
        shifted = marked.true_rate + figures.TURN_BIAS
        expected = {'bias': (figures.turn_y(marked.true_rate), figures.turn_y(shifted)),
                    'noise': (figures.turn_y(shifted), figures.turn_y(marked.reading))}
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            paths = {element.get('class'): element.attrib['d'] for element in svg.iter('path')}
            for kind, (start_y, tip_y) in expected.items():
                line = VERTICAL_LINE.fullmatch(paths[f'{kind}-line'])
                tip = HEAD_TIP.match(paths[f'{kind}-head'])
                assert line is not None and tip is not None
                self.assertAlmostEqual(float(line.group(2)), start_y,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{kind} {layout.name}')
                self.assertAlmostEqual(float(tip.group(2)), tip_y,
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{kind} {layout.name}')
                self.assertAlmostEqual(float(tip.group(1)), float(line.group(1)),
                                       delta=SVG_COORDINATE_TOLERANCE, msg=f'{kind} {layout.name}')
                head = HEAD.fullmatch(paths[f'{kind}-head'])
                assert head is not None
                tip_head_y = float(head.group(2))
                base_ys = (float(head.group(4)), float(head.group(6)))
                # The base lies behind the tip: below it for an arrow up, above it for one down
                pointing_up = tip_y < start_y
                for base_y in base_ys:
                    self.assertEqual(base_y > tip_head_y, pointing_up, f'{kind} {layout.name}')
            bias_line = VERTICAL_LINE.fullmatch(paths['bias-line'])
            noise_line = VERTICAL_LINE.fullmatch(paths['noise-line'])
            assert bias_line is not None and noise_line is not None
            bias_x, noise_x = float(bias_line.group(1)), float(noise_line.group(1))
            marked_x = figures.turn_x(marked.seconds, layout)
            self.assertLess(bias_x, marked_x, layout.name)
            self.assertLess(marked_x, noise_x, layout.name)

    def test_each_turn_layout_plots_the_curves_and_the_readings_at_their_values(self) -> None:
        """Check the curves at the marked time, the marked dot and every reading's dot."""
        figures = load_script()
        true_rate, shifted, reading = EXPECTED_MARKED_RATES
        samples = figures.turn_samples()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            marked_x = figures.turn_x(EXPECTED_MARKED_SECONDS, layout)
            curves = {element.get('class'): element.attrib['d'] for element in svg.iter('path')
                      if element.get('class') in ('true-line', 'shifted-line')
                      and len(element.attrib['d']) > 100}
            ramp_x = figures.turn_x(EXPECTED_RAMP_SECONDS, layout)
            ramp_true, ramp_shifted = EXPECTED_RAMP_RATES
            expected_points = (('true-line', marked_x, true_rate),
                               ('shifted-line', marked_x, shifted),
                               ('true-line', ramp_x, ramp_true),
                               ('shifted-line', ramp_x, ramp_shifted))
            for kind, x, rate in expected_points:
                points = [(float(px), float(py)) for px, py in PATH_POINT.findall(curves[kind])]
                point = min(points, key=lambda candidate: abs(candidate[0] - x))
                self.assertLess(math.dist(point, (x, figures.turn_y(rate))),
                                SVG_COORDINATE_TOLERANCE, f'{kind} at {x} in {layout.name}')
            dots = [(float(element.attrib['cx']), float(element.attrib['cy']))
                    for element in svg.iter('circle') if element.get('class') == 'reading']
            for sample in samples:
                expected = (figures.turn_x(sample.seconds, layout), figures.turn_y(sample.reading))
                self.assertTrue(any(math.dist(dot, expected) < SVG_COORDINATE_TOLERANCE
                                    for dot in dots), f'{sample.seconds} s in {layout.name}')
            ramp = samples[RAMP_READING_INDEX]
            for rate in (ramp.true_rate, ramp.true_rate + figures.TURN_BIAS):
                self.assertGreater(abs(figures.turn_y(ramp.reading) - figures.turn_y(rate)),
                                   SVG_COORDINATE_TOLERANCE)
            marked = [element for element in svg.iter('circle')
                      if element.get('class') == 'marked-reading']
            self.assertEqual(len(marked), 1, layout.name)
            self.assertAlmostEqual(float(marked[0].attrib['cx']), marked_x,
                                   delta=SVG_COORDINATE_TOLERANCE)
            self.assertAlmostEqual(float(marked[0].attrib['cy']), figures.turn_y(reading),
                                   delta=SVG_COORDINATE_TOLERANCE)

    def test_each_turn_layout_draws_every_reading_and_the_legends_dot(self) -> None:
        """Count the readings' dots: one per sample and one in the legend."""
        figures = load_script()
        count = len(figures.turn_samples())
        for layout in figures.TURN_LAYOUTS:
            svg = figures.turn_figure(layout).svg()
            self.assertEqual(svg.count('class="reading"'), count + 1, layout.name)

    def test_each_turn_layout_shows_its_legend_and_arrow_labels_once(self) -> None:
        """Check the three legend entries and the labels b and n_i by their text."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            texts = [''.join(element.itertext()) for element in svg.iter('text')]
            for label in EXPECTED_TURN_LEGEND + TURN_ARROW_LABELS:
                self.assertEqual(texts.count(label), 1, f'{label} in {layout.name}')

    def test_turn_legend_marks_only_the_reading_with_a_tilde(self) -> None:
        """Check that each layout has one tilde, over the reading's ω in the legend."""
        figures = load_script()
        for layout in figures.TURN_LAYOUTS:
            svg = ElementTree.fromstring(figures.turn_figure(layout).svg())
            readings = [(float(element.attrib['x']), float(element.attrib['y']))
                        for element in svg.iter('text')
                        if ''.join(element.itertext()) == EXPECTED_TURN_LEGEND[-1]]
            self.assertEqual(len(readings), 1, layout.name)
            x, y = readings[0]
            tildes = drawn_tildes(svg)
            self.assertEqual(len(tildes), 1, layout.name)
            self.assertTrue(is_over(tildes[0], x, y), layout.name)


class TestPlotLayouts(unittest.TestCase):
    """A stamp figure's wide layout is its narrow one with a longer time axis."""

    def test_wide_stamp_figures_put_each_mark_stretch_times_as_far_right(self) -> None:
        figures = load_script()
        narrow, wide = figures.PLOT_LAYOUTS
        for drawing, stamps in (
                (figures.intervals_figure, figures.STAMPS_WITH_ONE_LONG_INTERVAL),
                (figures.stamps_back_figure, figures.STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK)):
            narrow_x = [float(x) for x in re.findall(r'<circle[^>]* cx="([\d.]+)"',
                                                     drawing(narrow).svg())]
            wide_x = [float(x) for x in re.findall(r'<circle[^>]* cx="([\d.]+)"',
                                                   drawing(wide).svg())]
            self.assertEqual(len(narrow_x), len(stamps))
            self.assertEqual(len(wide_x), len(stamps))
            for narrow_value, wide_value in zip(narrow_x, wide_x):
                self.assertAlmostEqual(wide_value, narrow_value * wide.stretch,
                                       delta=SVG_COORDINATE_TOLERANCE)

    def test_wide_stamp_figures_are_as_wide_as_the_wide_layout(self) -> None:
        figures = load_script()
        wide = figures.PLOT_LAYOUTS[1]
        for drawing in (figures.intervals_figure, figures.stamps_back_figure):
            self.assertEqual(drawing(wide).width, figures.WIDE_WIDTH, drawing.__name__)

    def test_stamp_figures_number_their_marks_from_one_in_both_layouts(self) -> None:
        figures = load_script()
        for drawing, stamps in (
                (figures.intervals_figure, figures.STAMPS_WITH_ONE_LONG_INTERVAL),
                (figures.stamps_back_figure, figures.STAMPS_WITH_A_REPEAT_AND_A_STEP_BACK)):
            for layout in figures.PLOT_LAYOUTS:
                numbers = re.findall(
                    r'<circle class="pass-mark"[^>]*/>\n<text class="letter"[^>]*>(\d+)</text>',
                    drawing(layout).svg())
                self.assertEqual(numbers,
                                 [str(number) for number in range(1, len(stamps) + 1)],
                                 f'{drawing.__name__} {layout.css_class}')

    def test_repeated_stamp_label_keeps_its_horizontal_offset_in_both_layouts(self) -> None:
        figures = load_script()
        distances = []
        for layout in figures.PLOT_LAYOUTS:
            svg = figures.stamps_back_figure(layout).svg()
            second_stamp_x = float(re.findall(r'<circle[^>]* cx="([\d.]+)"', svg)[1])
            label_x = float(re.findall(r'<text[^>]* x="([\d.]+)"[^>]*>repeated</text>', svg)[0])
            distances.append(label_x - second_stamp_x)
        self.assertGreater(distances[0], 0)
        self.assertAlmostEqual(distances[0], distances[1], delta=SVG_COORDINATE_TOLERANCE)


class TestFlowFigure(unittest.TestCase):
    """The flow figure's texts and columns are built from the steps and their test classes."""

    def test_wide_cards_fit_the_width_with_equal_gaps(self) -> None:
        figures = load_script()
        cards = figures.wide_cards(figures.TOOL_STEPS)
        gaps = [following.left - card.left - card.width
                for card, following in zip(cards, cards[1:])]
        self.assertAlmostEqual(gaps[0], gaps[1])
        self.assertGreaterEqual(gaps[0], figures.WIDE_FLOW_MIN_GAP)
        self.assertAlmostEqual(cards[-1].left + cards[-1].width,
                               figures.WIDE_WIDTH - figures.WIDE_FLOW_MARGIN)

    def test_both_flow_layouts_show_the_same_words(self) -> None:
        figures = load_script()
        narrow, wide = (re.sub(r'<title.*?</title>|<[^>]+>', ' ', drawing.svg()).split()
                        for drawing in (figures.flow_figure(), figures.wide_flow_figure()))
        self.assertEqual(sorted(narrow), sorted(wide))

    def test_middle_inside_margins_moves_a_card_that_would_leave_the_wide_drawing(self) -> None:
        figures = load_script()
        left, right = figures.WIDE_FLOW_MARGIN, figures.WIDE_WIDTH - figures.WIDE_FLOW_MARGIN
        left_card_width, right_card_width = 150, 170
        self.assertEqual(figures.middle_inside_margins(left, left_card_width),
                         left + left_card_width / 2)
        self.assertEqual(figures.middle_inside_margins(right, right_card_width),
                         right - right_card_width / 2)

    def test_middle_inside_margins_keeps_the_middle_of_a_card_inside_the_margins(self) -> None:
        figures = load_script()
        inside_center, inside_card_width = 270, 100
        self.assertEqual(figures.middle_inside_margins(inside_center, inside_card_width),
                         inside_center)

    def test_wide_flow_layout_keeps_every_card_inside_its_margins(self) -> None:
        figures = load_script()
        left, right = figures.WIDE_FLOW_MARGIN, figures.WIDE_WIDTH - figures.WIDE_FLOW_MARGIN
        cards = re.findall(r'<rect [^>]*x="(-?[\d.]+)"[^>]* width="([\d.]+)"',
                           figures.wide_flow_figure().svg())
        self.assertEqual(len(cards), len(figures.TOOL_STEPS) + 3)
        for x, width in cards:
            self.assertGreaterEqual(float(x), left)
            self.assertLessEqual(float(x) + float(width), right + SVG_COORDINATE_TOLERANCE)

    def test_wide_cards_fail_when_the_names_leave_no_room_for_the_arrows(self) -> None:
        figures = load_script()
        long_name = figures.ClassOfTests('Test' + 'LongName' * 4, 1)
        steps = [figures.ToolStep('Read', 'read()', (long_name,))] * 3
        with self.assertRaises(ValueError):
            figures.wide_cards(steps)

    def test_flow_caption_adds_up_the_tests_of_each_step(self) -> None:
        figures = load_script()
        self.assertTrue(figures.flow_caption(two_steps(figures)).startswith(
            "The test classes in a step's card call that step's functions: 9 tests at Read and "
            '5 tests at Print. '))

    def test_flow_title_names_each_step_with_its_function(self) -> None:
        figures = load_script()
        self.assertEqual(
            figures.flow_title(two_steps(figures)),
            "The tool's two steps from a bag file to the report, each with its test classes: "
            'Read with read() and Print with show(). A failed check leaves the first step to '
            'one line on stderr and status 1. TestToolOnBags runs the tool as a command')

    def test_class_columns_puts_the_second_column_right_of_the_first_columns_longest_name(
            self) -> None:
        figures = load_script()
        first, second = figures.class_columns(two_steps(figures))
        self.assertGreater(second, first + len('TestCheck') * figures.CLASS_NAME_WIDTH)

    def test_class_columns_fails_for_a_name_that_leaves_its_card(self) -> None:
        figures = load_script()
        too_long = figures.ClassOfTests('Test' + 'LongName' * 6, 1)
        steps = (figures.ToolStep('Read', 'read()', (figures.ClassOfTests('TestOpen', 2),
                                                     too_long)),)
        with self.assertRaises(ValueError):
            figures.class_columns(steps)

    def test_tool_steps_have_the_test_classes_and_counts_of_the_tests_page(self) -> None:
        figures = load_script()
        script_counts = [(test_class.name, test_class.test_count)
                         for step in figures.TOOL_STEPS for test_class in step.test_classes]
        script_counts.append((figures.COMMAND_TEST_CLASS, figures.COMMAND_TESTS_WITH_A_REPORT
                              + figures.COMMAND_TESTS_WITH_ONE_LINE))
        self.assertEqual(script_counts, page_test_counts())

    def test_tool_steps_have_the_labels_of_the_tests_pages_list_of_steps(self) -> None:
        page = TESTS_PAGE.read_text(encoding='utf-8')
        for number, step in enumerate(load_script().TOOL_STEPS, start=1):
            self.assertIn(f'\n{number}. **{step.label}:** ', page)


if __name__ == '__main__':
    unittest.main()

"""Tests for scripts/figures/pid_windup_figure.py, which draws the blocked wheel on pid.md.

Run from the repository root: python -m unittest discover -s tests
"""

import contextlib
import math
from pathlib import Path
import re
import sys
import tempfile
from typing import List
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / 'scripts' / 'figures'), str(ROOT / 'tests')]

from board_drawings import Box  # noqa: E402
from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
import pid_windup_figure  # noqa: E402
from pid_windup_figure import (  # noqa: E402
    Chart,
    check_example,
    COMMAND_CHART,
    control_steps,
    EXAMPLE,
    steps_at_limit_after_release,
    SUM_CHART,
    Variant,
    windup_caption,
    windup_figure,
)
from svg_paths import path_segments, Segment  # noqa: E402

INCLUDE = ROOT / 'includes' / 'pid-windup.html'
PAGE = ROOT / 'docs' / 'packages' / 'diffbot_base' / 'pid.md'

# Calculated by hand from the firmware's gains 0.6, 0.3 and 0.5 and a constant error of 6 rad/s
FIRST_STEP_AT_LIMIT = 140
STORED_SUM_AT_LIMIT = 834.0              # rad/s, 139 * 6
SUM_WITHOUT_THE_RULE = 2034.0            # rad/s, 339 * 6
LARGEST_COMMAND = 255
# The free wheel turns at 5.56 / 96 * 255 = 14.77 rad/s, so the first error is 6 - 14.77
SUM_AFTER_THE_FIRST_FREE_STEP = 825.23   # rad/s, 834 - 8.77
LAST_BLOCKED_STEP = 339
# From diffbot's pid.cpp at the page's pinned commit, compiled and run with the same example. For
# the PID without rule 2, its limits were set so far out that the rule never applied
FIRST_FREE_COMMAND_WITH_RULE_2 = 234
LAST_STEP_AT_LIMIT_WITHOUT_RULE_2 = 472
FIRST_COMMAND_BELOW_LIMIT_WITHOUT_RULE_2 = 252
EXTRA_STEPS_AT_LIMIT = 133
# Steps whose raw output lies so close to a whole number that gains of the type double, and not
# float as in the firmware, give a command that is smaller by 1
COMMANDS_NEXT_TO_A_WHOLE_NUMBER = {38: 72, 43: 81, 48: 90, 53: 99, 58: 108, 63: 117, 68: 126,
                                   128: 234, 133: 243, 138: 252}
COORDINATE_ERROR = 0.0501  # px, half of the last decimal place, with room for the binary value
CHARACTER_WIDTH = 6.5  # px, more than the mean width of a character of the 12 px labels
LABEL_ASCENT, LABEL_DESCENT = 12, 4  # px, above and below a label's baseline


def section(heading: str) -> str:
    """Return the page's text from a heading to the next one."""
    text = PAGE.read_text(encoding='utf-8').split(f'{heading}\n')[1]
    return re.split(r'^#+ ', text, maxsplit=1, flags=re.MULTILINE)[0]


def line_paths(variant: Variant) -> List[str]:
    """Return the paths of a PID's lines: in the legend, the sum's chart and the command's."""
    return re.findall(rf'<path class="{variant.value}" d="([^"]+)"', windup_figure())


def label_box(label: str) -> Box:
    """Return the room that a label in the figure takes."""
    match = re.search(rf'<text x="([\d.]+)" y="([\d.]+)" text-anchor="(\w+)">{label}</text>',
                      windup_figure())
    if match is None:
        raise ValueError(f'the figure has no label "{label}"')
    width = len(label) * CHARACTER_WIDTH
    left = float(match[1]) - {'middle': width / 2, 'end': width}[match[3]]
    return Box(left, float(match[2]) - LABEL_ASCENT, width, LABEL_ASCENT + LABEL_DESCENT)


def height_at(segment: Segment, x: float) -> float:
    """Return the y of a segment that isn't vertical at an x between its ends."""
    share = (x - segment.x1) / (segment.x2 - segment.x1)
    return segment.y1 + share * (segment.y2 - segment.y1)


def crosses(segment: Segment, box: Box) -> bool:
    """Return whether a segment that runs from left to right touches a box."""
    left, right = max(segment.x1, box.x), min(segment.x2, box.right)
    if left > right:
        return False
    heights = ([segment.y1, segment.y2] if segment.x1 == segment.x2
               else [height_at(segment, x) for x in (left, right)])
    return min(heights) <= box.bottom and max(heights) >= box.y


class TestInclude(unittest.TestCase):
    """The committed include is what the script writes."""

    def test_script_writes_the_repository_include_from_any_folder(self) -> None:
        """Compare the bytes that the script writes with the repository's include."""
        written = run_with_an_ascii_locale('pid_windup_figure.py')
        self.assertEqual(written, {INCLUDE.name: INCLUDE.read_bytes()})


class TestCalculation(unittest.TestCase):
    """The control steps have the values that a calculation by hand gives."""

    def setUp(self) -> None:
        """Calculate the example with both PIDs."""
        self.with_rule = control_steps(EXAMPLE, Variant.WITH_RULE_2)
        self.without_rule = control_steps(EXAMPLE, Variant.WITHOUT_RULE_2)

    def test_command_reaches_the_limit_in_the_same_step_with_both_pids(self) -> None:
        """Look for the first step with the largest motor command."""
        for steps in (self.with_rule, self.without_rule):
            first = next(step for step in steps if step.motor_command == LARGEST_COMMAND)
            self.assertEqual(first.number, FIRST_STEP_AT_LIMIT)

    def test_commands_next_to_a_whole_number_are_those_of_the_compiled_firmware(self) -> None:
        """Compare the steps in which the firmware's type float changes the motor command."""
        for steps in (self.with_rule, self.without_rule):
            commands = {number: steps[number - 1].motor_command
                        for number in COMMANDS_NEXT_TO_A_WHOLE_NUMBER}
            self.assertEqual(commands, COMMANDS_NEXT_TO_A_WHOLE_NUMBER)

    def test_only_rule_2_keeps_the_sum_level_while_the_wheel_is_blocked(self) -> None:
        """Read the stored sums from the step before the limit to the last blocked one."""
        level = slice(FIRST_STEP_AT_LIMIT - 2, LAST_BLOCKED_STEP)
        for step in self.with_rule[level]:
            self.assertAlmostEqual(step.error_sum, STORED_SUM_AT_LIMIT, msg=step)
        for before, step in zip(self.without_rule[level], self.without_rule[level][1:]):
            self.assertAlmostEqual(step.error_sum - before.error_sum, EXAMPLE.target, msg=step)
        self.assertAlmostEqual(self.without_rule[LAST_BLOCKED_STEP - 1].error_sum,
                               SUM_WITHOUT_THE_RULE)

    def test_command_leaves_the_limit_at_once_only_with_rule_2(self) -> None:
        """Compare the motor commands of the first step with a free wheel."""
        first_free = LAST_BLOCKED_STEP
        self.assertEqual(self.with_rule[first_free].motor_command, FIRST_FREE_COMMAND_WITH_RULE_2)
        self.assertEqual(self.without_rule[first_free].motor_command, LARGEST_COMMAND)
        self.assertAlmostEqual(self.with_rule[first_free].error_sum,
                               SUM_AFTER_THE_FIRST_FREE_STEP, places=2)

    def test_command_without_rule_2_stays_at_the_limit_in_every_extra_step(self) -> None:
        """Read every command from the release to the first one below the limit."""
        extra_steps = self.without_rule[LAST_BLOCKED_STEP:LAST_STEP_AT_LIMIT_WITHOUT_RULE_2]
        self.assertEqual([step.number for step in extra_steps if
                          step.motor_command != LARGEST_COMMAND], [])
        self.assertEqual(self.without_rule[LAST_STEP_AT_LIMIT_WITHOUT_RULE_2].motor_command,
                         FIRST_COMMAND_BELOW_LIMIT_WITHOUT_RULE_2)

    def test_steps_at_the_limit_are_counted_from_the_release_to_the_first_drop(self) -> None:
        """Count them with both PIDs, and again with one lower command in between."""
        self.assertEqual(steps_at_limit_after_release(EXAMPLE, Variant.WITH_RULE_2), 0)
        self.assertEqual(steps_at_limit_after_release(EXAMPLE, Variant.WITHOUT_RULE_2),
                         EXTRA_STEPS_AT_LIMIT)
        step_with_gap = 400
        steps = list(self.without_rule)
        steps[step_with_gap - 1] = steps[step_with_gap - 1]._replace(motor_command=0)
        with mock.patch.object(pid_windup_figure, 'control_steps', return_value=steps):
            self.assertEqual(steps_at_limit_after_release(EXAMPLE, Variant.WITHOUT_RULE_2),
                             step_with_gap - 1 - LAST_BLOCKED_STEP)


class TestCheckExample(unittest.TestCase):
    """An example that doesn't show what rule 2 changes stops the script."""

    def test_check_accepts_the_figures_example(self) -> None:
        """Run the check on the example that the figure draws."""
        check_example(EXAMPLE)

    def test_check_reports_a_wheel_that_comes_free_before_the_limit(self) -> None:
        """Free the wheel one step before the command reaches its limit."""
        too_early = EXAMPLE._replace(last_blocked_step=FIRST_STEP_AT_LIMIT - 1)
        with self.assertRaisesRegex(ValueError, 'below 255 in step 139'):
            check_example(too_early)

    def test_check_reports_an_example_that_ends_at_the_limit(self) -> None:
        """End the example while the PID without rule 2 is still at its limit."""
        too_short = EXAMPLE._replace(
            last_step=EXAMPLE.last_blocked_step + EXTRA_STEPS_AT_LIMIT)
        with self.assertRaisesRegex(ValueError, 'still 255 in the last step, 472'):
            check_example(too_short)

    def test_check_reports_a_free_wheel_that_rule_2_does_not_slow_down_at_once(self) -> None:
        """Let the free wheel turn at 0.1 rad/s, which leaves the raw output at 255.46."""
        with mock.patch.object(pid_windup_figure, 'SPEED_PER_COMMAND', 0.1 / LARGEST_COMMAND), \
                self.assertRaisesRegex(ValueError, 'with rule 2, .* still 255 in step 340'):
            check_example(EXAMPLE)

    def test_check_reports_an_example_in_which_rule_2_changes_no_command(self) -> None:
        """Free the wheel after its first step at the limit, before the sums differ much."""
        too_short_at_limit = EXAMPLE._replace(last_blocked_step=FIRST_STEP_AT_LIMIT)
        with self.assertRaisesRegex(ValueError, 'already below 255 in step 141'):
            check_example(too_short_at_limit)

    def test_main_keeps_the_include_when_the_check_fails(self) -> None:
        """Run the script with a wrong example in a folder that has an include."""
        include_before = b'the include of an earlier run'
        with tempfile.TemporaryDirectory() as folder:
            include = Path(folder) / 'includes' / INCLUDE.name
            include.parent.mkdir()
            include.write_bytes(include_before)
            wrong = EXAMPLE._replace(last_blocked_step=1)
            with contextlib.chdir(folder), \
                    mock.patch.object(pid_windup_figure, 'EXAMPLE', wrong), \
                    self.assertRaisesRegex(ValueError, 'below 255 in step 1,'):
                pid_windup_figure.main()
            self.assertEqual(include.read_bytes(), include_before)


class TestCharts(unittest.TestCase):
    """The drawn lines pass through the calculated values."""

    def assert_line_passes(self, path: str, chart: Chart, step: int, value: float) -> None:
        """Check that a drawn line has the height of a value at a control step."""
        x, y = chart.x_for(step), chart.y_for(value)
        segment = next(segment for segment in path_segments(path)
                       if segment.x1 - COORDINATE_ERROR <= x <= segment.x2 + COORDINATE_ERROR)
        self.assertAlmostEqual(height_at(segment, x), y, delta=0.2)

    def assert_line_is_level(self, path: str, chart: Chart, steps: range, value: float) -> None:
        """Check that a drawn line stays at a value over all steps, without a gap."""
        start, end = chart.x_for(steps[0]), chart.x_for(steps[-1])
        level = [segment for segment in path_segments(path)
                 if segment.x2 > start + COORDINATE_ERROR and segment.x1 < end - COORDINATE_ERROR]
        self.assertLessEqual(level[0].x1, start + COORDINATE_ERROR)
        self.assertGreaterEqual(level[-1].x2, end - COORDINATE_ERROR)
        for before, after in zip(level, level[1:]):
            self.assertEqual((before.x2, before.y2), (after.x1, after.y1))
        for segment in level:
            for y in (segment.y1, segment.y2):
                self.assertAlmostEqual(y, chart.y_for(value), delta=COORDINATE_ERROR)

    def test_sum_lines_pass_through_the_sums_before_the_wheel_is_free(self) -> None:
        """Read both lines of the upper chart where the wheel is still blocked."""
        for variant, error_sum in ((Variant.WITH_RULE_2, STORED_SUM_AT_LIMIT),
                                   (Variant.WITHOUT_RULE_2, SUM_WITHOUT_THE_RULE)):
            _, sum_path, _ = line_paths(variant)
            self.assert_line_passes(sum_path, SUM_CHART, LAST_BLOCKED_STEP, error_sum)

    def test_command_lines_stay_at_the_limit_until_their_first_lower_command(self) -> None:
        """Read both lines of the lower chart from the first step at the limit to the drop."""
        for variant, last_step, next_command in (
                (Variant.WITH_RULE_2, LAST_BLOCKED_STEP, FIRST_FREE_COMMAND_WITH_RULE_2),
                (Variant.WITHOUT_RULE_2, LAST_STEP_AT_LIMIT_WITHOUT_RULE_2,
                 FIRST_COMMAND_BELOW_LIMIT_WITHOUT_RULE_2)):
            with self.subTest(variant=variant):
                _, _, path = line_paths(variant)
                self.assert_line_is_level(path, COMMAND_CHART,
                                          range(FIRST_STEP_AT_LIMIT, last_step + 1),
                                          LARGEST_COMMAND)
                self.assert_line_passes(path, COMMAND_CHART, last_step + 1, next_command)

    def test_no_drawn_line_passes_through_the_wheels_labels(self) -> None:
        """Look for pieces of the drawn lines in the room of the labels in the upper chart."""
        for label in ('wheel blocked', 'wheel free'):
            box = label_box(label)
            for variant in Variant:
                _, sum_path, command_path = line_paths(variant)
                segments = path_segments(sum_path) + path_segments(command_path)
                with self.subTest(label=label, variant=variant):
                    self.assertEqual([segment for segment in segments if crosses(segment, box)],
                                     [])

    def test_time_label_is_the_extra_steps_at_the_nominal_rate(self) -> None:
        """Look for the label: 133 steps at 20 steps per second are 6.65 s."""
        self.assertIn('>6.7 s longer</text>', windup_figure())


class TestPage(unittest.TestCase):
    """The page's numbers are those of the calculation."""

    def test_table_rows_have_the_calculated_values(self) -> None:
        """Compare every column of steps 139 to 141 with the stored sums and commands."""
        rows = [line for line in section('### A blocked wheel').replace('&nbsp;', ' ').splitlines()
                if re.match(r'\| \d', line)]
        steps = control_steps(EXAMPLE, Variant.WITH_RULE_2)
        expected = []
        for before, step in zip(steps[137:140], steps[138:141]):
            tried_sum = before.error_sum + EXAMPLE.target
            rule = 3 if math.isclose(step.error_sum, tried_sum) else 2
            expected.append(
                f'| {step.number} | {before.error_sum:g} + 6 = {tried_sum:g} '
                f'| 3.6 + 0.3 · {tried_sum:g} = {3.6 + 0.3 * tried_sum:.1f} '
                f'| {step.motor_command} | {step.error_sum:g}, by rule {rule} |')
        self.assertEqual(rows, expected)

    def test_text_names_the_values_of_the_calculation(self) -> None:
        """Look for the numbers of the paragraph below the figure."""
        text = section('### A blocked wheel').replace('&nbsp;', ' ')
        for words in ('834 + 200 · 6 = 2034 rad/s without it',
                      '255 · 5.56 / 96 = 14.77 rad/s, above the target',
                      'the command falls to 234',
                      'stays at 255 through step 472 and falls to 252 in step 473',
                      '133 extra steps take 6.65 s at 20 Hz'):
            with self.subTest(words=words):
                self.assertIn(words, text)

    def test_caption_takes_its_values_from_the_example(self) -> None:
        """Change the example and look for its values in the caption."""
        caption = windup_caption(EXAMPLE._replace(target=4.0, last_blocked_step=200))
        for words in ('target of 4&nbsp;rad/s', 'through step 200', 'From step 201 on'):
            self.assertIn(words, caption)


if __name__ == '__main__':
    unittest.main()

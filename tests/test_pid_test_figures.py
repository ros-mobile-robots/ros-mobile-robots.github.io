"""Tests for scripts/figures/pid_test_figures.py, which draws the pictures of the PID's tests.

WheelPid has to calculate as the firmware's PID does. The expected numbers are those of diffbot's
test_pid.cpp and of the pages PID Controllers and Wheel PID Tests. These tests run no C++ code. Run
from the repository root: python -m unittest discover -s tests
"""

from pathlib import Path
import re
import sys
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Sequence
from typing import Tuple
import unittest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from figure_script_runs import run_with_an_ascii_locale  # noqa: E402
import pid_test_figures as figures  # noqa: E402

PAGE = ROOT / 'docs' / 'packages' / 'diffbot_base' / 'pid-tests.md'
INCLUDE_NAMES = ['pid-tests-style.html',
                 *(f'pid-tests-{include.name}.html' for include in figures.INCLUDES)]
# The tests of test_pid.cpp, and after them those of test_adafruit_motor_controller.cpp, in the
# order in which GoogleTest runs them
CPP_TESTS = [
    'StateIsZeroWhenConstructed',
    'FirstOutputIsTheSumOfTheThreeGainsForAnErrorOfOne',
    'IntegralWaitsWhileTheDerivativePushesTheOutputBeyondItsLimit',
    'ResetClearsTheStoredState',
    'OutputStopsAtItsLimit',
    'IntegralStaysConstantAtTheOutputLimitWhileTheWheelIsTooSlow',
    'IntegralStaysConstantAtTheOtherLimitWithANegativeIGain',
    'IntegralShrinksAtTheOutputLimitWhenTheWheelIsTooFast',
    'IntegralStaysZeroWhileTheIGainIsZero',
    'IntegralIsClearedWhenTheIGainIsZeroBetweenTwoSteps',
    'OutputHasOnlyPAndDWhenTheTargetBecomesZero',
    'IntegralStaysZeroWhileTheTargetIsZero',
    'IntegralShrinksStepByStepWhenTheTargetChangesItsSign',
    'OutputAfterAResetIsThatOfANewPid',
    'RequestsFullOffFirstWhenTheFirstCommandIsForward',
    'RequestsFullOffFirstWhenTheFirstCommandIsBackward',
    'RequestsFullOffAndReleaseWhenTheFirstCommandIsZero',
    'ChangesOnlyTheDutyWhileTheDirectionStays',
    'RequestsFullOffBeforeChangingDirection',
    'RequestsFullOffAndReleaseForZero',
    'RequestsReleaseAgainOnRepeatedZero',
    'RequestsFullOffFirstAndTheDutyLastWhenAReleasedMotorStarts',
]

NEGATIVE_I_GAIN = figures.TEST_GAINS._replace(integral=-figures.TEST_GAINS.integral)
NO_I_GAIN = figures.TEST_GAINS._replace(integral=0.0)
DOUBLED_I_GAIN = figures.TEST_GAINS._replace(
    integral=figures.I_GAIN_FACTOR * figures.TEST_GAINS.integral)
FULL_OFF = 'fullOff()'
RUN_FORWARD = 'run(FORWARD)'
RUN_BACKWARD = 'run(BACKWARD)'
RUN_RELEASE = 'run(RELEASE)'
SET_NEXT_DUTY = 'setSpeed(5)'


class HeldBackCase(NamedTuple):
    """The gains of a PID with a held back wheel, and what has to happen at the output's limit."""

    gains: figures.Gains
    first_cut_step: int     # from 1
    output_at_limit: float  # PWM units
    sum_at_limit: float     # rad/s


class ExpectedStep(NamedTuple):
    """What a control step has to return, in PWM units, and to keep, in rad/s."""

    output: float
    error_sum: float


# The comments in test_pid.cpp name the steps. The sums are 84 and 88 errors of 9.8 rad/s
HELD_BACK_CASES = {
    'the I gain of the tests': HeldBackCase(
        figures.TEST_GAINS, first_cut_step=85, output_at_limit=255.0, sum_at_limit=823.2),
    'a negative I gain': HeldBackCase(
        NEGATIVE_I_GAIN, first_cut_step=89, output_at_limit=-255.0, sum_at_limit=862.4),
}
SUM_AT_LIMIT = HELD_BACK_CASES['the I gain of the tests'].sum_at_limit


def first_step_beyond_limit(gains: figures.Gains) -> int:
    """Return the first control step, from 1, whose raw output for the held back wheel is cut."""
    steps = figures.WheelPid(gains).run_held_back_steps()
    return next(number for number, step in enumerate(steps, start=1)
                if abs(step.raw_output) > figures.OUTPUT_LIMIT)


def checked_calls(values: Sequence[int]) -> Tuple[str, ...]:
    """Return the library's calls for the last of several motor commands after the start."""
    return figures.calls_of_commands(values, ()).commands[-1].library_calls


class WheelPidTest(unittest.TestCase):
    """The calculation of one or more control steps."""

    def setUp(self) -> None:
        """Make a PID with the gains and the limit of the C++ tests."""
        self.pid = figures.WheelPid()

    def assert_near(self, value: float, expected: float) -> None:
        """Check a value with the C++ tests' tolerance."""
        self.assertAlmostEqual(value, expected, delta=figures.TOLERANCE)

    def assert_steps(self, steps: Sequence[figures.Step],
                     expected_steps: Sequence[ExpectedStep]) -> None:
        """Check the output and the sum of each control step."""
        for step, expected in zip(steps, expected_steps, strict=True):
            self.assert_near(step.output, expected.output)
            self.assert_near(step.error_sum, expected.error_sum)

    def test_the_held_back_wheel_takes_the_output_beyond_a_limit_in_the_named_step(self) -> None:
        """Find the first cut step with each sign of the I gain."""
        for name, case in HELD_BACK_CASES.items():
            with self.subTest(name):
                self.assertEqual(first_step_beyond_limit(case.gains), case.first_cut_step)

    def test_the_output_stays_at_its_limit_while_the_wheel_is_held_back(self) -> None:
        """Read the outputs of steps 101 to 200 with each sign of the I gain."""
        for name, case in HELD_BACK_CASES.items():
            with self.subTest(name):
                pid = figures.WheelPid(case.gains)
                pid.run_held_back_steps()
                outputs = {step.output for step in pid.run_held_back_steps()}
                self.assertEqual(outputs, {case.output_at_limit})

    def test_the_sum_keeps_its_value_while_the_error_pushes_the_output_beyond_its_limit(
            self) -> None:
        """Compare the sums after 100 and 200 steps with each sign of the I gain."""
        for name, case in HELD_BACK_CASES.items():
            with self.subTest(name):
                pid = figures.WheelPid(case.gains)
                noted_sum = pid.run_held_back_steps()[-1].error_sum
                self.assert_near(noted_sum, case.sum_at_limit)
                self.assertEqual(pid.run_held_back_steps()[-1].error_sum, noted_sum)

    def test_an_error_that_takes_the_raw_output_beyond_the_limit_is_not_kept(self) -> None:
        """Run the two steps with a limit of 10 and all gains at 1."""
        pid = figures.WheelPid(figures.UNIT_GAINS, figures.SMALL_LIMIT)
        steps = [pid.compute(figures.SMALL_TARGET, 0.0) for _ in range(2)]
        self.assertGreater(steps[0].raw_output, figures.SMALL_LIMIT)
        self.assert_steps(steps, (ExpectedStep(output=10.0, error_sum=0.0),
                                  ExpectedStep(output=8.0, error_sum=4.0)))

    def test_an_error_that_takes_the_raw_output_exactly_to_the_limit_is_kept(self) -> None:
        """Run one step in which each of the three parts is a third of the limit."""
        limit = 3 * figures.SMALL_TARGET
        step = figures.WheelPid(figures.UNIT_GAINS, limit).compute(figures.SMALL_TARGET, 0.0)
        self.assertEqual(step.raw_output, limit)
        self.assertEqual(step.error_sum, figures.SMALL_TARGET)

    def test_an_error_of_zero_leaves_the_sum_as_it_is_beyond_the_limit(self) -> None:
        """Double the I gain at the limit, and let the wheel turn at its target speed."""
        noted_sum = self.pid.run_held_back_steps()[-1].error_sum
        self.pid.update_gains(DOUBLED_I_GAIN)
        step = self.pid.compute(figures.TARGET, figures.TARGET)
        self.assertGreater(step.raw_output, figures.OUTPUT_LIMIT)
        self.assertEqual(step.error_sum, noted_sum)

    def test_a_too_fast_wheel_reduces_the_sum_while_the_output_is_at_its_limit(self) -> None:
        """Double the I gain at the limit, and let the wheel turn 1 rad/s too fast."""
        expected_raw_output = 487.32
        self.pid.run_held_back_steps()
        self.pid.update_gains(DOUBLED_I_GAIN)
        step = self.pid.compute(figures.TARGET, figures.TARGET + figures.SPEED_CHANGE)
        self.assert_near(step.raw_output, expected_raw_output)
        self.assertEqual(step.output, figures.OUTPUT_LIMIT)
        self.assert_near(step.error_sum, SUM_AT_LIMIT - figures.SPEED_CHANGE)

    def test_a_zero_target_leaves_only_the_p_and_d_parts(self) -> None:
        """Stop a wheel that turns at its target speed."""
        expected_output = -11.0
        self.pid.run_held_back_steps()
        self.pid.compute(figures.TARGET, figures.TARGET)
        self.assert_near(self.pid.compute(0.0, figures.TARGET).output, expected_output)

    def test_the_sum_stays_zero_at_a_zero_target(self) -> None:
        """Run the four wheel speeds of the C++ test after the sum is filled."""
        self.pid.run_held_back_steps()
        sums = {self.pid.compute(0.0, speed).error_sum for speed in figures.SPEEDS_AT_ZERO_TARGET}
        self.assertEqual(sums, {0.0})

    def test_the_outputs_at_a_zero_target_follow_the_speeds_of_two_steps(self) -> None:
        """Compare the outputs that the picture shows without a check."""
        expected_outputs = (-255.0, 255.0, -255.0, 0.32)
        self.pid.run_held_back_steps()
        for speed, expected in zip(figures.SPEEDS_AT_ZERO_TARGET, expected_outputs, strict=True):
            self.assert_near(self.pid.compute(0.0, speed).output, expected)

    def test_the_sum_stays_zero_while_the_i_gain_is_zero(self) -> None:
        """Hold the wheel back for the 100 steps of the picture."""
        steps = figures.WheelPid(NO_I_GAIN).run_held_back_steps()
        self.assertEqual({step.error_sum for step in steps}, {0.0})

    def test_a_zero_i_gain_clears_the_sum_at_once_and_the_old_gain_does_not_bring_it_back(
            self) -> None:
        """Update the gains twice without a control step between."""
        self.pid.run_held_back_steps()
        self.assertGreater(self.pid.state.error_sum, 0.0)
        self.pid.update_gains(NO_I_GAIN)
        self.assertEqual(self.pid.state.error_sum, 0.0)
        self.pid.update_gains(figures.TEST_GAINS)
        self.assertEqual(self.pid.state.error_sum, 0.0)

    def test_a_target_with_another_sign_changes_the_sum_by_each_new_error(self) -> None:
        """Turn the target around while the wheel stands still."""
        self.pid.run_held_back_steps()
        steps = [self.pid.compute(-figures.TARGET, 0.0) for _ in range(2)]
        self.assert_steps(steps, (ExpectedStep(output=228.06, error_sum=813.2),
                                  ExpectedStep(output=234.96, error_sum=803.2)))

    def test_a_reset_clears_each_stored_value(self) -> None:
        """Compare the state before the reset, in which no value is zero, with the one after it."""
        expected_before = figures.State(error=8.8, error_sum=18.6, error_change=-1.0,
                                        previous_error=8.8)
        self.pid.compute(figures.TARGET, figures.HELD_BACK)
        self.pid.compute(figures.TARGET, figures.HELD_BACK + figures.SPEED_CHANGE)
        for value, expected in zip(self.pid.state, expected_before, strict=True):
            self.assert_near(value, expected)
        self.pid.reset()
        self.assertEqual(self.pid.state, figures.CLEARED_STATE)

    def test_the_outputs_and_the_sums_backward_mirror_those_forward(self) -> None:
        """Run a held back wheel and a stop in both directions."""
        backward = figures.WheelPid()
        speeds = [(figures.TARGET, figures.HELD_BACK)] * figures.STEPS_TO_OUTPUT_LIMIT
        for target, measured in (*speeds, (0.0, figures.TARGET)):
            step = self.pid.compute(target, measured)
            mirrored = backward.compute(-target, -measured)
            self.assertEqual(mirrored.output, -step.output)
            self.assertEqual(mirrored.error_sum, -step.error_sum)


class LibraryCallsTest(unittest.TestCase):
    """The calls to the motor driver's library for a sequence of motor commands."""

    def test_the_first_command_starts_with_a_full_off(self) -> None:
        """Send one command after the start, for each direction and for zero."""
        self.assertEqual(checked_calls((figures.NEXT_PWM,)),
                         (FULL_OFF, RUN_FORWARD, SET_NEXT_DUTY))
        self.assertEqual(checked_calls((-figures.NEXT_PWM,)),
                         (FULL_OFF, RUN_BACKWARD, SET_NEXT_DUTY))
        self.assertEqual(checked_calls((0,)), (FULL_OFF, RUN_RELEASE))

    def test_a_command_in_the_same_direction_has_no_full_off(self) -> None:
        """Send two commands in each direction."""
        self.assertEqual(checked_calls((figures.DRIVING_PWM, figures.NEXT_PWM)),
                         (RUN_FORWARD, SET_NEXT_DUTY))
        self.assertEqual(checked_calls((-figures.DRIVING_PWM, -figures.NEXT_PWM)),
                         (RUN_BACKWARD, SET_NEXT_DUTY))

    def test_a_new_direction_starts_with_a_full_off(self) -> None:
        """Turn the direction around both ways."""
        self.assertEqual(checked_calls((figures.DRIVING_PWM, -figures.NEXT_PWM)),
                         (FULL_OFF, RUN_BACKWARD, SET_NEXT_DUTY))
        self.assertEqual(checked_calls((-figures.DRIVING_PWM, figures.NEXT_PWM)),
                         (FULL_OFF, RUN_FORWARD, SET_NEXT_DUTY))

    def test_every_zero_command_releases_after_a_full_off(self) -> None:
        """Send a zero after a drive in each direction and after another zero."""
        for command_before in (figures.DRIVING_PWM, -figures.DRIVING_PWM, 0):
            with self.subTest(command_before=command_before):
                self.assertEqual(checked_calls((command_before, 0)), (FULL_OFF, RUN_RELEASE))

    def test_a_start_after_a_zero_begins_with_a_full_off(self) -> None:
        """Start again in the old direction."""
        self.assertEqual(checked_calls((figures.DRIVING_PWM, 0, figures.NEXT_PWM)),
                         (FULL_OFF, RUN_FORWARD, SET_NEXT_DUTY))


class ChartTest(unittest.TestCase):
    """The marks of the checks in the pictures with curves."""

    def held_back_charts(self) -> Dict[str, Tuple[figures.Chart, ...]]:
        """Return the charts of the held back wheel's two pictures by the case's name."""
        charts = {}
        pictures = (figures.too_slow_figure(), figures.negative_gain_figure())
        for name, figure in zip(HELD_BACK_CASES, pictures, strict=True):
            assert isinstance(figure.content, figures.Curves)
            charts[name] = figure.content.charts
        return charts

    def test_the_held_back_pictures_mark_the_steps_that_the_test_compares(self) -> None:
        """Read the marked steps of the output and of the sum."""
        steps_at_limit = figures.CheckedSteps(badge=1, first=101, last=200)
        noted_step = figures.CheckedSteps(badge=2, first=100, last=100)
        last_step = figures.CheckedSteps(badge=2, first=200, last=200)
        for name, (output_chart, sum_chart) in self.held_back_charts().items():
            with self.subTest(name):
                self.assertEqual(output_chart.checked_steps, (steps_at_limit,))
                self.assertEqual(sum_chart.checked_steps, (noted_step, last_step))

    def test_the_dashed_line_of_the_held_back_pictures_is_the_limit_that_the_output_reaches(
            self) -> None:
        """Compare the line's value with the limit of each case."""
        for name, (output_chart, _) in self.held_back_charts().items():
            with self.subTest(name):
                self.assertEqual(output_chart.limit, HELD_BACK_CASES[name].output_at_limit)

    def test_the_first_and_the_last_step_lie_within_the_chart(self) -> None:
        """Leave room for a disc at the last step."""
        step_count = 200
        self.assertGreater(figures.x_for_step(1, step_count), figures.CHART_X)
        self.assertLessEqual(
            figures.x_for_step(step_count, step_count) + figures.NUMBER_DISC_RADIUS,
            figures.RIGHT_X)

    def test_numbers_have_at_most_two_decimals_and_a_real_minus_sign(self) -> None:
        """Format numbers with and without decimals, and a negative one that rounds to zero."""
        numbers = {823.2000001: '823.2', 0.3249: '0.32', -11.0: '−11', -0.001: '0', 255.0: '255'}
        self.assertEqual({value: figures.number_text(value) for value in numbers}, numbers)


class IncludesTest(unittest.TestCase):
    """The includes on the page and in the repository."""

    def included_names(self) -> List[str]:
        """Return the file names of the script's includes in the order of the page."""
        return re.findall(r'"includes/(pid-tests-[a-z-]+\.html)"', PAGE.read_text('utf-8'))

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        """Compare every written file with the one in the repository."""
        written = run_with_an_ascii_locale('pid_test_figures.py')
        self.assertEqual(sorted(written), sorted(INCLUDE_NAMES))
        for name in INCLUDE_NAMES:
            with self.subTest(name):
                self.assertEqual(written[name], (ROOT / 'includes' / name).read_bytes())

    def test_the_page_has_each_include_once_in_the_scripts_order(self) -> None:
        """Compare the page's snippets with the script's list."""
        self.assertEqual(self.included_names(), INCLUDE_NAMES)

    def test_the_page_shows_each_test_once_in_the_order_of_the_run(self) -> None:
        """Compare the accessible names of the pictures with the tests' names."""
        text = ''.join((ROOT / 'includes' / name).read_text('utf-8')
                       for name in self.included_names())
        self.assertEqual(re.findall(r'>The test (\w+)</title>', text), CPP_TESTS)


if __name__ == '__main__':
    unittest.main()

"""Tests for scripts/figures/motion_lab_figures.py, which writes the interactive figure's include.

Run from the repository root: python -m unittest discover -s tests
"""

import json
import math
from pathlib import Path
import re
import sys
from typing import Any
from typing import Dict
from typing import NamedTuple
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts' / 'figures'))
sys.path.insert(0, str(ROOT / 'tests'))

from figure_styles import elements_in  # noqa: E402
from figure_styles import elements_with_class  # noqa: E402
import motion_lab_figures as figures  # noqa: E402

# The model's results are exact up to floating-point rounding
PLACES = 9
REMO = figures.ROBOTS[figures.EXAMPLE_ROBOT]
FORWARD = figures.COMMANDS[figures.CommandKind.FORWARD]
TURN = figures.COMMANDS[figures.CommandKind.TURN]
ARC = figures.COMMANDS[figures.CommandKind.ARC]
# The arc worked out by hand from test_drive.py's FORWARD_VELOCITY, TURN_VELOCITY and DURATION:
# 0.2 m/s and 0.5 rad/s for 3 s are 0.6 m along a circle of radius 0.2 / 0.5 = 0.4 m, through
# 0.5 x 3 = 1.5 rad
ARC_CIRCLE_RADIUS = 0.4
ARC_ANGLE = 1.5
# The configured wheel radius that ends the forward drive on the lower boundary of its check
BOUNDARY_RADIUS_PERCENT = 120


def example_with_key(example_key: str) -> figures.Example:
    """Return the guided example with this key."""
    return next(example for example in figures.EXAMPLES if example.key == example_key)


def other_drive(example: figures.Example) -> figures.Drive:
    """Return a guided example's drive on the test's other command."""
    kind = figures.OTHER_TEST_COMMAND[example.command]
    return figures.example_drive(REMO, example, kind)


def formatted_answer(example: figures.Example) -> str:
    """Return a guided example's answer for the drive it opens with, with its values filled in."""
    return figures.command_prompt(example, example.command).answer


def formatted_arc_answer(example: figures.Example) -> str:
    """Return a guided example's answer for the arc, with its values filled in."""
    return figures.command_prompt(example, figures.CommandKind.ARC).answer


def end_of_arc(circle_radius: float, angle: float) -> figures.GroundPoint:
    """Return where an arc to the left ends, in the frame of its start: the end of its chord.

    The chord of an arc through an angle on a circle is 2 r sin(angle / 2) long, and points
    angle / 2 to the left of the heading at the start.
    """
    chord = 2 * circle_radius * math.sin(angle / 2)
    return figures.GroundPoint(chord * math.cos(angle / 2), chord * math.sin(angle / 2))


def turned_about(
    point: figures.GroundPoint, center: figures.GroundPoint, angle: float
) -> figures.GroundPoint:
    """Return a point after a turn to the left by an angle about a center."""
    from_center_x, from_center_y = point.x - center.x, point.y - center.y
    cos, sin = math.cos(angle), math.sin(angle)
    return figures.GroundPoint(
        center.x + cos * from_center_x - sin * from_center_y,
        center.y + sin * from_center_x + cos * from_center_y,
    )


def turned_check() -> figures.Check:
    """Return the turn test's check of the angle turned, whatever its place in the test."""
    checks = figures.CHECKS[figures.CommandKind.TURN]
    return next(check for check in checks.each_view if check.quantity is figures.Quantity.TURNED)


def simulate_remo_with_settings(command: figures.CommandKind, **settings: int) -> figures.Drive:
    """Return Remo's drive of a command with some settings changed."""
    return figures.simulate(REMO, figures.COMMANDS[command], figures.Settings(**settings))


class TestGuidedExamples(unittest.TestCase):
    """The examples' results equal values worked out by hand from the kinematics.

    The drives are the test's commands, FORWARD.distance and TURN.angle, with Remo's wheels.
    """

    def test_a_radius_too_big_shortens_only_the_true_drive(self) -> None:
        example = example_with_key('radius')
        drive = figures.example_drive(REMO, example)
        factor = example.settings.radius_percent / 100
        # The controller commands 1 / factor of the wheel turns, and the odometry multiplies them
        # by the factor again
        self.assertAlmostEqual(drive.odometry.forward, FORWARD.distance, places=PLACES)
        self.assertAlmostEqual(drive.model.forward, FORWARD.distance / factor, places=PLACES)
        self.assertEqual(
            figures.failing_checks(example.command, drive), ['odometry and true pose, forward']
        )

    def test_a_separation_too_small_turns_the_robot_less_and_every_check_passes(self) -> None:
        example = example_with_key('separation')
        drive = figures.example_drive(REMO, example)
        factor = example.settings.separation_percent / 100
        self.assertAlmostEqual(drive.odometry.turned, TURN.angle, places=PLACES)
        self.assertAlmostEqual(drive.model.turned, TURN.angle * factor, places=PLACES)
        self.assertEqual(figures.failing_checks(example.command, drive), [])

    def test_a_frame_behind_the_axle_ends_a_chord_away_and_fails_the_distance_check(self) -> None:
        example = example_with_key('offset')
        drive = figures.example_drive(REMO, example)
        offset = example.settings.offset_mm / 1000
        # The point follows an arc. Its endpoints are a chord of 2 d sin(angle / 2) apart.
        chord = 2 * offset * math.sin(TURN.angle / 2)
        self.assertAlmostEqual(math.hypot(drive.model.forward, drive.model.left), chord,
                               places=PLACES)
        self.assertAlmostEqual(math.hypot(drive.odometry.forward, drive.odometry.left), 0.0,
                               places=PLACES)
        self.assertEqual(
            figures.failing_checks(example.command, drive), ['distance from the start, true pose']
        )

    def test_contact_at_the_outer_edges_turns_the_robot_less_than_its_odometry(self) -> None:
        example = example_with_key('contact')
        for robot in figures.ROBOTS.values():
            with self.subTest(robot=robot.name):
                drive = figures.example_drive(robot, example)
                wheels = robot.wheels
                share = wheels.separation / (wheels.separation + wheels.width)
                self.assertAlmostEqual(drive.model.turned, TURN.angle * share, places=PLACES)
                self.assertAlmostEqual(drive.odometry.turned, TURN.angle, places=PLACES)
                self.assertEqual(figures.failing_checks(example.command, drive),
                                 ['odometry and true pose, turned'])

    def test_slow_wheels_shorten_both_views_alike(self) -> None:
        example = example_with_key('tracking')
        drive = figures.example_drive(REMO, example)
        share = example.settings.tracking_percent / 100
        self.assertAlmostEqual(drive.odometry.forward, FORWARD.distance * share, places=PLACES)
        self.assertAlmostEqual(drive.model.forward, FORWARD.distance * share, places=PLACES)
        self.assertEqual(
            figures.failing_checks(example.command, drive),
            ['forward, odometry', 'forward, true pose'],
        )

    def test_each_example_changes_one_setting(self) -> None:
        for example in figures.EXAMPLES:
            changed = [
                name for name in figures.Settings._fields
                if getattr(example.settings, name) != getattr(figures.DEFAULT_SETTINGS, name)
            ]
            self.assertEqual(len(changed), 1, example.key)

    def test_every_example_text_has_all_its_values_filled_in(self) -> None:
        for example in figures.EXAMPLES:
            for kind in figures.CommandKind:
                prompt = figures.command_prompt(example, kind)
                for text in (prompt.question, prompt.answer, *prompt.alternatives.values()):
                    self.assertNotRegex(text, r'[{}]', f'{example.key}, {kind.value}')


class TestAnswerTexts(unittest.TestCase):
    """Each example's answer states the numbers worked out by hand, in the right sentence."""

    def test_the_radius_answer_states_the_commanded_and_the_shortened_distance(self) -> None:
        example = example_with_key('radius')
        true_distance = FORWARD.distance / (example.settings.radius_percent / 100)
        answer = formatted_answer(example)
        self.assertIn(f'The odometry reports {FORWARD.distance:.3f} m.', answer)
        self.assertIn(f'The robot drives {true_distance:.3f} m.', answer)

    def test_the_separation_answer_states_both_angles_and_their_difference(self) -> None:
        example = example_with_key('separation')
        true_angle = TURN.angle * example.settings.separation_percent / 100
        answer = formatted_answer(example)
        self.assertIn(f'The odometry reports {TURN.angle:.3f} rad, and the robot turns'
                      f' {true_angle:.3f} rad.', answer)
        self.assertIn(f'The two differ by {TURN.angle - true_angle:.3f} rad', answer)

    def test_the_offset_answer_states_the_chord_in_centimetres(self) -> None:
        example = example_with_key('offset')
        chord = 2 * example.settings.offset_mm / 1000 * math.sin(TURN.angle / 2)
        self.assertIn(f'ends {chord * 100:.1f} cm from its start', formatted_answer(example))

    def test_the_contact_answer_states_the_smaller_turn_and_both_separations(self) -> None:
        example = example_with_key('contact')
        prompt = figures.command_prompt(example, figures.CommandKind.TURN)
        self.assertIn('The robot turns 1.278 rad, about 15 % less', prompt.answer)
        self.assertIn('0.169 m apart instead of 0.144 m', prompt.answer)
        diffbot = prompt.alternatives['diffbot']
        self.assertIn('The robot turns 1.270 rad, about 15 % less', diffbot)
        self.assertIn('0.163 m apart instead of 0.138 m', diffbot)

    def test_the_tracking_answer_states_the_distance_that_both_views_show(self) -> None:
        example = example_with_key('tracking')
        reached = FORWARD.distance * example.settings.tracking_percent / 100
        self.assertIn(f'Both show {reached:.3f} m', formatted_answer(example))


class TestOtherDrives(unittest.TestCase):
    """On the other drive, each example's results equal values worked out by hand too."""

    def test_secondary_answers_give_the_result_of_the_other_command_on_both_robots(self) -> None:
        expected = {
            'radius': 'The robot turns 1.364 rad. The difference is 0.136 rad.',
            'separation': 'Both odometry and the ideal drive still give a forward distance of'
                          ' 0.600 m.',
            'offset': 'both move forward 0.600 m. All checks pass.',
            'contact': 'The robot travels 0.600 m.',
            'tracking': 'give 1.200 rad. That is the lower limit of 1.5 ± 0.3 rad.',
        }
        for example in figures.EXAMPLES:
            kind = figures.OTHER_TEST_COMMAND[example.command]
            prompt = figures.command_prompt(example, kind)
            for key in figures.ROBOTS:
                with self.subTest(robot=key, example=example.key):
                    answer = prompt.alternatives.get(key, prompt.answer)
                    self.assertIn(expected[example.key], answer)

    def test_a_radius_too_big_turns_the_robot_less_and_fails_the_comparison(self) -> None:
        example = example_with_key('radius')
        drive = other_drive(example)
        factor = example.settings.radius_percent / 100
        # Both wheels get 1 / factor of their turns: the robot turns 1 / factor of the angle
        self.assertAlmostEqual(drive.odometry.turned, TURN.angle, places=PLACES)
        self.assertAlmostEqual(drive.model.turned, TURN.angle / factor, places=PLACES)
        self.assertEqual(figures.failing_checks(figures.CommandKind.TURN, drive),
                         ['odometry and true pose, turned'])

    def test_a_separation_too_small_changes_nothing_on_a_straight_drive(self) -> None:
        drive = other_drive(example_with_key('separation'))
        self.assertAlmostEqual(drive.odometry.forward, FORWARD.distance, places=PLACES)
        self.assertAlmostEqual(drive.model.forward, FORWARD.distance, places=PLACES)
        self.assertEqual(figures.failing_checks(figures.CommandKind.FORWARD, drive), [])

    def test_a_frame_behind_the_axle_drives_as_far_as_the_axle(self) -> None:
        drive = other_drive(example_with_key('offset'))
        axle = figures.relative_motion(drive.samples[0].axle, drive.samples[-1].axle)
        self.assertAlmostEqual(drive.model.forward, axle.forward, places=PLACES)
        self.assertAlmostEqual(drive.model.left, axle.left, places=PLACES)
        self.assertAlmostEqual(drive.model.forward, FORWARD.distance, places=PLACES)
        self.assertAlmostEqual(drive.model.left, 0.0, places=PLACES)
        self.assertEqual(figures.failing_checks(figures.CommandKind.FORWARD, drive), [])

    def test_contact_at_the_outer_edges_changes_nothing_on_a_straight_drive(self) -> None:
        drive = other_drive(example_with_key('contact'))
        self.assertAlmostEqual(drive.model.forward, FORWARD.distance, places=PLACES)
        self.assertAlmostEqual(drive.odometry.forward, FORWARD.distance, places=PLACES)
        self.assertEqual(figures.failing_checks(figures.CommandKind.FORWARD, drive), [])

    def test_wheels_at_part_of_their_speed_turn_exactly_to_the_tolerance_boundary(self) -> None:
        example = example_with_key('tracking')
        drive = other_drive(example)
        share = example.settings.tracking_percent / 100
        turned = turned_check()
        self.assertAlmostEqual(drive.odometry.turned, TURN.angle * share, places=PLACES)
        self.assertAlmostEqual(drive.model.turned, TURN.angle * share, places=PLACES)
        self.assertAlmostEqual(drive.model.turned, turned.expected - turned.tolerance,
                               places=PLACES)
        self.assertEqual(figures.failing_checks(figures.CommandKind.TURN, drive), [])


class ArcTestCase(unittest.TestCase):
    """A test case of drives on the arc, with the assertion that a motion ends on an arc."""

    def assert_ends_at(
        self, motion: figures.Motion, place: figures.GroundPoint, turned: float
    ) -> None:
        """Assert that a motion ends at a place, in the frame of its start, turned by an angle."""
        self.assertAlmostEqual(motion.forward, place.x, places=PLACES)
        self.assertAlmostEqual(motion.left, place.y, places=PLACES)
        self.assertAlmostEqual(motion.turned, turned, places=PLACES)

    def assert_ends_on_arc(
        self, motion: figures.Motion, circle_radius: float, angle: float
    ) -> None:
        """Assert that a motion ends where an arc through an angle on a circle ends."""
        self.assert_ends_at(motion, end_of_arc(circle_radius, angle), angle)


class TestArc(ArcTestCase):
    """The arc is the figure's own drive: both wheels forward, on a circle worked out by hand."""

    def test_the_arc_holds_the_tests_two_velocities_for_the_tests_duration(self) -> None:
        # Written out from test_drive.py: FORWARD_VELOCITY, TURN_VELOCITY and DURATION
        self.assertEqual(ARC, figures.Command(linear_velocity=0.2, angular_velocity=0.5,
                                              duration=3.0))

    def test_both_wheels_turn_forward_and_the_left_one_slower(self) -> None:
        for robot in figures.ROBOTS.values():
            with self.subTest(robot=robot.name):
                speeds = figures.wheel_speeds_for_command(
                    figures.Velocity(ARC.linear_velocity, ARC.angular_velocity),
                    robot.wheels.radius, robot.wheels.separation,
                )
                self.assertGreater(speeds.left, 0.0)
                self.assertGreater(speeds.right, speeds.left)

    def test_remos_wheels_roll_at_the_speeds_worked_out_by_hand(self) -> None:
        # Remo's wheels are 0.144 m apart: 0.2 m/s -+ 0.5 rad/s x 0.072 m at their rims
        speeds = figures.wheel_speeds_for_command(
            figures.Velocity(ARC.linear_velocity, ARC.angular_velocity),
            REMO.wheels.radius, REMO.wheels.separation,
        )
        self.assertAlmostEqual(speeds.left * REMO.wheels.radius, 0.164, places=PLACES)
        self.assertAlmostEqual(speeds.right * REMO.wheels.radius, 0.236, places=PLACES)

    def test_with_each_robots_own_values_every_view_ends_on_the_commanded_arc(self) -> None:
        for robot in figures.ROBOTS.values():
            drive = figures.simulate(robot, ARC, figures.DEFAULT_SETTINGS)
            for view in (drive.command, drive.odometry, drive.model):
                with self.subTest(robot=robot.name):
                    self.assert_ends_on_arc(view, ARC_CIRCLE_RADIUS, ARC_ANGLE)

    def test_the_commanded_arc_ends_at_the_place_worked_out_by_hand(self) -> None:
        # 0.4 m x sin(1.5 rad) = 0.399 m forward, 0.4 m x (1 - cos(1.5 rad)) = 0.372 m to the left
        drive = figures.simulate(REMO, ARC, figures.DEFAULT_SETTINGS)
        self.assertEqual(f'{drive.command.forward:.3f}', '0.399')
        self.assertEqual(f'{drive.command.left:.3f}', '0.372')
        self.assertEqual(f'{drive.command.turned:.3f}', '1.500')

    def test_the_arc_has_no_checks(self) -> None:
        drive = figures.simulate(REMO, ARC, figures.DEFAULT_SETTINGS)
        self.assertEqual(figures.check_rows(figures.CommandKind.ARC), [])
        self.assertEqual(figures.failing_checks(figures.CommandKind.ARC, drive), [])


class TestArcExamples(ArcTestCase):
    """On the arc, each example's results equal values worked out by hand from the geometry.

    The odometry reports the commanded arc unless the test says otherwise.
    """

    def arc_drive(self, example_key: figures.ExampleKey) -> figures.Drive:
        """Return an example's drive on the arc."""
        return figures.example_drive(REMO, example_with_key(example_key), figures.CommandKind.ARC)

    def test_a_radius_too_big_shortens_the_arc_on_the_commanded_circle(self) -> None:
        key = figures.ExampleKey.RADIUS
        drive = self.arc_drive(key)
        factor = example_with_key(key).settings.radius_percent / 100
        # Both wheels get 1 / factor of their turns: the same circle, 1 / factor of the angle
        self.assert_ends_on_arc(drive.model, ARC_CIRCLE_RADIUS, ARC_ANGLE / factor)
        self.assert_ends_on_arc(drive.odometry, ARC_CIRCLE_RADIUS, ARC_ANGLE)

    def test_a_separation_too_small_widens_the_robots_circle(self) -> None:
        key = figures.ExampleKey.SEPARATION
        drive = self.arc_drive(key)
        factor = example_with_key(key).settings.separation_percent / 100
        # The wheel speeds differ by the factor of what the arc needs: the robot turns the factor
        # of the angle over the same 0.6 m, on a circle 1 / factor as big
        self.assert_ends_on_arc(drive.model, ARC_CIRCLE_RADIUS / factor, ARC_ANGLE * factor)
        self.assert_ends_on_arc(drive.odometry, ARC_CIRCLE_RADIUS, ARC_ANGLE)

    def test_a_frame_behind_the_axle_turns_about_the_center_of_the_axles_circle(self) -> None:
        key = figures.ExampleKey.OFFSET
        drive = self.arc_drive(key)
        offset = example_with_key(key).settings.offset_mm / 1000
        # base_footprint starts at 0, 0, the axle's midpoint the offset ahead of it. The center of
        # the axle's circle lies the circle's radius to the left of the axle's midpoint
        center = figures.GroundPoint(offset, ARC_CIRCLE_RADIUS)
        start = figures.GroundPoint(0.0, 0.0)
        last = len(drive.samples) - 1
        for index in (0, last // 2, last):
            with self.subTest(sample=index):
                sample = drive.samples[index]
                angle = ARC_ANGLE * index / last
                frame = turned_about(start, center, angle)
                self.assertAlmostEqual(sample.frame.x, frame.x, places=PLACES)
                self.assertAlmostEqual(sample.frame.y, frame.y, places=PLACES)
                self.assertAlmostEqual(sample.frame.theta, angle, places=PLACES)
                self.assertAlmostEqual(sample.axle.x, sample.command.x + offset, places=PLACES)
                self.assertAlmostEqual(sample.axle.y, sample.command.y, places=PLACES)
                self.assertAlmostEqual(sample.axle.theta, angle, places=PLACES)
        self.assert_ends_at(drive.model, turned_about(start, center, ARC_ANGLE), ARC_ANGLE)
        self.assert_ends_on_arc(drive.odometry, ARC_CIRCLE_RADIUS, ARC_ANGLE)

    def test_contact_at_the_outer_edges_widens_the_robots_circle(self) -> None:
        for robot in figures.ROBOTS.values():
            with self.subTest(robot=robot.name):
                example = example_with_key('contact')
                drive = figures.example_drive(robot, example, figures.CommandKind.ARC)
                wheels = robot.wheels
                share = wheels.separation / (wheels.separation + wheels.width)
                self.assert_ends_on_arc(drive.model, ARC_CIRCLE_RADIUS / share, ARC_ANGLE * share)
                self.assert_ends_on_arc(drive.odometry, ARC_CIRCLE_RADIUS, ARC_ANGLE)

    def test_slow_wheels_cover_part_of_the_commanded_circle_in_both_views(self) -> None:
        key = figures.ExampleKey.TRACKING
        drive = self.arc_drive(key)
        share = example_with_key(key).settings.tracking_percent / 100
        self.assert_ends_on_arc(drive.model, ARC_CIRCLE_RADIUS, ARC_ANGLE * share)
        self.assert_ends_on_arc(drive.odometry, ARC_CIRCLE_RADIUS, ARC_ANGLE * share)
        self.assert_ends_on_arc(drive.command, ARC_CIRCLE_RADIUS, ARC_ANGLE)


class TestArcAnswerTexts(unittest.TestCase):
    """Each example's answer for the arc states the numbers worked out by hand."""

    COMMANDED_END = end_of_arc(ARC_CIRCLE_RADIUS, ARC_ANGLE)

    def test_the_radius_answer_states_the_smaller_angle_and_the_gap(self) -> None:
        example = example_with_key('radius')
        true_angle = ARC_ANGLE / (example.settings.radius_percent / 100)
        gap = math.dist(end_of_arc(ARC_CIRCLE_RADIUS, true_angle), self.COMMANDED_END)
        answer = formatted_arc_answer(example)
        self.assertIn('After 3 s the robot has covered only part of the commanded arc.', answer)
        self.assertIn(f'It turns {true_angle:.3f} rad instead of {ARC_ANGLE:.3f} rad', answer)
        self.assertIn(f'The robot ends {gap * 100:.1f} cm from the position reported by'
                      ' the odometry.', answer)

    def test_the_separation_answer_states_the_smaller_angle_and_the_gap(self) -> None:
        example = example_with_key('separation')
        factor = example.settings.separation_percent / 100
        gap = math.dist(end_of_arc(ARC_CIRCLE_RADIUS / factor, ARC_ANGLE * factor),
                        self.COMMANDED_END)
        answer = formatted_arc_answer(example)
        self.assertIn(f'wheel speeds is {100 - example.settings.separation_percent} % too small',
                      answer)
        self.assertIn('The robot travels 0.6 m along a wider circle.', answer)
        self.assertIn(f'It turns {ARC_ANGLE * factor:.3f} rad while the odometry reports'
                      f' {ARC_ANGLE:.3f} rad', answer)
        self.assertIn(f'The robot ends {gap * 100:.1f} cm from the position reported by'
                      ' the odometry.', answer)

    def test_the_offset_answer_explains_the_axle_shift_the_gap_and_the_shared_turn(self) -> None:
        example = example_with_key('offset')
        center = figures.GroundPoint(example.settings.offset_mm / 1000, ARC_CIRCLE_RADIUS)
        frame_end = turned_about(figures.GroundPoint(0.0, 0.0), center, ARC_ANGLE)
        gap = math.dist(frame_end, self.COMMANDED_END)
        answer = formatted_arc_answer(example)
        self.assertIn(f'The axle midpoint starts {example.settings.offset_mm / 10:g} cm'
                      ' ahead of the cross and follows a copy of the commanded arc', answer)
        self.assertIn('the same center as the midpoint, on a slightly larger circle.', answer)
        self.assertIn(f'The dot ends {gap * 100:.1f} cm from the ring.', answer)
        self.assertIn(f'Odometry and true pose both show a turn of {ARC_ANGLE:.3f} rad.', answer)

    def test_the_contact_answer_states_both_separations_the_angle_and_the_gap(self) -> None:
        example = example_with_key('contact')
        prompt = figures.command_prompt(example, figures.CommandKind.ARC)
        self.assertIn('0.169 m apart instead of 0.144 m', prompt.answer)
        self.assertIn('turns 1.278 rad instead of the 1.500 rad', prompt.answer)
        self.assertIn('The robot ends 6.3 cm from the position reported', prompt.answer)
        diffbot = prompt.alternatives['diffbot']
        self.assertIn('0.163 m apart instead of 0.138 m', diffbot)
        self.assertIn('turns 1.270 rad instead of the 1.500 rad', diffbot)
        self.assertIn('The robot ends 6.5 cm from the position reported', diffbot)

    def test_the_tracking_answer_states_the_share_of_the_arc_and_its_angle(self) -> None:
        example = example_with_key('tracking')
        share = example.settings.tracking_percent / 100
        answer = formatted_arc_answer(example)
        self.assertIn(f'covers {example.settings.tracking_percent} % of the arc. It turns'
                      f' {ARC_ANGLE * share:.3f} rad instead of {ARC_ANGLE:.3f} rad', answer)


class TestChecks(unittest.TestCase):
    """The checks follow test_drive.py: their order, their tolerances and their boundaries."""

    def test_the_rows_follow_the_tests_order_each_view_then_the_agreement(self) -> None:
        names = {
            kind: [row.name for row in figures.check_rows(kind)] for kind in figures.CommandKind
        }
        self.assertEqual(names[figures.CommandKind.FORWARD], [
            'forward, odometry', 'left, odometry', 'turned, odometry',
            'forward, true pose', 'left, true pose', 'turned, true pose',
            'odometry and true pose, forward',
        ])
        self.assertEqual(names[figures.CommandKind.TURN], [
            'turned, odometry', 'distance from the start, odometry',
            'turned, true pose', 'distance from the start, true pose',
            'odometry and true pose, turned',
        ])

    def test_a_value_on_a_tolerance_boundary_passes(self) -> None:
        turned = turned_check()
        boundary = turned.expected - turned.tolerance
        # The wheels reach the share of their speed that ends the turn exactly on the boundary
        tracking = round(boundary / TURN.angle * 100)
        drive = simulate_remo_with_settings(figures.CommandKind.TURN, tracking_percent=tracking)
        self.assertAlmostEqual(drive.model.turned, boundary, places=PLACES)
        self.assertEqual(figures.failing_checks(figures.CommandKind.TURN, drive), [])

    def test_a_value_that_rounding_puts_beyond_a_boundary_passes(self) -> None:
        # A radius 20 % too big ends the drive at 0.6 m / 1.2 = 0.5 m, the lower boundary of
        # 0.6 ± 0.1 m. The expected distance is the product of 0.2 m/s and 3 s, a hair above 0.6,
        # so the difference is a hair above the tolerance: only the rounding allowance passes it
        kind = figures.CommandKind.FORWARD
        forward = next(
            check for check in figures.CHECKS[kind].each_view
            if check.quantity is figures.Quantity.FORWARD
        )
        drive = simulate_remo_with_settings(kind, radius_percent=BOUNDARY_RADIUS_PERCENT)
        self.assertGreater(abs(drive.model.forward - forward.expected), forward.tolerance)
        self.assertNotIn('forward, true pose', figures.failing_checks(kind, drive))

    def test_the_ideal_turn_agreement_passes_at_six_percent_error_and_fails_at_seven(
        self,
    ) -> None:
        agreement = 'odometry and true pose, turned'
        turn = figures.CommandKind.TURN
        passing_error, failing_error = 6, 7
        inside = simulate_remo_with_settings(turn, separation_percent=100 - passing_error)
        outside = simulate_remo_with_settings(turn, separation_percent=100 - failing_error)
        self.assertNotIn(agreement, figures.failing_checks(turn, inside))
        self.assertIn(agreement, figures.failing_checks(turn, outside))
        answer = formatted_answer(example_with_key('separation'))
        self.assertIn(f'passes at {passing_error} % separation error and fails at'
                      f' {failing_error} %', answer)


class TestKinematics(unittest.TestCase):
    """The model's two geometric steps give results that follow from the geometry alone."""

    def test_a_motion_is_measured_in_the_frame_of_the_start_pose(self) -> None:
        # The robot looks along the ground's y axis and moves 1 m along it: 1 m forward, not left
        start = figures.Pose(1.0, 2.0, math.pi / 2)
        end = figures.Pose(1.0, 3.0, math.pi / 2)
        motion = figures.relative_motion(start, end)
        self.assertAlmostEqual(motion.forward, 1.0, places=PLACES)
        self.assertAlmostEqual(motion.left, 0.0, places=PLACES)
        self.assertAlmostEqual(motion.turned, 0.0, places=PLACES)

    def test_a_turning_drive_follows_a_circle(self) -> None:
        # 1 m/s and 1 rad/s give a circle of radius 1 m around (0, 1). After a quarter turn the
        # robot is at (1, 1) and looks along the ground's y axis
        quarter_turn = math.pi / 2
        pose = figures.pose_after(figures.Velocity(linear=1.0, angular=1.0), quarter_turn)
        self.assertAlmostEqual(pose.x, 1.0, places=PLACES)
        self.assertAlmostEqual(pose.y, 1.0, places=PLACES)
        self.assertAlmostEqual(pose.theta, quarter_turn, places=PLACES)


class TestModelLimits(unittest.TestCase):
    """The model's two numerical limits decide as their constants say."""

    # Values that floating-point numbers hold exactly, so the boundary is the boundary
    CHECK = figures.Check(figures.Quantity.FORWARD, expected=1.0, tolerance=0.25)
    BOUNDARY = CHECK.expected + CHECK.tolerance
    SPEED = 1.0
    DURATION = 1.0

    def test_a_value_on_the_tolerance_boundary_passes(self) -> None:
        self.assertTrue(figures.passes(self.CHECK, self.BOUNDARY))

    def test_a_value_beyond_the_boundary_by_less_than_the_allowance_passes(self) -> None:
        value = self.BOUNDARY + figures.ROUNDING_ALLOWANCE / 2
        self.assertTrue(figures.passes(self.CHECK, value))

    def test_a_value_beyond_the_boundary_by_more_than_the_allowance_fails(self) -> None:
        value = self.BOUNDARY + 2 * figures.ROUNDING_ALLOWANCE
        self.assertFalse(figures.passes(self.CHECK, value))

    def test_an_angular_velocity_below_the_straight_limit_drives_straight(self) -> None:
        velocity = figures.Velocity(self.SPEED, figures.STRAIGHT_ANGULAR_VELOCITY / 2)
        self.assertEqual(figures.pose_after(velocity, self.DURATION),
                         figures.Pose(self.SPEED * self.DURATION, 0.0, 0.0))

    def test_an_angular_velocity_above_the_straight_limit_turns(self) -> None:
        angular = 2 * figures.STRAIGHT_ANGULAR_VELOCITY
        pose = figures.pose_after(figures.Velocity(self.SPEED, angular), self.DURATION)
        self.assertEqual(pose.theta, angular * self.DURATION)


class TestRobotsOwnValues(unittest.TestCase):
    """With each robot's own values, the three views agree and every check passes."""

    def test_every_check_passes_and_each_view_shows_the_commanded_motion(self) -> None:
        # The test's two drives: a straight line, and a turn on the spot
        for robot in figures.ROBOTS.values():
            for kind in figures.CHECKS:
                command = figures.COMMANDS[kind]
                drive = figures.simulate(robot, command, figures.DEFAULT_SETTINGS)
                self.assertEqual(figures.failing_checks(kind, drive), [], (robot.name, kind))
                for view in (drive.command, drive.odometry, drive.model):
                    self.assertAlmostEqual(view.forward, command.distance, places=PLACES)
                    self.assertAlmostEqual(view.left, 0.0, places=PLACES)
                    self.assertAlmostEqual(view.turned, command.angle, places=PLACES)


class TestDrawing(unittest.TestCase):
    """The static drawing's paths, reach and grid."""

    def test_the_offset_arc_draws_the_axle_path_last_before_the_robots(self) -> None:
        example = example_with_key('offset')
        drive = figures.example_drive(REMO, example, figures.CommandKind.ARC)
        inputs = figures.model_inputs(REMO, example.settings)
        scale = figures.drawing_scale(figures.DRAWING.static_width_px, drive.samples,
                                      figures.outline_reach_metres(inputs))
        svg = figures.static_drive_svg(drive, inputs, scale, figures.grid_step(scale))
        layers = [element.get('class', '') for element in ElementTree.fromstring(svg)]
        axle = layers.index('ix-path ix-axle')
        for path in ('ix-path ix-model', 'ix-path ix-odometry', 'ix-path ix-command'):
            self.assertLess(layers.index(path), axle, path)
        first_robot = next(layer for layer in layers if layer.startswith('ix-robot '))
        self.assertLess(axle, layers.index(first_robot))

    def test_each_straight_path_joins_its_start_to_its_end(self) -> None:
        drawing = ElementTree.fromstring(figures.static_drawing().svg)
        outlines = {group.attrib['class']: group for group in drawing.findall('g')}
        origin = outlines['ix-robot ix-start'].findall('line')[-1].attrib
        start = f"{origin['x1']},{origin['y1']}"
        heading = outlines['ix-robot ix-command'].findall('line')[0].attrib
        markers = {'ix-path ix-command': f"{heading['x1']},{heading['y1']}"}
        for view in ('odometry', 'model'):
            center = outlines[f'ix-robot ix-{view}'].findall('circle')[0].attrib
            markers[f'ix-path ix-{view}'] = f"{center['cx']},{center['cy']}"
        paths = drawing.findall('polyline')
        self.assertCountEqual([path.attrib['class'] for path in paths], markers)
        for path in paths:
            self.assertEqual(path.attrib['points'].split(), [start, markers[path.attrib['class']]])

    def test_the_offset_arc_keeps_each_sample_of_the_axles_curve(self) -> None:
        example = example_with_key('offset')
        drive = figures.example_drive(REMO, example, figures.CommandKind.ARC)
        inputs = figures.model_inputs(REMO, example.settings)
        scale = figures.drawing_scale(figures.DRAWING.static_width_px, drive.samples,
                                      figures.outline_reach_metres(inputs))
        svg = figures.static_drive_svg(drive, inputs, scale, figures.grid_step(scale))
        path = next(element for element in ElementTree.fromstring(svg)
                    if element.get('class') == 'ix-path ix-axle')
        points = path.attrib['points'].split()
        for sample, point in zip(drive.samples, points, strict=True):
            axle = scale.to_pixels(sample.axle.position)
            self.assertEqual(point, f'{axle.x:.1f},{axle.y:.1f}')

    def test_the_reach_takes_in_the_outer_wheel_edge_of_a_wider_configured_outline(self) -> None:
        # The odometry's outline is drawn with the configured separation: the reach ends the
        # drawing's margin beyond its wheel's outer edge
        widened_percent = 120
        wheels = REMO.wheels
        outer_edge = wheels.separation * widened_percent / 100 / 2 + wheels.width / 2
        wider = figures.model_inputs(REMO, figures.Settings(separation_percent=widened_percent))
        self.assertAlmostEqual(figures.outline_reach_metres(wider),
                               outer_edge + figures.DRAWING.margin, places=PLACES)

    def test_the_reach_takes_in_the_commands_line_with_the_robots_own_values(self) -> None:
        # Remo's own outline is narrower than the command's heading line is long
        own = figures.model_inputs(REMO, figures.DEFAULT_SETTINGS)
        self.assertLess(REMO.wheels.separation / 2 + REMO.wheels.width / 2,
                        figures.DRAWING.command_heading)
        self.assertAlmostEqual(figures.outline_reach_metres(own),
                               figures.DRAWING.command_heading + figures.DRAWING.margin,
                               places=PLACES)

    def test_grid_step_selects_the_smallest_spacing_at_least_the_pixel_minimum(self) -> None:
        drive = figures.example_drive(REMO, figures.EXAMPLES[0])
        inputs = figures.model_inputs(REMO, figures.EXAMPLES[0].settings)
        scale = figures.drawing_scale(figures.DRAWING.static_width_px, drive.samples,
                                      figures.outline_reach_metres(inputs))
        step = figures.grid_step(scale)
        self.assertGreaterEqual(step * scale.pixels_per_metre, figures.DRAWING.grid_spacing_px)
        for smaller in (spacing for spacing in figures.DRAWING.grid_steps if spacing < step):
            self.assertLess(smaller * scale.pixels_per_metre, figures.DRAWING.grid_spacing_px)


def include_data(text: str) -> Dict[str, Any]:
    """Return the data that the include carries for motion-lab.js."""
    match = re.search(r'<script type="application/json" class="ix-data">(.*?)</script>', text)
    if match is None:
        raise ValueError('the include has no data')
    data: Dict[str, Any] = json.loads(match.group(1))
    return data


class PinnedCheck(NamedTuple):
    """One comparison in test_drive.py at f5f282e, in the order the test runs it."""

    view: str
    quantity: str
    expected: float
    tolerance: float
    unit: str


class TestInclude(unittest.TestCase):
    """The include in the repository is what the script writes, and MkDocs can insert it."""

    def setUp(self) -> None:
        self.include = figures.INCLUDE.read_text(encoding='utf-8')

    def test_include_is_the_scripts_output(self) -> None:
        self.assertEqual(self.include, figures.motion_lab_include_html(),
                         'run python3 scripts/figures/motion_lab_figures.py')

    def test_include_names_its_script_on_its_first_line(self) -> None:
        self.assertEqual(self.include.splitlines()[0],
                         '<!-- Written by scripts/figures/motion_lab_figures.py -->')

    def test_include_has_no_blank_line_or_template_marker(self) -> None:
        figures.check_include(self.include)

    def test_check_include_rejects_a_blank_line_also_with_spaces_or_a_tab(self) -> None:
        for blank in ('', '  ', '\t'):
            with self.subTest(blank=blank), self.assertRaises(ValueError):
                figures.check_include(f'<p>one</p>\n{blank}\n<p>two</p>')

    def test_check_include_rejects_each_marker_that_starts_a_template_expression(self) -> None:
        # Written out here, not taken from the script's list: a marker missing there fails
        for broken in ('<p>{{ value }}</p>', '<p>{% if %}</p>', '<p>{# comment #}</p>'):
            with self.subTest(broken=broken), self.assertRaises(ValueError):
                figures.check_include(broken)

    def test_check_include_accepts_single_braces_and_single_line_breaks(self) -> None:
        figures.check_include('<p>{one}</p>\n<p>100 %</p>\n')

    def test_include_data_carries_the_models_two_limits(self) -> None:
        self.assertEqual(include_data(self.include)['modelLimits'], {
            'straightAngularVelocity': figures.STRAIGHT_ANGULAR_VELOCITY,
            'roundingAllowance': figures.ROUNDING_ALLOWANCE,
        })

    def test_display_precision_matches_the_example_answers(self) -> None:
        expected_digits = 3
        distance_m = 0.6
        self.assertEqual(include_data(self.include)['motionDecimals'], expected_digits)
        self.assertEqual(figures.motion_text(distance_m), '0.600')
        self.assertIn(f'odometry reports {distance_m:.{expected_digits}f} m.',
                      formatted_answer(example_with_key('radius')))

    def test_include_data_carries_the_drawing_sizes(self) -> None:
        data = include_data(self.include)
        self.assertEqual(data['drawing'], json.loads(json.dumps({
            figures.camel_case(name): value for name, value in figures.DRAWING._asdict().items()
        })))

    def test_include_data_carries_each_check_row_whole_in_the_tests_order(self) -> None:
        data = include_data(self.include)
        for kind in figures.CommandKind:
            expected = [
                {
                    'view': row.view.value,
                    'quantity': row.check.quantity.value,
                    'expected': row.check.expected,
                    'tolerance': row.check.tolerance,
                    'unit': figures.UNITS[row.check.quantity],
                    'name': row.name,
                    'nameInSentence': row.name_in_sentence,
                    'allowed': row.allowed,
                }
                for row in figures.check_rows(kind)
            ]
            self.assertEqual(data['checks'][kind.value], expected, kind.value)

    def test_the_forward_tests_first_check_row_has_the_values_of_test_drive_py(self) -> None:
        # Written out from test_drive.py: assertAlmostEqual(odometry.forward, 0.6, delta=0.1).
        # The expected distance is the product of 0.2 m/s and 3 s, which rounding takes off 0.6
        first = include_data(self.include)['checks'][figures.CommandKind.FORWARD.value][0]
        self.assertAlmostEqual(first.pop('expected'), 0.6, places=PLACES)
        self.assertEqual(first, {
            'view': 'odometry', 'quantity': 'forward', 'tolerance': 0.1, 'unit': 'm',
            'name': 'forward, odometry', 'nameInSentence': 'forward (odometry)',
            'allowed': '0.6 ± 0.1 m',
        })

    def test_all_check_targets_tolerances_and_units_match_test_drive_py(self) -> None:
        # The loops in test_forward and test_turn compare odometry first, then the true pose.
        views = ('odometry', 'model')
        forward = [check for view in views for check in (
            PinnedCheck(view, 'forward', 0.6, 0.1, 'm'),
            PinnedCheck(view, 'left', 0.0, 0.1, 'm'),
            PinnedCheck(view, 'turned', 0.0, 0.2, 'rad'),
        )]
        forward.append(PinnedCheck('agreement', 'forward', 0.0, 0.03, 'm'))
        turn = [check for view in views for check in (
            PinnedCheck(view, 'turned', 1.5, 0.3, 'rad'),
            PinnedCheck(view, 'distance', 0.0, 0.02, 'm'),
        )]
        turn.append(PinnedCheck('agreement', 'turned', 0.0, 0.1, 'rad'))
        checks = include_data(self.include)['checks']
        for kind, expected in {'forward': forward, 'turn': turn}.items():
            for row, check in zip(checks[kind], expected, strict=True):
                with self.subTest(drive=kind, row=row['name']):
                    self.assertEqual(row['view'], check.view)
                    self.assertEqual(row['quantity'], check.quantity)
                    self.assertAlmostEqual(row['expected'], check.expected, places=PLACES)
                    self.assertEqual(row['tolerance'], check.tolerance)
                    self.assertEqual(row['unit'], check.unit)

    def test_the_switches_select_the_opening_robot_and_drive(self) -> None:
        buttons = [element.attributes for element in elements_in(self.include)
                   if element.name == 'button']
        expected = {
            'data-robot-key': {'remo': 'true', 'diffbot': 'false'},
            'data-command': {'forward': 'true', 'turn': 'false', 'arc': 'false'},
        }
        for key, choices in expected.items():
            self.assertEqual({button[key]: button['aria-pressed'] for button in buttons
                              if key in button}, choices)

    def test_control_icons_are_inline_paths_hidden_from_screen_readers(self) -> None:
        icons = elements_with_class(self.include, 'svg', 'ix-icon')
        self.assertTrue(icons)
        for icon in icons:
            self.assertEqual(icon.attributes['aria-hidden'], 'true')
            self.assertEqual(icon.attributes['focusable'], 'false')
        paths = [element.attributes['d'] for element in elements_in(self.include)
                 if element.name == 'path' and 'ix-icon' in element.enclosing[-1].classes]
        self.assertEqual(len(paths), len(icons))
        self.assertTrue(all(paths))

    def test_the_ticks_mark_the_robots_values_within_each_range(self) -> None:
        # Radius and separation span 80 to 120 %. Wheel speed spans 70 to 110 %.
        # Offset and contact both start at zero.
        rails = elements_with_class(self.include, 'span', 'ix-rail')
        self.assertEqual([rail.attributes.get('style') for rail in rails], [
            None, '--ix-origin:50%', '--ix-origin:50%', '--ix-origin:0%', '--ix-origin:0%',
            '--ix-origin:75%',
        ])
        self.assertEqual(len(elements_with_class(self.include, 'span', 'ix-tick')),
                         len(figures.Settings._fields))

    def test_each_preset_carries_one_value_per_slider(self) -> None:
        sliders = figures.CONFIGURATION_SLIDERS + figures.WHAT_IF_SLIDERS
        self.assertCountEqual([slider.setting for slider in sliders], figures.Settings._fields)
        data = include_data(self.include)
        for example, preset in zip(figures.EXAMPLES, data['examples'], strict=True):
            self.assertEqual(preset['settings'], example.settings._asdict())

    def test_the_page_and_include_use_the_same_diffbot_revision(self) -> None:
        config = (ROOT / 'mkdocs.yml').read_text(encoding='utf-8')
        self.assertIn(f'  motion_lab_src_url: {figures.SOURCE_URL}', config.splitlines())
        self.assertEqual(include_data(self.include)['source'], figures.SOURCE_COMMIT)

    def test_the_caption_states_the_extra_allowance_in_both_units(self) -> None:
        self.assertIn('adds 0.000000001 m or 0.000000001 rad to each tolerance', self.include)
        self.assertIn('The simulation test uses the stated tolerances alone.', self.include)

    def test_the_include_has_no_data_expected_attribute(self) -> None:
        self.assertNotIn('data-expected', self.include)

    def test_include_data_carries_the_arc_with_its_text_and_without_checks(self) -> None:
        # Written out: test_drive.py's two velocities and its duration
        data = include_data(self.include)
        self.assertEqual(data['commands']['arc'], {
            'linearVelocity': 0.2, 'angularVelocity': 0.5, 'duration': 3.0,
            'text': 'drive 0.6 m along an arc while turning 1.5 rad',
        })
        self.assertEqual(data['checks']['arc'], [])

    def test_each_example_lists_its_opening_drive_then_the_other_test_drive_then_the_arc(
        self,
    ) -> None:
        drives: dict[str, list[str]] = {}
        for element in elements_in(self.include):
            if 'data-example-item' in element.attributes:
                current = element.attributes['data-example-item']
                drives[current] = []
            elif 'ix-question' in element.attributes.get('class', '').split():
                drives[current].append(element.attributes['data-drive'])
        for example in figures.EXAMPLES:
            opening = example.command.value
            other = 'turn' if opening == 'forward' else 'forward'
            self.assertEqual(drives[example.key], [opening, other, 'arc'], example.key)

    def test_only_the_contact_turn_and_arc_need_different_answers(self) -> None:
        different: dict[figures.ExampleKey, set[figures.CommandKind]] = {}
        for example in figures.EXAMPLES:
            for kind, prompt in figures.ordered_prompts(example).items():
                if prompt.alternatives:
                    different.setdefault(example.key, set()).add(kind)
        self.assertEqual(different, {
            figures.ExampleKey.CONTACT: {figures.CommandKind.TURN, figures.CommandKind.ARC},
        })


if __name__ == '__main__':
    unittest.main()

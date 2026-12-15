"""Write includes/motion-lab.html, the interactive figure "Three views of one drive".

The figure is on docs/development/simulation-test.md. Its include holds everything the figure
needs:

- the data for docs/custom_theme/js/interactive/motion-lab.js: the robots' wheel geometry, the
  test's two commands and the figure's arc, the rows of the test's checks with their texts, the
  model's limits, the guided examples and the drawing's sizes;
- a static drawing of the first example and the answers of all examples, computed here. They are
  what the page shows without JavaScript, and until the script has drawn the figure;
- the controls, which the script shows once the figure works.

The diffbot repository at SOURCE_COMMIT gives wheel_radius and wheel_separation in
diffbot_control/config/<robot>/geometry.yaml and the commands and tolerances in
diffbot_gazebo/test/test_drive.py. Wheel width is length in each robot's front_wheel.yaml.
diffbot_dev.repos pins remo_description to d966e189eab1c6e9b8844d9ddacff874755cea10.
The arc is the figure's own drive. test_drive.py drives no arc, so the arc has no checks.
Update the values here when they change there, and run from the repository root:

    python3 scripts/figures/motion_lab_figures.py

tests/test_motion_lab_figures.py checks the computed answers against values worked out by hand,
and that the include is the output of this script.
"""

from enum import Enum
from enum import StrEnum
import json
import math
from pathlib import Path
from typing import Dict
from typing import FrozenSet
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Tuple

from board_drawings import style_element
from board_drawings import svg_element

ROOT = Path(__file__).resolve().parent.parent.parent
INCLUDE = ROOT / 'includes' / 'motion-lab.html'

SOURCE_COMMIT = 'f5f282eed7b6a2b146d40c7d5fd641b8a339a77d'
SOURCE_URL = f'https://github.com/ros-mobile-robots/diffbot/blob/{SOURCE_COMMIT}'

# Approximate the path as straight below this angular speed (rad/s). This also avoids dividing
# by zero when computing the circle radius.
STRAIGHT_ANGULAR_VELOCITY = 1e-12
# A value on a tolerance's boundary can miss it by floating-point rounding: 1.5 - 1.2 gives
# 0.30000000000000004. This small allowance keeps such a value inside its range. It is a choice
# of the figure only. The ROS test compares without it. Both limits travel to diffdrive.js in
# the include's data (model_limits_data()), so the script and the page compute with one value
ROUNDING_ALLOWANCE = 1e-9
MOTION_DECIMALS = 3
# MkDocs inserts the include into a Markdown page: a blank line would end its HTML block, and
# these character pairs would start an expression of the macros plugin
TEMPLATE_MARKERS = ('{{', '{#', '{%')


# --- The robots, the test's commands and its checks ------------------------------------------

class WheelGeometry(NamedTuple):
    """A robot's wheels: their radius, the distance of their center planes, their width (m)."""

    radius: float
    separation: float
    width: float


class Robot(NamedTuple):
    """A robot's name and its wheels."""

    name: str
    wheels: WheelGeometry


class CommandKind(Enum):
    """The figure's drives: the simulation test's two, and an arc, which the test doesn't drive."""

    FORWARD = 'forward'
    TURN = 'turn'
    ARC = 'arc'


class Command(NamedTuple):
    """A velocity command, held for its duration.

    linear_velocity is in m/s, angular_velocity in rad/s and duration in s.
    """

    linear_velocity: float
    angular_velocity: float
    duration: float

    @property
    def distance(self) -> float:
        """Return how far (m) the command alone drives."""
        return self.linear_velocity * self.duration

    @property
    def angle(self) -> float:
        """Return how far (rad) the command alone turns."""
        return self.angular_velocity * self.duration


class Quantity(Enum):
    """What a check of the test measures in a motion from the start pose."""

    FORWARD = 'forward'
    LEFT = 'left'
    TURNED = 'turned'
    DISTANCE = 'distance'  # From the start, in any direction


class CheckView(Enum):
    """Whose motion a check measures: the odometry's, the true pose's, or their difference."""

    ODOMETRY = 'odometry'
    MODEL = 'model'
    AGREEMENT = 'agreement'


class DrawingView(Enum):
    """What the drawing shows of a drive: its three views, and the model's axle midpoint.

    The values are the names in the include's HTML and data.
    """

    COMMAND = 'command'
    ODOMETRY = 'odometry'
    MODEL = 'model'
    AXLE = 'axle'


class Check(NamedTuple):
    """One assertAlmostEqual of test_drive.py: the quantity, its expected value and its delta."""

    quantity: Quantity
    expected: float
    tolerance: float


class DriveChecks(NamedTuple):
    """A test's checks: those on each view's motion, and the one on how far the views are apart.

    The agreement check compares the odometry's value of its quantity with the true pose's.
    """

    each_view: Tuple[Check, ...]
    agreement: Check


ROBOTS = {
    'remo': Robot('Remo', WheelGeometry(radius=0.0330, separation=0.144, width=0.025)),
    'diffbot': Robot('DiffBot', WheelGeometry(radius=0.0333, separation=0.138, width=0.025)),
}
EXAMPLE_ROBOT = 'remo'
# test_drive.py: FORWARD_VELOCITY (m/s), TURN_VELOCITY (rad/s) and DURATION (s)
COMMANDS = {
    CommandKind.FORWARD: Command(linear_velocity=0.2, angular_velocity=0.0, duration=3.0),
    CommandKind.TURN: Command(linear_velocity=0.0, angular_velocity=0.5, duration=3.0),
}
# The arc is the figure's own drive: the test's two velocities at once, for the test's duration.
# Both wheels turn forward, the left one slower. The command ends as far along its arc as the
# forward drive is long, turned as far as the turn turns
COMMANDS[CommandKind.ARC] = Command(
    linear_velocity=COMMANDS[CommandKind.FORWARD].linear_velocity,
    angular_velocity=COMMANDS[CommandKind.TURN].angular_velocity,
    duration=COMMANDS[CommandKind.FORWARD].duration,
)
# test_drive.py: the expected value and the delta of each assertAlmostEqual, in its order. The
# arc has no entry: the test doesn't drive it
CHECKS = {
    CommandKind.FORWARD: DriveChecks(
        each_view=(
            Check(
                Quantity.FORWARD, expected=COMMANDS[CommandKind.FORWARD].distance, tolerance=0.1
            ),
            Check(Quantity.LEFT, expected=0.0, tolerance=0.1),
            Check(Quantity.TURNED, expected=0.0, tolerance=0.2),
        ),
        agreement=Check(Quantity.FORWARD, expected=0.0, tolerance=0.03),
    ),
    CommandKind.TURN: DriveChecks(
        each_view=(
            Check(Quantity.TURNED, expected=COMMANDS[CommandKind.TURN].angle, tolerance=0.3),
            Check(Quantity.DISTANCE, expected=0.0, tolerance=0.02),
        ),
        agreement=Check(Quantity.TURNED, expected=0.0, tolerance=0.1),
    ),
}
UNITS = {Quantity.FORWARD: 'm', Quantity.LEFT: 'm', Quantity.TURNED: 'rad', Quantity.DISTANCE: 'm'}
QUANTITY_NAMES = {
    Quantity.FORWARD: 'forward',
    Quantity.LEFT: 'left',
    Quantity.TURNED: 'turned',
    Quantity.DISTANCE: 'distance from the start',
}
VIEW_NAMES = {CheckView.ODOMETRY: 'odometry', CheckView.MODEL: 'true pose'}


def format_number(value: float) -> str:
    """Return a value as the figure's texts write it: 0.6, 1.5, 0.02."""
    return f'{value:g}'


def command_text(kind: CommandKind) -> str:
    """Return what a command tells the robot, as a sentence says it: "drive 0.6 m"."""
    command = COMMANDS[kind]
    distance, angle = format_number(command.distance), format_number(command.angle)
    texts = {
        CommandKind.FORWARD: f'drive {distance} m',
        CommandKind.TURN: f'turn {angle} rad on the spot',
        CommandKind.ARC: f'drive {distance} m along an arc while turning {angle} rad',
    }
    return texts[kind]


def command_button_text(kind: CommandKind) -> str:
    """Return the drive label with the distance or angle for a test command."""
    command = COMMANDS[kind]
    texts = {
        CommandKind.FORWARD: f'{format_number(command.distance)} m straight',
        CommandKind.TURN: f'{format_number(command.angle)} rad turn',
        CommandKind.ARC: 'arc',
    }
    return texts[kind]


class CheckRow(NamedTuple):
    """A row of the figure's table of checks: the check, the view it measures, and its texts.

    name is the row's name in the table, name_in_sentence its name in the summary's list of
    failing checks, and allowed the values that pass, as the table shows them.
    """

    check: Check
    view: CheckView
    name: str
    name_in_sentence: str
    allowed: str


def view_check_row(check: Check, view: CheckView) -> CheckRow:
    """Return the row of a check on one view's motion."""
    quantity, unit = QUANTITY_NAMES[check.quantity], UNITS[check.quantity]
    return CheckRow(
        check,
        view,
        name=f'{quantity}, {VIEW_NAMES[view]}',
        name_in_sentence=f'{quantity} ({VIEW_NAMES[view]})',
        allowed=f'{format_number(check.expected)} ± {format_number(check.tolerance)} {unit}',
    )


def agreement_check_row(check: Check) -> CheckRow:
    """Return the row of the check that compares the odometry with the true pose."""
    odometry, model = VIEW_NAMES[CheckView.ODOMETRY], VIEW_NAMES[CheckView.MODEL]
    return CheckRow(
        check,
        CheckView.AGREEMENT,
        name=f'{odometry} and {model}, {QUANTITY_NAMES[check.quantity]}',
        name_in_sentence=f'the comparison of the {odometry} with the {model}',
        allowed=f'at most {format_number(check.tolerance)} {UNITS[check.quantity]} apart',
    )


def check_rows(kind: CommandKind) -> List[CheckRow]:
    """Return a drive's checks in the test's order: each view's checks, then the agreement.

    The arc has none, because the test doesn't drive it.
    """
    if kind not in CHECKS:
        return []
    checks = CHECKS[kind]
    rows = [
        view_check_row(check, view)
        for view in (CheckView.ODOMETRY, CheckView.MODEL)
        for check in checks.each_view
    ]
    return rows + [agreement_check_row(checks.agreement)]


# --- The kinematic model ---------------------------------------------------------------------

class Settings(NamedTuple):
    """The values that the figure's sliders set, with their units in their names.

    The configured wheel radius and separation are percent of the robot's own values. offset_mm
    is how far base_footprint lies behind the axle's midpoint. contact_percent is where the wheels
    push on the ground: 0 in the middle of each wheel, 100 at the wheels' outer edges.
    tracking_percent is the share of its commanded speed that each wheel reaches.
    """

    radius_percent: int = 100
    separation_percent: int = 100
    offset_mm: int = 0
    contact_percent: int = 0
    tracking_percent: int = 100


DEFAULT_SETTINGS = Settings()


class ModelInputs(NamedTuple):
    """The kinematic model's inputs in SI units, from a robot and the figure's settings.

    configured is the geometry that the controller is configured with. contact_separation is the
    distance (m) at which the wheels push on the ground, frame_offset how far (m) base_footprint
    lies behind the axle's midpoint, and tracking the share of its commanded speed that each wheel
    reaches.
    """

    wheels: WheelGeometry
    configured: WheelGeometry
    contact_separation: float
    frame_offset: float
    tracking: float


class GroundPoint(NamedTuple):
    """A point on the ground: x and y (m)."""

    x: float
    y: float


class Pose(NamedTuple):
    """A pose on the ground: x and y (m) and the heading theta (rad)."""

    x: float
    y: float
    theta: float

    @property
    def position(self) -> GroundPoint:
        """Return the pose's point on the ground."""
        return GroundPoint(self.x, self.y)


class Velocity(NamedTuple):
    """A robot's linear (m/s) and angular (rad/s) velocity."""

    linear: float
    angular: float


class WheelSpeeds(NamedTuple):
    """The angular velocities (rad/s) of the left and the right wheel."""

    left: float
    right: float


class ViewVelocities(NamedTuple):
    """The velocities of a drive's three views: the command, the odometry and the model."""

    command: Velocity
    odometry: Velocity
    model: Velocity


class SamplePoses(NamedTuple):
    """A drive's poses at one time.

    command is where the command alone puts the robot, odometry where the odometry says it is.
    axle is the model's axle midpoint, and frame the model's base_footprint, which the test
    reports as the true pose.
    """

    command: Pose
    odometry: Pose
    axle: Pose
    frame: Pose


class Motion(NamedTuple):
    """An end pose relative to a start pose, as test_drive.py's RelativePose: m, m and rad."""

    forward: float
    left: float
    turned: float


class Drive(NamedTuple):
    """One drive: the motions that the test measures, and the poses for the drawing's paths."""

    command: Motion
    odometry: Motion
    model: Motion
    samples: Tuple[SamplePoses, ...]


def model_inputs(robot: Robot, settings: Settings) -> ModelInputs:
    """Return the model's inputs for a robot with the figure's settings."""
    wheels = robot.wheels
    return ModelInputs(
        wheels=wheels,
        configured=wheels._replace(
            radius=wheels.radius * settings.radius_percent / 100,
            separation=wheels.separation * settings.separation_percent / 100,
        ),
        contact_separation=wheels.separation + wheels.width * settings.contact_percent / 100,
        frame_offset=settings.offset_mm / 1000,
        tracking=settings.tracking_percent / 100,
    )


def wheel_speeds_for_command(velocity: Velocity, radius: float, separation: float) -> WheelSpeeds:
    """Return the wheel speeds that diff_drive_controller commands with its geometry."""
    return WheelSpeeds(
        left=(velocity.linear - velocity.angular * separation / 2) / radius,
        right=(velocity.linear + velocity.angular * separation / 2) / radius,
    )


def velocity_from_wheel_speeds(speeds: WheelSpeeds, radius: float, separation: float) -> Velocity:
    """Return the velocity that two wheel speeds give with a wheel radius and separation."""
    return Velocity(
        linear=radius * (speeds.right + speeds.left) / 2,
        angular=radius * (speeds.right - speeds.left) / separation,
    )


def view_velocities(inputs: ModelInputs, command: Command) -> ViewVelocities:
    """Return the velocities of a drive's command, odometry and model.

    The controller turns the command into wheel speeds with its configured radius and separation.
    The wheels reach `tracking` of them. The odometry converts the wheel turns back with the
    configured values. The model converts them with the robot's own radius and the separation at
    which the wheels push on the ground.
    """
    commanded = Velocity(command.linear_velocity, command.angular_velocity)
    configured = inputs.configured
    commanded_speeds = wheel_speeds_for_command(
        commanded, configured.radius, configured.separation
    )
    reached = WheelSpeeds(
        inputs.tracking * commanded_speeds.left, inputs.tracking * commanded_speeds.right
    )
    return ViewVelocities(
        command=commanded,
        odometry=velocity_from_wheel_speeds(reached, configured.radius, configured.separation),
        model=velocity_from_wheel_speeds(reached, inputs.wheels.radius, inputs.contact_separation),
    )


def pose_after(velocity: Velocity, duration: float) -> Pose:
    """Return the pose after a constant velocity for the duration, from 0, 0 with heading 0.

    A robot with an angular velocity drives on a circle of radius linear / angular velocity. The
    heading isn't wrapped, so a path can be drawn through more than half a turn.
    """
    if abs(velocity.angular) < STRAIGHT_ANGULAR_VELOCITY:
        return Pose(velocity.linear * duration, 0.0, 0.0)
    theta = velocity.angular * duration
    circle_radius = velocity.linear / velocity.angular
    return Pose(circle_radius * math.sin(theta), circle_radius * (1 - math.cos(theta)), theta)


def poses_at(velocities: ViewVelocities, frame_offset: float, time: float) -> SamplePoses:
    """Return a drive's poses at a time (s).

    base_footprint starts at 0, 0 and lies frame_offset behind the axle's midpoint, so the axle's
    midpoint starts frame_offset ahead of it.
    """
    axle_from_start = pose_after(velocities.model, time)
    axle = axle_from_start._replace(x=axle_from_start.x + frame_offset)
    frame = Pose(
        axle.x - frame_offset * math.cos(axle.theta),
        axle.y - frame_offset * math.sin(axle.theta),
        axle.theta,
    )
    return SamplePoses(
        command=pose_after(velocities.command, time),
        odometry=pose_after(velocities.odometry, time),
        axle=axle,
        frame=frame,
    )


def wrap(angle: float) -> float:
    """Return the same angle in -pi..pi, as the function of this name in test_drive.py."""
    return math.atan2(math.sin(angle), math.cos(angle))


def relative_motion(start: Pose, end: Pose) -> Motion:
    """Return the end pose relative to the start pose, in the start's frame, as test_drive.py."""
    dx, dy = end.x - start.x, end.y - start.y
    cos, sin = math.cos(start.theta), math.sin(start.theta)
    return Motion(cos * dx + sin * dy, -sin * dx + cos * dy, wrap(end.theta - start.theta))


def simulate(robot: Robot, command: Command, settings: Settings) -> Drive:
    """Compute one drive's three views with the figure's kinematic model."""
    inputs = model_inputs(robot, settings)
    velocities = view_velocities(inputs, command)
    samples = tuple(
        poses_at(velocities, inputs.frame_offset, command.duration * index / DRAWING.intervals)
        for index in range(DRAWING.intervals + 1)
    )
    start, end = samples[0], samples[-1]
    return Drive(
        command=relative_motion(start.command, end.command),
        odometry=relative_motion(start.odometry, end.odometry),
        model=relative_motion(start.frame, end.frame),
        samples=samples,
    )


def motion_quantity_value(quantity: Quantity, motion: Motion) -> float:
    """Return the value of a quantity in a motion."""
    values = {
        Quantity.FORWARD: motion.forward,
        Quantity.LEFT: motion.left,
        Quantity.TURNED: motion.turned,
        Quantity.DISTANCE: math.hypot(motion.forward, motion.left),
    }
    return values[quantity]


def row_value(row: CheckRow, drive: Drive) -> float:
    """Return the value that a row's check measures in a drive."""
    quantity = row.check.quantity
    if row.view is CheckView.AGREEMENT:
        return abs(
            motion_quantity_value(quantity, drive.odometry)
            - motion_quantity_value(quantity, drive.model)
        )
    motion = drive.odometry if row.view is CheckView.ODOMETRY else drive.model
    return motion_quantity_value(quantity, motion)


def passes(check: Check, value: float) -> bool:
    """Return whether a value lies within the check's tolerance of its expected value."""
    return abs(value - check.expected) <= check.tolerance + ROUNDING_ALLOWANCE


def failing_checks(kind: CommandKind, drive: Drive) -> List[str]:
    """Return the names of the checks that a drive fails, in the test's order."""
    return [row.name for row in check_rows(kind) if not passes(row.check, row_value(row, drive))]


# --- The guided examples ---------------------------------------------------------------------

class Prompt(NamedTuple):
    """An example's question and answer for one drive.

    Both are HTML. Their {placeholders} are the names of example_text_values().
    """

    question: str
    answer: str


class ExampleKey(StrEnum):
    """The five guided examples."""

    RADIUS = 'radius'
    SEPARATION = 'separation'
    OFFSET = 'offset'
    CONTACT = 'contact'
    TRACKING = 'tracking'


class Example(NamedTuple):
    """A guided example: its settings, and a question and an answer for each of the drives.

    command is the drive the example opens with, where its value matters most. primary_prompt is
    for that drive, other_prompt for the test's other one and arc_prompt for the arc.
    """

    key: ExampleKey
    command: CommandKind
    settings: Settings
    primary_prompt: Prompt
    other_prompt: Prompt
    arc_prompt: Prompt


# Each example changes one setting on either robot
EXAMPLES = (
    Example(
        key=ExampleKey.RADIUS,
        command=CommandKind.FORWARD,
        settings=Settings(radius_percent=110),
        primary_prompt=Prompt(
            question=(
                '<b>The configured wheel radius is {radius_error} % too big.</b> The command is'
                ' to {command}. How far will the ring and the dot travel?'
            ),
            answer=(
                'The odometry reports {odometry_forward} m. The robot drives {model_forward} m.'
                ' The controller asks for too few wheel revolutions because the configured radius'
                ' is too large. Odometry uses that same radius and assigns too much distance to'
                ' each revolution.'
                ' Only the check that compares the distances fails.'
            ),
        ),
        other_prompt=Prompt(
            question=(
                '<b>The configured wheel radius is {radius_error} % too big.</b> When the robot is'
                ' told to {command}, do the odometry and the true pose agree on the angle?'
            ),
            answer=(
                'The odometry reports {odometry_turned} rad. The robot turns {model_turned} rad.'
                ' The difference is {gap_turned} rad. Only the agreement check fails because'
                ' the gap exceeds {agreement_tolerance} rad.'
            ),
        ),
        arc_prompt=Prompt(
            question=(
                '<b>The configured wheel radius is {radius_error} % too big.</b> The command is'
                ' to {command}. Does the robot leave the commanded circle?'
            ),
            answer=(
                'No. The controller reduces both wheel speeds by the same fraction.'
                ' After {duration} s the robot has covered only part of the commanded arc.'
                ' It turns {model_turned} rad instead of {command_turned} rad.'
                ' The robot ends {gap_position_cm} cm from the position reported by the odometry.'
            ),
        ),
    ),
    Example(
        key=ExampleKey.SEPARATION,
        command=CommandKind.TURN,
        settings=Settings(separation_percent=95),
        primary_prompt=Prompt(
            question=(
                '<b>The configured wheel separation is {separation_error} % too small.</b> The'
                ' robot is told to {command}. Does a check fail?'
            ),
            answer=(
                'No. The odometry reports {odometry_turned} rad, and the robot turns'
                ' {model_turned} rad. The two differ by {gap_turned} rad, within the'
                " {agreement_tolerance} rad limit. With the other settings at the robot's values,"
                ' the angle comparison passes at {passing_error} % separation error and fails at'
                ' {failing_error} %.'
            ),
        ),
        other_prompt=Prompt(
            question=(
                '<b>The configured wheel separation is {separation_error} % too small.</b> When'
                ' the robot is told to {command}, does any check detect the error?'
            ),
            answer=(
                'All checks pass. Both wheels roll the same distance on this straight drive.'
                ' Both odometry and the ideal drive still give a forward distance of'
                ' {model_forward} m.'
            ),
        ),
        arc_prompt=Prompt(
            question=(
                '<b>The configured wheel separation is {separation_error} % too small.</b>'
                ' The command is to {command}. Does the robot turn as far as the odometry reports?'
            ),
            answer=(
                'No. The difference between the commanded wheel speeds is {separation_error} %'
                ' too small. The robot travels {command_distance} m along a wider circle.'
                ' It turns {model_turned} rad while the odometry reports {odometry_turned} rad.'
                ' The robot ends {gap_position_cm} cm from the position reported by the odometry.'
            ),
        ),
    ),
    Example(
        key=ExampleKey.OFFSET,
        command=CommandKind.TURN,
        settings=Settings(offset_mm=20),
        primary_prompt=Prompt(
            question=(
                '<b>Suppose the origin of <code>base_footprint</code> is {offset_cm} cm'
                ' behind the axle.</b>'
                ' The robot is told to {command}. Does that point stay in place?'
            ),
            answer=(
                'No. The axle midpoint stays in place, but the frame origin follows an arc and'
                ' ends {model_distance_cm} cm from its start. That distance exceeds the'
                ' {distance_tolerance} m limit. The odometry assumes the origin is at the'
                ' axle midpoint and reports no displacement.'
            ),
        ),
        other_prompt=Prompt(
            question=(
                '<b>Suppose the origin of <code>base_footprint</code> is {offset_cm} cm'
                ' behind the axle.</b>'
                " When the robot is told to {command}, does that point travel as far as the axle's"
                ' midpoint?'
            ),
            answer=(
                "Yes. The robot's heading stays constant, so the axle midpoint and the frame"
                ' origin both move forward {model_forward} m. All checks pass.'
            ),
        ),
        arc_prompt=Prompt(
            question=(
                '<b>Suppose the origin of <code>base_footprint</code> is {offset_cm} cm'
                ' behind the axle.</b>'
                ' The command is to {command}. Does that point follow the commanded arc?'
            ),
            answer=(
                'No. The axle midpoint starts {offset_cm} cm ahead of the cross and follows a'
                ' copy of the commanded arc from there. The dot turns about the same center as'
                ' the midpoint, on a slightly larger circle. The dot ends {gap_position_cm} cm'
                ' from the ring. Odometry and true pose both show a turn of {model_turned} rad.'
            ),
        ),
    ),
    Example(
        key=ExampleKey.CONTACT,
        command=CommandKind.TURN,
        settings=Settings(contact_percent=100),
        primary_prompt=Prompt(
            question=(
                '<b>What if the wheels pushed on the ground at their outer edges?</b> The robot is'
                ' told to {command}. How far does the robot turn?'
            ),
            answer=(
                'The robot turns {model_turned} rad, about {less_percent} % less than commanded.'
                ' The contact points are {contact_separation} m apart instead of {separation} m,'
                ' so the same wheel motion turns the robot less. The odometry still reports'
                ' {odometry_turned} rad and the agreement check fails.'
            ),
        ),
        other_prompt=Prompt(
            question=(
                '<b>What if the wheels pushed on the ground at their outer edges?</b> When the'
                ' robot is told to {command}, how far does it travel?'
            ),
            answer=(
                'The robot travels {model_forward} m. Both wheels roll the same distance, so'
                ' moving the contacts apart has no effect. All checks pass.'
            ),
        ),
        arc_prompt=Prompt(
            question=(
                '<b>Suppose the wheels push on the ground at their outer edges.</b> The command'
                ' is to {command}. How does the path change?'
            ),
            answer=(
                'The contact points are {contact_separation} m apart instead of {separation} m.'
                ' The robot follows a wider circle and turns {model_turned} rad instead of'
                ' the {odometry_turned} rad reported by the odometry. The robot ends'
                ' {gap_position_cm} cm from the position reported by the odometry.'
            ),
        ),
    ),
    Example(
        key=ExampleKey.TRACKING,
        command=CommandKind.FORWARD,
        settings=Settings(tracking_percent=80),
        primary_prompt=Prompt(
            question=(
                '<b>The wheels reach only {tracking} % of their commanded speed.</b> The robot is'
                ' told to {command}. Do the odometry and the true pose still agree?'
            ),
            answer=(
                'Yes. Both show {model_forward} m because the odometry counts the wheel turns.'
                ' The ring and dot travel together behind the cross. Both checks against'
                ' {expected_forward} m fail, but the agreement check passes.'
            ),
        ),
        other_prompt=Prompt(
            question=(
                '<b>The wheels reach only {tracking} % of their commanded speed.</b> When the'
                ' robot is told to {command}, does the smaller turn pass the checks?'
            ),
            answer=(
                'Yes. Both the odometry and the true pose give {model_turned} rad. That is the'
                ' lower limit of {expected_turned} ± {turned_tolerance} rad. The two angles agree'
                ' and the robot turns in place, so all checks pass in this figure.'
            ),
        ),
        arc_prompt=Prompt(
            question=(
                '<b>The wheels reach only {tracking} % of their commanded speed.</b> The command'
                ' is to {command}. Do the odometry and the true pose still agree?'
            ),
            answer=(
                'Yes. The robot covers {tracking} % of the arc. It turns {model_turned} rad'
                ' instead of {command_turned} rad. Odometry counts the wheel revolutions, so'
                ' the ring and dot travel together through {tracking} % of the commanded arc.'
            ),
        ),
    ),
)
OPENING_EXAMPLE_INDEX = 0
OPENING_EXAMPLE_NUMBER = OPENING_EXAMPLE_INDEX + 1
# Only the static examples belong in the search index.
EXCLUDE = 'data-search-exclude="true"'
LIVE = f'data-live hidden {EXCLUDE}'
HINT_TEXT = 'To reveal the answer, play to the end or move the time slider there.'
# In the place of the check table, while the figure shows a drive that the test doesn't have
NO_CHECKS_HINT = (
    'The simulation test drives straight and turns in place. The arc has no test checks.'
)
# The end of the summary for such a drive, in the place of the number of checks that pass
NO_CHECKS_SUMMARY = 'These are predictions. The simulation test does not drive an arc.'


OTHER_TEST_COMMAND = {CommandKind.FORWARD: CommandKind.TURN, CommandKind.TURN: CommandKind.FORWARD}


def example_drive_kinds(example: Example) -> Tuple[CommandKind, ...]:
    """Return an example's drives: the one it opens with, the test's other one, then the arc."""
    return (example.command, OTHER_TEST_COMMAND[example.command], CommandKind.ARC)


def example_prompt(example: Example, kind: CommandKind) -> Prompt:
    """Return a guided example's question and answer for one drive."""
    if kind is CommandKind.ARC:
        return example.arc_prompt
    return example.primary_prompt if kind is example.command else example.other_prompt


def example_drive(
    robot: Robot, example: Example, kind: Optional[CommandKind] = None
) -> Drive:
    """Return a guided example's drive: the one it opens with, or the drive of kind."""
    command = COMMANDS[kind or example.command]
    return simulate(robot, command, example.settings)


def largest_passing_separation_error() -> int:
    """Return the largest whole separation error (%) allowed by the ideal turn comparison."""
    turn = CommandKind.TURN
    return math.floor(100 * CHECKS[turn].agreement.tolerance / COMMANDS[turn].angle)


def check_text_values(kind: CommandKind) -> Dict[str, str]:
    """Return the expected values and tolerances for the example's text."""
    if kind not in CHECKS:
        return {}
    checks = CHECKS[kind]
    values = {}
    for check in checks.each_view:
        values[f'expected_{check.quantity.value}'] = format_number(check.expected)
        values[f'{check.quantity.value}_tolerance'] = format_number(check.tolerance)
    values['agreement_tolerance'] = format_number(checks.agreement.tolerance)
    if kind is CommandKind.TURN:
        passing_error = largest_passing_separation_error()
        values['passing_error'] = str(passing_error)
        values['failing_error'] = str(passing_error + 1)
    return values


def motion_text(value: float) -> str:
    """Format a motion or length with the standard precision of the figure."""
    return f'{value:.{MOTION_DECIMALS}f}'


def example_text_values(robot: Robot, example: Example, kind: CommandKind) -> Dict[str, str]:
    """Return the values for one robot's question and answer on the selected command."""
    drive = example_drive(robot, example, kind)
    settings = example.settings
    inputs = model_inputs(robot, settings)
    # How much less the robot turns than its odometry reports
    less = 1 - drive.model.turned / drive.odometry.turned if drive.odometry.turned else 0.0
    # How far apart the odometry and the true pose put base_footprint at the drive's end
    position_gap = math.hypot(
        drive.odometry.forward - drive.model.forward, drive.odometry.left - drive.model.left
    )
    return {
        **check_text_values(kind),
        'command': command_text(kind),
        'duration': format_number(COMMANDS[kind].duration),
        'command_distance': format_number(COMMANDS[kind].distance),
        'radius_error': f'{settings.radius_percent - 100}',
        'separation_error': f'{100 - settings.separation_percent}',
        'offset_cm': format_number(settings.offset_mm / 10),
        'tracking': f'{settings.tracking_percent}',
        'odometry_forward': motion_text(drive.odometry.forward),
        'model_forward': motion_text(drive.model.forward),
        'odometry_turned': motion_text(drive.odometry.turned),
        'model_turned': motion_text(drive.model.turned),
        'command_turned': motion_text(drive.command.turned),
        'gap_turned': motion_text(abs(drive.odometry.turned - drive.model.turned)),
        'gap_position_cm': f'{position_gap * 100:.1f}',
        'model_distance_cm': f'{motion_quantity_value(Quantity.DISTANCE, drive.model) * 100:.1f}',
        'less_percent': f'{less * 100:.0f}',
        'contact_separation': motion_text(inputs.contact_separation),
        'separation': motion_text(robot.wheels.separation),
    }


class CommandPrompt(NamedTuple):
    """One question, the static answer and any other robot’s differing answer."""

    question: str
    answer: str
    alternatives: Dict[str, str]


def command_prompt(example: Example, kind: CommandKind) -> CommandPrompt:
    """Compute both robots' answers and keep one copy of each shared text."""
    prompt = example_prompt(example, kind)
    values = {key: example_text_values(robot, example, kind) for key, robot in ROBOTS.items()}
    question = prompt.question.format(**values[EXAMPLE_ROBOT])
    answers = {key: prompt.answer.format(**texts) for key, texts in values.items()}
    answer = answers[EXAMPLE_ROBOT]
    return CommandPrompt(question, answer, {
        key: text for key, text in answers.items() if text != answer
    })


# --- The drawing -----------------------------------------------------------------------------

class DrawingSizes(NamedTuple):
    """The drawing's sizes, which motion-lab.js uses too.

    Lengths on the ground are in m, lengths on the screen in px of the drawing. aspect is the
    drawing's height as a share of its width. The static drawing is static_width_px wide, the
    live one as wide as the figure, at least minimum_width_px. margin lies around the robots,
    padding_px around the drawn area. nose is the length of the arrow from the axle's midpoint to
    the robot's front, with its head. command_heading is the length of the line from the
    command's cross in the command's heading. The grid's spacing is the smallest of grid_steps
    that puts its lines at least grid_spacing_px apart. intervals counts the steps between poses.
    The paths include both endpoints, so they have one more pose than intervals.
    """

    aspect: float
    static_width_px: int
    minimum_width_px: int
    padding_px: float
    margin: float
    nose: float
    head_length: float
    head_half_width: float
    command_heading: float
    cross_half_px: float
    dot_radius_px: float
    ring_radius_px: float
    diamond_half_px: float
    grid_steps: Tuple[float, ...]
    grid_spacing_px: float
    intervals: int


DRAWING = DrawingSizes(
    aspect=0.5,
    static_width_px=600,
    minimum_width_px=240,
    padding_px=14,
    margin=0.02,
    nose=0.05,
    head_length=0.012,
    head_half_width=0.008,
    command_heading=0.085,
    cross_half_px=5,
    dot_radius_px=5,
    ring_radius_px=5.5,
    diamond_half_px=5,
    grid_steps=(0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0),
    grid_spacing_px=22,
    intervals=150,
)
DRAWING_TITLE = 'One drive from above: the command, the odometry and the true pose'


class PixelPoint(NamedTuple):
    """A point of the drawing in px: x to the right and y down."""

    x: float
    y: float


class DrawingScale(NamedTuple):
    """How a drawing maps the ground (m) onto its pixels.

    The ground's x axis, the robot's forward at the start, points to the right of the drawing,
    and its y axis, the robot's left, points up.
    """

    width_px: float
    height_px: float
    center_x: float
    center_y: float
    pixels_per_metre: float

    def to_pixels(self, point: GroundPoint) -> PixelPoint:
        """Return the drawing's point of a point on the ground."""
        return PixelPoint(
            x=self.width_px / 2 + (point.x - self.center_x) * self.pixels_per_metre,
            y=self.height_px / 2 - (point.y - self.center_y) * self.pixels_per_metre,
        )


class StaticDrawing(NamedTuple):
    """The static drawing as SVG, and what the note under it and the legend say about it.

    grid_note is the grid's spacing, time_note the drive's time, example_note what the drawing
    shows, views the legend's views that it draws.
    """

    svg: str
    grid_note: str
    time_note: str
    example_note: str
    views: FrozenSet[DrawingView]


def outline_reach_metres(inputs: ModelInputs) -> float:
    """Return how far (m) the drawing reaches beyond the paths' poses.

    It takes in the wheels' outer edges of both outlines, the robot's arrow, the command's line
    and base_footprint behind the axle, with the margin.
    """
    outer_edge = max(
        wheels.separation / 2 + wheels.width / 2 for wheels in (inputs.wheels, inputs.configured)
    )
    front = max(
        inputs.wheels.radius,
        DRAWING.nose + DRAWING.head_length,
        DRAWING.command_heading,
        inputs.frame_offset,
    )
    return max(outer_edge, front) + DRAWING.margin


def drawing_scale(width_px: float, samples: Sequence[SamplePoses], reach_m: float) -> DrawingScale:
    """Return the scale that fits every pose of the samples into a drawing, with the reach."""
    poses = [pose for sample in samples for pose in sample]
    left = min(pose.x for pose in poses) - reach_m
    right = max(pose.x for pose in poses) + reach_m
    bottom = min(pose.y for pose in poses) - reach_m
    top = max(pose.y for pose in poses) + reach_m
    height_px = round(width_px * DRAWING.aspect)
    pixels_per_metre = min(
        (width_px - 2 * DRAWING.padding_px) / (right - left),
        (height_px - 2 * DRAWING.padding_px) / (top - bottom),
    )
    return DrawingScale(width_px, height_px, (left + right) / 2, (bottom + top) / 2,
                        pixels_per_metre)


def grid_step(scale: DrawingScale) -> float:
    """Return the grid's spacing (m): the smallest step whose lines lie far enough apart."""
    return next(
        (
            step
            for step in DRAWING.grid_steps
            if step * scale.pixels_per_metre >= DRAWING.grid_spacing_px
        ),
        DRAWING.grid_steps[-1],
    )


def grid_lines_svg(scale: DrawingScale, step: float) -> str:
    """Return the grid as SVG: lines at the multiples of the step across the whole drawing."""
    half_width = scale.width_px / 2 / scale.pixels_per_metre
    half_height = scale.height_px / 2 / scale.pixels_per_metre
    lines = []
    index = math.ceil((scale.center_x - half_width) / step)
    while index * step < scale.center_x + half_width:
        x_px = scale.to_pixels(GroundPoint(index * step, 0)).x
        lines.append(f'<line x1="{x_px:.1f}" y1="0" x2="{x_px:.1f}" y2="{scale.height_px}"/>')
        index += 1
    index = math.ceil((scale.center_y - half_height) / step)
    while index * step < scale.center_y + half_height:
        y_px = scale.to_pixels(GroundPoint(0, index * step)).y
        lines.append(f'<line x1="0" y1="{y_px:.1f}" x2="{scale.width_px}" y2="{y_px:.1f}"/>')
        index += 1
    return f'<g class="ix-grid">{"".join(lines)}</g>'


def points_attribute(points: Sequence[PixelPoint]) -> str:
    """Return points as an SVG points attribute, to a tenth of a pixel."""
    return ' '.join(f'{point.x:.1f},{point.y:.1f}' for point in points)


def path_polyline_svg(scale: DrawingScale, poses: Sequence[Pose], css_class: str) -> str:
    """Draw a constant-velocity path, using just the endpoints on a straight drive."""
    if poses[0].theta == poses[-1].theta:
        poses = [poses[0], poses[-1]]
    points = [scale.to_pixels(pose.position) for pose in poses]
    return f'<polyline class="ix-path {css_class}" points="{points_attribute(points)}"/>'


def line_svg(start: PixelPoint, end: PixelPoint) -> str:
    """Return an SVG line between two points of the drawing."""
    return f'<line x1="{start.x:.1f}" y1="{start.y:.1f}" x2="{end.x:.1f}" y2="{end.y:.1f}"/>'


def robot_point_on_ground(pose: Pose, forward: float, left: float) -> GroundPoint:
    """Return the point on the ground of a point given in the frame of a robot at a pose."""
    cos, sin = math.cos(pose.theta), math.sin(pose.theta)
    return GroundPoint(
        x=pose.x + forward * cos - left * sin, y=pose.y + forward * sin + left * cos
    )


def robot_outline_svg(
    scale: DrawingScale, pose: Pose, wheels: WheelGeometry, css_class: str, markers: str = ''
) -> str:
    """Return a robot from above as SVG: two wheels, the axle and an arrow to its front.

    The pose is the axle's midpoint. markers are further SVG elements of the robot's group.
    """
    def robot_point_in_pixels(forward: float, left: float) -> PixelPoint:
        """Return the pixel position of a point in the robot's frame."""
        return scale.to_pixels(robot_point_on_ground(pose, forward, left))

    parts = [f'<g class="ix-robot {css_class}">']
    for side in (1, -1):
        middle = side * wheels.separation / 2
        corners = [
            robot_point_in_pixels(wheels.radius, middle + wheels.width / 2),
            robot_point_in_pixels(wheels.radius, middle - wheels.width / 2),
            robot_point_in_pixels(-wheels.radius, middle - wheels.width / 2),
            robot_point_in_pixels(-wheels.radius, middle + wheels.width / 2),
        ]
        parts.append(f'<polygon class="ix-wheel" points="{points_attribute(corners)}"/>')
    parts.append(line_svg(
        robot_point_in_pixels(0, wheels.separation / 2),
        robot_point_in_pixels(0, -wheels.separation / 2),
    ))
    parts.append(line_svg(robot_point_in_pixels(0, 0), robot_point_in_pixels(DRAWING.nose, 0)))
    head = [
        robot_point_in_pixels(DRAWING.nose + DRAWING.head_length, 0),
        robot_point_in_pixels(DRAWING.nose, DRAWING.head_half_width),
        robot_point_in_pixels(DRAWING.nose, -DRAWING.head_half_width),
    ]
    parts.append(f'<polygon class="ix-head" points="{points_attribute(head)}"/>')
    parts.append(f'{markers}</g>')
    return ''.join(parts)


def axle_diamond_svg(center: PixelPoint) -> str:
    """Mark the axle midpoint with a diamond in the drawing and its key."""
    half = DRAWING.diamond_half_px
    points = [
        PixelPoint(center.x, center.y - half), PixelPoint(center.x + half, center.y),
        PixelPoint(center.x, center.y + half), PixelPoint(center.x - half, center.y),
    ]
    return f'<polygon class="ix-diamond" points="{points_attribute(points)}"/>'


def true_pose_markers_svg(scale: DrawingScale, axle: Pose, frame_offset: float) -> str:
    """Return the model's markers: a dot at base_footprint, and with an offset the axle's midpoint.

    With an offset, a thin line joins base_footprint to the axle's midpoint.
    """
    frame = scale.to_pixels(robot_point_on_ground(axle, -frame_offset, 0))
    markers = []
    if frame_offset > 0:
        middle = scale.to_pixels(axle.position)
        markers.append(
            f'<line class="ix-link" x1="{middle.x:.1f}" y1="{middle.y:.1f}" x2="{frame.x:.1f}"'
            f' y2="{frame.y:.1f}"/>'
        )
        markers.append(axle_diamond_svg(middle))
    markers.append(
        f'<circle class="ix-dot" cx="{frame.x:.1f}" cy="{frame.y:.1f}"'
        f' r="{DRAWING.dot_radius_px:g}"/>'
    )
    return ''.join(markers)


def odometry_marker_svg(scale: DrawingScale, pose: Pose) -> str:
    """Return the odometry's marker: a ring at its base_footprint."""
    ring = scale.to_pixels(pose.position)
    return (
        f'<circle class="ix-ring" cx="{ring.x:.1f}" cy="{ring.y:.1f}"'
        f' r="{DRAWING.ring_radius_px:g}"/>'
    )


def command_marker_svg(scale: DrawingScale, pose: Pose) -> str:
    """Return the command's end as SVG: a cross where the command alone puts the robot.

    A line from the cross shows the command's heading.
    """
    cross = scale.to_pixels(pose.position)
    heading = scale.to_pixels(robot_point_on_ground(pose, DRAWING.command_heading, 0))
    half = DRAWING.cross_half_px
    return (
        f'<g class="ix-robot ix-command"><line x1="{cross.x:.1f}" y1="{cross.y:.1f}"'
        f' x2="{heading.x:.1f}" y2="{heading.y:.1f}"/><path class="ix-cross"'
        f' d="M{cross.x - half:.1f},{cross.y - half:.1f} l{2 * half:g},{2 * half:g}'
        f' m0,{-2 * half:g} l{-2 * half:g},{2 * half:g}"/></g>'
    )


def static_drive_svg(drive: Drive, inputs: ModelInputs, scale: DrawingScale, step: float) -> str:
    """Return a drive at its end as SVG: the grid, the views' paths, the robots and the markers."""
    start, end = drive.samples[0], drive.samples[-1]
    elements = [
        grid_lines_svg(scale, step),
        path_polyline_svg(scale, [sample.frame for sample in drive.samples], 'ix-model'),
        path_polyline_svg(scale, [sample.odometry for sample in drive.samples], 'ix-odometry'),
        path_polyline_svg(scale, [sample.command for sample in drive.samples], 'ix-command'),
    ]
    if inputs.frame_offset > 0:
        elements.append(
            path_polyline_svg(scale, [sample.axle for sample in drive.samples], 'ix-axle')
        )
    elements += [
        robot_outline_svg(scale, start.axle, inputs.wheels, 'ix-start'),
        robot_outline_svg(
            scale, end.axle, inputs.wheels, 'ix-model',
            true_pose_markers_svg(scale, end.axle, inputs.frame_offset),
        ),
        robot_outline_svg(
            scale, end.odometry, inputs.configured, 'ix-odometry',
            odometry_marker_svg(scale, end.odometry),
        ),
        command_marker_svg(scale, end.command),
    ]
    return svg_element(
        'motion-lab', 'ix-static', (scale.width_px, scale.height_px), DRAWING_TITLE, elements
    )


def static_drawing() -> StaticDrawing:
    """Return the first example at the end of its drive for print and the static page."""
    example = EXAMPLES[OPENING_EXAMPLE_INDEX]
    robot = ROBOTS[EXAMPLE_ROBOT]
    inputs = model_inputs(robot, example.settings)
    drive = example_drive(robot, example)
    scale = drawing_scale(DRAWING.static_width_px, drive.samples, outline_reach_metres(inputs))
    step = grid_step(scale)
    views = {DrawingView.COMMAND, DrawingView.ODOMETRY, DrawingView.MODEL}
    if inputs.frame_offset > 0:
        views.add(DrawingView.AXLE)
    changes = ', '.join(
        setting_text(slider, getattr(example.settings, slider.setting))
        for slider in CONFIGURATION_SLIDERS + WHAT_IF_SLIDERS
        if getattr(example.settings, slider.setting) != getattr(DEFAULT_SETTINGS, slider.setting)
    )
    return StaticDrawing(
        static_drive_svg(drive, inputs, scale, step),
        grid_note=f'Grid: {round(step * 100)} cm',
        time_note=f't = {COMMANDS[example.command].duration:.2f} s, the end',
        example_note=(f'Example {OPENING_EXAMPLE_NUMBER} at the end of the drive'
                      f' · {robot.name} · {changes}'),
        views=frozenset(views),
    )


def setting_text(slider: 'Slider', value: int) -> str:
    """Return a setting with its value as the figure names it."""
    # A label that starts with a code name keeps its case
    label = slider.label
    if not label.startswith('<'):
        label = label[0].lower() + label[1:]
    return f'{label} {value} {slider.unit}'


# --- The include -----------------------------------------------------------------------------

class LegendEntry(NamedTuple):
    """An entry of the legend: its view, its text, and the SVG elements of its line and symbol.

    The entry of the axle's midpoint starts hidden: the script shows it while base_footprint
    lies behind the axle, and on paper it shows if the static drawing has that line.
    """

    view: DrawingView
    text: str
    glyph_elements_svg: str
    starts_hidden: bool = False


LEGEND = (
    LegendEntry(
        DrawingView.COMMAND,
        'command',
        '<line class="ix-path ix-command" x1="1" y1="6" x2="19" y2="6"/>'
        '<path class="ix-cross" d="M20.5,2.5 l7,7 m0,-7 l-7,7"/>',
    ),
    LegendEntry(
        DrawingView.ODOMETRY,
        'odometry',
        '<line class="ix-path ix-odometry" x1="1" y1="6" x2="17" y2="6"/>'
        '<circle class="ix-ring" cx="23" cy="6" r="4"/>',
    ),
    LegendEntry(
        DrawingView.MODEL,
        'true pose (model)',
        '<line class="ix-path ix-model" x1="1" y1="6" x2="18" y2="6"/>'
        '<circle class="ix-dot" cx="23" cy="6" r="4"/>',
    ),
    LegendEntry(
        DrawingView.AXLE,
        "axle's midpoint",
        '<line class="ix-path ix-axle" x1="2" y1="6" x2="18" y2="6"/>'
        + axle_diamond_svg(PixelPoint(23, 6)),
        starts_hidden=True,
    ),
)


class SliderUnit(StrEnum):
    """The units of the sliders' values."""

    PERCENT = '%'
    MILLIMETRES = 'mm'


class Setting(StrEnum):
    """The fields of Settings that the sliders change."""

    RADIUS = 'radius_percent'
    SEPARATION = 'separation_percent'
    OFFSET = 'offset_mm'
    CONTACT = 'contact_percent'
    TRACKING = 'tracking_percent'


class Slider(NamedTuple):
    """A slider of the figure: the setting it changes, its range and step, its texts.

    unit is the unit of the slider's value. help_text is HTML with the placeholders {lowest},
    {highest} and {default}. short_help_html is the short form of it that the enlarged figure
    shows, with the same placeholders.
    """

    setting: Setting
    unit: SliderUnit
    lowest: int
    highest: int
    step: int
    label: str
    help_text: str
    short_help_html: str

    @property
    def element_id(self) -> str:
        """Return the slider's HTML id."""
        return 'motion-lab-' + self.setting.replace('_', '-')


CONFIGURATION_SLIDERS = (
    Slider(
        Setting.RADIUS, SliderUnit.PERCENT, 80, 120, 1, 'Configured wheel radius',
        "At {default} %, <code>wheel_radius</code> matches the robot's wheel radius.",
        "{default} %: the robot's wheel radius",
    ),
    Slider(
        Setting.SEPARATION, SliderUnit.PERCENT, 80, 120, 1, 'Configured wheel separation',
        'At {default} %, <code>wheel_separation</code> matches the distance between the'
        ' wheel centers.',
        '{default} %: distance between wheel centers',
    ),
)
WHAT_IF_SLIDERS = (
    Slider(
        Setting.OFFSET, SliderUnit.MILLIMETRES, 0, 60, 1,
        '<code>base_footprint</code> behind the axle',
        'In the figure both robots start with the tracked point at the axle midpoint.'
        ' Move the point behind the axle. Odometry still tracks the midpoint.',
        '{default} mm: at the axle midpoint',
    ),
    Slider(
        Setting.CONTACT, SliderUnit.PERCENT, 0, 100, 5, 'Where the wheels push on the ground',
        'At {lowest} % each wheel pushes directly under its center. At {highest} % each'
        ' pushes at its outer edge. The contacts are then one wheel width farther apart.'
        ' The wheels stay put.',
        "{lowest} %: the wheels' middle · {highest} %: their outer edges",
    ),
    Slider(
        Setting.TRACKING, SliderUnit.PERCENT, 70, 110, 1, 'Wheel speed reached',
        'Both wheels keep this percentage of their commanded speeds from the start.'
        ' Above {default} % the wheels run faster than commanded.',
        '{default} %: the commanded speed',
    ),
)


def camel_case(name: str) -> str:
    """Return a Python name in JavaScript's form: wheel_width becomes wheelWidth."""
    first, *rest = name.split('_')
    return first + ''.join(word.capitalize() for word in rest)


def robots_data() -> Dict[str, Dict[str, object]]:
    """Return each robot's name and wheel geometry, by its key."""
    return {
        key: {
            'name': robot.name,
            'radius': robot.wheels.radius,
            'separation': robot.wheels.separation,
            'wheelWidth': robot.wheels.width,
        }
        for key, robot in ROBOTS.items()
    }


def commands_data() -> Dict[str, Dict[str, object]]:
    """Return each command's velocities, duration and text, by its kind."""
    return {
        kind.value: {
            'linearVelocity': command.linear_velocity,
            'angularVelocity': command.angular_velocity,
            'duration': command.duration,
            'text': command_text(kind),
        }
        for kind, command in COMMANDS.items()
    }


def checks_data() -> Dict[str, List[Dict[str, object]]]:
    """Return each drive's checks in the test's order, with their values and texts, by its kind.

    A drive that the test doesn't have, the arc, has an empty list.
    """
    return {
        kind.value: [
            {
                'view': row.view.value,
                'quantity': row.check.quantity.value,
                'expected': row.check.expected,
                'tolerance': row.check.tolerance,
                'unit': UNITS[row.check.quantity],
                'name': row.name,
                'nameInSentence': row.name_in_sentence,
                'allowed': row.allowed,
            }
            for row in check_rows(kind)
        ]
        for kind in CommandKind
    }


def model_limits_data() -> Dict[str, float]:
    """Return the model's two numerical limits, which diffdrive.js computes with too."""
    return {
        'straightAngularVelocity': STRAIGHT_ANGULAR_VELOCITY,
        'roundingAllowance': ROUNDING_ALLOWANCE,
    }


def figure_data() -> Dict[str, object]:
    """Return the data that motion-lab.js reads from the include."""
    return {
        'source': SOURCE_COMMIT,
        'robots': robots_data(),
        'commands': commands_data(),
        'checks': checks_data(),
        'modelLimits': model_limits_data(),
        'viewNames': {
            entry.view.value: entry.text for entry in LEGEND if entry.view is not DrawingView.AXLE
        },
        'drawing': {camel_case(name): value for name, value in DRAWING._asdict().items()},
        'defaultRobot': EXAMPLE_ROBOT,
        'motionDecimals': MOTION_DECIMALS,
        'noChecks': NO_CHECKS_SUMMARY,
        'examples': [
            {
                'key': example.key.value,
                'command': example.command.value,
                'settings': example.settings._asdict(),
            }
            for example in EXAMPLES
        ],
    }


def legend_glyph_svg(entry: LegendEntry) -> str:
    """Return the small line-and-symbol sample of a legend entry."""
    return (
        '<svg class="ix-glyph" width="28" height="12" viewBox="0 0 28 12" aria-hidden="true">'
        f'{entry.glyph_elements_svg}</svg>'
    )


def legend_html(drawing: StaticDrawing) -> str:
    """Return the legend: a sample of line and symbol per view, marked if the drawing has none."""
    entries = ''.join(
        f'<li data-view="{entry.view.value}"{" hidden" if entry.starts_hidden else ""}'
        f'{"" if entry.view in drawing.views else " data-static-unused"}>'
        f'{legend_glyph_svg(entry)}{entry.text}</li>'
        for entry in LEGEND
    )
    return f'<ul class="ix-legend" {EXCLUDE}>{entries}</ul>'


def ordered_prompts(example: Example) -> Dict[CommandKind, CommandPrompt]:
    """Prepare both robots' prompts in display order, opening drive first."""
    return {kind: command_prompt(example, kind) for kind in example_drive_kinds(example)}


def example_item_html(example: Example, prompts: Dict[CommandKind, CommandPrompt]) -> str:
    """Show the opening question and answer on paper and keep the other texts for the controls."""
    parts = [f'<li data-example-item="{example.key.value}">']
    for kind, prompt in prompts.items():
        live = '' if kind is example.command else f' {LIVE}'
        parts.append(f'<span class="ix-question" data-drive="{kind.value}"{live}>'
                     f'{prompt.question}</span> ')
        parts.append(f'<span class="ix-answer" data-drive="{kind.value}"{live}>'
                     f'{prompt.answer}</span>')
        for robot, answer in prompt.alternatives.items():
            parts.append(f'<span class="ix-answer" data-drive="{kind.value}"'
                         f' data-robot="{robot}" {LIVE}>{answer}</span>')
    return ''.join(parts) + '</li>'


class Icon(Enum):
    """Paths for the controls in a 24 by 24 view box."""

    PREVIOUS = 'M15 5l-7 7 7 7'
    NEXT = 'M9 5l7 7-7 7'
    RESET = 'M4 10a8 8 0 1 1 2 8M4 4v6h6'
    ENLARGE = 'M4 10V4h6m4 0h6v6m0 4v6h-6m-4 0H4v-6'
    BACK = 'M10 4v6H4m16 0h-6V4m0 16v-6h6M4 14h6v6'
    FORWARD = 'M3 12h17m-6-6 6 6-6 6'
    TURN = 'M6 17a8 8 0 1 0 0-10L4 10m0-6v6h6'
    ARC = 'M4 20A15 15 0 0 1 19 5m-5-3 5 3-3 5'
    PLAY = 'M7 4l13 8-13 8Z'
    PAUSE = 'M6 5h4v14H6zM14 5h4v14h-4z'
    DISCLOSE = 'M5 9l7 7 7-7'


def icon_svg(icon: Icon) -> str:
    """Return a decorative symbol that takes its color from the control."""
    return (
        f'<svg class="ix-icon ix-icon-{icon.name.lower()}" viewBox="0 0 24 24"'
        ' width="18" height="18" aria-hidden="true" focusable="false">'
        f'<path d="{icon.value}"/></svg>'
    )


def button_label_html(text: str) -> str:
    """Give the label a copy for measuring its width at the enabled weight."""
    return f'<span data-label="{text}">{text}</span>'


def stepper_html() -> str:
    """Return the example navigation, reset and enlarged view controls."""
    reset_label = button_label_html("Reset to the example's values")
    # Material stops excluding a div at the first closing div inside it.
    return (
        f'<div class="ix-stepper" {LIVE}><span class="ix-navigation">'
        f'<button type="button" class="ix-previous">{icon_svg(Icon.PREVIOUS)}'
        f'{button_label_html("Previous")}</button>'
        '<span class="ix-step-count"></span>'
        f'<button type="button" class="ix-next">{button_label_html("Next")}'
        f'{icon_svg(Icon.NEXT)}</button></span>'
        f'<button type="button" class="ix-reset">{icon_svg(Icon.RESET)}'
        f'{reset_label}</button><button type="button" class="ix-enlarge">'
        f'{icon_svg(Icon.ENLARGE)}{icon_svg(Icon.BACK)}<span>Enlarge</span></button></div>'
    )


def steps_html() -> str:
    """Return the introduction, the stepper and the examples' questions and answers."""
    robot = ROBOTS[EXAMPLE_ROBOT].name
    examples = ''.join(
        example_item_html(example, ordered_prompts(example)) for example in EXAMPLES
    )
    return ''.join([
        '<div class="ix-steps">',
        f'<p class="ix-static-only" {EXCLUDE}>The drawing shows {robot} at the end of example'
        f' {OPENING_EXAMPLE_NUMBER}. Compare the ring and dot with the distances in the'
        ' first answer. All'
        f' {len(EXAMPLES)} examples assume the wheels roll without slipping.</p>',
        f'<p {LIVE}>Each example changes one setting. <b>Previous</b> and <b>Next</b> load the'
        ' example’s settings and command and keep the selected robot. Printing shows the'
        f' {len(EXAMPLES)} {robot} examples.</p>',
        stepper_html(),
        f'<b class="ix-setup" {LIVE}></b>',
        f'<div class="ix-prompts"><ol class="ix-examples">{examples}</ol>'
        f'<p class="ix-custom" {LIVE}></p></div>',
        '</div>',
    ])


def robot_switch_html() -> str:
    """Offer both robots outside the settings disclosure."""
    buttons = ''.join(
        f'<button type="button" data-robot-key="{key}"'
        f' aria-pressed="{"true" if key == EXAMPLE_ROBOT else "false"}">{robot.name}</button>'
        for key, robot in ROBOTS.items()
    )
    return (
        '<span class="ix-choice" role="group" aria-labelledby="motion-lab-robot">'
        '<span id="motion-lab-robot">Robot</span>'
        f'<span class="ix-segments">{buttons}</span></span>'
    )


def drive_switch_html() -> str:
    """Offer the three drives with the opening command selected."""
    first = EXAMPLES[OPENING_EXAMPLE_INDEX].command
    buttons = ''.join(
        f'<button type="button" data-drive="{kind.value}"'
        f' aria-pressed="{"true" if kind is first else "false"}">'
        f'{icon_svg(Icon[kind.name])}{command_button_text(kind)}</button>'
        for kind in CommandKind
    )
    return (
        '<span class="ix-choice" role="group" aria-labelledby="motion-lab-drive">'
        '<span id="motion-lab-drive">Drive</span>'
        f'<span class="ix-segments">{buttons}</span></span>'
    )


def toolbar_html(drawing: StaticDrawing) -> str:
    """Return the two switches and the legend above the drawing."""
    return (
        f'<div class="ix-toolbar"><div class="ix-switches" {LIVE}>'
        f'{robot_switch_html()}{drive_switch_html()}</div>{legend_html(drawing)}</div>'
    )


def range_html(control: str, origin_percent: Optional[float] = None) -> str:
    """Put the track behind a native range, with a tick for a setting's nominal value."""
    origin = '' if origin_percent is None else f' style="--ix-origin:{origin_percent:g}%"'
    tick = '' if origin_percent is None else '<span class="ix-tick"></span>'
    return (
        f'<span class="ix-slider"><span class="ix-rail" aria-hidden="true"{origin}>'
        f'<span class="ix-fill"></span>{tick}</span>{control}</span>'
    )


def playbar_html() -> str:
    """Return the playback button, time slider and elapsed and total times."""
    scrubber = range_html(
        '<input type="range" autocomplete="off" class="ix-scrub" min="0"'
        f' max="{DRAWING.intervals}" value="0" aria-label="Time in the drive">'
    )
    return (
        f'<div class="ix-playbar" {LIVE}><button type="button" class="ix-play"'
        f' aria-label="Play">{icon_svg(Icon.PLAY)}{icon_svg(Icon.PAUSE)}<span></span></button>'
        f'{scrubber}<span class="ix-time"></span></div>'
    )


def plot_html(drawing: StaticDrawing) -> str:
    """Return the drawing, the notes under it and the play bar.

    The static notes describe the static drawing, for the page without the script and on paper.
    The live ones, the grid and the time, the script fills. So does the drawing's description for
    screen readers: what the drawing shows at the play bar's time.
    """
    return '\n'.join([
        f'<div class="ix-player" {EXCLUDE}>',
        f'<div class="ix-plot" style="aspect-ratio: 1 / {DRAWING.aspect}">{drawing.svg}</div>',
        playbar_html(),
        '</div>',
        f'<p class="ix-now ix-sr" id="motion-lab-now" {LIVE}></p>',
        f'<p class="ix-plotnote" {EXCLUDE}>'
        f'<span class="ix-static-only">{drawing.grid_note}</span> '
        f'<span class="ix-static-only">{drawing.example_note}</span> '
        f'<span class="ix-static-only">{drawing.time_note}</span></p>',
        f'<div class="ix-measurements" {LIVE}>'
        '<p class="ix-readings"><b></b>'
        '<span class="ix-separator"> · </span><span class="ix-odometry"></span>'
        '<span class="ix-separator"> · </span><span class="ix-model"></span></p>'
        '<span class="ix-gridnote"></span></div>',
    ])


def results_html() -> str:
    """Put the end results below the controls."""
    return (
        f'<div class="ix-results" {LIVE}>'
        f'<p class="ix-hint"><span>{HINT_TEXT}</span></p>'
        '<p class="ix-shown-answer"></p><p class="ix-summary"></p></div>'
    )


def tables_html() -> str:
    """Return the places of the motion table and the check table, filled by the script.

    A drive without checks shows the hint in the check table's place.
    """
    return ''.join([
        f'<div class="ix-tables" {LIVE}>',
        '<table class="ix-table"><caption>Motion at <span class="ix-end-time"></span>,'
        ' relative to the start'
        '</caption><thead><tr><th scope="col">View</th><th'
        ' scope="col">forward</th><th scope="col">left</th><th scope="col">turned</th></tr>'
        '</thead><tbody class="ix-motion-rows"></tbody></table>',
        '<table class="ix-table ix-checks"><caption>Predicted checks at'
        ' <span class="ix-end-time"></span></caption><thead><tr><th scope="col">Check</th>'
        '<th scope="col">Allowed</th><th'
        ' scope="col">This drive</th><th scope="col">Result</th></tr></thead><tbody'
        ' class="ix-check-rows"></tbody></table>',
        f'<p class="ix-no-checks" hidden>{NO_CHECKS_HINT}</p>',
        '</div>',
    ])


def slider_html(slider: Slider) -> str:
    """Return one labelled slider with its value and help text."""
    default = getattr(DEFAULT_SETTINGS, slider.setting)
    values = {'lowest': slider.lowest, 'highest': slider.highest, 'default': default}
    origin = 100 * (default - slider.lowest) / (slider.highest - slider.lowest)
    control = range_html(
        f'<input type="range" autocomplete="off" id="{slider.element_id}"'
        f' data-setting="{slider.setting.value}" data-unit="{slider.unit}" min="{slider.lowest}"'
        f' max="{slider.highest}"'
        f' step="{slider.step}" value="{default}" aria-describedby="{slider.element_id}-help">',
        origin,
    )
    # The short help repeats the help text: screen readers hear the help text only
    return (
        f'<div class="ix-control"><label for="{slider.element_id}">{slider.label}</label><output'
        f' for="{slider.element_id}" aria-hidden="true"></output>{control}'
        f'<small id="{slider.element_id}-help">{slider.help_text.format(**values)}</small>'
        f'<small class="ix-key" aria-hidden="true">{slider.short_help_html.format(**values)}'
        '</small></div>'
    )


def settings_html() -> str:
    """Return the folded settings with two groups of sliders and a common reset."""
    reset_label = button_label_html("Reset to the robot's values")
    return '\n'.join([
        f'<details class="ix-settings" {LIVE}><summary>Change the values'
        f' yourself{icon_svg(Icon.DISCLOSE)}</summary>',
        '<div class="ix-controls">',
        '<div class="ix-settings-group"><p class="ix-group">The controller\'s configuration</p>',
        *(slider_html(slider) for slider in CONFIGURATION_SLIDERS),
        '</div><div class="ix-settings-group"><p class="ix-group">What if</p>',
        *(slider_html(slider) for slider in WHAT_IF_SLIDERS),
        '</div>',
        f'<div class="ix-actions"><button type="button" class="ix-reset">{icon_svg(Icon.RESET)}'
        f'{reset_label}</button>'
        " <small>Each mark shows the robot's value. The list shows changes from the example."
        " Double-click or double-tap a setting's slider to reset only that value to the robot's"
        ' setting.</small></div>',
        '<p class="ix-changes" hidden></p>',
        '</div>',
        '</details>',
    ])


def caption_html() -> str:
    """Return the figure's caption: what the drawing shows, and what the figure computes."""
    return (
        f'<figcaption {EXCLUDE}><p>The cross marks the command and the ring marks odometry.'
        " The dot marks the origin of <code>base_footprint</code>, the robot's ground"
        ' reference frame.</p>'
        f'<p {LIVE}>When the dot is behind the axle, the diamond marks the axle midpoint.</p>'
        "<p>The dashed outline uses the controller's wheel settings. The solid one uses the"
        " robot's dimensions. At the faint starting outline, the robot faces right. Its left"
        ' side points up.</p>'
        f'<p {LIVE}>For turns, compare the arrows.</p>'
        '<details><summary>Check limits</summary>'
        '<p class="ix-model-note">To allow for rounding in the calculation, the figure'
        f' adds {ROUNDING_ALLOWANCE:.9f} m or {ROUNDING_ALLOWANCE:.9f} rad to each tolerance.'
        ' The simulation test uses the stated tolerances alone. See the'
        f' <a href="{SOURCE_URL}/diffbot_gazebo/test/test_drive.py#L186-L223">checks in'
        ' <code>test_drive.py</code></a>.</p></details></figcaption>'
    )


def motion_lab_include_html() -> str:
    """Return the include's HTML."""
    data = json.dumps(figure_data(), separators=(',', ':'))
    drawing = static_drawing()
    lines = [
        '<!-- Written by scripts/figures/motion_lab_figures.py -->',
        '<figure class="ix ix-motion" data-ix="motion-lab">',
        # Material sets display on details. Keep controls hidden and markers legible even
        # without interactive.css. Its drawing rules take precedence over :where().
        style_element([
            ('.md-typeset .ix [hidden]', 'display:none!important'),
            (':where(.ix .ix-path, .ix .ix-cross, .ix .ix-ring, .ix .ix-robot line,'
             ' .ix .ix-wheel)', 'fill:none;stroke:currentColor'),
            (':where(.ix .ix-dot, .ix .ix-head)', 'fill:currentColor'),
            (':where(.ix .ix-grid line)', 'stroke:var(--md-default-fg-color--lightest,#8884)'),
            (':where(.ix .ix-path.ix-model)', 'stroke-width:4'),
            (':where(.ix .ix-path.ix-odometry)', 'stroke:gray;stroke-width:2'),
            (':where(.ix .ix-path.ix-command)', 'stroke-dasharray:5 4'),
            (':where(.ix .ix-odometry .ix-wheel, .ix .ix-odometry line)', 'stroke-dasharray:5 3'),
            (':where(.ix .ix-start)', 'opacity:.45'),
        ]),
        f'<script type="application/json" class="ix-data">{data}</script>',
        # Enlarged, the figure shows the stage and the side next to each other
        '<div class="ix-stage">',
        steps_html(),
        toolbar_html(drawing),
        plot_html(drawing),
        '</div>',
        '<div class="ix-side" role="region" aria-label="Settings and results">',
        settings_html(),
        results_html(),
        tables_html(),
        '</div>',
        '<div class="ix-announce" aria-live="polite" aria-atomic="true"></div>',
        caption_html(),
        '</figure>',
    ]
    return '\n'.join(lines) + '\n'


def check_no_blank_lines(text: str) -> None:
    """Raise ValueError if the include has a blank line, which would end its HTML block.

    A line of only spaces or tabs counts as blank too.
    """
    if any(not line.strip(' \t') for line in text.splitlines()):
        raise ValueError('the include has a blank line, which would end its HTML block')


def check_no_template_markers(text: str) -> None:
    """Raise ValueError if the include has a marker that starts a template expression."""
    markers = [marker for marker in TEMPLATE_MARKERS if marker in text]
    if markers:
        raise ValueError(f'the include has the template markers {markers}')


def check_include(text: str) -> None:
    """Run the include's checks. Each one raises ValueError for what MkDocs can't insert."""
    check_no_blank_lines(text)
    check_no_template_markers(text)


def main() -> None:
    """Build the include, check it and write it."""
    text = motion_lab_include_html()
    check_include(text)
    INCLUDE.write_text(text, encoding='utf-8')
    print(f'wrote {INCLUDE.relative_to(ROOT)}')


if __name__ == '__main__':
    main()

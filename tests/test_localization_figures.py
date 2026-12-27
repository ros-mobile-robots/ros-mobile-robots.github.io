"""Tests for the figure scripts of the Localization chapter, scripts/figures/localization_*.py.

localization_figures.py writes the figures of the Localization pages as fourteen includes, and
localization_drift_figure.py writes the figure of amcl's correction as one.
localization_control_test_figures.py and localization_gazebo_test_figures.py write the figures
of the chapter's test pages as twelve and three includes.

Run from the repository root: python -m unittest discover -s tests
"""

import ast
import collections
import functools
import importlib.util
import itertools
import math
import os
from pathlib import Path
import re
import socket
import statistics
import sys
import tempfile
from types import ModuleType
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Set
from typing import Tuple
import unittest
import urllib.error
import urllib.request
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
FIGURES = ROOT / 'scripts' / 'figures'
sys.path.insert(0, str(ROOT / 'tests'))

import figure_script_runs  # noqa: E402
from figure_styles import css_rules_in  # noqa: E402
from figure_styles import dash_pattern  # noqa: E402
from figure_styles import drawn_styles  # noqa: E402
from figure_styles import Element  # noqa: E402
from figure_styles import elements_in  # noqa: E402
from figure_styles import elements_with_class  # noqa: E402
from figure_styles import EnclosingTag  # noqa: E402
from figure_styles import key_of  # noqa: E402
from figure_styles import length  # noqa: E402
from figure_styles import Look  # noqa: E402
from figure_styles import LOOKS  # noqa: E402
from figure_styles import Rule  # noqa: E402
from figure_styles import specificity  # noqa: E402
from figure_styles import stroke_shows  # noqa: E402
from figure_styles import style_of  # noqa: E402
from figure_styles import winning_declarations  # noqa: E402

# The includes that each script writes
INCLUDE_NAMES = {
    'localization_figures.py': [
        'localization-covariances.html', 'localization-distance.html',
        'localization-frames.html', 'localization-fused-values.html', 'localization-loop.html',
        'localization-odom-frame.html', 'localization-pose.html',
        'localization-stamp-check.html', 'localization-time-step.html',
        'localization-validator-frame.html',
        'localization-validator-order.html', 'localization-validator-time.html',
        'localization-validator-values.html', 'localization-validator-variances.html'],
    'localization_control_test_figures.py': [
        'localization-test-stepped-clock-between-wheels.html',
        'localization-test-stepped-clock-robot-rates.html',
        'localization-test-stepped-clock-step.html', 'localization-test-stepped-clock.html',
        'localization-test-validator-clock-back.html',
        'localization-test-validator-decision.html', 'localization-test-validator-limits.html',
        'localization-test-validator-order.html',
        'localization-test-validator-silence-clock-back.html',
        'localization-test-validator-silence-grows.html',
        'localization-test-validator-silence-restart.html',
        'localization-test-validator-silence-zero.html'],
    'localization_drift_figure.py': ['localization-drift.html'],
    'localization_gazebo_test_figures.py': [
        'localization-test-gazebo.html', 'localization-test-odom-tf.html',
        'localization-test-switch.html'],
}
# The includes whose drawings have two layouts, with the number of drawings in each layout: a
# narrow one, and a wide one that the CSS shows where the figure's block is WIDE_FROM wide
TWO_LAYOUT_DRAWINGS = {
    'localization-frames.html': 1,
    'localization-test-stepped-clock-between-wheels.html': 2,
    'localization-test-stepped-clock-robot-rates.html': 1,
    'localization-test-stepped-clock.html': 1,
    'localization-test-validator-clock-back.html': 2,
    'localization-test-validator-decision.html': 1,
    'localization-test-validator-limits.html': 1,
    'localization-test-validator-order.html': 1,
    'localization-test-validator-silence-clock-back.html': 3,
    'localization-test-validator-silence-grows.html': 3,
    'localization-test-validator-silence-restart.html': 1,
    'localization-test-validator-silence-zero.html': 2,
}
# A viewBox as the scripts write it: the origin, then the width and the height
VIEW_BOX = re.compile(r'0 0 (\d+) (\d+)')
# How far a drawn arrow's direction may differ from the drawn robot's, in degrees. The positions
# in the SVG are rounded to 0.1 px, on arrows of about 60 px
DRAWN_ANGLE_TOLERANCE = 0.5
# The heading of the robot of small_robot() before its group is turned, in degrees: it faces up
UNTURNED_ROBOT_HEADING = 90
# The measured data that the scripts read, from the repository's root
MEASURED_DATA = 'scripts/figures/data'
LOCALIZATION_PAGE = ROOT / 'docs' / 'packages' / 'imu' / 'robot_localization' / 'index.md'
POSE_ESTIMATION_PAGE = LOCALIZATION_PAGE.with_name('pose-estimation.md')
CONFIGURATION_PAGE = LOCALIZATION_PAGE.with_name('configuration.md')
QUATERNIONS_PAGE = ROOT / 'docs' / 'theory' / 'preliminaries' / 'quaternions.md'
POSITION_AND_AXES_PAGE = ROOT / 'docs' / 'packages' / 'imu' / 'simulation' / 'position-and-axes.md'
# The joint origin of DiffBot's IMU as Position and Axes gives it: its rpy
DIFFBOT_JOINT_ORIGIN = re.compile(r"In DiffBot's URDF model, the joint's origin is "
                                  r'`<origin rpy="([^"]+)" xyz="[^"]+"/>`')
# The frames figure as a reader sees it: the frames from the top, and each transform's label,
# whose lines a layout may wrap
EXPECTED_FRAMES = ['odom', 'base_footprint', 'base_link', 'chassis_link', 'imu_link',
                   'front_left_wheel', 'front_right_wheel']
EXPECTED_TRANSFORM_LABELS = [
    "can change: the robot's pose in odom, on /tf",
    'published by the EKF, or by the drive controller when the EKF is off',
    'fixed: the joint base_footprint_joint, on /tf_static',
    'published once by robot_state_publisher',
    'fixed: the joint chassis_joint, on /tf_static',
    'published once by robot_state_publisher',
    'fixed: the joint imu_joint, on /tf_static',
    'published once by robot_state_publisher',
    'URDF mounting yaw: Remo −90°, DiffBot 0° (unmeasured default)',
    "can change: the wheels' joints, on /tf",
    "published by robot_state_publisher from the wheels' angles on /diffbot/joint_states"]
EXPECTED_FRAMES_LEGEND = ['Fixed joint · /tf_static · robot_state_publisher',
                          'Can change as the robot moves · /tf']
# Each transform from a parent to a child and whether it can change
EXPECTED_TRANSFORMS = [('odom', 'base_footprint', True), ('base_footprint', 'base_link', False),
                       ('base_link', 'chassis_link', False), ('chassis_link', 'imu_link', False),
                       ('chassis_link', 'front_left_wheel', True),
                       ('chassis_link', 'front_right_wheel', True)]


def run_with_an_ascii_locale(script_name: str) -> Dict[str, bytes]:
    """Run a script with an ASCII locale and return the includes it writes, by file name.

    The script runs in a folder with only a copy of the measured data that the scripts read, so
    the repository's includes stay as they are.
    """
    return figure_script_runs.run_with_an_ascii_locale(script_name, [MEASURED_DATA])


def include_text(include_name: str) -> str:
    """Return the text of one of the repository's includes."""
    return (ROOT / 'includes' / include_name).read_text(encoding='utf-8')


def localization_includes_by_page() -> Dict[str, List[str]]:
    """Return the Localization includes that each page of the docs includes, by the page."""
    includes: Dict[str, List[str]] = {}
    for page in sorted((ROOT / 'docs').rglob('*.md')):
        found = re.findall(r'--8<-- "includes/(localization-[a-z-]+\.html)"',
                           page.read_text(encoding='utf-8'))
        if found:
            includes[str(page.relative_to(ROOT))] = found
    return includes


def pages_that_include(include_name: str) -> List[str]:
    """Return a page for each time that the docs include a Localization figure."""
    return [page for page, include_names in localization_includes_by_page().items()
            for name in include_names if name == include_name]


def load_script(script_name: str = 'localization_figures.py') -> ModuleType:
    """Return a figure script as a module, without running its main().

    The scripts import localization_figures.py from their own folder.
    """
    if str(FIGURES) not in sys.path:
        sys.path.insert(0, str(FIGURES))
    script = FIGURES / script_name
    specification = importlib.util.spec_from_file_location(script.stem, script)
    assert specification is not None and specification.loader is not None
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def elements_of(include_name: str) -> List[Element]:
    """Return the start tags of one of the repository's includes."""
    return elements_in(include_text(include_name))


def drawings_of(include_name: str, layout_class: str) -> List[Element]:
    """Return the SVG drawings of an include that have a layout's class."""
    return [element for element in elements_of(include_name)
            if element.name == 'svg'
            and layout_class in element.attributes.get('class', '').split()]


def css_style(include_name: str) -> str:
    """Return the text of an include's style element."""
    return style_of(include_text(include_name))


def css_rules(include_name: str) -> List[Rule]:
    """Return the rules of an include's style element in their order, one per selector."""
    return css_rules_in(include_text(include_name))


def changes_by_added_rules(page: str, include_names: Sequence[str],
                           added_names: Sequence[str]) -> List[str]:
    """Return the values that the rules of an added include would change on a page.

    The added rules come after the page's rules. Of rules with the same specificity the last
    one wins, so an added rule changes an element where it gives a property another value with
    the same specificity as the page's winning rule or a higher one. In a narrow and a wide
    block for the layouts, and in both color schemes.
    """
    elements = {key_of(element) for include_name in include_names
                for element in elements_of(include_name)}
    changes = []
    for block_is_wide, dark in itertools.product((False, True), (False, True)):
        def applies(rule: Rule) -> bool:
            return rule.condition == '' or (block_is_wide
                                            and rule.condition.startswith('@container'))
        page_rules = [rule for include_name in include_names
                      for rule in css_rules(include_name) if applies(rule)]
        added_rules = {name: [rule for rule in css_rules(name) if applies(rule)]
                       for name in added_names}
        for element in sorted(elements):
            page_values = winning_declarations(page_rules, element, dark)
            for added_name, rules in added_rules.items():
                for name, added in winning_declarations(rules, element, dark).items():
                    before = page_values.get(name)
                    if before is None or (added.specificity >= before.specificity
                                          and added.value != before.value):
                        changes.append(f'{page} with {added_name}: <{element.name} class="'
                                       f'{element.classes}"> {name}: '
                                       f'{before.value if before else "unset"} -> '
                                       f'{added.value}')
    return changes


# The diffbot test file that the validator page's time-axis figures draw. The page's excerpts
# come from the commit that mkdocs.yml pins as ekf_test_src_raw, and so does this file
PINNED_TEST_FILE = 'diffbot_control/test/test_imu_validator.py'
# The test class whose tests the silence figures draw, one drawing per test
SILENCE_TEST_CLASS = 'TestSecondsSinceLastValidSample'
# A call of a silence test as the test file writes it: ('sample', stamp, now, drop reason,
# frame) or ('query', now, expected silence), with the times as sums and differences of names
ParsedCall = Tuple[Optional[str], ...]


@functools.lru_cache(maxsize=None)
def pinned_source(path: str) -> str:
    """Return a file of the diffbot repository at the commit that mkdocs.yml pins for the tests.

    The download needs the network, as the site's build does. Without it, the caller skips the
    test, except in CI, where the variable CI is set and a missing file fails.
    """
    pin = re.search(r'^\s*ekf_test_src_raw:\s*(\S+)',
                    (ROOT / 'mkdocs.yml').read_text(encoding='utf-8'), re.MULTILINE)
    assert pin is not None, 'mkdocs.yml has no ekf_test_src_raw'
    with urllib.request.urlopen(f'{pin.group(1)}/{path}', timeout=30) as response:
        return response.read().decode('utf-8')


def pinned_test_tree(test_case: unittest.TestCase) -> ast.Module:
    """Return the syntax tree of the pinned test file, or skip the test without the network.

    An answer of the server, such as 404 for a file missing at the pin, fails the test
    everywhere. No connection or no answer in time skips it, except in CI.
    """
    try:
        return ast.parse(pinned_source(PINNED_TEST_FILE))
    except urllib.error.HTTPError:
        raise
    except (urllib.error.URLError, socket.timeout, TimeoutError, ConnectionError) as error:
        if os.environ.get('CI'):
            raise
        test_case.skipTest(f'{PINNED_TEST_FILE} at the pinned commit needs the network: {error}')


def bound_arguments(call: ast.Call, parameters: Sequence[str]) -> Dict[str, ast.expr]:
    """Return a call's arguments by the names of the parameters, positional ones in order.

    A ValueError says that the call has an argument that the parameters don't name, or one
    that the figures can't read, such as *args.
    """
    if len(call.args) > len(parameters) or any(
            isinstance(argument, ast.Starred) for argument in call.args):
        raise ValueError(f'more positional arguments than {parameters}: {ast.dump(call)}')
    bound = dict(zip(parameters, call.args))
    for keyword in call.keywords:
        if keyword.arg is None or keyword.arg not in parameters or keyword.arg in bound:
            raise ValueError(f'an argument that {parameters} lacks: {ast.dump(call)}')
        bound[keyword.arg] = keyword.value
    return bound


def seconds_of(node: ast.expr, names: Dict[str, float]) -> float:
    """Return the value in s of a test file's expression of times.

    The expression holds numbers, names of constants, rospy.Time() and rospy.Duration() of
    seconds and nanoseconds, the test's helper seconds(), and the four basic operations.
    """
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
        return float(node.value)
    if isinstance(node, ast.Name):
        return names[node.id]
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        return -seconds_of(node.operand, names)
    if isinstance(node, ast.BinOp):
        left, right = seconds_of(node.left, names), seconds_of(node.right, names)
        operations = {ast.Add: left + right, ast.Sub: left - right}
        if isinstance(node.op, (ast.Add, ast.Sub)):
            return operations[type(node.op)]
        if isinstance(node.op, ast.Mult):
            return left * right
        if isinstance(node.op, ast.Div):
            return left / right
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and (
            node.func.attr in ('Time', 'Duration')):
        bound = bound_arguments(node, ('secs', 'nsecs'))
        whole = seconds_of(bound['secs'], names) if 'secs' in bound else 0.0
        nanoseconds = seconds_of(bound['nsecs'], names) if 'nsecs' in bound else 0.0
        return whole + nanoseconds * 1e-9
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and (
            node.func.id == 'seconds'):
        return seconds_of(bound_arguments(node, ('value',))['value'], names)
    raise ValueError(f'no time: {ast.dump(node)}')


def pinned_constants(tree: ast.Module) -> Dict[str, float]:
    """Return the test file's constants that are times or numbers, in s for a time."""
    constants: Dict[str, float] = {}
    for statement in tree.body:
        if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                and isinstance(statement.targets[0], ast.Name)):
            try:
                constants[statement.targets[0].id] = seconds_of(statement.value, constants)
            except (ValueError, KeyError):
                continue  # a text, a list or a message
    return constants


def names_of(node: ast.expr, local: Dict[str, str]) -> str:
    """Return a test file's expression of times as the figures write it, such as NOW + RECENT.

    A local variable stands for the expression assigned to it, and seconds() for its argument.
    """
    if isinstance(node, ast.Name):
        return local.get(node.id, node.id)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and (
            node.func.id == 'seconds'):
        return names_of(bound_arguments(node, ('value',))['value'], local)
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.Sub)):
        right = names_of(node.right, local)
        if isinstance(node.op, ast.Sub) and (' + ' in right or ' - ' in right):
            raise ValueError('a difference of a sum needs parentheses, which a figure lacks')
        sign = '+' if isinstance(node.op, ast.Add) else '-'
        return f'{names_of(node.left, local)} {sign} {right}'
    raise ValueError(f'no expression of names: {ast.dump(node)}')


# The parameters of the test file's calls that the silence figures show, in their order
SAMPLE_PARAMETERS = ('stamp', 'frame_id', 'yaw_rate')
CALL_PARAMETERS = {
    'assert_accepted': ('message', 'now', 'msg'),
    'assert_rejected': ('reason', 'message', 'now', 'msg'),
    'assert_silence': ('expected', 'now'),
    'assertIsNone': ('obj', 'msg'),
}


def default_stamp(tree: ast.Module) -> str:
    """Return the name of the stamp that make_imu_sample() gives a sample by default."""
    for statement in tree.body:
        if isinstance(statement, ast.FunctionDef) and statement.name == 'make_imu_sample':
            parameters = tuple(argument.arg for argument in statement.args.args)
            default = statement.args.defaults[0]
            assert parameters == SAMPLE_PARAMETERS, parameters
            assert isinstance(default, ast.Name), ast.dump(default)
            return default.id
    raise ValueError('the test file has no make_imu_sample()')


def parsed_sample(node: ast.expr, local: Dict[str, str], stamp_default: str) -> Tuple[str, str]:
    """Return the stamp and the frame ('' for the default) of a make_imu_sample() call.

    A ValueError says that the call sets what a figure doesn't show: the yaw rate, or a frame
    that isn't a text or that is empty, which the figures write for the default frame.
    """
    assert isinstance(node, ast.Call) and isinstance(node.func, ast.Name), ast.dump(node)
    assert node.func.id == 'make_imu_sample', node.func.id
    bound = bound_arguments(node, SAMPLE_PARAMETERS)
    if 'yaw_rate' in bound:
        raise ValueError('a sample with its own yaw rate, which no figure shows')
    stamp = names_of(bound['stamp'], local) if 'stamp' in bound else stamp_default
    frame = bound.get('frame_id')
    if frame is not None and not (isinstance(frame, ast.Constant)
                                  and isinstance(frame.value, str) and frame.value):
        raise ValueError(f'a frame that is not a text or is empty: {ast.dump(frame)}')
    return stamp, frame.value if isinstance(frame, ast.Constant) else ''


def is_attribute_of(node: ast.expr, names: Sequence[str]) -> bool:
    """Return whether node is an attribute chain such as self.validator, given as its names."""
    for name in reversed(names[1:]):
        if not (isinstance(node, ast.Attribute) and node.attr == name):
            return False
        node = node.value
    return isinstance(node, ast.Name) and node.id == names[0]


def parsed_call(node: ast.Call, local: Dict[str, str], stamp_default: str) -> ParsedCall:
    """Return a call of a silence test: a sample through an assertion, or a query.

    The assertions are the test case's own, and the query goes to the test's validator,
    self.validator: the one validator that a drawing shows.
    """
    assert isinstance(node.func, ast.Attribute), ast.dump(node)
    if not is_attribute_of(node.func.value, ('self',)):
        raise ValueError(f'a call on another object than the test: {ast.dump(node.func)}')
    method = node.func.attr
    if method not in CALL_PARAMETERS:
        raise ValueError(f'a silence test calls {method}(), which no figure shows')
    bound = bound_arguments(node, CALL_PARAMETERS[method])
    if method == 'assert_accepted':
        stamp, frame = parsed_sample(bound['message'], local, stamp_default)
        return ('sample', stamp, names_of(bound['now'], local), '', frame)
    if method == 'assert_rejected':
        reason = bound['reason']
        assert isinstance(reason, ast.Attribute), ast.dump(reason)
        stamp, frame = parsed_sample(bound['message'], local, stamp_default)
        return ('sample', stamp, names_of(bound['now'], local), reason.attr, frame)
    if method == 'assert_silence':
        return ('query', names_of(bound['now'], local), names_of(bound['expected'], local))
    query = bound['obj']
    assert isinstance(query, ast.Call) and isinstance(query.func, ast.Attribute)
    assert query.func.attr == 'seconds_since_last_valid_sample', query.func.attr
    if not is_attribute_of(query.func.value, ('self', 'validator')):
        raise ValueError(f'a query of another validator: {ast.dump(query.func.value)}')
    return ('query', names_of(bound_arguments(query, ('now',))['now'], local), None)


def pinned_silence_tests(tree: ast.Module) -> List[Tuple[str, List[ParsedCall]]]:
    """Return the tests of the silence class in the file's order, each with its calls."""
    stamp_default = default_stamp(tree)
    classes = [node for node in tree.body
               if isinstance(node, ast.ClassDef) and node.name == SILENCE_TEST_CLASS]
    assert len(classes) == 1, SILENCE_TEST_CLASS
    tests = []
    for method in classes[0].body:
        if not (isinstance(method, ast.FunctionDef) and method.name.startswith('test_')):
            continue
        local: Dict[str, str] = {}
        calls = []
        for statement in method.body:
            if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                    and isinstance(statement.targets[0], ast.Name)):
                local[statement.targets[0].id] = names_of(statement.value, local)
            elif isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Call):
                calls.append(parsed_call(statement.value, local, stamp_default))
            else:
                raise ValueError(f'{method.name}: a statement that no figure shows')
        tests.append((method.name, calls))
    return tests


def figure_calls(control: ModuleType, test: Tuple[object, ...]) -> List[ParsedCall]:
    """Return the calls of a silence figure's test in the parsed form of the test file.

    control is the control tests' figure script, test one of its SILENCE_TESTS.
    """
    calls: List[ParsedCall] = []
    for call in getattr(test, 'calls'):
        if isinstance(call, control.SampleCall):
            calls.append(('sample', call.stamp, call.now, call.reason, call.frame_id))
        else:
            calls.append(('query', call.now, call.silence))
    return calls


class TestIncludes(unittest.TestCase):
    """Each script writes the repository's includes, whatever the locale's encoding is.

    The includes have characters outside ASCII, such as the Greek letters of the symbols.
    """

    def assert_script_writes_the_repository_includes(self, script_name: str) -> None:
        """Assert that a script, run with an ASCII locale, writes its includes byte for byte."""
        written = run_with_an_ascii_locale(script_name)
        self.assertEqual(sorted(written), INCLUDE_NAMES[script_name])
        for include_name in INCLUDE_NAMES[script_name]:
            committed = (ROOT / 'includes' / include_name).read_bytes()
            self.assertEqual(written[include_name], committed,
                             f'{include_name} is not what {script_name} writes')

    def test_script_writes_the_repository_includes_with_an_ascii_locale(self) -> None:
        self.assert_script_writes_the_repository_includes('localization_figures.py')

    def test_control_test_script_writes_the_repository_includes_with_an_ascii_locale(
            self) -> None:
        self.assert_script_writes_the_repository_includes(
            'localization_control_test_figures.py')

    def test_gazebo_test_script_writes_the_repository_includes_with_an_ascii_locale(
            self) -> None:
        self.assert_script_writes_the_repository_includes('localization_gazebo_test_figures.py')

    def test_drift_script_writes_the_repository_include_with_an_ascii_locale(self) -> None:
        """Run the drift figure's script in a copy of the repository."""
        self.assert_script_writes_the_repository_includes('localization_drift_figure.py')


class TestIncludeComment(unittest.TestCase):
    """write_parts() and write_layout_parts() start an include with the comment they are given."""

    def written_include(self, function_name: str, comment: str) -> str:
        """Return the include that a function writes for one drawing, with or without comment."""
        figures = load_script()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'include.html'
            getattr(figures, function_name)(str(path), ['<svg/>'], 'A caption', figures.RULES,
                                            'lv-large', comment)
            return path.read_text(encoding='utf-8')

    def test_writers_start_an_include_with_the_given_comment_on_a_line_of_its_own(self) -> None:
        comment = '<!-- Written by scripts/figures/some_figures.py -->'
        for function_name in ('write_parts', 'write_layout_parts'):
            include = self.written_include(function_name, comment)
            self.assertTrue(include.startswith(f'{comment}\n<style>\n'), function_name)

    def test_writers_start_an_include_with_its_style_element_without_a_comment(self) -> None:
        for function_name in ('write_parts', 'write_layout_parts'):
            include = self.written_include(function_name, '')
            self.assertTrue(include.startswith('<style>\n'), function_name)

    def test_write_layout_parts_puts_the_figure_into_the_block_that_the_css_measures(
            self) -> None:
        figures = load_script()
        include = self.written_include('write_layout_parts', '')
        self.assertIn(f'<div class="{figures.LAYOUT_SPACE}">\n'
                      '<figure class="lv-figure lv-large lv-layouts">\n<svg/>\n', include)


class TestLayouts(unittest.TestCase):
    """A figure with two layouts has both drawings, and a page's drawings have their own ids.

    The CSS shows one layout of a drawing and hides the other one with display:none. Both are in
    the page, so an id of the narrow drawing must not appear in the wide one.
    """

    def test_two_layout_figure_stands_in_the_block_that_the_css_measures(self) -> None:
        """Check each figure's classes, the block around it and the block's container rule."""
        figures = load_script()
        for include_name in TWO_LAYOUT_DRAWINGS:
            figure_elements = [element for element in elements_of(include_name)
                               if element.name == 'figure']
            self.assertEqual(len(figure_elements), 1, include_name)
            figure = figure_elements[0]
            self.assertEqual(figure.attributes['class'], 'lv-figure lv-large lv-layouts',
                             include_name)
            self.assertEqual(figure.enclosing, (EnclosingTag('div', figures.LAYOUT_SPACE),),
                             include_name)
            block_rules = [rule for rule in css_rules(include_name)
                           if rule.selector == f'.md-typeset .{figures.LAYOUT_SPACE}']
            self.assertEqual([rule.declarations.get('container-type') for rule in block_rules],
                             ['inline-size'], include_name)

    def test_css_shows_one_layout_on_each_side_of_the_threshold(self) -> None:
        """The narrow drawings show in a narrower block, and the wide ones from WIDE_FROM on.

        Each drawing's display comes from the rules that match it on that side of the
        threshold. Without such a rule an SVG element shows.
        """
        figures = load_script()
        wide_block = f'@container (min-width:{figures.WIDE_FROM})'
        for include_name, dark in itertools.product(TWO_LAYOUT_DRAWINGS, (False, True)):
            for block_is_wide, shown in ((False, figures.NARROW_LAYOUT),
                                         (True, figures.WIDE_LAYOUT)):
                rules = [rule for rule in css_rules(include_name) if rule.condition == ''
                         or (block_is_wide and rule.condition == wide_block)]
                for layout in (figures.NARROW_LAYOUT, figures.WIDE_LAYOUT):
                    for drawing in drawings_of(include_name, layout):
                        winners = winning_declarations(rules, key_of(drawing), dark)
                        display = winners['display'].value if 'display' in winners else 'inline'
                        self.assertEqual(display != 'none', layout == shown,
                                         f'{include_name}: {layout}, wide block {block_is_wide}')

    def test_two_layout_include_has_its_drawings_in_both_layouts(self) -> None:
        figures = load_script()
        for include_name, count in TWO_LAYOUT_DRAWINGS.items():
            self.assertEqual(len(drawings_of(include_name, figures.NARROW_LAYOUT)), count,
                             include_name)
            self.assertEqual(len(drawings_of(include_name, figures.WIDE_LAYOUT)), count,
                             include_name)

    def test_layout_drawings_have_the_layouts_widths(self) -> None:
        control = load_script('localization_control_test_figures.py')
        widths = {control.NARROW_LAYOUT: control.DRAWING_WIDTH,
                  control.WIDE_LAYOUT: control.WIDE_WIDTH}
        for include_name in TWO_LAYOUT_DRAWINGS:
            for layout_class, width in widths.items():
                for drawing in drawings_of(include_name, layout_class):
                    view_box = VIEW_BOX.fullmatch(drawing.attributes.get('viewbox', ''))
                    self.assertIsNotNone(view_box, f'{include_name}: {drawing.attributes}')
                    assert view_box is not None
                    self.assertEqual(int(view_box.group(1)), width, include_name)
                    self.assertGreater(int(view_box.group(2)), 0, include_name)

    def test_one_layout_include_has_no_drawing_of_a_layout(self) -> None:
        figures = load_script()
        all_names = [name for names in INCLUDE_NAMES.values() for name in names]
        for include_name in sorted(set(all_names) - set(TWO_LAYOUT_DRAWINGS)):
            text = include_text(include_name)
            self.assertFalse(figures.NARROW_LAYOUT in text, include_name)
            self.assertFalse(figures.WIDE_LAYOUT in text, include_name)
            self.assertFalse(figures.LAYOUT_SPACE in text, include_name)

    def test_wide_cap_outranks_the_other_caps_of_a_two_layout_figure(self) -> None:
        """The largest width of a figure with two layouts wins whatever the rules' order.

        Over a link, the theme shows a preview of the linked section and adds that section's
        style element after the page's own. Its rules then come later than the page's.
        """
        all_names = [name for names in INCLUDE_NAMES.values() for name in names]
        figure_classes = {'lv-figure', 'lv-large', 'lv-layouts'}
        caps = set()
        for include_name in all_names:
            for rule in css_rules(include_name):
                figure = re.search(r'figure((?:\.[\w-]+)+)', rule.selector)
                if (figure and 'max-width' in rule.declarations
                        and set(figure.group(1).split('.')[1:]) <= figure_classes):
                    caps.add(rule.selector)
        wide_caps = {selector for selector in caps if 'lv-layouts' in selector}
        self.assertEqual(len(wide_caps), 1)
        wide_cap = wide_caps.pop()
        self.assertGreater(len(caps), 1)
        for selector in caps - {wide_cap}:
            self.assertGreater(specificity(wide_cap), specificity(selector), selector)

    def test_rules_of_any_include_added_to_a_page_change_none_of_its_elements(self) -> None:
        """A previewed section's style element leaves the page's figures as they are.

        Over a link, the theme shows a preview of the linked section, also of another page, and
        adds that section's style element after the page's own. The test adds each include's
        rules in turn after each page's rules.
        """
        all_names = [name for names in INCLUDE_NAMES.values() for name in names]
        # The includes with the same style element add the same rules
        added_names = list({css_style(name): name for name in all_names}.values())
        changes = [change for page, include_names in localization_includes_by_page().items()
                   for change in changes_by_added_rules(page, include_names, added_names)]
        self.assertEqual(changes, [])

    def test_ids_are_unique_on_each_page(self) -> None:
        pages = localization_includes_by_page()
        self.assertTrue(pages)
        for page, include_names in pages.items():
            ids = [found for include_name in include_names
                   for found in re.findall(r'\bid="([^"]+)"', include_text(include_name))]
            repeated = [name for name, count in collections.Counter(ids).items() if count > 1]
            self.assertEqual(repeated, [], f'{page} has an id more than once')


class TestSilenceFigures(unittest.TestCase):
    """The silence figures draw the pinned test file's silence tests, with its calls and values.

    The figures' script can't import the tests, so it copies them: the tests' names, their calls
    with the names of the times, and the constants behind those names.
    """

    def test_figures_show_the_pinned_silence_tests_with_their_calls(self) -> None:
        control = load_script('localization_control_test_figures.py')
        pinned = pinned_silence_tests(pinned_test_tree(self))
        drawn = [(test.name, figure_calls(control, test)) for test in control.SILENCE_TESTS]
        self.assertEqual(drawn, pinned)

    def test_figures_use_the_pinned_values_of_the_times(self) -> None:
        control = load_script('localization_control_test_figures.py')
        constants = pinned_constants(pinned_test_tree(self))
        for name, value in control.SILENCE_TEST_TIMES.items():
            self.assertAlmostEqual(value, constants[name], places=9, msg=name)

    def test_copied_constants_of_the_other_time_axes_equal_the_pinned_ones(self) -> None:
        control = load_script('localization_control_test_figures.py')
        constants = pinned_constants(pinned_test_tree(self))
        # The script's copy, the test file's name, and the unit of the copy in s
        copies = (
            ('NOW_S', 'NOW', 1), ('MAX_AGE_S', 'MAX_AGE', 1), ('MAX_FUTURE_S', 'MAX_FUTURE', 1),
            ('ONE_MICROSECOND_S', 'ONE_MICROSECOND', 1), ('JUST_TOO_OLD_S', 'JUST_TOO_OLD', 1),
            ('JUST_TOO_FAR_AHEAD_S', 'JUST_TOO_FAR_AHEAD', 1),
            ('SHORTLY_BEFORE_S', 'SHORTLY_BEFORE', 1), ('ORDER_LATER_NS', 'ONE_NANOSECOND', 1e-9),
            ('FAR_AHEAD_S', 'FAR_AHEAD', 1), ('RESTART_NEAR_ZERO_S', 'RESTART_NEAR_ZERO', 1),
            ('REPEAT_DELAY_MS', 'ONE_MILLISECOND', 1e-3), ('RESTART_S', 'RESTART', 1),
            ('OLD_AFTER_RESTART_S', 'ONE_SECOND', 1),
        )
        for copy, name, unit in copies:
            self.assertAlmostEqual(getattr(control, copy) * unit, constants[name], places=9,
                                   msg=copy)

    def test_figures_show_each_silence_test_once_in_the_order_of_the_file(self) -> None:
        control = load_script('localization_control_test_figures.py')
        shown = [test for _, tests in control.SILENCE_FIGURES for test in tests]
        self.assertEqual(shown, list(control.SILENCE_TESTS))

    def test_model_rejects_a_test_whose_expected_silence_it_does_not_return(self) -> None:
        control = load_script('localization_control_test_figures.py')
        test = control.SILENCE_TESTS[1]
        wrong = test._replace(calls=test.calls[:-1] + (control.SilenceQuery('NOW + SILENCE',
                                                                            'RECENT'),))
        with self.assertRaises(ValueError):
            control.trace_silence_test(wrong)

    def test_model_returns_none_after_the_clock_went_back(self) -> None:
        control = load_script('localization_control_test_figures.py')
        traced = control.trace_silence_test(control.SILENCE_TESTS[6])
        self.assertEqual([step.clock_went_back for step in traced], [False, False, True, False])
        self.assertEqual([step.after.last_valid_arrival_time for step in traced],
                         [100, 100, None, None])


def parsed_snippet(test_body: str) -> List[Tuple[str, List[ParsedCall]]]:
    """Return the silence tests of a small test file with one test of the given body."""
    source = (
        'def make_imu_sample(stamp=NOW, frame_id=FRAME, yaw_rate=YAW_RATE):\n'
        '    pass\n'
        f'class {SILENCE_TEST_CLASS}(ValidatorTestCase):\n'
        '    def test_it(self):\n'
        f'        {test_body}\n')
    return pinned_silence_tests(ast.parse(source))


class TestPinnedFileParser(unittest.TestCase):
    """The reader of the pinned test file binds every argument or rejects the call.

    An argument that the reader skipped, or a call that a drawing can't show, would let a
    changed test still match the figures.
    """

    def test_sample_with_a_stamp_by_keyword_has_that_stamp(self) -> None:
        tests = parsed_snippet(
            'self.assert_accepted(make_imu_sample(stamp=NOW - seconds(SHORTLY_BEFORE)), NOW)')
        self.assertEqual(tests, [('test_it', [('sample', 'NOW - SHORTLY_BEFORE', 'NOW', '', '')])])

    def test_difference_of_a_sum_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            parsed_snippet('self.assert_silence(SILENCE, NOW - seconds(SILENCE + RECENT))')

    def test_time_with_nanoseconds_by_keyword_counts_them(self) -> None:
        node = ast.parse('rospy.Time(0, nsecs=1)', mode='eval').body
        self.assertAlmostEqual(seconds_of(node, {}), 1e-9, places=15)

    def test_sample_with_its_own_yaw_rate_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            parsed_snippet('self.assert_accepted(make_imu_sample(NOW, yaw_rate=0.0), NOW)')

    def test_call_with_an_unknown_keyword_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            parsed_snippet('self.assert_silence(SILENCE, NOW, delta=0.1)')

    def test_query_of_another_validator_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            parsed_snippet('self.assertIsNone(imu_validator.ImuValidator()'
                           '.seconds_since_last_valid_sample(NOW))')

    def test_sample_with_an_empty_frame_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            parsed_snippet("self.assert_accepted(make_imu_sample(NOW, frame_id=''), NOW)")

    def test_query_of_the_tests_validator_is_read(self) -> None:
        tests = parsed_snippet(
            'self.assertIsNone(self.validator.seconds_since_last_valid_sample(RESTART))')
        self.assertEqual(tests, [('test_it', [('query', 'RESTART', None)])])


class TestDecisionSteps(unittest.TestCase):
    """The two layouts of the validator's decision break the same text of a step into lines."""

    def test_both_layouts_have_the_same_words(self) -> None:
        control = load_script('localization_control_test_figures.py')
        for step in control.DECISION_STEPS:
            self.assertEqual(' '.join(step.lines), ' '.join(step.wide_lines), step.reason)


class TestStretch(unittest.TestCase):
    """stretched() multiplies the x positions and lengths of an element, and nothing else."""

    def test_rectangle_in_a_group_gets_its_position_and_width_stretched(self) -> None:
        figures = load_script()
        interval = '<g><title>interval</title><rect x="18" y="4" width="20" height="6"/></g>'
        self.assertEqual(
            figures.stretched(interval, 1.8),
            '<g><title>interval</title><rect x="32.4" y="4" width="36.0" height="6"/></g>')

    def test_path_with_a_leading_decimal_point_gets_its_x_positions_stretched(self) -> None:
        figures = load_script()
        self.assertEqual(figures.stretched_path('M.5,10 H10 v4 h-2', 1.8),
                         'M0.9,10 H18.0 v4 h-2')

    def test_rectangle_keeps_the_width_of_its_outline(self) -> None:
        figures = load_script()
        self.assertEqual(figures.stretched('<rect x="10" width="8" stroke-width="2"/>', 1.8),
                         '<rect x="18.0" width="14.4" stroke-width="2"/>')

    def test_path_with_a_trailing_decimal_point_gets_its_x_positions_stretched(self) -> None:
        figures = load_script()
        self.assertEqual(figures.stretched_path('M1.,2 H5', 1.8), 'M1.8,2 H9.0')

    def test_group_shifted_vertically_gets_its_elements_stretched(self) -> None:
        figures = load_script()
        self.assertEqual(
            figures.stretched('<g transform="translate(0,20)"><circle cx="4" r="2"/></g>', 1.8),
            '<g transform="translate(0,20)"><circle cx="7.2" r="2"/></g>')

    def test_mark_keeps_its_size(self) -> None:
        figures = load_script()
        self.assertEqual(figures.stretched('<circle cx="10" cy="5" r="3"/>', 2),
                         '<circle cx="20.0" cy="5" r="3"/>')

    def test_element_with_a_position_that_is_not_stretched_is_rejected(self) -> None:
        figures = load_script()
        for element in ('<polyline points="0,0 10,10"/>', '<line x1="0" x2="10"/>',
                        '<g transform="translate(5,0)"><circle cx="1" r="1"/></g>',
                        '<g transform="translate(0,20) scale(2)"><circle cx="1" r="1"/></g>',
                        '<path d="M0,0 C1,1 2,2 3,3"/>'):
            with self.assertRaises(ValueError, msg=element):
                figures.stretched(element, 1.8)


class TestLoopFigure(unittest.TestCase):
    """The loop figure's two variants differ only above the filter's inputs.

    The page shows the variants in two tabs and says that the real robot and the simulation
    share everything from the drive controller and the IMU sample validator on.
    """

    def test_loop_variants_match_from_measurement_arrows_on(self) -> None:
        figures = load_script()
        robot = figures.loop_figure(figures.REAL_ROBOT)
        simulation = figures.loop_figure(figures.SIMULATION)
        # What both variants are to share, drawn alone: it starts with the two measurements'
        # arrows into the EKF and ends with the boxes that send velocity commands
        shared = figures.Figure('shared', 'The part that both variants share', robot.height,
                                robot.width)
        figures.filter_and_way_back(shared, figures.NODES_Y + figures.NODES_HEIGHT)
        self.assertLess(len(shared.elements), len(robot.elements))
        self.assertLess(len(shared.elements), len(simulation.elements))
        self.assertEqual(robot.elements[-len(shared.elements):], shared.elements)
        self.assertEqual(simulation.elements[-len(shared.elements):], shared.elements)

    def test_imu_reading_has_its_tilde_over_the_omega_in_both_variants(self) -> None:
        """Check that one accent lies over the IMU's ω, within its width and above its height.

        The page writes the IMU's reading with a tilde. The ω's size comes from KaTeX's font
        metrics and the font size that the include's rules give the ω, in each look. The
        accent's box holds its curve, whatever commands the path uses.
        """
        figures = load_script()
        html = include_text('localization-loop.html')
        for hardware in (figures.REAL_ROBOT, figures.SIMULATION):
            root = ElementTree.fromstring(figures.loop_figure(hardware).svg())
            reading = one_text(drawn_texts(root), IMU_READING)
            styles = drawn_styles(html, include_element(html, piece_path(root, IMU_READING, 'ω')))
            self.assertTrue(styles, hardware.name)
            for font_size in {length(style['font-size']) for style in styles.values()}:
                omega = Extent(reading.x, reading.y - KATEX_OMEGA_HEIGHT * font_size,
                               reading.x + KATEX_OMEGA_WIDTH * font_size, reading.y)
                accents = accents_over(root, Extent(omega.left, omega.top - 10, omega.right,
                                                    omega.bottom))
                self.assertEqual(len(accents), 1, hardware.name)
                accent = extent_of(accents[0])
                self.assertGreaterEqual(accent.left, omega.left, hardware.name)
                self.assertLessEqual(accent.right, omega.right, hardware.name)
                self.assertGreater(accent.right - accent.left,
                                   TILDE_SHARE_OF_WIDTH * (omega.right - omega.left),
                                   hardware.name)
                self.assertLess(accent.bottom, omega.top, hardware.name)

    def test_imu_readings_tilde_rises_then_falls_across_the_omega(self) -> None:
        """Check the wave of the accent over the IMU's ω, which tells a tilde from a bar.

        Left of its middle, the accent rises above its left end. Right of its middle, it falls
        below that end.
        """
        figures = load_script()
        for hardware in (figures.REAL_ROBOT, figures.SIMULATION):
            root = ElementTree.fromstring(figures.loop_figure(hardware).svg())
            reading = one_text(drawn_texts(root), IMU_READING)
            accents = accents_over(root, Extent(reading.x, reading.y - LINE_ABOVE_BASELINE,
                                                reading.x + LINE_ABOVE_BASELINE, reading.y))
            self.assertEqual(len(accents), 1, hardware.name)
            rise, fall = wave_of(accents[0])
            self.assertGreater(rise, VISIBLE_WAVE, hardware.name)
            self.assertGreater(fall, VISIBLE_WAVE, hardware.name)

    def test_imu_readings_omega_has_the_math_italic_whose_metrics_the_test_uses(self) -> None:
        """Check the font that the include's rules give the IMU's ω, in each look.

        KATEX_OMEGA_WIDTH and KATEX_OMEGA_HEIGHT are the metrics of KaTeX_Math's italic ω.
        """
        figures = load_script()
        html = include_text('localization-loop.html')
        for hardware in (figures.REAL_ROBOT, figures.SIMULATION):
            root = ElementTree.fromstring(figures.loop_figure(hardware).svg())
            styles = drawn_styles(html, include_element(html, piece_path(root, IMU_READING, 'ω')))
            self.assertEqual(set(styles), set(LOOKS), hardware.name)
            for look, style in styles.items():
                self.assertEqual(style['font-family'].split(',')[0], 'KaTeX_Math', look)
                self.assertEqual(style['font-style'], 'italic', look)

    def test_imu_readings_prefix_is_right_aligned_where_its_omega_starts(self) -> None:
        """Compare the anchors and the places of the prefix and of the reading's symbol."""
        figures = load_script()
        for hardware in (figures.REAL_ROBOT, figures.SIMULATION):
            texts = drawn_texts(ElementTree.fromstring(figures.loop_figure(hardware).svg()))
            prefix = one_text(texts, IMU_READING_PREFIX)
            reading = one_text(texts, IMU_READING)
            self.assertEqual(prefix.anchor, 'end', hardware.name)
            self.assertEqual(reading.anchor, 'start', hardware.name)
            self.assertEqual((prefix.x, prefix.y), (reading.x, reading.y), hardware.name)

    def test_wheels_reading_has_no_accent_over_it(self) -> None:
        """Check that no accent lies over the line of the wheels' reading, in both variants.

        The line's band runs from the drawing's left edge to the IMU's arrow, so it holds the
        line whatever texts the line is split into.
        """
        figures = load_script()
        for hardware in (figures.REAL_ROBOT, figures.SIMULATION):
            root = ElementTree.fromstring(figures.loop_figure(hardware).svg())
            baseline = line_baseline(drawn_texts(root), WHEELS_READING)
            line = Extent(0, baseline - LINE_ABOVE_BASELINE, figures.IMU_ARROW_X, baseline)
            self.assertEqual(accents_over(root, line), [], hardware.name)


class TestPathPoints(unittest.TestCase):
    """path_points() gives points along the paths of the accents, as SVG draws them."""

    def test_relative_and_absolute_commands_give_the_same_points(self) -> None:
        """Read one path written with relative and with absolute commands."""
        self.assertEqual(path_points('M1 2 q1.5 -2 3 0 t3 0 h1 v1 l-1 1 z'),
                         path_points('M1 2 Q2.5 0 4 2 T7 2 H8 V3 L7 4 Z'))

    def test_t_after_a_q_mirrors_the_control_point_before(self) -> None:
        """Check the extent and the last point of a curve that continues with T."""
        points = path_points('M0 0 Q1 -2 2 0 T4 0')
        self.assertEqual(extent_of(points), Extent(0, -1, 4, 1))
        self.assertEqual(points[-1], DrawnPoint(4, 0))

    def test_t_after_a_line_has_its_control_point_at_the_current_point(self) -> None:
        """Check a T after a line after a Q: its curve is straight, and the Q's isn't mirrored."""
        self.assertEqual(extent_of(path_points('M0 0 Q1 -2 2 0 L3 0 T5 0')), Extent(0, -1, 5, 0))

    def test_box_of_the_points_holds_a_curves_turning_point(self) -> None:
        """Check a curve whose highest point lies between two steps of the points.

        The curve's y, -6t(1 - t) + t², turns back at t = 3/7, at y = -9/7.
        """
        self.assertAlmostEqual(extent_of(path_points('M0 0 Q1 -3 2 1')).top, -9 / 7)

    def test_command_that_no_accent_uses_is_rejected(self) -> None:
        """Expect a ValueError for paths with the commands C, S and A."""
        for commands in ('M0 0 C0 0 1 4 2 0 T4 0', 'M0 0 S1 4 2 0', 'M0 0 A1 1 0 0 1 2 0'):
            with self.assertRaises(ValueError, msg=commands):
                path_points(commands)


class FrameBox(NamedTuple):
    """A frame's box in the frames figure: its name and its edges."""

    name: str
    left: float
    top: float
    right: float
    bottom: float


class DrawnPoint(NamedTuple):
    """A point of a drawing, in SVG units."""

    x: float
    y: float


class TransformEdge(NamedTuple):
    """A drawn arrow of a transform: where its line starts, its head's tip, and its kind."""

    start: DrawnPoint
    tip: DrawnPoint
    dotted: bool  # a changing transform's arrow, or a fixed joint's when false


def frame_boxes(root: ElementTree.Element) -> List[FrameBox]:
    """Return the frames' boxes of a drawing in drawing order, each with the name inside it."""
    names = [text for text in drawn_texts(root) if text.css_class == 'mono strong']
    boxes = []
    for rectangle in root.iter('rect'):
        if rectangle.get('class') != 'frame-box':
            continue
        x, y, width, height = (float(rectangle.attrib[name])
                               for name in ('x', 'y', 'width', 'height'))
        inside = [text.content for text in names
                  if x < text.x < x + width and y < text.y < y + height]
        if len(inside) != 1:
            raise AssertionError(f'{len(inside)} names in the box at {x}, {y}')
        boxes.append(FrameBox(inside[0], x, y, x + width, y + height))
    return boxes


def path_start(element: ElementTree.Element) -> DrawnPoint:
    """Return the point where a path starts, its first move."""
    found = re.match(r'M\s*(-?[\d.]+)[ ,](-?[\d.]+)', element.attrib['d'])
    assert found is not None, element.attrib['d']
    return DrawnPoint(float(found.group(1)), float(found.group(2)))


def drawn_transforms(root: ElementTree.Element) -> List[TransformEdge]:
    """Return each arrow of a drawing in drawing order: its line's start and its head's tip.

    Each line is followed by its head of the same kind.
    """
    kinds = {'tf-static': False, 'tf-changing': True}
    lines = [(path_start(element), kinds[element.attrib['class'][:-len('-line')]])
             for element in root.iter('path')
             if element.get('class') in ('tf-static-line', 'tf-changing-line')]
    heads = [(path_start(element), kinds[element.attrib['class'][:-len('-head')]])
             for element in root.iter('path')
             if element.get('class') in ('tf-static-head', 'tf-changing-head')]
    if len(lines) != len(heads):
        raise AssertionError(f'{len(lines)} lines and {len(heads)} heads')
    edges = []
    for (start, line_dotted), (tip, head_dotted) in zip(lines, heads):
        if line_dotted != head_dotted:
            raise AssertionError(f'a line and its head of two kinds at {start}')
        edges.append(TransformEdge(start, tip, line_dotted))
    return edges


def label_between(root: ElementTree.Element, top: float, bottom: float) -> str:
    """Return the label lines whose baselines lie between two heights, joined by spaces."""
    return ' '.join(text.content for text in drawn_texts(root)
                    if text.css_class != 'mono strong' and top < text.y < bottom)


class DrawnRobot(NamedTuple):
    """A robot seen from above in a drawing: its place, the heading it is drawn with, its look."""

    place: DrawnPoint
    heading: float  # degrees, from the drawing's x direction to the left
    body_class: str


def drawn_robots(root: ElementTree.Element) -> List[DrawnRobot]:
    """Return the robots of a drawing in drawing order. small_robot() draws each as a group."""
    robots = []
    for group in root.iter('g'):
        found = re.match(r'translate\((-?[\d.]+),(-?[\d.]+)\) rotate\((-?[\d.]+)\)',
                         group.attrib.get('transform', ''))
        if found is not None:
            axle_x, axle_y, rotation = map(float, found.groups())
            robots.append(DrawnRobot(DrawnPoint(axle_x, axle_y),
                                     UNTURNED_ROBOT_HEADING - rotation,
                                     group.findall('rect')[-1].attrib['class']))
    return robots


class DrawnLine(NamedTuple):
    """The two ends of a drawn arrow or arc."""

    start: DrawnPoint
    end: DrawnPoint


def drawn_arrows(root: ElementTree.Element, series: str) -> List[DrawnLine]:
    """Return a series' arrows in drawing order, each up to its head's tip."""
    starts, tips = ([path_start(path) for path in root.iter('path')
                     if path.get('class') == f'{series}-{part}'] for part in ('line', 'head'))
    if len(starts) != len(tips):
        raise AssertionError(f'{len(starts)} lines and {len(tips)} heads')
    return [DrawnLine(start, tip) for start, tip in zip(starts, tips)]


def direction_of(line: DrawnLine) -> float:
    """Return a line's direction in degrees, from the drawing's x direction to the left."""
    return math.degrees(math.atan2(line.start.y - line.end.y, line.end.x - line.start.x))


class DrawnArc(NamedTuple):
    """An arc of a circle, drawn the short way, with its directions at both ends in degrees."""

    ends: DrawnLine
    start_direction: float
    end_direction: float


def drawn_arc(root: ElementTree.Element, css_class: str) -> DrawnArc:
    """Return the one arc of a drawing with this class, and fail for an arc the long way round.

    An arc that turns to the left by an angle starts half the angle right of its chord's
    direction and ends half the angle left of it.
    """
    number = r'(-?[\d.]+)'
    arcs = [found for path in root.iter('path') if path.get('class') == css_class
            for found in [re.fullmatch(rf'M{number},{number} A{number},{number} 0 ([01]) ([01]) '
                                       rf'{number},{number}', path.attrib['d'])] if found]
    if len(arcs) != 1:
        raise AssertionError(f'{len(arcs)} arcs of the class {css_class}')
    start_x, start_y, radius, radius_y, takes_long_way, turns_right, end_x, end_y = map(
        float, arcs[0].groups())
    if radius != radius_y or takes_long_way:
        raise AssertionError(f'no short arc of a circle: {arcs[0].group()}')
    ends = DrawnLine(DrawnPoint(start_x, start_y), DrawnPoint(end_x, end_y))
    half_turn = math.degrees(math.asin(math.dist(*ends) / (2 * radius)))
    if turns_right:
        half_turn = -half_turn
    return DrawnArc(ends, direction_of(ends) - half_turn, direction_of(ends) + half_turn)


class TestPoseFigure(unittest.TestCase):
    """The opening's figure draws x, y and the heading from the robot's start to its place."""

    def setUp(self) -> None:
        self.figures = load_script()
        self.root = ElementTree.fromstring(self.figures.pose_figure().svg())
        self.start, self.robot = drawn_robots(self.root)
        self.ahead, self.left, self.heading = drawn_arrows(self.root, 'frame-axis')

    def assert_same_direction(self, direction: float, expected: float) -> None:
        """Assert that two directions in degrees agree, but for the rounding in the SVG."""
        self.assertAlmostEqual(direction, expected, delta=DRAWN_ANGLE_TOLERANCE)

    def test_robot_at_the_start_faces_the_x_direction(self) -> None:
        self.assertEqual(self.start.body_class, 'start-robot')
        self.assertEqual(self.start.heading, direction_of(self.ahead))

    def test_only_the_robot_at_the_start_is_a_dashed_outline(self) -> None:
        """Check the strokes and the fill of both robots' parts, in each look."""
        html = include_text('localization-pose.html')
        for css_class, is_start in (('start-robot', True), ('pose-body', False)):
            parts = elements_with_class(html, 'rect', css_class)
            self.assertTrue(parts, css_class)
            for part in parts:
                styles = drawn_styles(html, part)
                self.assertEqual({look.dark for look in styles}, {False, True}, css_class)
                for look, style in styles.items():
                    self.assertTrue(stroke_shows(style), f'{css_class}, {look}')
                    self.assertEqual(bool(dash_pattern(style)), is_start, f'{css_class}, {look}')
                    self.assertEqual(style['fill'] == 'none', is_start, f'{css_class}, {look}')

    def test_driven_curve_turns_left_from_the_start_to_the_robot(self) -> None:
        """Check the curve's ends, and that it leaves and arrives in the robots' directions."""
        curve = drawn_arc(self.root, 'driven')
        self.assertEqual(curve.ends, DrawnLine(self.start.place, self.robot.place))
        self.assert_same_direction(curve.start_direction, self.start.heading)
        self.assert_same_direction(curve.end_direction, self.robot.heading)

    def test_x_and_y_arrows_lead_from_the_start_to_the_robot(self) -> None:
        """Check that x runs ahead of the start and that y goes on to the left, up to the robot."""
        corner = DrawnPoint(self.robot.place.x, self.start.place.y)
        self.assertEqual(self.ahead, DrawnLine(self.start.place, corner))
        self.assertEqual(self.left, DrawnLine(corner, self.robot.place))
        self.assertGreater(corner.x, self.start.place.x)
        self.assertLess(self.robot.place.y, corner.y)

    def test_heading_arrow_points_where_the_robot_faces(self) -> None:
        """Compare the arrow's direction with the robot's, a turn to the left from the start."""
        self.assertEqual(self.heading.start, self.robot.place)
        self.assert_same_direction(direction_of(self.heading), self.robot.heading)
        self.assertGreater(self.robot.heading, self.start.heading)

    def test_heading_arc_runs_around_the_robot_from_the_x_direction_to_the_arrow(self) -> None:
        """Check the arc's ends as seen from the robot, and that it curves around the robot."""
        arc = drawn_arc(self.root, 'angle')
        for end, direction, along in ((arc.ends.start, 0, arc.start_direction),
                                      (arc.ends.end, self.robot.heading, arc.end_direction)):
            self.assert_same_direction(direction_of(DrawnLine(self.robot.place, end)), direction)
            self.assert_same_direction(along, direction + 90)

    def test_pose_is_the_pose_of_the_figure_with_the_frames(self) -> None:
        """Compare how far the robot is from its start, and its heading, in the two drawings."""
        start, robot = drawn_robots(ElementTree.fromstring(
            self.figures.odom_frame_figure().svg()))
        self.assertAlmostEqual(robot.place.x - start.place.x,
                               self.robot.place.x - self.start.place.x)
        self.assertAlmostEqual(robot.place.y - start.place.y,
                               self.robot.place.y - self.start.place.y)
        self.assertEqual(robot.heading, self.robot.heading)

    def test_labels_name_the_three_values_without_the_frames(self) -> None:
        labels = ' '.join(text.content for text in drawn_texts(self.root))
        for label in ('x: ahead of the start', 'y: to the left', 'θ : heading'):
            self.assertIn(label, labels)
        for frame in ('odom', 'base_footprint'):
            self.assertNotIn(frame, labels)

    def test_drawing_is_labelled_by_its_own_title(self) -> None:
        label = self.root.get('aria-labelledby')
        self.assertTrue(label)
        titles = [title.text for title in self.root.iter('title') if title.get('id') == label]
        self.assertEqual(titles, ['Position and heading of a robot after a left turn'])


def grid_lines(root: ElementTree.Element) -> List[DrawnLine]:
    """Return the lines of a drawing's floor grid, and fail for a path that has other parts."""
    grid, = (path.attrib['d'] for path in root.iter('path') if path.get('class') == 'floor-grid')
    lines = []
    for segment in re.split(r' (?=M)', grid):
        found = re.fullmatch(r'M(-?[\d.]+),(-?[\d.]+) ([HV])(-?[\d.]+)', segment)
        if found is None:
            raise AssertionError(f'no line of a grid: "{segment}"')
        start = DrawnPoint(float(found.group(1)), float(found.group(2)))
        end = float(found.group(4))
        lines.append(DrawnLine(start, DrawnPoint(end, start.y) if found.group(3) == 'H'
                               else DrawnPoint(start.x, end)))
    return lines


class TestFloorFromAbove(unittest.TestCase):
    """floor_from_above() draws a floor whose grid ends at its edges."""

    def test_grid_has_lines_in_both_directions_that_stay_inside_the_floor(self) -> None:
        figures = load_script()
        for figure in (figures.pose_figure(), figures.odom_frame_figure()):
            root = ElementTree.fromstring(figure.svg())
            floor, = (element for element in root.iter('rect') if element.get('class') == 'floor')
            left, top, width, height = (float(floor.attrib[name])
                                        for name in ('x', 'y', 'width', 'height'))
            lines = grid_lines(root)
            self.assertEqual({line.start.x == line.end.x for line in lines}, {False, True},
                             figure.name)
            for point in (point for line in lines for point in line):
                self.assertTrue(left < point.x < left + width, f'{figure.name}, {point}')
                self.assertTrue(top < point.y < top + height, f'{figure.name}, {point}')


def distance_to_walls(root: ElementTree.Element, point: DrawnPoint) -> float:
    """Return how far a point of the drift figure is from the nearest drawn wall."""
    distances = []
    for path in root.iter('path'):
        if path.get('class') != 'wall':
            continue
        corners = [DrawnPoint(float(x), float(y))
                   for x, y in re.findall(r'(-?[\d.]+),(-?[\d.]+)', path.attrib['d'])]
        for start, end in zip(corners, corners[1:]):
            along_x, along_y = end.x - start.x, end.y - start.y
            share = ((point.x - start.x) * along_x + (point.y - start.y) * along_y) / (
                along_x ** 2 + along_y ** 2)
            share = min(max(share, 0), 1)
            distances.append(math.hypot(point.x - start.x - share * along_x,
                                        point.y - start.y - share * along_y))
    return min(distances)


class PlaceInFrame(NamedTuple):
    """Where a point of a drawing is, seen from a frame: how far away and in which direction."""

    distance: float  # in units of the drawing
    direction: float  # degrees, from the frame's x direction to the left


def seen_from(origin: DrawnPoint, heading: float, point: DrawnPoint) -> PlaceInFrame:
    """Return a point's place in a frame, whose x axis has a heading (degrees) in the drawing."""
    direction = direction_of(DrawnLine(origin, point)) - heading
    return PlaceInFrame(math.dist(origin, point), (direction + 180) % 360 - 180)


class DriftDrawing(NamedTuple):
    """What a test reads from one drawing of the drift: places, and the frames of map and odom."""

    laser_points: List[DrawnPoint]
    laser_distances: List[float]  # of each laser point to the nearest wall
    estimated_path: List[DrawnPoint]
    robots: List[DrawnRobot]  # the last one is the estimate
    map_axis: DrawnLine
    odom_axis: DrawnLine
    corrections: List[DrawnLine]


def read_drift_drawing(root: ElementTree.Element) -> DriftDrawing:
    """Read a drawing. Its frame axes come in pairs, x before y, and odom's pair is the last."""
    laser_points = [DrawnPoint(float(point.attrib['cx']), float(point.attrib['cy']))
                    for point in root.iter('circle') if point.get('class') == 'laser-point']
    paths = [path for path in root.iter('path') if path.get('class') == 'estimated-path']
    if len(paths) != 1:
        raise AssertionError(f'expected one estimated path, found {len(paths)}')
    axes = drawn_arrows(root, 'frame-axis')
    return DriftDrawing(
        laser_points, [distance_to_walls(root, point) for point in laser_points],
        [DrawnPoint(float(x), float(y))
         for x, y in re.findall(r'(-?[\d.]+),(-?[\d.]+)', paths[0].attrib['d'])],
        drawn_robots(root), axes[0], axes[-2], drawn_arrows(root, 'correction'))


class TestDriftFigure(unittest.TestCase):
    """The two drawings of the drift: amcl moves the odom frame, and the pose in odom stays."""

    # Coordinates and headings that the drawing gives directly
    PLACE_TOLERANCE = 0.1  # units of the drawing
    HEADING_TOLERANCE = 0.1  # degrees
    # Values that a test calculates from several rounded coordinates
    CALCULATED_PLACE_TOLERANCE = 0.3  # units of the drawing
    CALCULATED_HEADING_TOLERANCE = 0.5  # degrees

    def setUp(self) -> None:
        """Read both drawings as the script makes them."""
        figures = load_script('localization_drift_figure.py')
        self.before, self.after = (
            read_drift_drawing(ElementTree.fromstring(figure.svg()))
            for figure in (figures.before_correction_figure(), figures.after_correction_figure()))

    def assert_same_place(self, first: PlaceInFrame, second: PlaceInFrame) -> None:
        """Assert that a point has the same distance and direction in two frames."""
        self.assertAlmostEqual(first.distance, second.distance,
                               delta=self.CALCULATED_PLACE_TOLERANCE)
        # Near a frame's origin, the rounding turns the direction, not the point
        turn = math.remainder(first.direction - second.direction, 360)
        self.assertAlmostEqual(math.radians(turn) * first.distance, 0,
                               delta=self.CALCULATED_PLACE_TOLERANCE)

    def test_laser_points_lie_on_the_walls_only_after_the_correction(self) -> None:
        """Compare the mean distance before with the largest one after."""
        clearly_beside = 10  # units of the drawing, whose robot is 48 long
        self.assertGreater(statistics.mean(self.before.laser_distances), clearly_beside)
        self.assertLess(max(self.after.laser_distances), self.PLACE_TOLERANCE)

    def test_robot_sees_the_same_scan_in_both_drawings(self) -> None:
        """Compare each laser point's place as seen from the estimated robot."""
        enough_for_both_walls = 10
        self.assertGreater(len(self.before.laser_points), enough_for_both_walls)
        self.assertEqual(len(self.before.laser_points), len(self.after.laser_points))
        for before, after in zip(self.before.laser_points, self.after.laser_points):
            self.assert_same_place(*(
                seen_from(robot.place, robot.heading, point)
                for robot, point in ((self.before.robots[-1], before),
                                     (self.after.robots[-1], after))))

    def test_estimated_robot_stands_on_the_true_pose_only_after_the_correction(self) -> None:
        """Compare the solid robots of both drawings with the dashed one, the true pose."""
        clearly_beside = 20  # units of the drawing
        true_pose, estimate = self.before.robots
        corrected, = self.after.robots
        self.assertEqual(true_pose.body_class, 'start-robot')
        self.assertGreater(math.dist(true_pose.place, estimate.place), clearly_beside)
        self.assertLess(math.dist(true_pose.place, corrected.place), self.PLACE_TOLERANCE)
        self.assertAlmostEqual(true_pose.heading, corrected.heading,
                               delta=self.HEADING_TOLERANCE)

    def test_estimated_path_is_the_same_in_odom_in_both_drawings(self) -> None:
        """Compare each point of the two curves as seen from the odom frame of its drawing."""
        self.assertEqual(len(self.before.estimated_path), len(self.after.estimated_path))
        for before, after in zip(self.before.estimated_path, self.after.estimated_path):
            self.assert_same_place(*(
                seen_from(drawing.odom_axis.start, direction_of(drawing.odom_axis), point)
                for drawing, point in ((self.before, before), (self.after, after))))

    def test_estimated_path_runs_from_the_odom_frame_to_the_robot(self) -> None:
        """Compare the ends of each curve with the frame's origin and the middle of the axle."""
        for drawing in (self.before, self.after):
            start, end = drawing.estimated_path[0], drawing.estimated_path[-1]
            self.assertLess(math.dist(start, drawing.odom_axis.start), self.PLACE_TOLERANCE)
            self.assertLess(math.dist(end, drawing.robots[-1].place), self.PLACE_TOLERANCE)

    def test_heading_in_odom_is_the_same_in_both_drawings(self) -> None:
        """Compare the angles between the x axis of odom and the robot."""
        before, after = (drawing.robots[-1].heading - direction_of(drawing.odom_axis)
                         for drawing in (self.before, self.after))
        self.assertAlmostEqual(before, after, delta=self.CALCULATED_HEADING_TOLERANCE)

    def test_only_the_correction_moves_odom_away_from_map(self) -> None:
        """Compare the two frames of each drawing, and the dashed arrow between their origins."""
        self.assertEqual(self.before.map_axis, self.before.odom_axis)
        self.assertEqual(self.before.corrections, [])
        self.assertEqual(self.after.corrections,
                         [DrawnLine(self.after.map_axis.start, self.after.odom_axis.start)])
        self.assertNotEqual(self.after.map_axis.start, self.after.odom_axis.start)


class TestFiguresOnOnePage(unittest.TestCase):
    """The docs show each figure of the robot's pose and frames once, on the page it belongs to."""

    def assert_included_only_on(self, page_path: Path, include_name: str) -> None:
        """Assert that the docs include a figure exactly once, on the given page."""
        self.assertEqual(pages_that_include(include_name), [str(page_path.relative_to(ROOT))])

    def test_pose_figure_is_only_on_the_overview(self) -> None:
        """Search all pages for the pose in plain words, without the frames' names."""
        self.assert_included_only_on(LOCALIZATION_PAGE, 'localization-pose.html')

    def test_odom_frame_figure_is_only_on_the_pose_estimation_page(self) -> None:
        """Search all pages for the drawing of the floor with the two frames."""
        self.assert_included_only_on(POSE_ESTIMATION_PAGE, 'localization-odom-frame.html')

    def test_drift_figure_is_only_on_the_pose_estimation_page(self) -> None:
        """Search all pages for the two drawings of amcl's correction."""
        self.assert_included_only_on(POSE_ESTIMATION_PAGE, 'localization-drift.html')

    def test_frame_tree_figure_is_only_on_the_configuration_page(self) -> None:
        """Search all pages for the tree of the transforms from odom to the IMU and the wheels."""
        self.assert_included_only_on(CONFIGURATION_PAGE, 'localization-frames.html')


class TestPlacesOfTheFigures(unittest.TestCase):
    """Each figure stands next to the text that prepares the reader for it."""

    def assert_include_stands_between(self, page_path: Path, include_name: str, before: str,
                                      after: str) -> None:
        """Assert that a page's figure comes after one of its texts and before another."""
        page = page_path.read_text(encoding='utf-8')
        include = page.index(f'--8<-- "includes/{include_name}"')
        self.assertLess(page.index(before), include)
        self.assertLess(include, page.index(after))

    def test_pose_figure_stands_between_the_definitions_of_the_pose_and_the_odometry(
            self) -> None:
        """Find the bold terms that define the pose and the odometry on the overview."""
        self.assert_include_stands_between(LOCALIZATION_PAGE, 'localization-pose.html',
                                           'its **pose**', '[**Odometry**]')

    def test_odom_frame_figure_stands_below_the_anchor_that_other_pages_link(self) -> None:
        """Find the anchor and the next section's heading on the pose estimation page."""
        self.assert_include_stands_between(POSE_ESTIMATION_PAGE, 'localization-odom-frame.html',
                                           '<a id="where-the-odom-frame-sits"></a>',
                                           '### The drift in `odom`')

    def test_drift_figure_stands_between_its_introduction_and_its_first_step(self) -> None:
        """Find the sentence that says what to compare, and the step for the first drawing."""
        self.assert_include_stands_between(POSE_ESTIMATION_PAGE, 'localization-drift.html',
                                           'Compare the laser points with the walls',
                                           '1. **Before the correction:**')


class TestFramesFigure(unittest.TestCase):
    """The tree of the robots' frames: the URDF models' frames and who publishes each transform.

    A dotted arrow is a transform on /tf that can change, a solid one a fixed joint on
    /tf_static. The EKF's Configuration page shows the figure once.
    """

    def test_each_layout_draws_the_frames_from_odom_to_the_imu_and_the_wheels(self) -> None:
        """Read the names of the frames' boxes in drawing order, in both layouts."""
        figures = load_script()
        for layout in figures.FRAMES_LAYOUTS:
            root = ElementTree.fromstring(figures.frames_figure(layout).svg())
            self.assertEqual([box.name for box in frame_boxes(root)], EXPECTED_FRAMES,
                             layout.name)

    def test_each_arrow_leads_from_its_parent_into_its_child(self) -> None:
        """Check that each arrow starts at its parent's lower edge and ends at its child's.

        An arrow ends at its child's upper or left edge. The legend's two arrows come last and
        connect no frames.
        """
        figures = load_script()
        for layout in figures.FRAMES_LAYOUTS:
            root = ElementTree.fromstring(figures.frames_figure(layout).svg())
            boxes = {box.name: box for box in frame_boxes(root)}
            arrows = drawn_transforms(root)
            self.assertEqual(len(arrows), len(EXPECTED_TRANSFORMS) + len(EXPECTED_FRAMES_LEGEND))
            for (parent, child, changing), arrow in zip(EXPECTED_TRANSFORMS, arrows):
                name = f'{layout.name}: {parent} to {child}'
                start, tip = arrow.start, arrow.tip
                self.assertEqual(arrow.dotted, changing, name)
                self.assertEqual(start.y, boxes[parent].bottom, name)
                self.assertTrue(boxes[parent].left < start.x < boxes[parent].right, name)
                into_top = (tip.y == boxes[child].top
                            and boxes[child].left < tip.x < boxes[child].right)
                into_left = (tip.x == boxes[child].left
                             and boxes[child].top < tip.y < boxes[child].bottom)
                self.assertTrue(into_top or into_left, name)

    def test_each_transforms_label_stands_at_its_arrow_with_its_topic_and_publisher(
            self) -> None:
        """Check each label between the frames that its transform joins, in both layouts.

        A label of the chain stands between the parent's box and the child's. The IMU's stands
        under its box, the wheels' under the second wheel's box, and the legend under that.
        """
        figures = load_script()
        for layout in figures.FRAMES_LAYOUTS:
            root = ElementTree.fromstring(figures.frames_figure(layout).svg())
            boxes = {box.name: box for box in frame_boxes(root)}
            legend_top = drawn_transforms(root)[-2].start.y - LINE_ABOVE_BASELINE
            places = [(boxes[parent].bottom, boxes[child].top)
                      for parent, child in zip(EXPECTED_FRAMES[:3], EXPECTED_FRAMES[1:4])]
            places += [(boxes['imu_link'].bottom, boxes['front_left_wheel'].top),
                       (boxes['front_right_wheel'].bottom, legend_top)]
            self.assertEqual(len(places), len(EXPECTED_EDGE_LABELS))
            for (top, bottom), label in zip(places, EXPECTED_EDGE_LABELS):
                self.assertEqual(label_between(root, top, bottom), label, layout.name)
            height = float(root.attrib['viewBox'].split()[3])
            self.assertEqual(label_between(root, legend_top, height),
                             ' '.join(EXPECTED_FRAMES_LEGEND), layout.name)

    def test_dotted_and_solid_arrows_have_their_strokes_in_the_tree_and_in_the_legend(
            self) -> None:
        """Check the stroke that each arrow's line shows with, in its layout and both schemes.

        A changing transform's line is a row of round dots, a fixed joint's line is solid, and
        each legend's swatch has the stroke of its kind of arrow in the tree.
        """
        html = include_text('localization-frames.html')
        lines = {kind: elements_with_class(html, 'path', kind)
                 for kind in ('tf-changing-line', 'tf-static-line')}
        # Per layout: three arrows of each kind in the tree, and one swatch of each in the legend
        self.assertEqual({kind: len(elements) for kind, elements in lines.items()},
                         {'tf-changing-line': 8, 'tf-static-line': 8})
        for kind, elements in lines.items():
            strokes: Dict[Look, Set[Tuple[Tuple[str, str], ...]]] = (
                collections.defaultdict(set))
            for element in elements:
                styles = drawn_styles(html, element)
                self.assertEqual({look.dark for look in styles}, {False, True}, kind)
                for look, style in styles.items():
                    strokes[look].add(tuple(sorted(style.items())))
            for look, found in strokes.items():
                self.assertEqual(len(found), 1, f'one stroke for each {kind}, {look}')
                style = dict(found.pop())
                self.assertTrue(stroke_shows(style), f'{kind}, {look}')
                self.assertEqual(style['fill'], 'none', f'{kind}, {look}')
                if kind == 'tf-static-line':
                    self.assertEqual(dash_pattern(style), (), look)
                    continue
                self.assertEqual(len(dash_pattern(style)), 2, look)
                dash, gap = dash_pattern(style)
                self.assertLess(dash, 0.5, look)
                self.assertGreater(gap, length(style['stroke-width']), look)
                self.assertEqual(style['stroke-linecap'], 'round', look)

    def test_legend_pairs_the_solid_arrow_with_tf_static_and_the_dotted_with_tf(self) -> None:
        """Compare the legend's entries and the dash of its two arrows, in both layouts."""
        figures = load_script()
        self.assertEqual([(changing, entry) for changing, entry in figures.FRAMES_LEGEND],
                         [(False, EXPECTED_FRAMES_LEGEND[0]), (True, EXPECTED_FRAMES_LEGEND[1])])
        for layout in figures.FRAMES_LAYOUTS:
            root = ElementTree.fromstring(figures.frames_figure(layout).svg())
            legend_arrows = drawn_transforms(root)[-2:]
            self.assertEqual([arrow.dotted for arrow in legend_arrows], [False, True])

    def test_wide_layout_puts_each_label_on_one_line_and_the_narrow_one_wraps_some(
            self) -> None:
        """Check the lines of the labels in both layouts.

        Whether the narrow layout's lines fit its width depends on the font: the render check
        measures that, at 390 px, with the lines' real extents.
        """
        figures = load_script()
        narrow, wide = (drawn_texts(ElementTree.fromstring(figures.frames_figure(layout).svg()))
                        for layout in figures.FRAMES_LAYOUTS)
        wide_lines = [text.content for text in wide]
        for label in EXPECTED_TRANSFORM_LABELS:
            self.assertIn(label, wide_lines)
        self.assertGreater(len(narrow), len(wide))

    def test_wrapped_lines_break_a_text_at_spaces_into_lines_of_the_width(self) -> None:
        """Wrap a text that needs two lines and a word that is wider than the width."""
        figures = load_script()
        self.assertEqual(figures.wrapped_lines('on /tf_static published once', 70, 5),
                         ['on /tf_static', 'published once'])
        self.assertEqual(figures.wrapped_lines('/diffbot/joint_states', 20, 5),
                         ['/diffbot/joint_states'])

    def test_imu_label_gives_remos_mounting_yaw_of_the_quaternions_page(self) -> None:
        """Look for the script's yaw in the page's sentence and in the joint's notes."""
        figures = load_script()
        page = QUATERNIONS_PAGE.read_text(encoding='utf-8')
        yaw = f'{round(math.degrees(figures.IMU_YAW))}°'.replace('-', '−')
        self.assertIn(f'the fixed mount of the IMU has the yaw $\\psi$ = {yaw} about the z axis',
                      page)
        self.assertIn(f'URDF mounting yaw: Remo {yaw},', ' '.join(figures.IMU_JOINT.notes))

    def test_imu_label_gives_diffbots_mounting_yaw_of_its_joint_on_position_and_axes(
            self) -> None:
        """Check DiffBot's yaw in the label against the joint's rpy on Position and Axes."""
        figures = load_script()
        origin = DIFFBOT_JOINT_ORIGIN.search(POSITION_AND_AXES_PAGE.read_text(encoding='utf-8'))
        self.assertIsNotNone(origin)
        assert origin is not None
        yaw = float(origin.group(1).split()[2])
        self.assertEqual(figures.DIFFBOT_IMU_YAW, yaw)
        self.assertIn(f'DiffBot {round(math.degrees(yaw))}° (unmeasured default)',
                      ' '.join(figures.IMU_JOINT.notes))

    def test_frames_title_names_the_dotted_and_the_solid_transforms(self) -> None:
        """Read the title's two sentences that list the transforms of each kind."""
        title = load_script().frames_title()
        self.assertIn('Dotted arrows are transforms on /tf that can change as the robot moves: '
                      'odom to base_footprint; chassis_link to front_left_wheel and '
                      'front_right_wheel.', title)
        self.assertIn('Solid arrows are fixed joints on /tf_static: base_footprint to '
                      'base_link; base_link to chassis_link; chassis_link to imu_link', title)

    def test_frame_tree_follows_its_anchor_without_another_figure_or_heading(self) -> None:
        """Read the text from the anchor to the figure, which only says what to trace."""
        page = CONFIGURATION_PAGE.read_text(encoding='utf-8')
        anchor = page.index('<a id="the-robots-frames"></a>')
        include = page.index('--8<-- "includes/localization-frames.html"')
        self.assertLess(anchor, include)
        self.assertNotIn('--8<--', page[anchor:include])
        self.assertNotIn('\n#', page[anchor:include])


# KaTeX 0.19.0's metrics of the italic ω of KaTeX_Math, in em: its width and its height above
# the baseline (katex.min.js, font "Math-Italic", character 969)
KATEX_OMEGA_WIDTH = 0.62245
KATEX_OMEGA_HEIGHT = 0.43056
# The texts of the loop figure's two readings: the IMU's before its ω, the IMU's from its ω on,
# and the wheels', which has its ω in the text of its vector
IMU_READING_PREFIX = 'zIMU = ('
IMU_READING = 'ωz)'
WHEELS_READING = 'zwheels = (vx, vy, ωz)'
LINE_ABOVE_BASELINE = 16  # px, how far a line's letters and accents reach above its baseline
# The least rise and fall of an accent's wave that the test counts as a tilde's, in px, as in
# test_imu_sim_figures.py, and the least share of the ω's width that the tilde spans
VISIBLE_WAVE = 0.7
TILDE_SHARE_OF_WIDTH = 0.5
# The labels of the frames figure, one per transform's arrow: the four of the chain from odom
# to chassis_link and the IMU's, then the two wheels' shared one
EXPECTED_EDGE_LABELS = [' '.join(EXPECTED_TRANSFORM_LABELS[0:2]),
                        ' '.join(EXPECTED_TRANSFORM_LABELS[2:4]),
                        ' '.join(EXPECTED_TRANSFORM_LABELS[4:6]),
                        ' '.join(EXPECTED_TRANSFORM_LABELS[6:9]),
                        ' '.join(EXPECTED_TRANSFORM_LABELS[9:11])]


class DrawnText(NamedTuple):
    """A text of a drawing: where it is anchored, how, its characters and its class."""

    x: float
    y: float
    anchor: str
    content: str
    css_class: str


class Extent(NamedTuple):
    """The box around something drawn, by its four edges, in SVG units."""

    left: float
    top: float
    right: float
    bottom: float

    def overlaps(self, other: 'Extent') -> bool:
        """Return whether the two boxes share some area."""
        return (self.left < other.right and other.left < self.right
                and self.top < other.bottom and other.top < self.bottom)


def drawn_texts(root: ElementTree.Element) -> List[DrawnText]:
    """Return the texts of a drawing that stand at a position of their own, in drawing order.

    A text without x and y, such as one in a group that a transform places, is left out.
    """
    return [DrawnText(float(element.attrib['x']), float(element.attrib['y']),
                      element.get('text-anchor', 'start'), ''.join(element.itertext()),
                      element.get('class', ''))
            for element in root.iter('text') if 'x' in element.attrib and 'y' in element.attrib]


def one_text(texts: Sequence[DrawnText], content: str) -> DrawnText:
    """Return the one text of a drawing with these characters, and fail for none or more."""
    found = [text for text in texts if text.content == content]
    if len(found) != 1:
        raise AssertionError(f'{len(found)} texts "{content}"')
    return found[0]


def line_baseline(texts: Sequence[DrawnText], content: str) -> float:
    """Return the baseline of the one line of a drawing with these characters, and fail else.

    The line is one text or texts that follow each other in the drawing on one baseline, such
    as a part anchored at its end and a part anchored at its start.
    """
    found = []
    for first, text in enumerate(texts):
        joined = ''
        for piece in texts[first:]:
            if piece.y != text.y or not content.startswith(joined + piece.content):
                break
            joined += piece.content
            if joined == content:
                found.append(text.y)
                break
    if len(found) != 1:
        raise AssertionError(f'{len(found)} lines "{content}"')
    return found[0]


def piece_path(root: ElementTree.Element, content: str,
               piece: str) -> List[ElementTree.Element]:
    """Return the elements from a drawing's root to a piece of the one text with these characters.

    The piece is the one element of the text, the text itself or a tspan in it, whose own
    characters are piece. An AssertionError says that there is no such text or piece, or more.
    """
    texts = [text for text in root.iter('text') if ''.join(text.itertext()) == content]
    if len(texts) != 1:
        raise AssertionError(f'{len(texts)} texts "{content}"')
    pieces = [element for element in texts[0].iter() if element.text == piece]
    if len(pieces) != 1:
        raise AssertionError(f'{len(pieces)} pieces "{piece}" in "{content}"')
    parents = {child: parent for parent in root.iter() for child in parent}
    path = [pieces[0]]
    while path[0] is not root:
        path.insert(0, parents[path[0]])
    return path


def include_element(html: str, path: Sequence[ElementTree.Element]) -> Element:
    """Return an element of a drawing as it stands in the include that holds the drawing.

    path runs from the drawing's root to the element. The include holds the one drawing that
    has the root's title, and the element stands in the elements around that drawing.
    """
    root, *between, element = path
    drawings = [found for found in elements_in(html) if found.name == 'svg'
                and found.attributes.get('aria-labelledby') == root.get('aria-labelledby')]
    if len(drawings) != 1:
        raise AssertionError(f'{len(drawings)} drawings {root.get("aria-labelledby")}')
    enclosing = drawings[0].enclosing + tuple(EnclosingTag(outer.tag, outer.get('class', ''))
                                              for outer in [root] + between)
    return Element(element.tag, dict(element.attrib), enclosing)


# A path's command or number as the scripts write them, and the numbers that each command of
# the accents takes
PATH_TOKEN = re.compile(r'[A-Za-z]|-?(?:\d+\.?\d*|\.\d+)')
PATH_ARGUMENTS = {'m': 2, 'l': 2, 'h': 1, 'v': 1, 'q': 4, 't': 2, 'z': 0}
CURVE_STEPS = 8  # the equal steps of a curve's parameter at which path_points() takes points


def quadratic_points(start: DrawnPoint, control: DrawnPoint,
                     end: DrawnPoint) -> List[DrawnPoint]:
    """Return points along a quadratic curve after its start, in order.

    The points lie at CURVE_STEPS equal steps of the curve's parameter and where the curve's x
    or y turns back, so that the box around them is the curve's box.
    """
    steps = [index / CURVE_STEPS for index in range(1, CURVE_STEPS + 1)]
    for first, middle, last in ((start.x, control.x, end.x), (start.y, control.y, end.y)):
        bend = first - 2 * middle + last
        if bend != 0 and 0 < (first - middle) / bend < 1:
            steps.append((first - middle) / bend)
    return [DrawnPoint((1 - step) ** 2 * start.x + 2 * (1 - step) * step * control.x
                       + step ** 2 * end.x,
                       (1 - step) ** 2 * start.y + 2 * (1 - step) * step * control.y
                       + step ** 2 * end.y)
            for step in sorted(steps)]


def path_points(commands: str) -> List[DrawnPoint]:
    """Return points along a path in order: its corners and points along its curves.

    For the commands that the accents use, M, L, H, V, Q, T and Z, absolute or relative. A
    ValueError names another command. A T's control point is the control point of a Q or T just
    before, mirrored at the current point, and else the current point (SVG 2, Paths, the
    quadratic Bézier commands).
    """
    tokens = PATH_TOKEN.findall(commands)
    points: List[DrawnPoint] = []
    current = start = DrawnPoint(0.0, 0.0)
    control: Optional[DrawnPoint] = None  # of a Q or T just before
    command = ''
    index = 0
    while index < len(tokens):
        if tokens[index].isalpha():
            command, index = tokens[index], index + 1
            if command.lower() not in PATH_ARGUMENTS:
                raise ValueError(f'the test reads no path command such as {command}')
            if command in 'Zz':
                current, control = start, None
                points.append(current)
                continue
        kind = command.lower()
        if kind in ('', 'z'):
            raise ValueError(f'a number without a command in {commands}')
        count = PATH_ARGUMENTS[kind]
        values = [float(token) for token in tokens[index:index + count]]
        index += count
        base = current if command.islower() else DrawnPoint(0.0, 0.0)
        if kind == 'h':
            pairs = [DrawnPoint(base.x + values[0], current.y)]
        elif kind == 'v':
            pairs = [DrawnPoint(current.x, base.y + values[0])]
        else:
            pairs = [DrawnPoint(base.x + values[at], base.y + values[at + 1])
                     for at in range(0, count, 2)]
        if kind == 't':
            pairs.insert(0, current if control is None else DrawnPoint(
                2 * current.x - control.x, 2 * current.y - control.y))
        if kind in 'qt':
            points += quadratic_points(current, pairs[0], pairs[1])
            control = pairs[0]
        else:
            points.append(pairs[-1])
            control = None
        current = pairs[-1]
        if kind == 'm':
            start = current
            command = 'l' if command.islower() else 'L'  # further pairs after a move are lines
    return points


def extent_of(points: Sequence[DrawnPoint]) -> Extent:
    """Return the box around points."""
    return Extent(min(point.x for point in points), min(point.y for point in points),
                  max(point.x for point in points), max(point.y for point in points))


def accents_over(root: ElementTree.Element, area: Extent) -> List[List[DrawnPoint]]:
    """Return the points along each of a drawing's accents, its paths of the class hat, in an area.

    An accent counts when the box around its points reaches into the area.
    """
    return [points for points in (path_points(element.attrib['d'])
                                  for element in root.iter('path')
                                  if 'hat' in element.get('class', '').split())
            if extent_of(points).overlaps(area)]


class Wave(NamedTuple):
    """How far a stroke rises above its left end left of its middle and falls below it right of it.

    In px. SVG's y axis points down, so a rise goes toward a smaller y.
    """

    rise: float
    fall: float


def wave_of(points: Sequence[DrawnPoint]) -> Wave:
    """Return the wave of a stroke through points."""
    left_end = min(points, key=lambda point: point.x)
    middle = (left_end.x + max(point.x for point in points)) / 2
    return Wave(left_end.y - min(point.y for point in points if point.x <= middle),
                max(point.y for point in points if point.x >= middle) - left_end.y)


if __name__ == '__main__':
    unittest.main()

"""Draw the clear Joy-IT robot05 plate for DiffBot, in millimetres.

The top view starts at the rear tip. x runs forward (down the kit photo), y to the
robot's left (right in the photo). The drawing combines dimensions measured on the
robot, readings from the kit photo (docs/resources/components/car-kit05.jpg) and
estimates for obscured details and the axle position.

For photo row v the lateral scale is s(v) = 7.28 + 0.001277 (v - 700) pixels/mm.
Estimate the center column as 1097 + 0.0035 (v - 642). Divide the distance from that
column by s. Along the plate interpolate in 1/s between reference positions.
Anchor rows 598, 642, 784, 1356 and 1826 to the rear, the two caster rows, the
calculated bracket centers and the step. Beyond the step use 1 / (0.1082 s²) mm per row.
The two sides share a profile. Keep asymmetric holes.
"""

import math
from typing import NamedTuple

# Measured on the robot. The ear span is approximate.
THICKNESS = 3
LENGTH = 220
BODY_WIDTH = 109.73
EAR_SPAN = 149.25
CASTER_REAR = 7.10
CASTER_PITCH = 24.5
CASTER_SPAN = 29.6
BRACKET_DEPTH = 25
OUTER_SPAN = 112
INNER_GAP = 62.13
UPPER_SCREW = 2.5
LOWER_SCREW = 20

# The step is about 35 mm from the front. Use an estimated 40 mm from the step to
# the axle. The two distances place the axle 145 mm from the rear.
STEP = LENGTH - 35
AXLE = STEP - 40

# Use 11.5 mm for the bracket width along x. Assume the brackets are as thick
# as the 3 mm plate.
BRACKET_WIDTH = 11.5

# provenance/dg01d_e_gearmotor.md in the pinned component package, both x positions.
SHAFT_X = 23.765
MOUNT_X = 3.765
# Calculate the seat center from the motor's mounting holes. The resulting gap
# from the bracket's front edge to the step is 54.25 mm (55 mm measured on the robot).
BRACKET_X = AXLE - (SHAFT_X - MOUNT_X)
OUTER_FACE = OUTER_SPAN / 2
INNER_FACE = INNER_GAP / 2


class Point(NamedTuple):
    """A point on the plate or on the side of a bracket."""

    x: float
    y: float


class Hole(NamedTuple):
    """A round opening with its diameter."""

    x: float
    y: float
    diameter: float


class Slot(NamedTuple):
    """Centers of the round ends and the width of a slot."""

    start: Point
    end: Point
    width: float


def arc(center: Point, radii: Point, start: int, end: int) -> list[Point]:
    """Sample an elliptical arc between two angles in degrees, including both ends."""
    # Draw the arcs in 5° steps.
    segments = abs(end - start) // 5
    points = []
    for index in range(segments + 1):
        angle = math.radians(start + (end - start) * index / segments)
        points.append(Point(round(center.x + radii.x * math.cos(angle), 3),
                            round(center.y + radii.y * math.sin(angle), 3)))
    return points


def outline() -> list[Point]:
    """Trace the photo's rear curve, bracket notch, rounded step and ear on both sides."""
    body = BODY_WIDTH / 2
    ear = EAR_SPAN / 2
    # The rear ellipse and the 5 mm and 2 mm corner radii approximate the photo.
    # The measured length fixes the front tip. The curve behind the board is estimated.
    rear_curve = 17.5
    step_radius = 5
    corner = 2
    shoulder = STEP + corner
    half = [
        *arc(Point(rear_curve, 0), Point(rear_curve, body), 180, 90),
        Point(BRACKET_X - BRACKET_WIDTH / 2, body),
        Point(BRACKET_X - BRACKET_WIDTH / 2, OUTER_FACE - THICKNESS),
        Point(BRACKET_X + BRACKET_WIDTH / 2, OUTER_FACE - THICKNESS),
        Point(BRACKET_X + BRACKET_WIDTH / 2, body),
        *arc(Point(STEP - step_radius, body + step_radius),
             Point(step_radius, step_radius), -90, 0),
        *arc(Point(shoulder, ear - corner), Point(corner, corner), 180, 90),
        # Ear coordinates read from the kit photo up to row 2070.
        Point(190.3, 74.2), Point(193.9, 73), Point(196.5, 71.5),
        Point(199.8, 69.2), Point(202.1, 67), Point(205.1, 63.9),
        Point(208.5, 58.7), Point(211.4, 55), Point(213.6, 50.5),
        # Estimated continuation behind the board.
        Point(216, 43), Point(218, 33), Point(219.2, 22), Point(219.8, 11),
        Point(LENGTH, 0),
    ]
    return half + [Point(point.x, -point.y) for point in reversed(half[1:-1])]


def round_holes() -> list[Hole]:
    """Locate round holes from the photo, using measured centers for the four caster holes."""
    # Diameters and non-caster centers read from the kit photo. The large center
    # opening spans about 162 pixels. Estimate the hidden holes by mirroring their mates.
    caster = [
        Hole(row, side * CASTER_SPAN / 2, 4)
        for row in (CASTER_REAR, CASTER_REAR + CASTER_PITCH) for side in (-1, 1)
    ]
    pairs = [
        Hole(4.5, 5, 3.4), Hole(9.7, 35, 3.8), Hole(12.2, 44.5, 3.2),
        Hole(19.3, 20, 4), Hole(22.1, 41.5, 3.8), Hole(30.4, 41.5, 3.2),
        Hole(66.8, 50, 3.4), Hole(67.8, 41.5, 3.4), Hole(74, 34.5, 4),
        Hole(77.7, 50, 3.4), Hole(78.5, 22.4, 4), Hole(85, 44.4, 3.4),
        Hole(96.4, 19.4, 3.4),  # Right in the photo estimated under the wire.
        Hole(104.2, 34.8, 4), Hole(112, 22, 3.8), Hole(117, 22, 3.4),
        Hole(124, 22, 3.8), Hole(125.4, 14, 3.8),
        Hole(140, 19.5, 3.4),  # Left in the photo estimated under the tie.
        Hole(153.4, 21, 3.4), Hole(153.4, 32, 3.4),
        Hole(160.6, 22, 3.8),  # Right in the photo estimated under the tie.
        Hole(164, 26.4, 3.4), Hole(172.6, 19.4, 3.4), Hole(183.1, 13.8, 3.4),
        Hole(205, 22, 3.8), Hole(208.5, 52.3, 3.4),
    ]
    singles = [
        Hole(17.3, -26, 3.8), Hole(22.1, 26, 3.8), Hole(46.4, 0, 3.4),
        Hole(52, 25.9, 3.8), Hole(58.5, 16.8, 3.4), Hole(66.8, 18.7, 3.4),
        Hole(67.8, -17.5, 3.4), Hole(68, 0, 3.4), Hole(69, -25.1, 3.8),
        Hole(73.1, -40.3, 3.4), Hole(104.3, 0, 20.4),
        Hole(106.2, -17.5, 3.4), Hole(109.6, 18.1, 3.4),
        Hole(127.6, -17.4, 3.4), Hole(127.6, 18.7, 3.4),
        Hole(131, -18.9, 3.4), Hole(131, 19.6, 3.4),
        Hole(164, -17.4, 3.4), Hole(164, 18.8, 3.4),
    ]
    return caster + singles + pairs + [Hole(hole.x, -hole.y, hole.diameter) for hole in pairs]


def rectangle(center: Point, length: float, width: float) -> list[Point]:
    """Return a rectangular cutout in perimeter order."""
    return [Point(center.x + along * length / 2, center.y + across * width / 2)
            for along, across in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def cross() -> list[Point]:
    """Trace the photo's cross with 5 mm arms and a 21 by 17 mm overall span."""
    center = Point(146.4, 26.4)
    corners = [
        Point(-10.5, -2.5), Point(-2.5, -2.5), Point(-2.5, -8.5),
        Point(2.5, -8.5), Point(2.5, -2.5), Point(10.5, -2.5),
        Point(10.5, 2.5), Point(2.5, 2.5), Point(2.5, 8.5),
        Point(-2.5, 8.5), Point(-2.5, 2.5), Point(-10.5, 2.5),
    ]
    return [Point(center.x + point.x, center.y + point.y) for point in corners]


def cutouts() -> list[list[Point]]:
    """Trace the photo's rectangular openings, crosses and paired rows of three slots."""
    # Visible windows, crosses and slots read from the kit photo. Mirror the visible
    # ends to estimate the ends behind leads and encoder disks. The bracket seats use
    # the calculated x and measured face spacings. The outer seats open onto the outline.
    paired = [
        *(rectangle(Point(row, 42.8), 7, 8.3) for row in (37.7, 48.4, 59)),
        rectangle(Point(91.8, 27.4), 10, 5.3),
        rectangle(Point(BRACKET_X, INNER_FACE + THICKNESS / 2), BRACKET_WIDTH, THICKNESS),
        cross(),
        *(rectangle(Point(184, column), 9, 4) for column in (27, 35, 43)),
    ]
    middle = [rectangle(Point(135.6, 0), 21, 13.2), rectangle(Point(184, 0), 13, 23)]
    return middle + paired + [[Point(point.x, -point.y) for point in path] for path in paired]


def bracket() -> dict[str, object]:
    """Trace the loose bracket in the photo, with height relative to the plate bottom."""
    # Use the plate thickness for each bracket when locating its center between
    # its faces. Keep the screw heights measured on the robot.
    # Estimate the T head, its projection, corner radii and screw opening sizes from
    # the loose brackets beside the two motors in the kit photo.
    half = BRACKET_WIDTH / 2
    head = half + 2.5
    top = THICKNESS + 4
    radius = Point(2, 2)
    profile = [
        *arc(Point(-half + 2, -BRACKET_DEPTH + 2), radius, 180, 270),
        *arc(Point(half - 2, -BRACKET_DEPTH + 2), radius, 270, 360),
        Point(half, THICKNESS), Point(head, THICKNESS),
        *arc(Point(head - 2, top - 2), radius, 0, 90),
        *arc(Point(-head + 2, top - 2), radius, 90, 180),
        Point(-head, THICKNESS), Point(-half, THICKNESS),
    ]
    return {
        'outline': profile,
        'holes': [Hole(0, -LOWER_SCREW, 3.5)],
        'slots': [Slot(Point(0, -UPPER_SCREW + 1.5), Point(0, -UPPER_SCREW - 1.5), 3.5)],
        'x': BRACKET_X,
        'centers': [side * offset for side in (-1, 1)
                    for offset in (INNER_FACE + THICKNESS / 2, OUTER_FACE - THICKNESS / 2)],
    }


def plate(axle_x: float, top_z: float) -> dict[str, object]:
    """Place the plate and its four brackets in chassis_link, in millimetres."""
    return {
        'rearX': round(axle_x - AXLE, 6),
        'bottomZ': top_z - THICKNESS,
        'thickness': THICKNESS,
        'outline': outline(),
        'holes': round_holes(),
        'cutouts': cutouts(),
        # End centers and width of each long slot in the ears read from the kit photo.
        'slots': [Slot(Point(196.5, side * 60), Point(209, side * 33.2), 4)
                  for side in (-1, 1)],
        'bracket': bracket(),
    }

# Describe where the head and bed were when a motor fault was signalled.
#
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Directions are as seen from the front of the printer: low Y is the front,
# high Y the back, low X the left. A growing Z lowers the bed.
import math

UNKNOWN = "Where: position not known."
AT_CUTTER = "Where: at the filament cutter, on the left side"
PLACES = (
    ("front left", "front", "front right"),
    ("left side", "middle", "right side"),
    ("back left", "back", "back right"),
)
BEHIND_BED = {
    "behind": "behind the bed",
    "chute": "behind the bed, near the purge chute",
    "pad": "behind the bed, near the cleaning pad",
}
# An axis counts towards a diagonal within 22.5 degrees of it.
DIAGONAL = math.sin(math.radians(22.5))


def _third(value, low, high):
    return min(2, max(0, int(3. * (value - low) / (high - low))))


def capture(printer, eventtime, homing):
    """Read the planned motion at eventtime, or None if it is not available.

    The motion history is read for the moment of the event. A later reading
    would show where the queued moves lead, not where the fault happened.
    """
    report = printer.lookup_object("motion_report", None)
    trapq = report.dtrapqs.get("toolhead") if report is not None else None
    if trapq is None:
        return None
    print_time = printer.lookup_object("mcu").estimated_print_time(eventtime)
    position, _velocity = trapq.get_trapq_position(print_time)
    if position is None:
        return None
    moves, _raw = trapq.extract_trapq(print_time - .000001, print_time)
    direction = None
    if moves and print_time <= moves[-1].print_time + moves[-1].move_t:
        direction = (moves[-1].x_r, moves[-1].y_r, moves[-1].z_r)
    kinematics = printer.lookup_object("toolhead").get_kinematics()
    status = kinematics.get_status(eventtime)
    return {
        "position": tuple(position),
        "direction": direction,
        # Homing marks an axis as homed before its position is known.
        "homed": "" if homing else status["homed_axes"],
        "homing": homing,
        "minimum": tuple(status["axis_minimum"][:2]),
        "maximum": tuple(status["axis_maximum"][:2]),
    }


def _xy_known(sample):
    return sample is not None and {"x", "y"} <= set(sample["homed"])


def _bed_back(printer, sample):
    zone = printer.lookup_object("extended_zone_transform", None)
    # The Y limit changes while the head visits the area behind the bed.
    return sample["maximum"][1] if zone is None else zone.standard_y_max


def _behind_bed(printer, sample):
    """Name the service zone behind the bed, or None over the bed."""
    x, y = sample["position"][:2]
    if y <= _bed_back(printer, sample):
        return None
    box = printer.lookup_object("box", None)
    if box is None:
        return "behind"
    return "chute" if x <= box.clean_chute_right_x else "pad"


def _place(printer, sample):
    zone = _behind_bed(printer, sample)
    if zone is not None:
        return BEHIND_BED[zone]
    x, y = sample["position"][:2]
    left, front = (max(0., low) for low in sample["minimum"])
    row = _third(y, front, _bed_back(printer, sample))
    return PLACES[row][_third(x, left, sample["maximum"][0])]


def _at_cutter(printer, sample):
    box = printer.lookup_object("box", None)
    if box is None or (sample is not None and sample["homing"]):
        return False
    if box.cutting:
        return True
    if not _xy_known(sample):
        return False
    x, y = sample["position"][:2]
    front = max(0., sample["minimum"][1])
    back = sample["maximum"][1]
    return (x < max(0., sample["minimum"][0])
            and _third(y, front, back) == _third(box.cut_y, front, back))


def _heading(direction):
    x, y = direction[:2]
    length = math.hypot(x, y)
    if length < .01:
        return ""
    words = []
    if abs(y) > DIAGONAL * length:
        words.append("back" if y > 0. else "front")
    if abs(x) > DIAGONAL * length:
        words.append("right" if x > 0. else "left")
    return "moving toward the " + " ".join(words)


def describe(printer, sample, axes):
    """Say where the fault happened, or that the position is not known."""
    if ("x" in axes or "y" in axes) and _at_cutter(printer, sample):
        if not _xy_known(sample):
            return AT_CUTTER + "."
        return "%s (about X%.0f Y%.0f)." % (
            (AT_CUTTER,) + sample["position"][:2])
    if sample is None:
        return UNKNOWN
    direction = sample["direction"] or (0., 0., 0.)
    parts = []
    if "x" in axes or "y" in axes:
        place, moving = "position not known", _heading(direction)
        if _xy_known(sample):
            place = "%s (about X%.0f Y%.0f)" % (
                (_place(printer, sample),) + sample["position"][:2])
        elif sample["homing"] and moving:
            place, moving = "while " + moving, ""
        parts.append(", ".join(filter(None, (place, moving))))
    if any(axis.startswith("z") for axis in axes):
        place = "bed height not known"
        if "z" in sample["homed"]:
            place = "bed at about Z%g" % round(
                sample["position"][2], 1)
        if abs(direction[2]) > .01:
            place += ", moving " + ("down" if direction[2] > 0. else "up")
        parts.append(place)
    if not parts:
        return UNKNOWN
    return "Where: %s." % "; ".join(parts)


def locate(printer, sample, axes):
    """The same answer as data, so that a display can draw it.

    A coordinate is None unless it was known. Zone is "cutter", "chute",
    "pad", "behind" or None.
    """
    place = {"where": describe(printer, sample, axes), "axes": list(axes),
             "position": [None] * 3, "direction": None, "zone": None}
    if not {"x", "y"}.isdisjoint(axes) and _at_cutter(printer, sample):
        place["zone"] = "cutter"
    if sample is None:
        return place
    x, y, z = (round(value, 1) for value in sample["position"][:3])
    if _xy_known(sample):
        place["position"][:2] = x, y
        place["zone"] = place["zone"] or _behind_bed(printer, sample)
    if "z" in sample["homed"]:
        place["position"][2] = z
    if sample["direction"] is not None:
        place["direction"] = [round(value, 3) for value in sample["direction"]]
    return place

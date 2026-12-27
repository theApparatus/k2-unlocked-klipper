# Tests for the plain-language location of a motor fault.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
from types import SimpleNamespace
import unittest
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
import chelper
from extras import fault_location, motion_report

# Limits and service positions from the shipped Plus and Pro profiles.
PLUS = dict(minimum=(-4., -6.2), maximum=(352.5, 352.), standard_y=352.,
            chute=(133., 378.), pad_left=154., pad=(200., 354.), cut_y=200.)
PRO = dict(minimum=(-4., -6.5), maximum=(302., 302.), standard_y=302.,
           chute=(124., 329.), pad_left=153., pad=(170., 306.), cut_y=200.)


def make_printer(model=PLUS, **objects):
    objects = {
        "extended_zone_transform": SimpleNamespace(
            standard_y_max=model["standard_y"]),
        "box": SimpleNamespace(clean_chute_right_x=model["pad_left"],
                               cut_y=model["cut_y"], cutting=False),
        **objects}
    return SimpleNamespace(
        lookup_object=lambda name, default=None: objects.get(name, default))


def make_sample(x=100., y=100., z=20., model=PLUS, homed="xyz",
                direction=None, homing=False):
    return dict(position=(x, y, z), direction=direction, homed=homed,
                homing=homing, minimum=model["minimum"],
                maximum=model["maximum"])


class DescribeTest(unittest.TestCase):
    def where(self, *args, axes=("x",), printer=None, model=PLUS, **kwargs):
        return fault_location.describe(
            printer or make_printer(model),
            make_sample(*args, model=model, **kwargs), axes)

    def test_every_zone_on_both_models(self):
        for model in (PLUS, PRO):
            width, depth = model["maximum"]
            for row, y in enumerate((.1, .5, .9)):
                for column, x in enumerate((.1, .5, .9)):
                    place = fault_location.PLACES[row][column]
                    with self.subTest(width=width, place=place):
                        self.assertIn(
                            "Where: %s (about" % place,
                            self.where(x * width, y * depth, model=model))
        self.assertEqual(self.where(12., 245.),
                         "Where: back left (about X12 Y245).")

    def test_zone_borders(self):
        model = dict(PLUS, minimum=(0., 0.), maximum=(300., 300.),
                     standard_y=300.)
        for value, column, row in (
                (0., "left side", "front"), (99.9, "left side", "front"),
                (100., "middle", "middle"), (199.9, "middle", "middle"),
                (200., "right side", "back"), (300., "right side", "back")):
            with self.subTest(value=value):
                self.assertIn("Where: %s (" % column,
                              self.where(value, 150., model=model))
                self.assertIn("Where: %s (" % row,
                              self.where(150., value, model=model))

    def test_chute_pad_and_cutter(self):
        for model in (PLUS, PRO):
            with self.subTest(model=model["maximum"]):
                self.assertIn("near the purge chute",
                              self.where(*model["chute"], model=model))
                self.assertIn("near the cleaning pad",
                              self.where(*model["pad"], model=model))
                self.assertIn("at the filament cutter, on the left side "
                              "(about X-3 Y200).",
                              self.where(-3., model["cut_y"], model=model))
                # The bed itself ends at the standard limit.
                self.assertIn("Where: back (", self.where(
                    150., model["standard_y"], model=model))
        self.assertIn("Where: left side", self.where(0., 200.))
        self.assertIn("Where: front left", self.where(-3., 10.))
        # The Y limit is raised while the head is behind the bed.
        raised = dict(PLUS, maximum=(352.5, 380.))
        self.assertIn("near the purge chute",
                      self.where(133., 370., model=raised))
        bare = make_printer(box=None)
        self.assertIn("behind the bed (about",
                      self.where(133., 378., printer=bare))
        self.assertNotIn("cutter", self.where(-3., 200., printer=bare))

    def test_a_cut_in_progress_names_the_cutter(self):
        printer = make_printer()
        box = printer.lookup_object("box")
        box.cutting = True
        # The stroke starts over the bed, so position alone would miss it.
        self.assertEqual(self.where(8., 200., printer=printer),
                         "Where: at the filament cutter, on the left side "
                         "(about X8 Y200).")
        for sample in (None, make_sample(homed="z")):
            self.assertEqual(
                fault_location.describe(printer, sample, ("y",)),
                "Where: at the filament cutter, on the left side.")
        self.assertIn("bed at about",
                      self.where(axes=("z",), printer=printer))
        self.assertNotIn("cutter", self.where(
            8., 200., printer=printer, homing=True, homed=""))
        box.cutting = False
        self.assertNotIn("cutter", self.where(8., 200., printer=printer))
        self.assertNotIn("cutter", self.where(-3., 200., homed="y"))

    def test_direction_of_travel(self):
        for direction, words in (
                ((0., -1.), "front"), ((0., 1.), "back"),
                ((-1., 0.), "left"), ((1., 0.), "right"),
                ((-.7, -.7), "front left"), ((.7, .7), "back right"),
                ((.3, -.95), "front")):
            with self.subTest(direction=direction):
                self.assertTrue(self.where(
                    direction=direction + (0.,)).endswith(
                        "moving toward the %s." % words))
        self.assertNotIn("moving", self.where(direction=(0., 0., 1.)))

    def test_no_coordinates_unless_x_and_y_are_homed(self):
        for homed in ("", "y", "x", "z", "yz"):
            with self.subTest(homed=homed):
                self.assertEqual(self.where(homed=homed),
                                 "Where: position not known.")
                self.assertEqual(
                    self.where(homed=homed, direction=(0., -1., 0.)),
                    "Where: position not known, moving toward the front.")
        self.assertEqual(
            self.where(homed="", homing=True, direction=(0., -1., 0.)),
            "Where: while moving toward the front.")
        self.assertEqual(self.where(homed="", homing=True),
                         "Where: position not known.")
        self.assertEqual(fault_location.describe(
            make_printer(), None, ("x",)), "Where: position not known.")

    def test_z_fault_describes_the_bed(self):
        for axis in ("z", "z1"):
            self.assertEqual(
                self.where(z=120., axes=(axis,), direction=(0., 0., 1.)),
                "Where: bed at about Z120, moving down.")
        self.assertEqual(
            self.where(axes=("z",), homed="xy", direction=(0., 0., -1.)),
            "Where: bed height not known, moving up.")
        self.assertEqual(self.where(z=.4, axes=("z",)),
                         "Where: bed at about Z0.4.")
        # Bed mesh changes Z slightly during every printed line.
        self.assertNotIn("moving", self.where(
            axes=("z",), direction=(1., 0., .002)))

    def locate(self, *args, axes=("x",), printer=None, model=PLUS, **kwargs):
        return fault_location.locate(
            printer or make_printer(model),
            make_sample(*args, model=model, **kwargs), axes)

    def test_location_as_data_matches_the_words(self):
        place = self.locate(12.04, 245., 5.3, direction=(0., -1., 0.))
        self.assertEqual(place, {
            "where": "Where: back left (about X12 Y245), moving toward "
                     "the front.",
            "axes": ["x"], "position": [12., 245., 5.3],
            "direction": [0., -1., 0.], "zone": None})
        for model in (PLUS, PRO):
            for zone, spot in (("cutter", (-3., model["cut_y"])),
                               ("chute", model["chute"]),
                               ("pad", model["pad"])):
                with self.subTest(zone=zone, model=model["maximum"]):
                    self.assertEqual(
                        self.locate(*spot, model=model)["zone"], zone)
        json.dumps(place)

    def test_location_data_never_invents_a_coordinate(self):
        place = self.locate(homed="", homing=True, direction=(0., -1., 0.))
        self.assertEqual(place["position"], [None] * 3)
        self.assertEqual(place["direction"], [0., -1., 0.])
        self.assertEqual(self.locate(homed="yz")["position"],
                         [None, None, 20.])
        place = fault_location.locate(make_printer(), None, ("x",))
        self.assertEqual(place["where"], fault_location.UNKNOWN)
        self.assertEqual(place["position"], [None] * 3)
        self.assertIsNone(place["direction"])
        # The cutter flag names the place even without a position.
        printer = make_printer()
        printer.lookup_object("box").cutting = True
        place = self.locate(homed="", printer=printer)
        self.assertEqual(place["zone"], "cutter")
        self.assertEqual(place["position"], [None] * 3)


class CaptureTest(unittest.TestCase):
    """Read real motion history, as the shutdown report does."""

    def setUp(self):
        try:
            ffi_main, ffi_lib = chelper.get_ffi()
        except Exception as error:
            self.skipTest("C helper not available: %s" % error)
        self.lib = ffi_lib
        self.trapq = ffi_main.gc(ffi_lib.trapq_alloc(), ffi_lib.trapq_free)
        dump = motion_report.DumpTrapQ.__new__(motion_report.DumpTrapQ)
        dump.trapq = self.trapq
        self.status = {"homed_axes": "xyz", "axis_minimum": (-4., -6.2, -3.),
                       "axis_maximum": (352.5, 352., 352.5)}
        kinematics = SimpleNamespace(get_status=lambda now: self.status)
        self.objects = {
            "motion_report": SimpleNamespace(dtrapqs={"toolhead": dump}),
            "mcu": SimpleNamespace(estimated_print_time=lambda now: now - 90.),
            "toolhead": SimpleNamespace(get_kinematics=lambda: kinematics)}
        self.printer = make_printer(**self.objects)
        # Back to front at 100 mm/s from 10s, then to the right from 13s.
        self.add(10., 3., (50., 340., 5.), (0., -1., 0.))
        self.add(13., 2., (50., 40., 5.), (1., 0., 0.))

    def add(self, start, duration, position, direction):
        self.lib.trapq_append(self.trapq, start, 0., duration, 0., *position,
                              *direction, 100., 100., 0.)

    def capture(self, print_time, homing=False):
        return fault_location.capture(self.printer, print_time + 90., homing)

    def test_position_is_taken_from_the_move_in_progress(self):
        for finalized in (False, True):
            if finalized:
                # Most moves are already processed when a fault arrives.
                self.lib.trapq_finalize_moves(self.trapq, 14., 0.)
            with self.subTest(finalized=finalized):
                sample = self.capture(11.)
                self.assertAlmostEqual(sample["position"][1], 240.)
                self.assertEqual(sample["direction"], (0., -1., 0.))
                self.assertEqual(
                    fault_location.describe(self.printer, sample, ("x",)),
                    "Where: back left (about X50 Y240), "
                    "moving toward the front.")
                sample = self.capture(14.)
                self.assertAlmostEqual(sample["position"][0], 150.)
                self.assertEqual(sample["direction"], (1., 0., 0.))

    def test_idle_head_has_a_position_but_no_direction(self):
        sample = self.capture(20.)
        self.assertAlmostEqual(sample["position"][0], 250.)
        self.assertIsNone(sample["direction"])

    def test_homing_never_trusts_the_provisional_position(self):
        sample = self.capture(11., homing=True)
        self.assertEqual(
            fault_location.describe(self.printer, sample, ("y",)),
            "Where: while moving toward the front.")

    def test_missing_motion_data(self):
        self.assertIsNone(self.capture(5.))
        self.objects["motion_report"].dtrapqs.clear()
        self.assertIsNone(self.capture(11.))
        self.printer = make_printer()
        self.assertIsNone(self.capture(11.))


if __name__ == "__main__":
    unittest.main()

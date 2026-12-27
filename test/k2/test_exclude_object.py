# Tests for skipping objects: which moves are left out, and what is reported.
import io
import json
import unittest
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
import gcode
from extras import virtual_sdcard
from extras.exclude_object import _PRINT_MOVE, ExcludeObject
from extras.gcode_move import GCodeMove


class Mutex:
    held = False

    def test(self):
        return self.held

    def __enter__(self):
        assert not self.held, "G-code mutex taken twice"
        self.held = True

    def __exit__(self, *args):
        self.held = False


class Toolhead:
    """Records every move the printer would really make."""

    def __init__(self):
        self.position = [0., 0., 0., 0.]
        self.moves = []
        self.flush_step_generation = mock.Mock()

    def get_position(self):
        return list(self.position)

    def move(self, position, speed):
        self.moves.append(
            [round(new - old, 6) if axis == 3 else round(new, 6)
             for axis, (new, old) in enumerate(zip(position, self.position))])
        self.position = list(position)

    def get_extruder(self):
        return SimpleNamespace(get_name=lambda: "extruder")


class Printer:
    command_error = gcode.CommandError
    config_error = Exception

    def __init__(self):
        self.events = {}
        self.objects = {}
        self.reactor = mock.Mock(monotonic=lambda: 0., NEVER=1e30)
        self.reactor.mutex.return_value = Mutex()

    def get_start_args(self):
        return {}

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, event, callback):
        self.events.setdefault(event, []).append(callback)

    def send_event(self, event, *args):
        for callback in self.events.get(event, []):
            callback(*args)

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def load_object(self, config, name):
        return self.objects[name]

    def get_printer(self):
        return self


HEADER = ("G90\nM83\n"
          "EXCLUDE_OBJECT_DEFINE NAME=A POLYGON=[[0,0],[9,0],[9,9]]\n"
          "EXCLUDE_OBJECT_DEFINE NAME=B POLYGON=[[100,0],[109,0],[109,9]]\n"
          "EXCLUDE_OBJECT_DEFINE NAME=C POLYGON=[[200,0],[209,0],[209,9]]\n"
          "G1 E5\nG1 E-.8\n")
LEFT = {"A": 0, "B": 100, "C": 200}


def lines(name, z, inside="", after=0):
    """Six printed lines of one object, with commands in the middle."""
    x = LEFT[name]
    moves = ["G1 X%d Y%d E1 F6000" % (x + i, i % 2) for i in range(6)]
    moves.insert(after or 3, inside)
    return ("EXCLUDE_OBJECT_START NAME=%s\nG1 X%d Y0\nG1 Z%s\nG1 E.8\n%s\n"
            "G1 E-.8\nEXCLUDE_OBJECT_END NAME=%s\n"
            % (name, x, z, "\n".join(moves), name))


class Print(unittest.TestCase):
    def setUp(self):
        self.printer = printer = Printer()
        self.toolhead = printer.objects["toolhead"] = Toolhead()
        self.tuning_tower = mock.Mock()
        self.tuning_tower.is_active.return_value = False
        printer.objects["tuning_tower"] = self.tuning_tower
        self.gcode = printer.objects["gcode"] = gcode.GCodeDispatch(printer)
        self.answers = []
        self.gcode.output_callbacks.append(self.answers.append)
        self.move = printer.objects["gcode_move"] = GCodeMove(printer)
        self.sd = sd = virtual_sdcard.VirtualSD.__new__(
            virtual_sdcard.VirtualSD)
        sd.printer, sd.gcode, sd.reactor = printer, self.gcode, printer.reactor
        sd.print_stats = mock.Mock()
        sd.on_error_gcode = mock.Mock()
        sd._start_prefetch = mock.Mock()
        sd.prefetch_stop = sd.dispatch_line = sd.current_file = None
        sd.file_error_pending = sd.cmd_from_sd = False
        sd.bed_inspection_retry_pending = sd.retrying_bed_inspection = False
        printer.objects["virtual_sdcard"] = sd
        self.pause = printer.objects["pause_resume"] = SimpleNamespace(
            is_paused=False, cancel_request_pending=False)
        self.objects = printer.objects["exclude_object"] = ExcludeObject(
            printer)
        self.gcode.register_command("SERVICE", self.cmd_service)
        self.gcode.register_command("PAUSE", self.cmd_pause)
        self.gcode.register_command("LIFT", self.cmd_lift)
        printer.send_event("klippy:connect")
        printer.send_event("klippy:ready")

    def cmd_service(self, gcmd):
        # As a filament change: save, go to the chute, purge, come back.
        run = self.gcode.run_script_from_command
        origin = self.move.get_status()["gcode_position"]
        run("SAVE_GCODE_STATE NAME=S\nG90\nG0 Z%s" % (origin.z + 2.,))
        run("G0 X-50 Y300\nM83\nG1 E-30\nG1 E70\nG92 E0\nG1 E-2")
        run("G0 X%s Y%s\nG0 Z%s" % (origin.x, origin.y, origin.z))
        run("G1 E2\nRESTORE_GCODE_STATE NAME=S MOVE=0")

    def cmd_pause(self, gcmd):
        run = self.gcode.run_script_from_command
        run("SAVE_GCODE_STATE NAME=P")
        self.pause.is_paused = True
        self.sd.must_pause_work = True
        run("M83\nG1 E-2\nG91\nG1 Z10\nG90\nG0 X-50 Y300")

    def resume(self):
        self.gcode.run_script(
            "G1 E2\nRESTORE_GCODE_STATE NAME=P MOVE=1")
        self.pause.is_paused = False
        self.dispatch()

    def cmd_lift(self, gcmd):
        # Baby stepping from the screen
        self.gcode.run_script_from_command(
            "SET_GCODE_OFFSET Z_ADJUST=.1 MOVE=1")

    def dispatch(self):
        self.sd.must_pause_work = False
        self.sd.work_timer = object()
        self.sd.work_handler(0.)

    def print_file(self, text):
        self.sd.current_file = io.StringIO(HEADER + text)
        self.sd.file_position = self.sd.next_file_position = 0
        self.toolhead.moves.clear()
        self.dispatch()

    def body(self, inside="", start="", end="", by_object=False):
        """Two layers of three objects. B holds the extra commands."""
        def part(name, z, special):
            text = lines(name, z, inside if special else "")
            return start * special + text + end * special
        order = [(name, z) for z in (.2, .4) for name in "ABC"]
        if by_object:
            order = [(name, z) for name in "ABC" for z in (.2, .4)]
        return "".join(part(name, z, name == "B" and z == .4)
                       for name, z in order)

    def assert_no_error(self):
        self.assertFalse([a for a in self.answers if a.startswith("!!")])

    def printed(self, name):
        left = LEFT[name]
        return [m for m in self.toolhead.moves
                if left <= m[0] <= left + 9 and m[1] < 10 and m[3] == 1.]

    def service_moves(self):
        return [m for m in self.toolhead.moves if m[1] == 300.]


class SkippedMoveTest(Print):
    def test_only_the_skipped_object_is_left_out(self):
        for by_object in (False, True):
            for skip in ("A", "B", "C", "AB", "BC", "AC"):
                with self.subTest(by_object=by_object, skip=skip):
                    self.setUp()
                    # The first layer of A teaches the retraction state.
                    first = lines("A", .2) if "A" not in skip else (
                        lines("B", .2) if "B" not in skip else
                        lines("C", .2))
                    self.print_file("".join(
                        "EXCLUDE_OBJECT NAME=%s\n" % n for n in skip)
                        + first + self.body(by_object=by_object))
                    self.assert_no_error()
                    for name in "ABC":
                        extra = 6 * first.startswith(
                            "EXCLUDE_OBJECT_START NAME=" + name)
                        self.assertEqual(
                            len(self.printed(name)),
                            0 if name in skip else 12 + extra, name)
                    self.assertEqual(self.objects.skipped_objects, list(skip))
                    # The file always prints from its own height.
                    self.assertLessEqual(
                        {m[2] for m in self.toolhead.moves}, {0., .2, .4})
                    self.check_extrusion()

    def check_extrusion(self):
        """Nothing prints retracted, and no restart pushes out extra."""
        depth = 0.
        for move in self.toolhead.moves[1:]:
            if move[3] == 1.:
                self.assertAlmostEqual(depth, 0., msg=str(move))
            else:
                depth -= move[3]
                self.assertGreater(depth, -1e-6, str(move))

    def run_with_command(self, command, place, skip="B", **kwargs):
        self.setUp()
        # A printed layer first: B is skipped from the second one on.
        text = (lines("A", .2) + "".join(
            "EXCLUDE_OBJECT NAME=%s\n" % n for n in skip)
            + self.body(**{place: command + "\n"}, **kwargs))
        self.print_file(text)
        self.assert_no_error()
        return list(self.toolhead.moves)

    def test_filament_change_runs_wherever_the_slicer_puts_it(self):
        # "start" and "end" are files with a prime tower, "inside" without.
        for place in ("start", "inside", "end"):
            for by_object in (False, True):
                for skip in ("B", "BC"):
                    with self.subTest(place=place, by_object=by_object,
                                      skip=skip):
                        self.run_with_command("SERVICE", place, skip,
                                              by_object=by_object)
                        service = self.service_moves()
                        self.assertEqual(sum(m[3] for m in service), 38.)
                        self.assertEqual([m[3] for m in service],
                                         [0., -30., 70., -2.])
                        # Every line after it starts primed.
                        depth = 0.
                        for move in self.toolhead.moves:
                            if move[3] == 1.:
                                self.assertAlmostEqual(depth, 0.)
                            else:
                                depth = max(0., depth - move[3])
                        # Skipping goes on, and the others are complete.
                        self.assertEqual(self.printed("B"), [])
                        self.assertEqual(len(self.printed("A")), 18)
                        self.assertEqual(len(self.printed("C")),
                                         0 if "C" in skip else 12)

    def test_service_comes_back_to_the_last_printed_place(self):
        moves = self.run_with_command("SERVICE", "inside")
        chute = max(i for i, m in enumerate(moves) if m[1] == 300.)
        before = next(m for m in reversed(moves[:chute]) if m[0] >= 0)
        self.assertEqual(before[:2], [5., 1.])
        self.assertEqual(moves[chute + 1][:2], [5., 1.])
        # It never visits the skipped object.
        self.assertFalse([m for m in moves if 100 <= m[0] < 200])

    def test_pause_parks_and_resume_keeps_skipping(self):
        for place in ("start", "inside", "end"):
            with self.subTest(place=place):
                self.run_with_command("PAUSE", place)
                self.assertTrue(self.pause.is_paused)
                self.assertEqual(self.toolhead.position[:2], [-50., 300.])
                self.assertGreater(self.toolhead.position[2], 10.)
                self.resume()
                self.assertEqual(self.printed("B"), [])
                self.assertEqual(len(self.printed("C")), 12)
                self.assertEqual(self.printed("C")[-1][:3], [205., 1., .4])
                self.sd.print_stats.note_complete.assert_called_once()

    def test_object_skipped_during_its_own_pause(self):
        self.print_file(self.body(inside="PAUSE\n"))
        self.gcode.run_script("EXCLUDE_OBJECT NAME=B")
        self.toolhead.moves.clear()
        self.resume()
        self.assert_no_error()
        # A few extrusions are still needed to learn the retraction state.
        self.assertLess(len(self.printed("B")), 4)
        self.assertEqual(len(self.printed("C")), 6)

    def test_partial_and_relative_file_lines_keep_the_files_position(self):
        # "G1 X" alone takes its Y from the file, not from the toolhead.
        tail = ("G1 X250\nG1 E.8\nG1 X251 E1\nG91\nG1 X1 Y1 E1\nG90\n")
        self.print_file(lines("A", .2) + "EXCLUDE_OBJECT NAME=B\n"
                        + lines("B", .4, "SERVICE") + tail)
        self.assert_no_error()
        self.assertEqual([m[:3] for m in self.toolhead.moves[-3:]],
                         [[250., 1., .4], [251., 1., .4], [252., 2., .4]])

    def test_height_change_during_a_skipped_object_is_kept(self):
        self.run_with_command("LIFT", "inside")
        self.assertEqual({m[2] for m in self.printed("C")}, {.2, .5})
        self.setUp()
        self.print_file(lines("A", .2) + "EXCLUDE_OBJECT NAME=B\n"
                        + lines("B", .2, "LIFT") + "G1 X200 Y0\nG1 X205 E1\n")
        self.assertEqual(self.toolhead.moves[-1][2], .3)

    def test_arcs_and_firmware_retraction_belong_to_the_object(self):
        for line in ("G0 X1", "G1X1", "N12 G2 X1 I1", "g3 x1", "G10", "G11",
                     "G92 E0", "  G1 Z1"):
            self.assertTrue(_PRINT_MOVE(line), line)
        for line in ("T1", "PAUSE", "G28", "G4 P1", "G17", "M104 S1", "",
                     "; G1 X1", "NOZZLE_CLEAN", "G100"):
            self.assertFalse(_PRINT_MOVE(line), line)

    def test_flush_once_per_excluded_region(self):
        self.print_file(lines("A", .2) + "EXCLUDE_OBJECT NAME=B\n"
                        + lines("B", .2) + lines("A", .4))
        self.toolhead.flush_step_generation.assert_called_once_with()

    def test_a_new_file_starts_clean(self):
        self.run_with_command("PAUSE", "inside")
        self.printer.send_event("virtual_sdcard:reset_file")
        self.assertIsNone(self.objects.next_transform)
        self.assertEqual(self.move.last_position[:3],
                         self.toolhead.position[:3])
        self.assertEqual(self.objects.get_status()["skipped_objects"], [])

    def test_moves_after_the_file_is_closed_are_made(self):
        # Cancel closes the file first, then parks.
        self.run_with_command("PAUSE", "inside")
        self.sd.current_file = None
        self.pause.is_paused = False
        self.gcode.run_script("G0 X33 Y44")
        self.assertEqual(self.toolhead.position[:2], [33., 44.])


class SkipRequestTest(Print):
    def define(self, *names):
        self.sd.current_file = io.StringIO()
        for name in names:
            self.gcode.run_script("EXCLUDE_OBJECT_DEFINE NAME=" + name)

    def skip(self, name):
        self.gcode.run_script("EXCLUDE_OBJECT NAME=" + name)

    def refused(self, name, words):
        before = list(self.objects.excluded_objects)
        with self.assertRaisesRegex(gcode.CommandError, words):
            self.skip(name)
        self.assertEqual(self.objects.excluded_objects, before)

    def test_names_from_slicers_and_json_clients(self):
        for name in ("clip-é_2.stl_id_2", "部件.stl", "ß😀", '"two words"',
                     '"it\'s"', '"a;b #c"', "x" * 200):
            for ascii_only in (True, False):
                with self.subTest(name=name, ascii_only=ascii_only):
                    self.setUp()
                    self.define(name, "other")
                    known = next(o["name"] for o in self.objects.objects
                                 if o["name"] != "OTHER")
                    self.skip(json.dumps(known, ensure_ascii=ascii_only))
                    self.assertEqual(self.objects.excluded_objects, [known])
                    self.assertIn("// Excluding object " + known, self.answers)

    def test_unknown_name_is_refused(self):
        self.define("one", "two")
        self.refused("three", "no object named THREE. Nothing was skipped")
        self.assertIsNone(self.objects.next_transform)

    def test_last_object_is_refused(self):
        self.define("one", "two", "three")
        self.skip("one")
        self.skip("one")
        self.skip("three")
        self.refused("two", "TWO is the last object left.*Use Stop")
        self.gcode.run_script("EXCLUDE_OBJECT_START NAME=two")
        with self.assertRaisesRegex(gcode.CommandError, "Use Stop"):
            self.gcode.run_script("EXCLUDE_OBJECT CURRENT=1")
        self.assertEqual(self.objects.excluded_objects, ["ONE", "THREE"])

    def test_refused_when_nothing_could_be_left_out(self):
        self.define("one", "two")
        self.tuning_tower.is_active.return_value = True
        self.refused("one", "tuning tower. Nothing was skipped")
        self.tuning_tower.is_active.return_value = False
        self.sd.current_file = None
        self.refused("one", "while a file is printing")

    def test_printers_without_a_print_file(self):
        # A host sends the lines itself, so there is no file to compare with.
        self.objects.v_sd = None
        run = self.gcode.run_script
        for line in (HEADER + "EXCLUDE_OBJECT NAME=B\n" + lines("A", .2)
                     + lines("B", .2) + lines("C", .2)
                     + "EXCLUDE_OBJECT NAME=A\nEXCLUDE_OBJECT NAME=C\n"
                     + lines("C", .4)).split("\n"):
            run(line)
        self.assertEqual(self.objects.excluded_objects, ["A", "B", "C"])
        self.assertEqual(len(self.printed("A")), 6)
        self.assertEqual(self.printed("B"), [])
        self.assertEqual({m[2] for m in self.printed("C")}, {.2})
        self.pause.is_paused = True
        run("G0 X-50 Y300")
        self.assertEqual(self.toolhead.position[:2], [-50., 300.])

    def test_status_tells_a_request_from_a_skipped_object(self):
        self.print_file(lines("A", .2) + "EXCLUDE_OBJECT NAME=B\n")
        status = self.objects.get_status()
        self.assertEqual(status["excluded_objects"], ["B"])
        self.assertEqual(status["skipped_objects"], [])
        self.print_file(lines("A", .2) + "EXCLUDE_OBJECT NAME=B\n"
                        + lines("B", .2))
        self.assertEqual(self.objects.get_status()["skipped_objects"], ["B"])


if __name__ == "__main__":
    unittest.main()

# BOX_RELEASE against a simulated CFS, extruder and printhead sensor.
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import os
import re
import struct
import unittest
from unittest import mock

from extruder_follower import follow_extruder
import test_cfs_api as api
import test_cfs_pipeline as pipeline
from extras import box, box_protocol as protocol
from extras.box_change import ChangeRequest
from gcode import CommandError, GCodeCommand

TIMEOUT = protocol.STATUS_UNLOAD_BUFFER_TIMEOUT


class StuckController(pipeline.LoadController):
    """A loaded slot whose buffer never empties, as on the real printer."""

    def __init__(self):
        super().__init__()
        self.sensor = self.path_present = True
        self.pulls = [262.9, 0.0, 2.5]
        self.clears_after = 3
        self.pull_status = TIMEOUT
        self.motor_flags = 0
        self.error = 0
        self.four_byte_status = False
        self.commands = []
        self.path = None
        self.taken = 0.0
        self.on_pull = lambda: None

    def reply(self, command, data, status=0):
        return pipeline.build_485_frame(1, command, data, header_byte=status)

    def cmd_send_data_with_response(self, request, timeout):
        command, payload = request[3], bytes(request[4:])
        self.commands.append((command, payload))
        if command == protocol.CMD_TRACKING:
            self.error = 0
        elif command == protocol.CMD_ENCODER:
            return self.reply(command, struct.pack(">f", self.encoder))
        elif command == protocol.CMD_BOX_STATE and not self.drop_state:
            state = 4 if self.error else 2 if self.tracking else 0
            data = bytes((25, 40, self.motor_flags, state,
                          int(self.path_present), 1))
            if self.four_byte_status:
                data = data[:4]
            return self.reply(command, data, self.error)
        elif command == protocol.CMD_UNLOAD and payload[1] == 0:
            self.unload_requests.append(payload)
            self.on_pull()
            if self.pull_status is None:
                return None
            done = len(self.unload_requests)
            if self.path is not None:
                self.pulls = [0.0] * (done - 1) + [self.path.take_up()]
            moved = (self.pulls + [0.0] * done)[done - 1]
            self.encoder -= moved
            self.taken += moved
            if done == self.clears_after:
                self.path_present = False
            self.error = self.pull_status
            return self.reply(command, b"", self.pull_status)
        elif command == protocol.CMD_UNLOAD and self.path is not None:
            free = self.path.free()
            self.unload_status = (
                0 if free else protocol.STATUS_UNLOAD_HUB_PE_TIMEOUT)
        return super().cmd_send_data_with_response(request, timeout)


class UnbrokenPath:
    """Filament from the CFS to the nozzle, with a buffer that holds 40 mm.

    Backing the extruder out fills the buffer; only the CFS empties it. Once
    it is full, more turning wedges the filament at the printhead. Until the
    end has left the gears, an enabled extruder motor holds it.
    """

    BUFFER = 40.0

    def __init__(self, to_gears=80.0, grip=True):
        self.to_gears = to_gears
        self.grip = grip
        self.slack = 0.0
        self.wedged = False
        self.motor_on = True

    def back_out(self, distance):
        if self.to_gears <= 0.0 or not self.grip:
            return
        self.to_gears -= distance
        self.slack += distance
        self.wedged = self.wedged or self.slack > self.BUFFER

    def take_up(self):
        slack, self.slack = self.slack, 0.0
        return slack

    def free(self):
        return not self.wedged and (self.to_gears <= 0.0 or not self.motor_on)


class ReleaseTests(unittest.TestCase):
    legacy = False

    def setUp(self):
        with mock.patch.object(pipeline, "LoadController", StuckController):
            pipeline.CFSPipelineTests.setUp(self)
        del self.box.read_live_state
        pipeline.CFSPipelineTests.configure_hotend(self)
        self.printer.command_error = CommandError
        self.bus = self.controller
        if self.legacy:
            self.bus.four_byte_status = True
            self.bus.version = b"113"
        self.engine = self.box.change_engine
        self.scripts = []
        self.backed = 0.0
        self.slip = 0.0
        self.sensor_clears_at = None
        self.printer.gcode.run_script_from_command = mock.Mock(
            side_effect=self.script)
        follow_extruder(self.printer.objects["toolhead"], self.printer.gcode)
        # Homing and parking have their own tests.
        self.engine._enter_service = mock.Mock()
        self.box.move_to_wastebin = mock.Mock()
        self.box.cut_filament = mock.Mock()
        self.box.set_profile(0, {"material": "ABS", "target_temp": 255})
        heater = self.printer.objects["heaters"].lookup_heater("extruder")
        heater.get_temp = lambda now: (255.0, 255.0)
        self.box._filament_sensor().runout_helper.min_event_systime = 0.0
        self.box._filament_sensor().runout_helper.event_delay = 3.0
        self.box.read_live_state()
        self.bus.commands.clear()

    def tearDown(self):
        if not self.bus.stages:
            forward = [s for s in self.scripts if re.search(r"G1 E\d", s)]
            self.assertEqual(forward, [])
            self.assertNotIn(True, self.bus.tracking_requests)
        self.box.cut_filament.assert_not_called()
        # How far the extruder got ahead of a CFS that holds the other end.
        self.assertLessEqual(self.slip, 40.0)

    def script(self, text):
        self.scripts.append(text)
        move = re.match(r"G1 E-([\d.]+)", text)
        if move:
            self.backed += float(move[1])
            if self.bus.path_present:
                self.slip = max(self.slip, self.backed - self.bus.taken)
            if self.bus.path is not None:
                self.bus.path.motor_on = True
                self.bus.path.back_out(float(move[1]))
            if self.sensor_clears_at is not None and (
                    self.backed >= self.sensor_clears_at):
                self.bus.sensor = False
        if self.bus.path is not None and "ENABLE=0" in text:
            self.bus.path.motor_on = False

    def release(self, **params):
        gcode = self.printer.gcode
        gcode.error = CommandError
        handler, = [call.args[1] for call in gcode.register_command.mock_calls
                    if call.args[:1] == ("BOX_RELEASE",)]
        handler(GCodeCommand(
            gcode, "BOX_RELEASE", "BOX_RELEASE", params, False))
        self.assert_cooled()
        said = [call.args[0] for call
                in self.printer.gcode.respond_info.call_args_list]
        self.assertIn("heater is off", said[-1])
        self.details = next(
            text for text in reversed(said) if "Release details" in text)
        # One line, then at most three numbered steps.
        lines = said[-2].split("\n")
        self.assertLessEqual(len(lines), 4)
        for number, line in enumerate(lines[1:], 1):
            self.assertTrue(line.startswith("%d. " % number), line)
        return said[-2]

    def assert_cooled(self):
        targets = [s for s in self.scripts if s.startswith("M104")]
        self.assertEqual(targets[-1], "M104 S0")
        self.assertIsNone(self.engine.operation)
        self.assertEqual(self.box.operation_depth, 0)

    def test_real_case_sensor_stays_on(self):
        text = self.release()
        self.assertEqual(self.scripts[0], "M104 S255")
        self.box.move_to_wastebin.assert_called()
        # 40 mm while the hub is lit, then 200 for the piece left behind.
        self.assertEqual(self.backed, 240.0)
        self.assertEqual(len(self.bus.unload_requests), 3)
        self.assertEqual(text, (
            "[CFS]: The printhead sensor still sees filament.\n"
            "1. While it is hot, pull the filament out at the printhead.\n"
            "2. Load again once the sensors are clear."))
        for part in ("extruder back 240 mm", "CFS back 2 mm",
                     "printhead sensor sees filament", "hub clear"):
            self.assertIn(part, self.details)
        # The slot stays loaded and unprimed while a sensor disagrees.
        self.assertEqual(self.box.snapshot.loaded_slot, 0)
        self.assertTrue(self.box.hotend_feed_pending(0))
        self.assertEqual(self.box.fault_episodes, {})
        self.assertIn("SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0",
                      self.scripts)

    def test_loads_again_after_the_piece_is_pulled(self):
        self.release()
        self.bus.sensor = False
        self.box.read_live_state()
        self.assertIsNone(self.box.path_owner)
        self.assertFalse(self.box.physical_load(0))
        self.assertEqual(self.box.snapshot.loaded_slot, 0)
        self.assertTrue(self.box.snapshot.tracking)

    def test_a_latched_fault_does_not_prevent_release(self):
        with self.assertRaises(box.BoxError):
            self.box._buffer_retract(self.box.drivers[1], "test")
        self.assertTrue(self.box.fault_episodes)
        self.box.read_live_state()
        self.bus.unload_requests.clear()
        self.release()
        self.assertEqual(self.backed, 240.0)
        self.assertEqual(self.box.fault_episodes, {})
        self.assertIsNone(self.box.get_status(0.)["boxes"][0]["fault"])

    def during_status(self, action, reads):
        """Run action while each of the first status reads is waiting."""
        send = self.bus.cmd_send_data_with_response
        seen = []

        def exchange(request, timeout):
            if request[3] == protocol.CMD_BOX_STATE:
                seen.append(1)
                if len(seen) in reads:
                    action()
            return send(request, timeout)

        self.bus.cmd_send_data_with_response = exchange

    def new_fault(self):
        self.box.fault_generation += 1

    def test_fault_during_a_state_read_does_not_end_release(self):
        for reads in ((1,), (1, 2)):
            with self.subTest(reads=reads):
                self.setUp()
                self.during_status(self.new_fault, reads)
                self.release()
                self.assertEqual(self.backed, 240.0)
                self.assertIn("hub clear", self.details)

    def test_the_poll_stays_out_of_a_release_read(self):
        poll = []
        self.during_status(
            lambda: poll.append(self.box._poll(20.0)), (1,))
        with mock.patch.object(
                self.box, "read_live_state",
                wraps=self.box.read_live_state) as read:
            self.engine._release_state()
        self.assertEqual(poll, [20.25])
        read.assert_called_once()

    def test_clear_sensors_forget_the_old_path(self):
        self.sensor_clears_at = 40.0
        self.box.legacy_attempted = True
        text = self.release()
        self.assertEqual(self.backed, 40.0)
        # The path retract follows by itself.
        self.assertEqual(self.bus.unload_requests[-1], 1)
        self.assertIn("filament sensors are clear", text)
        self.assertIn("2. Load again.", text)
        self.assertEqual(self.box.snapshot.loaded_slot, -1)
        self.assertFalse(self.box.hotend_feed_pending(0))
        self.assertFalse(self.box.legacy_attempted)

    def test_clear_printhead_goes_straight_to_the_path_retract(self):
        self.bus.sensor = False
        self.box.cut_unfinished = True
        self.release()
        self.assertEqual(self.backed, 0.0)
        self.assertNotIn("M104 S255", self.scripts)
        self.assertEqual(self.bus.unload_requests, [1])

    def test_two_still_pulls_or_the_limit_stop_the_cfs(self):
        self.bus.clears_after = None
        # The first pull is the one before the extruder moves.
        for pulls, count in (([50.0], 3), ([50.0] * 9, box.RELEASE_PULLS + 1)):
            with self.subTest(count=count):
                self.bus.pulls = pulls
                self.bus.unload_requests.clear()
                self.release()
                self.assertIn("hub sees filament", self.details)
                self.assertEqual(len(self.bus.unload_requests), count)
                self.assertNotIn(1, self.bus.unload_requests)
                self.backed = self.bus.taken = 0.0

    def unbroken(self, **kwargs):
        self.bus.path = UnbrokenPath(**kwargs)
        self.bus.pull_status = protocol.STATUS_OK
        self.bus.clears_after = None

    def test_healthy_filament_is_never_wedged(self):
        self.unbroken()
        self.bus.path.slack = 30.0
        text = self.release()
        self.assertFalse(self.bus.path.wedged)
        # 80 mm to leave the gears, then two steps that move nothing.
        self.assertEqual(self.backed, 120.0)
        self.assertEqual(self.bus.unload_requests[-1], 1)
        self.assertIn("filament sensors are clear", text)
        self.assertEqual(self.box.snapshot.loaded_slot, -1)
        self.assertIsNone(self.box.path_owner)

    def test_motor_is_off_before_the_path_retract(self):
        # The gears slip on filament that is still between them.
        self.unbroken(grip=False)
        self.assertIn("filament sensors are clear", self.release())
        self.assertEqual(self.backed, 40.0)

    def test_held_filament_is_pulled_by_hand_then_by_the_cfs(self):
        # What the printer reported: 29.6 mm, then nothing more followed.
        self.unbroken(grip=False)
        self.bus.path.slack = 29.6
        self.bus.path.wedged = True
        text = self.release()
        self.assertEqual(self.backed, 40.0)
        self.assertEqual(self.bus.unload_requests.count(1), 1)
        self.assertIn("1. While it is hot, pull the filament out", text)
        self.assertIn("2. Then use Unload. The CFS pulls the rest", text)
        self.assertEqual(self.box.snapshot.loaded_slot, 0)
        self.assertTrue(self.box.hotend_feed_pending(0))
        # Too early: nothing may heat or move.
        self.scripts.clear()
        self.bus.unload_requests.clear()
        with self.assertRaisesRegex(CommandError, "at the printhead first"):
            self.release(CFS_ONLY="1")
        self.assertEqual(self.scripts, ["M104 S0"])
        self.assertEqual(self.bus.unload_requests, [])
        # Pulled out by hand.
        self.bus.sensor = self.bus.path.wedged = False
        self.assertIn("sensors are clear", self.release(CFS_ONLY="1"))
        self.assertEqual(self.backed, 40.0)
        self.assertNotIn("M104 S255", self.scripts)
        self.assertEqual(self.bus.unload_requests, [1])
        self.assertEqual(self.box.snapshot.loaded_slot, -1)

    def test_failed_path_retract_does_not_move_the_printhead(self):
        self.bus.sensor = False
        self.bus.unload_status = protocol.STATUS_UNLOAD_MOTOR_BLOCKED
        self.box.filament_retry_motion = mock.Mock()
        text = self.release()
        self.box.filament_retry_motion.assert_not_called()
        self.assertIn("stalled", text)
        self.assertIn("1. Try Unload again.", text)
        self.assertEqual(self.bus.unload_requests.count(1), 1)
        self.assertEqual(self.box.snapshot.loaded_slot, 0)

    def test_piece_left_at_the_printhead_after_the_path_retract(self):
        self.unbroken()
        self.bus.keep_sensor_on_unload = True
        text = self.release()
        self.assertIn("printhead sensor still sees", text)
        self.assertIn("hub clear", self.details)
        # With nothing behind it, the piece can be backed out further.
        self.assertEqual(self.backed, 320.0)
        self.assertNotIn("Unload", text)
        self.assertTrue(self.box.hotend_feed_pending(0))

    def test_no_path_retract_at_the_printhead_after_an_unfinished_cut(self):
        self.unbroken()
        self.box.cut_unfinished = True
        self.assertIn("may be broken", self.release())
        self.assertNotIn(1, self.bus.unload_requests)

    def test_motor_stall_or_lost_reply_stops_the_cfs(self):
        self.bus.motor_flags = 0x90
        self.assertIn("motor stalled", self.release())
        self.assertEqual(len(self.bus.unload_requests), 2)
        self.backed = self.bus.taken = 0.0
        self.bus.unload_requests.clear()
        self.bus.motor_flags, self.bus.pull_status = 0, None
        text = self.release()
        self.assertIn("stopped responding", text)
        self.assertNotIn("hub", text)
        self.assertEqual(len(self.bus.unload_requests), 2)

    def test_lost_cfs_backs_the_extruder_out_a_little(self):
        self.box._transport_disconnect()
        self.bus.commands.clear()
        text = self.release()
        # The CFS may still grip its end, so the bound stays small.
        self.assertEqual(self.backed, 40.0)
        self.assertIn("CFS isn't responding", text)
        self.assertEqual(self.bus.unload_requests, [])

    def test_disconnect_while_pulling(self):
        self.bus.on_pull = self.box._transport_disconnect
        self.assertIn("CFS isn't responding", self.release())
        self.assertEqual(len(self.bus.unload_requests), 1)

    def test_external_spool_never_moves_the_cfs(self):
        self.bus.path_present = False
        self.box.path_owner = None
        self.assertIn("pull the filament out at the printhead", self.release())
        self.assertEqual(self.backed, 200.0)
        self.assertEqual(self.bus.unload_requests, [])

    def test_more_than_one_lit_lane_blocks_the_cfs_pull(self):
        self.bus.path_present = 3
        self.assertIn("slots 1 and 2", self.release())
        self.assertEqual(self.backed, 40.0)
        self.assertEqual(self.bus.unload_requests, [])

    def test_failures_cool_the_nozzle(self):
        cold = mock.Mock(side_effect=RuntimeError("no heat"))
        jam = mock.Mock(side_effect=RuntimeError("extruder fault"))
        for name, broken in (("_wait_for_heat", cold),
                             ("_relative_extrude", jam)):
            with self.subTest(name), mock.patch.object(
                    self.engine, name, broken):
                with self.assertRaisesRegex(CommandError, "Heater off"):
                    self.release()
                self.assert_cooled()

    def test_unfinished_cut_is_reported_and_not_repeated(self):
        self.box.get_cut_sensor_state = lambda: True
        self.box._cut_extruder_jog = mock.Mock()
        zone = mock.Mock()
        # The approach is fine; the stroke stops partway.
        zone.service_move.side_effect = [None, RuntimeError("motor fault")]
        with self.assertRaisesRegex(RuntimeError, "motor fault"):
            self.box._cut_strokes(mock.Mock(), zone)
        self.sensor_clears_at = 40.0
        self.assertIn("last cut didn't finish", self.release())
        # tearDown checks that Release did not cut.
        zone.service_move.side_effect = None
        self.box._cut_strokes(mock.Mock(), zone)
        self.assertNotIn("last cut", self.release())

    def interrupt_cut(self):
        self.box.get_cut_sensor_state = lambda: True
        self.box._cut_extruder_jog = mock.Mock()
        zone = mock.Mock()
        seen = []

        def move(**kwargs):
            seen.append(self.stored_cut())
            if len(seen) == 2:
                raise RuntimeError("MCU shutdown")

        zone.service_move.side_effect = move
        with self.assertRaisesRegex(RuntimeError, "MCU shutdown"):
            self.box._cut_strokes(mock.Mock(), zone)
        # Saved before the stroke, but not for the approach.
        self.assertEqual(seen, [False, True])

    def stored_cut(self):
        """What a restarted Klipper would read."""
        if not os.path.exists(self.box.store.path):
            return False
        with open(self.box.store.path) as stream:
            return json.load(stream)["runtime"].get("cut_unfinished", False)

    def test_interrupted_cut_outlives_a_restart(self):
        self.interrupt_cut()
        self.box.read_live_state()
        self.assertTrue(self.stored_cut())
        self.assertTrue(self.box.get_status(0.0)["cut_unfinished"])
        # The printhead sensor clears it, also if that happened while off.
        self.bus.sensor = False
        self.box.read_live_state()
        self.assertFalse(self.stored_cut())
        self.assertFalse(self.box.get_status(0.0)["cut_unfinished"])

    def test_unload_does_not_cut_twice(self):
        self.interrupt_cut()
        self.box.cut_x = -7.0
        self.bus.unload_requests.clear()
        self.scripts.clear()
        handler, = [call.args[1] for call
                    in self.printer.gcode.register_command.mock_calls
                    if call.args[:1] == ("BOX_UNLOAD",)]
        gcode = self.printer.gcode
        gcode.error = CommandError
        with self.assertRaisesRegex(CommandError, "BOX_RELEASE"):
            handler(GCodeCommand(gcode, "BOX_UNLOAD", "BOX_UNLOAD", {}, False))
        # Nothing heated or moved.
        self.assertEqual([s for s in self.scripts
                          if not s.startswith("SET_FILAMENT_SENSOR")],
                         ["M104 S0"])
        self.assertEqual(self.bus.unload_requests, [])
        self.assertTrue(self.stored_cut())

    def test_a_retry_of_the_same_change_may_cut_again(self):
        self.box.cut_unfinished = True
        self.box.cut_x = -7.0
        live = self.box.read_live_state()
        for retracted, refused in ((None, True), (0, False)):
            request = ChangeRequest(
                target=1, source=0, flush=False, print_context=False,
                retracted_source=retracted)
            stop = mock.Mock(side_effect=RuntimeError("heating"))
            with self.subTest(retracted=retracted), mock.patch.object(
                    self.engine, "_start_heat_home_and_wait", stop):
                with self.assertRaisesRegex(
                        RuntimeError,
                        "didn't finish" if refused else "heating"):
                    self.engine._unload_physical(
                        None, request, live, self.box.fault_generation)

    def test_unsaved_cut_state_does_not_stop_the_cut(self):
        with mock.patch.object(
                self.box.store, "save", side_effect=OSError("disk full")):
            self.box.cut_unfinished = True
        self.assertTrue(self.box.cut_unfinished)

    def test_refused_while_printing(self):
        self.printer.objects["print_stats"].state = "printing"
        with self.assertRaisesRegex(CommandError, "Pause the print"):
            self.release()
        self.assertEqual(self.scripts, [])

    def test_paused_print_needs_a_slot_before_resume(self):
        self.printer.objects["print_stats"].state = "paused"
        self.printer.objects["pause_resume"].is_paused = True
        self.release()
        command = mock.Mock(error=RuntimeError)
        with self.assertRaisesRegex(RuntimeError, "Load a slot, then resume"):
            self.engine.resume_check(command, retry=True)
        self.assertEqual(self.engine.pause_resume_temperature(), 220.0)

    def test_api_request_reports_and_cancels(self):
        self.printer.gcode.get_mutex.return_value = api.Mutex()
        self.api = self.box.api
        self.callbacks = self.printer.reactor.callbacks
        self.callbacks.clear()
        run = lambda: api.CFSAPITests.run_request(
            self, api.CFSAPITests.request(self, "release", "loaded"))
        self.assertIn("release", self.api.info()["capabilities"]["operations"])
        result = run()
        self.assertEqual(result["state"], "succeeded")
        self.assertIn("at the printhead", result["result"]["message"])
        self.assertFalse(result["result"]["pull_by_hand"])

        with self.assertRaisesRegex(Exception, "cfs_only"):
            self.api.submit({
                "api_version": 1, "operation": "unload", "slot": "loaded",
                "request_id": self.api.info()["next_request_id"],
                "topology": self.api.info()["topology"], "cfs_only": True})

        def cancel():
            self.api.cancel({"api_version": 1,
                             "request_id": self.api.active})

        self.bus.path_present = True
        self.bus.clears_after = None
        self.bus.unload_requests.clear()
        self.bus.on_pull = cancel
        self.assertEqual(run()["state"], "cancelled")
        self.assertEqual(len(self.bus.unload_requests), 1)
        self.assertEqual(self.bus.error, 0)
        self.assert_cooled()

        self.bus.on_pull = lambda: None
        self.box._transport_disconnect()
        self.assertEqual(run()["state"], "succeeded")


class LegacyReleaseTests(ReleaseTests):
    """The same behavior from firmware 113, which names the lane."""

    legacy = True

    def test_pull_names_the_lane(self):
        self.release()
        self.assertEqual(self.bus.unload_requests, [b"\x01\x00"] * 3)


if __name__ == "__main__":
    unittest.main()

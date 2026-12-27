# Staged 113 manual feed and release with a simulated controller.
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from unittest import mock

from extruder_follower import follow_extruder
import test_cfs_pipeline as pipeline


class LegacyController(pipeline.LoadController):
    def __init__(self):
        super().__init__()
        self.short_status.add(1)
        self.version = b"113"
        self.commands = []
        self.slot = 0
        self.inlet = 15
        self.hub = 0
        self.buffer = 2
        self.legacy_state = 0
        self.return_events = []
        self.events = []
        self.release = True
        self.skip_return = False
        self.lose_feed = False

    def get_status(self, now):
        return dict(connected=True, connects=1, request_worker_alive=True,
                    blocked_cfs_masks=[], timeouts=0, crc_errors=0,
                    unmatched=0, stale_dropped=0)

    def cmd_send_data_with_response(self, request, timeout):
        op, data = request[3], bytes(request[4:])
        self.commands.append((op, data))
        reply = lambda value: pipeline.build_485_frame(1, op, value)
        if op == 0x14:
            return reply(self.version + b"0" * 19)
        if op == 8:
            return reply(bytes([self.hub if data[0] else self.inlet]))
        if op == 5:
            return reply(bytes([self.buffer]))
        if op == 10:
            flags = self.events.pop(0) if self.events else 0
            return reply(bytes([24, 29, flags, self.legacy_state]))
        if op == 16 and data[1] == 4 and self.lose_feed:
            return None
        if op == 16 and data[1] == 5:
            self.hub = data[0]
            self.buffer = 1
        if op == 17:
            if data[1] == 0 and self.release:
                self.sensor = False
            if data[1] == 1 and not self.skip_return:
                self.hub = 0
                self.events = list(self.return_events)
                self.buffer = 2
            return reply(b'')
        return super().cmd_send_data_with_response(request, timeout)


class LegacyTests(unittest.TestCase):
    def setUp(self):
        pipeline.CFSPipelineTests.setUp(self)
        del self.box.read_live_state
        self.printer.objects['homing'] = None
        self.printer.objects['toolhead'] = mock.Mock()
        self.box.gcode.run_script_from_command = mock.Mock()
        follow_extruder(self.printer.objects['toolhead'], self.box.gcode)
        self.bus = LegacyController()
        self.box.serial = self.bus
        self.box.drivers[1] = pipeline.protocol.BoxDriver(self.bus, 1)
        self.box.get_filament_sensor_state = lambda: (self.bus.sensor, None)
        name = 'filament_switch_sensor filament_sensor'
        self.printer.objects[name].get_status = lambda now: dict(
            filament_detected=self.bus.sensor)
        self.box._extruder_can_move = lambda: True
        self.box.read_live_state(strict=False)
        self.cmd = mock.Mock(error=RuntimeError)
        self.cmd.get_int.return_value = 0

    def tearDown(self):
        self.assertNotIn(13, [op for op, _ in self.bus.commands])
        self.assertNotIn(True, self.bus.tracking_requests)
        self.assertFalse(self.box.drivers[1].reader_ready)

    def test_load_then_unload(self):
        for slot in range(4):
            self.bus.commands.clear()
            self.cmd.get_int.return_value = slot
            self.box.cmd_legacy_check(self.cmd)
            self.assertFalse(self.bus.stages)
            self.box.cmd_legacy_load(self.cmd)
            self.assertEqual(self.bus.stages, [0, 4, 5, 6])
            self.bus.stages.clear()
            self.assertEqual(self.bus.hub, 1 << slot)
            self.assertTrue(self.bus.sensor)
            self.box.cmd_legacy_unload(self.cmd)
            self.assertFalse(self.bus.sensor)
            self.assertEqual(self.bus.hub, 0)
            self.assertFalse(self.box.hotend_feed_pending(slot))
            pulls = [d for op, d in self.bus.commands if op == 17]
            self.assertEqual([bytes([1 << slot, i]) for i in (0, 0, 1)],
                             pulls)

    def test_missing_conditions(self):
        for key, value in (("version", b"122"), ("version", b"11"),
                           ("inlet", 14), ("hub", 2), ("hub", 3),
                           ("buffer", 3), ("buffer", 1), ("sensor", True),
                           ("sensor", None),
                           ("legacy_state", 1)):
            with mock.patch.object(self.bus, key, value):
                with self.assertRaises(RuntimeError):
                    self.box.cmd_legacy_load(self.cmd)
        self.assertFalse(self.bus.stages)
        self.assertFalse(self.bus.tracking_requests)

    def test_prevent_mismatched_or_cold_retract(self):
        self.box.cmd_legacy_load(self.cmd)
        self.cmd.get_int.return_value = 1
        with self.assertRaises(RuntimeError):
            self.box.cmd_legacy_unload(self.cmd)
        self.cmd.get_int.return_value = 0
        self.box._extruder_can_move = lambda: False
        with self.assertRaisesRegex(RuntimeError, "Heat"):
            self.box.cmd_legacy_unload(self.cmd)
        self.assertFalse(any(op == 17 for op, _ in self.bus.commands))

    def test_no_pull_before_printhead_clear(self):
        self.box.cmd_legacy_load(self.cmd)
        self.bus.release = False
        with self.assertRaisesRegex(RuntimeError, "still occupied"):
            self.box.cmd_legacy_unload(self.cmd)
        self.assertNotIn((17, bytes([1, 1])), self.bus.commands)

    def test_missing_feed_ack(self):
        self.bus.lose_feed = True
        with self.assertRaisesRegex(RuntimeError, "acknowledgement"):
            self.box.cmd_legacy_load(self.cmd)
        self.assertEqual(self.bus.stages, [0, 6])
        self.assertIsNone(self.box.legacy_loaded)

    def test_no_false_release(self):
        self.box.cmd_legacy_load(self.cmd)
        self.bus.skip_return = True
        with self.assertRaisesRegex(RuntimeError, "disagree"):
            self.box.cmd_legacy_unload(self.cmd)
        self.assertTrue(self.box.hotend_feed_pending(0))

    def test_return_partial(self):
        self.bus.hub = 1
        self.box.mark_hotend_feed_pending(0)
        self.box.cmd_legacy_return(self.cmd)
        self.assertEqual(self.bus.hub, 0)
        self.assertFalse(self.box.hotend_feed_pending(0))
        self.assertEqual([data for op, data in self.bus.commands if op == 17],
                         [bytes([1, 1])])
        self.assertFalse(self.bus.stages)
        self.box.gcode.run_script_from_command.assert_not_called()

    def _ungripped(self, slot=0):
        self.cmd.get_int.side_effect = lambda key, *a, **kw: (
            1 if key == "UNGRIPPED" else slot)
        self.bus.hub, self.bus.sensor, self.bus.buffer = 1 << slot, True, 0
        self.box.mark_hotend_feed_pending(slot)

    def test_return_ungripped_tip(self):
        self._ungripped()
        send = self.bus.cmd_send_data_with_response

        def pull(request, timeout):
            if request[3] == 17:
                self.bus.sensor = False
            return send(request, timeout)

        self.bus.cmd_send_data_with_response = pull
        self.box.cmd_legacy_return(self.cmd)
        self.assertEqual([d for op, d in self.bus.commands if op == 17],
                         [bytes([1, 1])])
        self.assertFalse(self.box.hotend_feed_pending(0))
        self.assertFalse(self.bus.stages)
        self.assertEqual(
            [c.args[0][:19] for c in
             self.box.gcode.run_script_from_command.call_args_list],
            ["SET_FILAMENT_SENSOR"] * 2)

    def test_ungripped_return_reports_tip_left_behind(self):
        # The hub clears but the switch stays on: a piece is still inside.
        self._ungripped()
        with self.assertRaisesRegex(RuntimeError, "disagree"):
            self.box.cmd_legacy_return(self.cmd)
        self.assertTrue(self.box.hotend_feed_pending(0))
        self.assertEqual([d for op, d in self.bus.commands if op == 17],
                         [bytes([1, 1])])
        with self.assertRaisesRegex(RuntimeError, "fresh controller"):
            self.box.cmd_legacy_return(self.cmd)

    def test_ungripped_return_still_checks_the_lane(self):
        self._ungripped()
        for key, value in (("hub", 0), ("hub", 2), ("inlet", 14),
                           ("sensor", False), ("hub", 3), ("buffer", 1)):
            with mock.patch.object(self.bus, key, value):
                with self.assertRaises(RuntimeError):
                    self.box.cmd_legacy_return(self.cmd)
        self.assertFalse(any(op in (4, 16, 17) for op, _ in self.bus.commands))

    def test_reject_uncertain_return(self):
        self.bus.hub = 1
        with self.assertRaises(RuntimeError):
            self.box.cmd_legacy_return(self.cmd)
        self.box.mark_hotend_feed_pending(0)
        for key, value in (("hub", 0), ("hub", 2), ("inlet", 14),
                           ("sensor", True), ("hub", 3), ("buffer", 1)):
            with mock.patch.object(self.bus, key, value):
                with self.assertRaises(RuntimeError):
                    self.box.cmd_legacy_return(self.cmd)
        self.assertFalse(any(op in (4, 16, 17) for op, _ in self.bus.commands))

    def test_stall_does_not_refill_buffer(self):
        send = self.bus.cmd_send_data_with_response

        def stall(request, timeout):
            if request[3] == 16 and request[5] == 5:
                self.bus.stages.append(5)
                return pipeline.build_485_frame(
                    1, 16, bytes(4), header_byte=12)
            return send(request, timeout)

        self.bus.cmd_send_data_with_response = stall
        with self.assertRaises(RuntimeError):
            self.box.cmd_legacy_load(self.cmd)
        self.assertEqual(self.bus.stages, [0, 4, 5])

    def test_transient_after_pull_never_repeats_motor_command(self):
        self.bus.hub = 1
        self.bus.return_events = [1]
        self.box.mark_hotend_feed_pending(0)
        self.box.cmd_legacy_return(self.cmd)
        self.assertFalse(self.box.hotend_feed_pending(0))
        self.assertEqual([d for op, d in self.bus.commands if op == 17],
                         [bytes([1, 1])])

    def test_escalation_or_repeated_events_block_verification(self):
        self.box.mark_hotend_feed_pending(0)
        self.cmd.get_int.side_effect = lambda key, *a, **kw: int(
            key == "TUBE_CLEAR")
        for events in ([129], [1, 1, 1, 1]):
            self.bus.events = list(events)
            with self.assertRaises(RuntimeError):
                self.box.cmd_legacy_verify_return(self.cmd)
            self.assertTrue(self.box.hotend_feed_pending(0))
        self.assertFalse(any(op in (4, 16, 17) for op, _ in self.bus.commands))

    def test_delayed_confirmation_reads_only(self):
        self.box.mark_hotend_feed_pending(0)
        self.box.legacy_attempted = True
        with self.assertRaises(RuntimeError):
            self.box.cmd_legacy_verify_return(self.cmd)
        self.cmd.get_int.side_effect = lambda key, *a, **kw: int(
            key == "TUBE_CLEAR")
        self.bus.hub = 1
        with self.assertRaises(RuntimeError):
            self.box.cmd_legacy_verify_return(self.cmd)
        self.bus.hub = 0
        self.box.cmd_legacy_verify_return(self.cmd)
        self.assertFalse(self.box.hotend_feed_pending(0))
        self.assertFalse(any(op in (4, 16, 17) for op, _ in self.bus.commands))

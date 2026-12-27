# Read-only CFS hub diagnostics on a simulated serial bus.
# This file may be distributed under the terms of the GNU GPLv3 license.
from contextlib import nullcontext
import unittest
from unittest import mock

import test_cfs_pipeline as pipeline

protocol = pipeline.protocol


class HubBus:
    def __init__(self):
        self.requests = []
        self.replies = []
        self.after_read = lambda: None
        self.blocked = False
        self.connects = 1

    def get_status(self, eventtime):
        return dict(connected=True, connects=self.connects)

    def request_session(self):
        return nullcontext(self)

    def cfs_mask_blocked(self, address):
        return self.blocked

    def cmd_send_data_with_response(self, request, timeout):
        self.requests.append(bytes(request))
        value = self.replies.pop(0)
        self.after_read()
        if value is None:
            return None
        return pipeline.build_485_frame(1, 8, bytes([value]))


class HubTests(unittest.TestCase):
    def setUp(self):
        pipeline.CFSPipelineTests.setUp(self)
        del self.box.read_live_state
        self.printer.objects["homing"] = None
        self.controller.short_status.add(1)
        self.box.read_live_state(strict=False)
        self.bus = HubBus()
        self.driver = protocol.BoxDriver(self.bus, 1)
        self.box.drivers = {1: self.driver}
        self.box.serial = self.bus
        self.cmd = mock.Mock(error=RuntimeError)

    def tearDown(self):
        for request in self.bus.requests:
            self.assertEqual(request, bytes((1, 4, 255, 8, 1)))
        self.assertFalse(self.driver.reader_ready)
        self.assertFalse(self.driver.scan_ready)

    def test_mask_is_diagnostic_only(self):
        original = self.box.snapshot
        for mask, text in ((0, "none"), (1, "A"), (2, "B"), (4, "C"),
                           (8, "D"), (5, "conflict")):
            self.bus.replies = [mask, mask]
            self.box.cmd_query_hub(self.cmd)
            message = self.cmd.respond_info.call_args.args[0]
            self.assertIn("hub=0x%02x lane=%s" % (mask, text), message)
            self.assertFalse(self.bus.replies)
        self.assertIs(self.box.snapshot, original)
        self.assertFalse(original.data_ready)
        self.assertIsNone(original.loaded_slot)
        self.assertEqual(self.box.unsupported_status, {1})
        self.assertIsNone(self.box.path_owner)

    def test_no_result_for_unstable_or_missing_read(self):
        for replies in ([0, 2], [None], [1, None], [16]):
            self.bus.replies = list(replies)
            with self.assertRaises(RuntimeError):
                self.box.cmd_query_hub(self.cmd)
        self.cmd.respond_info.assert_not_called()

    def test_no_read_on_blocked_or_unsupported_context(self):
        for obj, key, value in (
            (self.bus, "blocked", True),
            (self.bus, "cfs_mask_blocked", None),
            (self.box, "operation_depth", 1),
            (self.box, "unsupported_status", set()),
            (self.box, "drivers", {1: self.driver, 2: object()}),
            (self.box, "box_ids", {}),
            (self.box, "box_misses", {1: 1}),
            (self.printer.objects["print_stats"], "state", "paused"),
        ):
            with mock.patch.object(obj, key, value):
                with self.assertRaises(RuntimeError):
                    self.box.cmd_query_hub(self.cmd)
        self.assertFalse(self.bus.requests)

    def test_context_change_aborts_before_second_read(self):
        self.bus.replies = [1]
        self.bus.after_read = lambda: self.box.box_ids.clear()
        with self.assertRaises(RuntimeError):
            self.box.cmd_query_hub(self.cmd)
        self.assertEqual(len(self.bus.requests), 1)
        self.cmd.respond_info.assert_not_called()

    def test_reopened_serial_port_invalidates_sample(self):
        self.bus.replies = [4]
        self.bus.after_read = lambda: setattr(self.bus, "connects", 2)
        with self.assertRaisesRegex(RuntimeError, "state changed"):
            self.box.cmd_query_hub(self.cmd)
        self.assertEqual(len(self.bus.requests), 1)
        self.cmd.respond_info.assert_not_called()

    def test_nozzle_change_discards_read(self):
        self.bus.replies = [1]
        self.bus.after_read = lambda: setattr(self.controller, "sensor", True)
        with self.assertRaises(RuntimeError):
            self.box.cmd_query_hub(self.cmd)
        self.assertEqual(len(self.bus.requests), 1)
        self.cmd.respond_info.assert_not_called()

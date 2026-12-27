"""CFS reader settings and scans must wait for a usable controller status."""
import unittest
from unittest import mock

import test_cfs_pipeline as pipeline
from extras import box, box_protocol as protocol
from extras.serial_485 import build_485_frame


class StartupTests(unittest.TestCase):
    def setUp(self):
        pipeline.CFSPipelineTests.setUp(self)
        del self.box.read_live_state
        self.commands = []
        self.states = {}
        self.box.drivers = {}
        self.box.box_ids = {}
        self.box.drivers_ready = False
        self.controller.cmd_send_data_with_response = self.exchange
        self.printer.objects['serial_485 serial485'] = self.controller
        self.box.store.set_setting('rfid_startup_reading_enabled', True)

    def exchange(self, request, timeout):
        addr, command, data = request[0], request[3], bytes(request[4:])
        self.commands.append((addr, command, data))
        if command == protocol.AUTO_QUERY:
            if addr not in self.states:
                return None
            payload = bytes([1, 0]) + bytes([addr]) * 12
        elif command == protocol.AUTO_DISCOVER:
            return None
        elif command == protocol.CMD_BOX_STATE:
            return self.states[addr]
        elif command == protocol.CMD_SLOT_MASK:
            payload = bytes([1 if data == bytes([0]) else 0])
        elif command == protocol.CMD_BUFFER:
            payload = bytes([2])
        elif command == protocol.CMD_RFID_RECORDS:
            payload = b'A:none;'
        elif command == protocol.CMD_RFID_CONTROL:
            payload = b''
        else:
            raise AssertionError(command)
        return build_485_frame(addr, command, payload)

    def writes(self, addr=1):
        return [data for unit, cmd, data in self.commands
                if unit == addr and cmd == protocol.CMD_RFID_CONTROL]

    def normal(self, address=1, lane=0):
        return build_485_frame(address, 10, [27, 42, 0, 0, lane, 1])

    def test_normal_status_precedes_policy_and_scan(self):
        self.states[1] = self.normal()
        self.box._enumerate(0.)
        ops = [cmd for unit, cmd, data in self.commands if unit == 1]
        self.assertLess(ops.index(10), ops.index(13))
        self.assertEqual(self.writes(), [bytes([0, 0]), bytes([1, 2])])

    def test_mixed_units_and_failed_status_block_startup_scan(self):
        for reply in (None, build_485_frame(1, 10, [27, 42, 0, 0]),
                      build_485_frame(1, 10, [0, 1, 2, 3], 0x30),
                      build_485_frame(1, 10, [], 2),
                      self.normal()[:-1] + bytes([0])):
            with self.subTest(reply=reply):
                self.commands.clear()
                self.states = {1: reply, 2: self.normal(2)}
                self.box._enumerate(0.)
                self.assertEqual(self.writes(), [])
                self.assertEqual(self.writes(2), [])

    def test_nonempty_path_blocks_scan_even_when_hub_query_says_clear(self):
        self.states[1] = self.normal(lane=1)
        self.box._enumerate(0.)
        self.assertNotIn(bytes([1, 2]), self.writes())

    def test_reconnect_does_not_reuse_old_eligibility(self):
        self.states[1] = self.normal()
        self.box._enumerate(0.)
        self.commands.clear()
        self.states[1] = build_485_frame(1, 10, [27, 42, 0, 0])
        self.box._box_reconnected(1)
        self.box.read_live_state(strict=False)
        with self.assertRaises(box.BoxError):
            self.box.cmd_rfid_insert(mock.Mock(get_int=lambda *a, **k: 1))
        self.assertEqual(self.writes(), [])
        self.states[1] = self.normal()
        self.box._poll(15.)
        self.assertEqual(self.writes(), [bytes([0, 0])])

    def test_slot_event_drained_before_authorizing_reader(self):
        self.states[1] = self.normal()
        driver = self.box
        status = iter([build_485_frame(1, 10, [0, 1, 0, 0], 0x30),
                       self.normal()])

        def exchange(request, timeout):
            if request[3] == 10:
                self.commands.append((1, 10, b''))
                return next(status)
            return self.exchange(request, timeout)

        self.controller.cmd_send_data_with_response = exchange
        with mock.patch.object(driver, '_handle_slot_events') as events:
            driver._enumerate(0.)
        events.assert_called_once_with(1, (0, 1, 0, 0))
        ops = [op for unit, op, data in self.commands if unit == 1]
        self.assertEqual(ops[:ops.index(13)].count(10), 2)
        self.assertEqual(self.writes(), [bytes([0, 0]), bytes([1, 2])])

    def test_sensor_fault_blocks_use_despite_valid_normal_status(self):
        self.states[1] = self.normal()
        self.controller.cfs_mask_blocked = lambda addr: False
        self.box._enumerate(0.)
        self.box.read_live_state()
        self.commands.clear()
        self.controller.cfs_mask_blocked = lambda addr: True
        self.box.next_idle_snapshot = 20.
        self.box._poll(2.)
        self.assertFalse(self.box.snapshot.data_ready)
        self.assertIsNone(self.box.snapshot.loaded_slot)
        status = self.box.get_status(0.)['boxes'][0]
        self.assertEqual(status['fault']['status'], 'SENSOR_REPLY_UNCERTAIN')
        with self.assertRaisesRegex(box.BoxError, 'sensor reply uncertain'):
            self.box.physical_load(0)
        self.assertFalse(self.writes())
        self.assertFalse(any(cmd in (4, 16, 17)
                             for _, cmd, _ in self.commands))

    def during_status(self, action):
        """Run action once, while a status query waits for its reply."""
        pending = [action]

        def exchange(request, timeout):
            if request[3] == protocol.CMD_BOX_STATE and pending:
                pending.pop()()
            return self.exchange(request, timeout)

        self.controller.cmd_send_data_with_response = exchange

    def new_fault(self):
        self.box.fault_generation += 1

    def test_fault_during_startup_read_leaves_setup_to_the_poll(self):
        self.states[1] = self.normal()
        self.during_status(self.new_fault)
        self.box._enumerate(0.)
        self.assertTrue(self.box.drivers_ready)
        self.assertEqual(self.writes(), [])
        self.box._poll(15.)
        self.assertEqual(self.writes(), [bytes([0, 0])])

    def test_only_discovery_reads_before_the_drivers_are_ready(self):
        self.states[1] = self.normal()
        self.box._enumerate(0.)
        self.commands.clear()
        self.box.drivers_ready = False
        with self.assertRaises(box.StaleBoxRead):
            self.box.read_live_state()
        self.assertEqual(self.commands, [])

    def test_stale_short_status_changes_nothing(self):
        self.states[1] = self.normal()
        self.box._enumerate(0.)
        before = self.box.snapshot

        def short_status(*args):
            self.new_fault()
            raise protocol.UnsupportedBoxStatus()

        with mock.patch.object(
                self.box, '_query_box_snapshot', short_status), \
                self.assertRaises(box.StaleBoxRead):
            self.box.read_live_state(strict=False)
        self.assertEqual(self.box.unsupported_status, set())
        self.assertIs(self.box.snapshot, before)

    def test_unknown_path_releases_no_other_unit(self):
        self.states[1] = self.normal()
        self.box._enumerate(0.)
        with mock.patch.object(self.box, '_release_unused_boxes') as release:
            self.box._poll(15.)
            release.assert_called_once_with()
            self.states[1] = build_485_frame(1, 10, [27, 42, 0, 0])
            self.box._poll(30.)
            release.assert_called_once_with()

    def test_poll_ends_if_the_path_changes_during_reader_setup(self):
        self.states[1] = self.normal()
        self.box._enumerate(0.)
        self.box._pending_reader_policy.add(1)

        def setup(address, driver):
            self.box.snapshot = box.BoxSnapshot(loaded_slot=None)

        with mock.patch.object(self.box, '_initialize_box_rfid', setup), \
                mock.patch.object(self.box, '_release_unused_boxes') as rest:
            self.assertEqual(self.box._poll(15.), 15.25)
        rest.assert_not_called()

    def test_reconnected_unit_reports_no_path_until_read(self):
        self.states[1] = self.normal(lane=1)
        self.box._enumerate(0.)
        self.box.read_live_state(strict=False)
        self.assertTrue(self.box.snapshot.data_ready)
        self.box._box_reconnected(1)
        self.assertFalse(self.box.snapshot.data_ready)
        self.assertIsNone(self.box.snapshot.loaded_slot)

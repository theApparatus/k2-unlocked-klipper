# Supervised 113 release tests. All hardware is simulated.
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from unittest import mock

import test_cfs_legacy as legacy


class HotTests(unittest.TestCase):
    def setUp(self):
        legacy.LegacyTests.setUp(self)
        self.box.cmd_legacy_load(self.cmd)
        self.cmd.get_int.side_effect = lambda k, *a, **kw: int(
            k == "NONE")
        self.box.cut_x = -7.8
        self.box.move_to_wastebin = mock.Mock()
        self.bus.commands.clear()
        self.bus.tracking_requests.clear()
        self.bus.stages.clear()
        self.bus.buffer = 1
        self.level = 40.
        self.delay = 0
        self.bus.encoder = -990.
        # The head sensor can remain asserted through buffer-only assists.
        self.bus.release = False
        self.bus.legacy_state = 0
        self.forward = -1.
        self.reverse = 1.
        self.assists = 0
        self.release_after = 2
        self.refill = True
        self.drawn = True
        self.polls = 20
        self.edges = True
        self.trace = []
        self.send = self.bus.cmd_send_data_with_response
        self.bus.cmd_send_data_with_response = self.exchange
        self.box._legacy_hot = mock.Mock(return_value=True)
        self.box.cut_sensor_state = True
        self.box.cut_filament = mock.Mock(side_effect=self.cut)
        self.box.change_engine._relative_extrude = mock.Mock(
            side_effect=self.extrude)

    def tearDown(self):
        self.assertFalse(self.bus.tracking, self.trace)
        self.assertNotIn(13, [op for op, _ in self.bus.commands])
        self.assertFalse(set(self.bus.stages) - {7}, self.trace)
        self.assertFalse(self.box.drivers[1].reader_ready)

    def exchange(self, request, timeout):
        op, payload = request[3], bytes(request[4:])
        if op == 4:
            enabled = payload == bytes((1, 0))
            self.assertIn(payload, (bytes((1, 0)), bytes((0, 1))))
            self.trace.append("print" if enabled else "idle")
            self.bus.legacy_state = 2 if enabled else 0
        if op == 5 and self.bus.tracking and self.bus.buffer == 2:
            # The hub runs only from free, and takes several polls to fill.
            self.delay -= 1
            if self.refill and self.delay <= 0:
                self.bus.encoder += self.forward * (40. - self.level)
                self.level, self.bus.buffer = 40., 1
        if op == 16:
            self.assertEqual(payload, bytes((1, 7, 3)))
            self.assertFalse(self.bus.tracking)
            self.trace.append("push")
        if op == 17:
            self.assertIn(payload, (bytes((1, 0)), bytes((1, 1))))
            if payload[1] == 0:
                self.trace.append("buffer")
                if self.bus.buffer != 2:
                    self.bus.encoder += 10. * self.reverse
                self.bus.buffer = 2
            else:
                self.trace.append("pull")
                self.bus.sensor = False
                self.bus.encoder += 990.
        return self.send(request, timeout)

    def extrude(self, name, distance, speed):
        self.assertGreater(speed, 0.)
        self.trace.append(distance)
        if distance > 0:
            if self.drawn:
                self.level = max(0., self.level - distance)
            self.bus.buffer = (1 if self.level >= 40. else
                               2 if self.level < 5. else 0)
            self.delay = self.polls
        else:
            self.assertFalse(self.bus.tracking)
            # Slack is taken up on the next BUFFER exchange until the
            # simulated gear release. The head switch is independent.
            self.assists += 1
            self.bus.buffer = 0 if self.assists <= self.release_after else 2

    def cut(self, *args, **kwargs):
        self.trace.append("cut")
        self.box.cut_strikes_made = self.box.cut_strikes
        for _ in range(self.box.cut_strikes - (not self.edges)):
            self.box._cut_sensor_callback(self.box.reactor.monotonic(), False)
            self.box._cut_sensor_callback(self.box.reactor.monotonic(), True)
        return True

    def prime(self):
        self.box.cmd_legacy_prime(self.cmd)

    def release(self):
        self.box.cmd_legacy_release(self.cmd)

    def test_prime_and_release(self):
        self.prime()
        self.box._legacy_hot.assert_called()
        self.assertEqual(self.trace.count("print"), 1)
        self.assertEqual(self.trace[-1], "idle")
        moves = [x for x in self.trace if isinstance(x, (int, float))]
        self.assertTrue(moves and all(x > 0 for x in moves))
        self.assertEqual(self.trace[:3], [9., "push", "print"])
        self.assertFalse(self.bus.tracking)
        self.trace.clear()
        self.release()
        self.assertEqual(self.trace.count("cut"), 1)
        actions = [x for x in self.trace if x in ("cut", "buffer", -10.)]
        self.assertEqual(actions, ["cut"] + ["buffer", -10.] * 3 + ["buffer"])

    def test_no_duplicate_prime(self):
        self.prime()
        with self.assertRaises(RuntimeError):
            self.prime()
        self.assertEqual(self.trace.count("print"), 1)

    def test_middle_buffer_is_enough_to_start(self):
        self.level, self.bus.buffer = 20., 0
        self.prime()

    def test_no_refill_stops_and_can_still_be_released(self):
        self.refill = False
        with self.assertRaisesRegex(RuntimeError, "did not refill"):
            self.prime()
        self.assertEqual(self.trace[-1], "idle")
        self.refill = True
        self.release()
        self.assertFalse(self.box.hotend_feed_pending(0))

    def test_extruder_not_drawing(self):
        self.drawn = False
        with self.assertRaisesRegex(RuntimeError, "did not draw"):
            self.prime()
        self.assertNotIn("print", self.trace)
        self.assertEqual(self.trace.count("push"), 2)

    def test_already_clear_of_the_gears(self):
        self.prime()
        self.release_after = 0
        self.release()
        self.assertEqual(self.trace.count(-10.), 3)

    def test_sensor_stuck_after_pull(self):
        self.prime()
        self.bus.skip_return = True
        with self.assertRaises(RuntimeError):
            self.release()
        self.assertEqual(self.trace.count("pull"), 1)
        self.assertTrue(self.box.hotend_feed_pending(0))

    def test_release_requires_prime(self):
        with self.assertRaises(RuntimeError):
            self.release()
        self.assertEqual(self.trace, [])

    def test_heat_or_park_refusal(self):
        self.box._legacy_hot.side_effect = legacy.pipeline.box.BoxError("cold")
        with self.assertRaises(RuntimeError):
            self.prime()
        self.assertEqual(self.trace, [])

    def test_wrong_feed_direction(self):
        self.forward = 1.
        with self.assertRaises(RuntimeError):
            self.prime()
        self.assertEqual(self.trace[-1], "idle")

    def test_no_return_on_missing_cut_edge(self):
        self.prime()
        self.edges = False
        with self.assertRaises(RuntimeError):
            self.release()
        self.assertNotIn("pull", self.trace)

    def test_two_edges_are_required_for_every_strike(self):
        for edges in (False, True):
            with self.subTest(edges=edges):
                self.trace.clear()
                self.prime()
                self.edges = edges
                self.cmd.get_int.side_effect = lambda k, *a, **kw: (
                    3 if k == "STRIKES" else int(k == "NONE"))
                if edges:
                    self.release()
                    self.assertIn("pull", self.trace)
                else:
                    with self.assertRaisesRegex(
                            RuntimeError, "Cut and return not verified"):
                        self.release()
                    self.assertNotIn("pull", self.trace)
                self.assertEqual(self.box.cut_strikes, 1)
                self.box.legacy_attempted = False
                self.box.legacy_primed = None

    def test_wrong_retract_direction(self):
        self.prime()
        self.reverse = -1.
        with self.assertRaises(RuntimeError):
            self.release()
        self.assertNotIn("pull", self.trace)

    def test_still_gripped_after_all_assists(self):
        self.prime()
        self.release_after = 6
        with self.assertRaises(RuntimeError):
            self.release()
        self.assertNotIn("pull", self.trace)

    def test_fresh_process_with_pending_slot(self):
        self.box.legacy_loaded = None
        self.box.legacy_attempted = False
        self.prime()
        self.assertEqual(self.trace.count("print"), 1)
        self.assertEqual(self.trace[-1], "idle")

    def test_unverified_hub(self):
        self.bus.hub = 2
        with self.assertRaises(RuntimeError):
            self.prime()
        self.assertEqual(self.trace, [])

    def test_tracking_cleanup_on_extruder_error(self):
        def fail(name, distance, speed):
            if self.bus.tracking:
                raise RuntimeError("simulated motion error")
            self.extrude(name, distance, speed)

        self.box.change_engine._relative_extrude.side_effect = fail
        with self.assertRaises(RuntimeError):
            self.prime()
        self.assertEqual(self.trace[-1], "idle")


if __name__ == "__main__":
    unittest.main()

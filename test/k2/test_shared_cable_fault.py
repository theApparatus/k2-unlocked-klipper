# A flooded or dead CFS and motor cable, simulated at full line rate.
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import random
import sys
import time
from types import SimpleNamespace
import unittest
from unittest import mock

import test_motor_control as host
from extras import motor_control as motor, serial_485

BYTES_PER_SECOND = 230400 / 10
# One device sending the same reply over and over, back to back.
REPEATED = serial_485.build_485_frame(0x22, 0x00, bytes(4)) * 500
GARBAGE = random.Random(485).randbytes(5000)
POSITION = [120., 130., 14., 7.]


class Line:
    """The serial device: motors answer unless the line is unusable."""

    def __init__(self, firmware):
        self.firmware = firmware
        self.noise = None       # bytes repeated at full line rate
        self.dead = False
        self.until = None       # when the fault clears by itself
        self.pending = bytearray()
        self.last = time.monotonic()
        self.sent = 0

    def _broken(self):
        if self.until is not None and time.monotonic() >= self.until:
            self.noise, self.dead, self.until = None, False, None
        return self.dead or self.noise is not None

    def write(self, wire):
        if self._broken():
            pass
        elif wire[1] <= 4:
            self.pending += serial_485.build_485_frame(wire[1], wire[4])
        else:
            self.pending += self.firmware.reply(wire[1:-1]) or b""
        return len(wire)

    @property
    def in_waiting(self):
        return 4096

    def read(self, count):
        time.sleep(.001)
        now, last, self.last = time.monotonic(), self.last, time.monotonic()
        if self._broken() and self.noise is not None:
            size = int((now - last) * BYTES_PER_SECOND)
            start = self.sent % len(self.noise)
            self.sent += size
            return (self.noise * 2)[start:start + size]
        data = bytes(self.pending[:count])
        del self.pending[:count]
        return data

    def flush(self):
        pass

    reset_input_buffer = reset_output_buffer = close = flush

    def fileno(self):
        raise OSError("simulated")


class CableCase(unittest.TestCase):
    def setUp(self):
        logging.disable(logging.CRITICAL)
        self.addCleanup(logging.disable, logging.NOTSET)
        printer = self.printer = host.Printer()
        self.reactor = printer.reactor
        config = mock.Mock()
        config.get_printer.return_value = printer
        config.get_name.return_value = "serial_485 serial485"
        config.get.side_effect = lambda name, default=None: default
        config.getint.side_effect = lambda name, default, **kw: default
        config.getfloat.side_effect = (
            lambda name, default, **kw:
            0. if name == "connect_settle" else default)
        bus = self.bus = serial_485.Serial_485_Wrapper(config)
        printer.objects["serial_485 serial485"] = bus
        line = self.line = Line(printer.firmware)
        serial = SimpleNamespace(Serial=lambda **kw: line, EIGHTBITS=8,
                                 PARITY_NONE="N", STOPBITS_ONE=1)
        with mock.patch.dict(sys.modules, serial=serial):
            bus._handle_connect()
        self.addCleanup(bus._disconnect, "test")
        for name, value in (("MOTOR_COMMAND_TIMEOUT", .1),
                            ("LINE_QUERY_TIMEOUT", .05),
                            ("STARTUP_DISCOVERY_WINDOW", .3)):
            patcher = mock.patch.object(motor, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.pause, self.stats = host.prepare_fault_pause(printer)
        self.toolhead = printer.objects["toolhead"]
        self.toolhead.motion_guard = None
        self.toolhead.get_position.side_effect = lambda: list(POSITION)
        self.control = motor.MotorControl(host.make_config(printer))
        for callback in printer.nozzle.callbacks:
            callback()

    def startup(self):
        self.stats.state = "standby"
        self.control._handle_serial485_ready()
        for _ in range(40):
            if (self.control._startup_handler(self.reactor.now)
                    == self.reactor.NEVER):
                break
        self.printer.objects["stepper_enable"].get_status.return_value = {
            "steppers": {"stepper_" + axis: True for axis in "xy"}}

    def enter(self, activity):
        self.startup()
        self.assertTrue(self.control.is_ready, self.control._startup_error)
        self.stats.state = {"idle": "standby", "paused": "paused"}.get(
            activity, "printing")
        self.pause.is_paused = activity == "paused"
        if activity in ("printing", "homing"):
            self.toolhead.check_busy.return_value = (200., 100., False)
        if activity == "homing":
            self.control._homing_move_depth = 1
            self.control.is_homing = True

    def poll(self):
        """Run the timer that is due and let queued callbacks finish."""
        when = self.control._protection_poll_handler(self.reactor.now)
        self.reactor.now = min(when, self.reactor.now + 60.)
        while self.reactor.callbacks:
            self.reactor.callbacks.pop(0)(self.reactor.now)
        return when

    def said(self):
        gcode = self.printer.gcode
        return "\n".join(str(call.args[0]) for call in (
            gcode.respond_raw.call_args_list
            + gcode.respond_info.call_args_list))

    def assert_held(self):
        self.assertIsNone(self.printer.shutdown)
        self.assertTrue(self.control.get_status()["line_hold"])
        with self.assertRaisesRegex(RuntimeError, "nothing may move"):
            self.toolhead.motion_guard()
        with self.assertRaisesRegex(RuntimeError, "nothing may move"):
            self.control.cmd_REQUIRE_EXTRUDER_CLEAR(mock.Mock())
        with self.assertRaisesRegex(RuntimeError, "nothing may move"):
            self.control._require_readable_motors()
        self.assertIn("nothing may move",
                      self.control.get_homing_fault_blocker())
        self.assertIn("cable", self.said())
        self.assertIn("power switch", self.said())
        self.assertNotIn("X motor", self.said())


class RuntimeTests(CableCase):
    def test_flooded_or_silent_cable(self):
        for name, noise in (("repeated", REPEATED), ("garbage", GARBAGE),
                            ("silent", None)):
            for activity in ("idle", "paused", "change", "printing",
                             "homing"):
                with self.subTest(name, activity=activity):
                    self.setUp()
                    self.enter(activity)
                    self.line.noise, self.line.dead = noise, noise is None
                    self.poll()
                    if activity in ("printing", "homing"):
                        self.assertIn("no readable status",
                                      self.printer.shutdown)
                        continue
                    self.assert_held()
                    self.assertEqual(self.bus.line_fault,
                                     "flooded" if noise else "silent")
                    # The real PAUSE ran for the interrupted change.
                    self.assertEqual(self.pause.is_paused,
                                     activity == "paused")
                    if activity == "change":
                        self.pause.v_sd.do_pause.assert_called_once()
                        self.printer.gcode.run_script_from_command\
                            .assert_called_with("PAUSE SKIP_RETRACT_WIPE=1")
                    self.poll()
                    self.assert_held()

    def test_noise_that_stops_releases_the_hold(self):
        for activity in ("idle", "paused", "change"):
            with self.subTest(activity=activity):
                self.setUp()
                self.enter(activity)
                self.line.noise = GARBAGE
                self.line.until = time.monotonic() + 1.
                self.poll()
                self.assert_held()
                time.sleep(max(0., self.line.until - time.monotonic()))
                # One good answer is not enough.
                self.poll()
                self.assert_held()
                # The tail of the noise may still swallow the first reply.
                for _ in range(3):
                    if self.control._line_hold is not None:
                        self.poll()
                self.assertIsNone(self.printer.shutdown)
                self.assertFalse(self.control.get_status()["line_hold"])
                self.assertIsNone(self.toolhead.motion_guard)
                self.assertIsNone(self.bus.line_fault)
                self.assertIn("position was kept", self.said())
                self.assertEqual("not parked" in self.said(),
                                 activity == "change")
                self.control.cmd_REQUIRE_EXTRUDER_CLEAR(mock.Mock())
                self.control._require_readable_motors()

    def test_noise_that_stops_while_moving(self):
        for activity in ("printing", "homing"):
            with self.subTest(activity=activity):
                self.setUp()
                self.enter(activity)
                self.line.noise = GARBAGE
                self.line.until = time.monotonic() + 1.
                self.poll()
                self.assertIn("no readable status", self.printer.shutdown)

    def test_one_dead_motor_still_stops_the_printer(self):
        for activity in ("idle", "paused", "change", "printing", "homing"):
            with self.subTest(activity=activity):
                self.setUp()
                self.enter(activity)
                self.printer.firmware.missing.add(0x82)
                self.poll()
                self.assertIn("the X motor gave no readable status",
                              self.printer.shutdown)

    def test_a_stall_signal_during_noise_still_stops_the_printer(self):
        for activity in ("idle", "paused", "change", "printing", "homing"):
            with self.subTest(activity=activity):
                self.setUp()
                self.enter(activity)
                self.line.noise = GARBAGE
                if activity in ("idle", "paused", "change"):
                    self.poll()
                    self.assert_held()
                self.control.stall_monitor.states["y"] = 1
                self.control.note_stall_pin_event("y", 1, self.reactor.now)
                while self.reactor.callbacks:
                    self.reactor.callbacks.pop(0)(self.reactor.now)
                self.assertIn("Y", self.printer.shutdown)

    def cfs_answers_while_waiting(self):
        pause = self.reactor.pause

        def poll_cfs(deadline):
            pause(deadline)
            self.bus.cmd_send_data_with_response(
                serial_485.build_485_body(0x01, 0x05), timeout=.05)

        self.reactor.pause = poll_cfs

    def test_silent_motors_beside_a_working_cfs_stop_the_printer(self):
        self.enter("paused")
        self.printer.firmware.missing.update(range(0x81, 0x85))
        self.cfs_answers_while_waiting()
        self.poll()
        self.assertIn("no readable status", self.printer.shutdown)

    def test_motors_that_stay_silent_after_the_cfs_returns_stop_it(self):
        self.enter("paused")
        self.line.noise = GARBAGE
        self.poll()
        self.assert_held()
        self.line.noise = None
        self.printer.firmware.missing.update(range(0x81, 0x85))
        self.cfs_answers_while_waiting()
        checks = 0
        # The tail of the noise may still swallow the first CFS reply.
        while (self.printer.shutdown is None
               and checks <= motor.LINE_LONE_MOTOR_CHECKS):
            self.reactor.pause(self.reactor.now)
            self.poll()
            checks += 1
        self.assertIn("no readable status", self.printer.shutdown or "")
        self.assertGreaterEqual(checks, motor.LINE_LONE_MOTOR_CHECKS)

    def test_a_stall_signal_before_the_poll_prevents_a_hold(self):
        self.enter("paused")
        self.line.noise = GARBAGE
        self.control.stall_monitor.states["y"] = 1
        self.poll()
        self.assertIsNotNone(self.printer.shutdown)

    def test_a_latched_error_found_after_the_noise_stops_the_printer(self):
        self.enter("paused")
        self.line.noise = GARBAGE
        self.poll()
        self.assert_held()
        self.line.noise = None
        self.printer.firmware.errors[0x81] = 1 << 8
        self.poll()
        self.assertIn("could not keep up", self.printer.shutdown)

    def test_one_motor_still_missing_after_the_noise_stops_the_printer(self):
        self.enter("paused")
        self.line.noise = GARBAGE
        self.poll()
        self.line.noise = None
        self.printer.firmware.missing.add(0x83)
        for _ in range(motor.LINE_LONE_MOTOR_CHECKS):
            self.assertIsNone(self.printer.shutdown)
            self.poll()
        self.assertIn("the Z motor gave no readable status",
                      self.printer.shutdown)

    def test_motion_during_the_check_stops_the_printer(self):
        self.enter("idle")
        positions = [list(POSITION), [121.] + POSITION[1:]]
        self.toolhead.get_position.side_effect = positions
        self.line.dead = True
        self.poll()
        self.assertIsNotNone(self.printer.shutdown)

    def test_a_motor_that_lost_power_loses_the_position(self):
        self.enter("paused")
        self.line.dead = True
        self.poll()
        self.line.dead = False
        self.printer.firmware.xy_enabled = False
        self.poll()
        self.poll()
        self.toolhead.get_kinematics().clear_homing_state.assert_called_with(
            "xyz")
        self.assertIn("position is lost", self.said())
        self.assertIsNone(self.printer.shutdown)

    def test_checks_end_and_resume_starts_them_again(self):
        self.enter("paused")
        self.line.dead = True
        self.poll()
        with mock.patch.object(motor, "LINE_RETRY_LIMIT", 2):
            self.poll()
            self.assertEqual(self.poll(), self.reactor.NEVER)
            self.assertIn("stopped checking", self.said())
            self.assert_held()
        timer = self.control._protection_poll_timer
        self.control._line_hold["checks"] = motor.LINE_RETRY_LIMIT
        self.reactor.timers[timer] = self.reactor.NEVER
        with self.assertRaises(RuntimeError):
            self.control.cmd_REQUIRE_EXTRUDER_CLEAR(mock.Mock())
        self.assertEqual(self.reactor.timers[timer], self.reactor.NOW)

    def test_resume_checks_the_cable_before_the_next_poll(self):
        self.enter("paused")
        self.line.noise = REPEATED
        with self.assertRaisesRegex(RuntimeError, "nothing may move"):
            self.control.cmd_REQUIRE_EXTRUDER_CLEAR(mock.Mock())
        self.assert_held()


class RestartTests(CableCase):
    def test_unreadable_cable_is_named_and_blocks_prints(self):
        for noise in (REPEATED, GARBAGE, None):
            with self.subTest(noise=noise and noise[:4]):
                self.setUp()
                self.line.noise, self.line.dead = noise, noise is None
                self.startup()
                self.assertFalse(self.control.get_status()["motor_ready"])
                self.assertEqual(self.bus.get_status(0.)["line_fault"],
                                 "flooded" if noise else "silent")
                self.assertIn("cable shared by the CFS and motors",
                              self.said())
                self.assertNotIn("X motor", self.said())
                with self.assertRaisesRegex(RuntimeError, "not ready"):
                    self.control._require_readable_motors()

    def test_missing_motors_beside_a_working_cfs(self):
        self.printer.firmware.missing.update(range(0x81, 0x85))
        pause = self.reactor.pause

        def poll_cfs(deadline):
            pause(deadline)
            self.bus.cmd_send_data_with_response(
                serial_485.build_485_body(0x01, 0x05), timeout=.05)

        self.reactor.pause = poll_cfs
        self.startup()
        self.assertIn("No motor answers, but the CFS does", self.said())
        self.assertIsNone(self.bus.line_fault)
        self.assertFalse(self.control.get_status()["motor_ready"])

    def test_one_missing_motor_is_still_named(self):
        self.printer.firmware.missing.add(0x82)
        self.startup()
        self.assertIsNone(self.bus.line_fault)
        self.assertIn("X motor", self.said())


class TransportTests(CableCase):
    def request(self, timeout=.05):
        return self.bus.cmd_send_data_with_response(
            serial_485.build_485_body(0x01, 0x0a), timeout=timeout)

    def test_an_absent_cfs_is_not_a_cable_fault(self):
        self.line.dead = True
        for _ in range(6):
            self.assertIsNone(self.request())
        self.assertIsNone(self.bus.line_fault)

    def test_ended_noise_stays_a_fault_until_something_answers(self):
        self.line.noise = GARBAGE
        for _ in range(serial_485.FLOODED_REQUESTS):
            self.request()
        self.assertEqual(self.bus.line_fault, "flooded")
        self.line.noise, self.line.dead = None, True
        self.request()
        self.request()
        self.assertEqual(self.bus.line_fault, "silent")
        self.line.dead = False
        self.control.query_protection_status(axes=("x",))
        self.assertIsNone(self.bus.line_fault)

    def test_noise_does_not_flood_the_log(self):
        logging.disable(logging.NOTSET)
        for noise in (REPEATED, GARBAGE):
            self.line.noise = noise
            with self.assertLogs(level="INFO") as log:
                for _ in range(40):
                    self.request()
            self.assertLess(len(log.output), 30)
        self.assertLess(len(self.bus._last_log_time), 20)


class MotionTests(unittest.TestCase):
    def test_guard_refuses_every_move_and_keeps_the_position(self):
        try:
            import toolhead
        except Exception as exc:
            self.skipTest("needs the C helper: %s" % exc)
        head = object.__new__(toolhead.ToolHead)
        head.commanded_pos = list(POSITION)
        head.max_accel = head.max_velocity = 100.
        head.junction_deviation = head.mcr_pseudo_accel = 0.
        head.motion_guard = mock.Mock(side_effect=RuntimeError("held"))
        for target in ([1.] + POSITION[1:], POSITION[:3] + [9.]):
            with self.assertRaisesRegex(RuntimeError, "held"):
                head.move(target, 10.)
        with self.assertRaisesRegex(RuntimeError, "held"):
            head.drip_move([1., 2., 3.], 10., None)
        self.assertEqual(head.commanded_pos, POSITION)
        head.move(POSITION, 10.)  # no distance


if __name__ == "__main__":
    unittest.main()

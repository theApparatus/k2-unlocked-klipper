# Guided hand brushing: heater, motion, refusals and every way it can end.
# Copyright (C) 2026  K2 Unlocked contributors
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
import gcode
from extras import box_api
from extras.nozzle_brush import (
    BRUSH_TIME, BUSY, HANDS_CLEAR_TIME, NozzleBrush)
from test_nozzle_shake import Rig as CleanRig

# Axis limits from the K2 Plus and K2 Pro profiles, and the expected spot.
MODELS = {
    'K2 Plus': ((-4., -6.2, -3.), (352.5, 352., 352.5), (174.25, 13.8, 176.25)),
    'K2 Pro': ((-4., -6.5, -3.), (302., 302., 302.5), (149., 13.5, 151.25)),
}
MOVING = ('G0', 'G1', 'G28', 'M84', 'M104', 'M109', 'PAUSE', 'NOZZLE_CLEAN',
          'BOX_UNLOAD', 'SDCARD_PRINT_FILE', 'CFS_FINISH_PRINT_UNLOAD',
          'SET_HEATER_TEMPERATURE', 'SET_STEPPER_ENABLE')


class Heater:
    min_extrude_temp, max_temp = 170., 350.
    temperature = target = 25.

    def set_temp(self, value):
        self.target = value

    def get_temp(self, now):
        return self.temperature, self.target


class Mutex:
    held = False

    def test(self):
        return self.held

    def __enter__(self):
        assert not self.held
        self.held = True

    def __exit__(self, *args):
        self.held = False


class Rig(CleanRig):
    """CleanRig's real Box behind the real G-code dispatcher."""
    def __init__(self, model, directory):
        super().__init__(model, directory)
        low, high, self.spot = MODELS[model]
        printer = self.printer
        self.homed = 'xyz'
        self.position[:] = [150., 200., 20., 0.]
        reactor = printer.reactor
        reactor.mutex = Mutex
        gcode_object = gcode.GCodeDispatch(SimpleNamespace(
            get_start_args=dict, get_reactor=lambda: reactor,
            register_event_handler=printer.register_event_handler,
            send_event=printer.send_event, invoke_shutdown=mock.Mock(),
            lookup_object=printer.lookup_object, config_error=RuntimeError,
            objects=printer.objects))
        self.gcode = printer.objects['gcode'] = self.box.gcode = gcode_object
        self.box.change_engine.gcode = self.box.api.gcode = gcode_object
        self.output, self.commands = [], []
        gcode_object.register_output_handler(self.output.append)
        self.heater = printer.objects['extruder'] = Heater()
        self.heater.set_temp(0.)
        printer.objects['heaters'] = SimpleNamespace(
            lookup_heater=lambda name: self.heater)
        self.toolhead = printer.objects['toolhead']
        self.toolhead.get_status.side_effect = lambda now: dict(
            self.limits, homed_axes=self.homed,
            axis_minimum=low, axis_maximum=high)
        self.toolhead.manual_move.side_effect = self.manual_move
        self.sequence = printer.objects['k2_homing_sequence'] = mock.Mock(
            z_service_speed=10.)
        printer.objects['z_align'] = mock.Mock()
        kinematics = self.toolhead.get_kinematics.return_value
        kinematics.max_z_velocity = 20.
        self.homing = printer.objects['homing'] = mock.Mock()
        self.homing.has_active_homing_session.return_value = False
        self.homing.is_homing_abort_in_progress.return_value = False
        self.stats = printer.objects['print_stats'] = SimpleNamespace(
            state='standby')
        printer.objects['virtual_sdcard'] = mock.Mock(
            is_active=lambda: False)
        self.box.pause_resume = self.box.change_engine.pause_resume = (
            SimpleNamespace(is_paused=False))
        self.box.get_filament_sensor_state = lambda: (True, None)
        for name in (*MOVING, 'M107', 'M83', 'TURN_OFF_HEATERS', 'SET_PIN',
                     'SAVE_GCODE_STATE', 'RESTORE_GCODE_STATE',
                     'HOME_IF_NEEDED', 'SET_VELOCITY_LIMIT', 'G90'):
            gcode_object.register_command(name, self.record)
        config = mock.Mock()
        config.getfloat.side_effect = lambda name, default: default
        self.brush = self.box.brush = NozzleBrush(self.box, config)
        gcode_object._handle_ready()
        del self.moves[:]

    def record(self, gcmd):
        assert self.gcode.get_mutex().held
        line = gcmd.get_commandline()
        self.commands.append(line)
        if line == 'TURN_OFF_HEATERS':
            self.heater.set_temp(0.)
        if line.startswith(('G0', 'SET_VELOCITY_LIMIT')):
            super().run(line)

    def manual_move(self, coord, speed):
        target = [now if new is None else new
                  for now, new in zip(self.position, coord)]
        self.move(target + self.position[3:], speed)

    def send(self, script):
        self.gcode.run_script(script)

    def wait(self, seconds):
        """Run the driver's own timer, as the reactor would."""
        reactor = self.printer.reactor
        end = reactor.now + seconds
        while reactor.now < end:
            reactor.now += 1.
            if reactor.timers[self.brush.timer] <= reactor.now:
                reactor.timers[self.brush.timer] = self.brush._tick(
                    reactor.now)

    def reach(self, stage):
        self.send('NOZZLE_BRUSH')
        if stage != 'heating':
            self.heater.temperature = self.heater.target
            self.wait(2)
        if stage == 'hands_clear':
            self.send('NOZZLE_BRUSH ACTION=DONE')
        assert self.brush.stage == stage, self.brush.stage
        del self.moves[:], self.commands[:]


class NozzleBrushTests(unittest.TestCase):
    def setUp(self):
        quiet = mock.patch('gcode.logging.warning')
        quiet.start()
        self.addCleanup(quiet.stop)

    def rig(self, model='K2 Plus'):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        return Rig(model, directory.name)

    def assert_ended(self, rig, result):
        self.assertEqual(rig.brush.stage, 'idle')
        self.assertEqual(rig.brush.result, result)
        self.assertEqual(rig.heater.target, 0.)
        self.assertEqual(rig.output[-2], '// action:prompt_end')
        rig.send('G1 X1')  # Other commands work again.

    def test_parks_front_centre_with_the_bed_low_on_both_models(self):
        for model in MODELS:
            with self.subTest(model=model):
                rig = self.rig(model)
                rig.send('NOZZLE_BRUSH')
                for got, want in zip(rig.position, rig.spot):
                    self.assertAlmostEqual(got, want, places=6)
                # The bed drops before the head crosses it.
                self.assertEqual(rig.moves[0][1][:2], [150., 200.])
                self.assertAlmostEqual(rig.moves[0][1][2], rig.spot[2])
                self.assertEqual(rig.commands[:2], ['TURN_OFF_HEATERS', 'M107'])
                self.assertEqual(rig.brush.stage, 'heating')

    def test_never_raises_the_bed_toward_a_finished_print(self):
        for start, expected in ((250., 255.), (351., 352.5), (352.5, 352.5)):
            with self.subTest(start=start):
                rig = self.rig()
                rig.position[2] = start
                rig.send('NOZZLE_BRUSH')
                self.assertEqual(rig.position[2], expected)
                self.assertTrue(all(b[2] >= a[2] for a, b, *_ in rig.moves))

    def test_unknown_z_uses_the_bottom_switches_or_homes_z(self):
        for align, axes in ((True, 'XY'), (False, 'XYZ')):
            with self.subTest(bottom_switches=align):
                rig = self.rig()
                rig.homed = 'xy'
                if not align:
                    rig.printer.objects['z_align'] = None
                rig.send('NOZZLE_BRUSH')
                rig.sequence.ensure_service_clearance.assert_called_once()
                self.assertIn('HOME_IF_NEEDED AXIS=' + axes, rig.commands)
                self.assertEqual(rig.position[2], 20.)

    def test_temperature_follows_the_filament(self):
        rig = self.rig()
        self.assertEqual(rig.box.hotend_filament(), None)
        rig.send('NOZZLE_BRUSH')
        self.assertEqual(rig.heater.target, 220)  # Nothing is known.
        rig.send('NOZZLE_BRUSH ACTION=CANCEL')
        rig.box.hotend_filament = lambda: {'temperature': 245}
        rig.send('NOZZLE_BRUSH')
        self.assertEqual(rig.heater.target, 245)
        rig.send('NOZZLE_BRUSH ACTION=CANCEL')
        rig.send('NOZZLE_BRUSH TEMP=200')
        self.assertEqual(rig.heater.target, 200.)
        rig.send('NOZZLE_BRUSH ACTION=CANCEL')
        with self.assertRaises(gcode.CommandError):
            rig.send('NOZZLE_BRUSH TEMP=400')
        self.assertEqual(rig.brush.stage, 'idle')

    def test_whole_cycle_heats_only_while_heating(self):
        rig = self.rig()
        rig.send('NOZZLE_BRUSH')
        rig.wait(20)
        self.assertEqual((rig.brush.stage, rig.heater.target),
                         ('heating', 220))
        rig.heater.temperature = 219.
        rig.wait(1)
        self.assertEqual((rig.brush.stage, rig.heater.target),
                         ('brushing', 0.))
        self.assertIn('G1 E-2.000 F360.0', rig.commands)
        del rig.moves[:]
        rig.send('NOZZLE_BRUSH ACTION=DONE')
        rig.wait(5)
        self.assertEqual(rig.brush.stage, 'hands_clear')
        self.assertEqual(rig.moves, [])
        rig.send('NOZZLE_BRUSH ACTION=CLEAN')
        self.assertTrue(rig.moves)
        self.assertAlmostEqual(rig.position[0], rig.box.wastebin_x)
        self.assertAlmostEqual(rig.position[1], rig.box.wastebin_y)
        self.assert_ended(rig, 'done')

    def test_reheat_restarts_the_time_and_retracts_only_once(self):
        rig = self.rig()
        rig.reach('brushing')
        rig.wait(BRUSH_TIME - 10)
        rig.heater.temperature = 60.
        rig.send('NOZZLE_BRUSH ACTION=REHEAT')
        self.assertEqual((rig.brush.stage, rig.heater.target),
                         ('heating', 220))
        rig.wait(20)
        rig.heater.temperature = 220.
        rig.wait(1)
        status = rig.brush.get_status(rig.printer.reactor.now)
        self.assertEqual((status['stage'], status['remaining']),
                         ('brushing', BRUSH_TIME))
        self.assertEqual((rig.heater.target, rig.moves, rig.commands),
                         (0., [], []))

    def test_timeouts_end_without_moving(self):
        rig = self.rig()
        rig.reach('brushing')
        rig.wait(BRUSH_TIME + 1)
        self.assertEqual(rig.brush.stage, 'hands_clear')
        self.assertEqual(rig.brush.message, 'Time is up.')
        rig.wait(HANDS_CLEAR_TIME + 1)
        self.assertEqual((rig.moves, rig.commands), ([], []))
        self.assert_ended(rig, 'done')

    def test_heating_timeout_turns_the_heater_off(self):
        rig = self.rig()
        rig.reach('heating')
        rig.wait(rig.box.change_engine.nozzle_wait_timeout + 1)
        self.assertEqual(rig.moves, [])
        self.assert_ended(rig, 'failed')

    def test_deadline_turns_the_heater_off_even_if_commands_are_stuck(self):
        rig = self.rig()
        rig.reach('heating')
        rig.printer.reactor.now += 1000.
        mutex = rig.gcode.get_mutex()
        with mock.patch.object(Mutex, '__enter__',
                               side_effect=lambda: self.assertEqual(
                                   rig.heater.target, 0.)) as entered:
            rig.brush._tick(rig.printer.reactor.now)
        entered.assert_called_once()
        self.assertFalse(mutex.held)

    def test_cancel_at_each_stage_turns_the_heater_off_without_moving(self):
        for stage in ('heating', 'brushing', 'hands_clear'):
            with self.subTest(stage=stage):
                rig = self.rig()
                rig.reach(stage)
                rig.send('NOZZLE_BRUSH ACTION=CANCEL')
                self.assertEqual((rig.moves, rig.commands), ([], []))
                self.assert_ended(
                    rig, 'done' if stage == 'hands_clear' else 'cancelled')
                self.assertEqual(rig.brush._tick(0.), rig.printer.reactor.NEVER)

    def test_heaters_off_from_elsewhere_ends_heating(self):
        rig = self.rig()
        rig.reach('heating')
        rig.send('TURN_OFF_HEATERS')
        rig.wait(1)
        self.assert_ended(rig, 'cancelled')

    def test_nothing_else_moves_or_heats_while_waiting(self):
        for stage in ('heating', 'brushing', 'hands_clear'):
            rig = self.rig()
            rig.reach(stage)
            target = rig.heater.target
            for command in MOVING:
                with self.subTest(stage=stage, command=command):
                    with self.assertRaisesRegex(gcode.CommandError, BUSY):
                        rig.send(command)
            rig.send('SET_PIN PIN=chamber_led VALUE=1')
            with self.assertRaisesRegex(box_api.APIError, BUSY):
                rig.box.drivers_ready = True
                rig.box.api.require_manual_operation()
            self.assertEqual(rig.moves, [])
            self.assertEqual(rig.commands, ['SET_PIN PIN=chamber_led VALUE=1'])
            self.assertEqual(rig.heater.target, target)

    def test_commands_after_it_in_the_same_script_do_not_run(self):
        rig = self.rig()
        with self.assertRaisesRegex(gcode.CommandError, BUSY):
            rig.send('NOZZLE_BRUSH\nG28')
        self.assertNotIn('G28', rig.commands)
        self.assertEqual(rig.brush.stage, 'heating')

    def test_every_waiting_stage_restarts_the_idle_timeout(self):
        rig = self.rig()
        rig.reach('hands_clear')
        self.assertEqual(rig.toolhead.get_last_move_time.call_count, 3)

    def test_refuses_to_start_when_the_printer_is_busy(self):
        def printing(rig, state):
            rig.stats.state = state
        cases = {
            'printing': (lambda rig: printing(rig, 'printing'), 'print'),
            'paused': (lambda rig: printing(rig, 'paused'), 'print'),
            'homing': (lambda rig: setattr(
                rig.homing.has_active_homing_session, 'return_value', True),
                'homing'),
            'calibration': (lambda rig: rig.printer.objects.update(
                manual_probe=SimpleNamespace(
                    get_status=lambda now: {'is_active': True})),
                'calibration'),
            'filament': (lambda rig: setattr(rig.box, 'operation_depth', 1),
                         'filament'),
            'request': (lambda rig: setattr(rig.box.api, 'active', 'x:1'),
                        'filament'),
            'unload after print': (lambda rig: setattr(
                rig.box, 'finish_unload_job', 'part.gcode'), 'filament'),
        }
        for name, (prepare, reason) in cases.items():
            with self.subTest(name):
                rig = self.rig()
                prepare(rig)
                with self.assertRaisesRegex(gcode.CommandError, reason):
                    rig.send('NOZZLE_BRUSH')
                self.assertEqual((rig.moves, rig.commands), ([], []))
                self.assertEqual(rig.heater.target, 0.)

    def test_actions_only_work_in_their_stage(self):
        allowed = {'heating': (), 'brushing': ('DONE', 'REHEAT'),
                   'hands_clear': ('CLEAN',)}
        for stage, actions in allowed.items():
            for action in {'DONE', 'REHEAT', 'CLEAN', 'START'} - set(actions):
                with self.subTest(stage=stage, action=action):
                    rig = self.rig()
                    rig.reach(stage)
                    with self.assertRaises(gcode.CommandError):
                        rig.send('NOZZLE_BRUSH ACTION=' + action)
                    self.assertEqual((rig.brush.stage, rig.moves), (stage, []))

    def test_failures_turn_the_heater_off_and_release_commands(self):
        rig = self.rig()
        rig.fail_after = 0
        with rig.gcode.get_mutex(), self.assertRaisesRegex(
                RuntimeError, 'motion failed'):
            rig.brush.cmd_NOZZLE_BRUSH(
                rig.gcode.create_gcode_command('NOZZLE_BRUSH', '', {}))
        self.assertEqual((rig.brush.result, rig.heater.target), ('failed', 0.))
        rig.send('M83')

        rig = self.rig()
        rig.reach('heating')
        rig.heater.temperature = 220.
        rig.brush._retract = mock.Mock(side_effect=RuntimeError('jam'))
        with self.assertLogs(level='ERROR'):
            rig.wait(1)
        self.assert_ended(rig, 'failed')

    def test_shutdown_keeps_only_the_commands_allowed_after_one(self):
        rig = self.rig()
        rig.reach('brushing')
        rig.printer.send_event('klippy:shutdown')
        self.assertEqual((rig.brush.stage, rig.brush.result),
                         ('idle', 'failed'))
        self.assertIs(rig.gcode.gcode_handlers, rig.gcode.base_gcode_handlers)
        self.assertEqual(rig.brush._tick(1.e9), rig.printer.reactor.NEVER)
        self.assertIs(rig.gcode.gcode_handlers, rig.gcode.base_gcode_handlers)

    def test_every_stage_can_be_answered_from_a_web_interface(self):
        for stage, buttons in (
            ('heating', ['CANCEL']),
            ('brushing', ['CANCEL', 'REHEAT', 'DONE']),
            ('hands_clear', ['CANCEL', 'CLEAN']),
        ):
            rig = self.rig()
            rig.reach(stage)
            shown = '\n'.join(rig.output).split('prompt_begin')[-1]
            self.assertEqual(
                [line.split('ACTION=')[1].split('|')[0]
                 for line in shown.splitlines() if 'prompt_button' in line],
                buttons)
            self.assertTrue(shown.endswith('prompt_show'))


if __name__ == '__main__':
    unittest.main()

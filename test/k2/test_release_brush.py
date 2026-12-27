# BOX_RELEASE and hand brushing share the extruder, heater and CFS.
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from unittest import mock

import test_nozzle_brush as brushing
import gcode
from extras import box_api
from extras.nozzle_brush import BUSY


class ReleaseWhileBrushingTests(unittest.TestCase):
    rig = brushing.NozzleBrushTests.rig

    def setUp(self):
        brushing.NozzleBrushTests.setUp(self)

    def test_filament_commands_are_refused_from_arrival_to_the_end(self):
        for stage in ('heating', 'brushing', 'hands_clear'):
            rig = self.rig()
            release = rig.box.change_engine.release = mock.Mock()
            rig.gcode.unrestrict_commands()
            rig.gcode.register_command('BOX_RELEASE', rig.box.cmd_release)
            rig.box.drivers_ready = False  # Release also works without a CFS.
            rig.reach(stage)
            target = rig.heater.target
            for command in ('BOX_RELEASE', 'BOX_RELEASE CFS_ONLY=1',
                            'BOX_UNLOAD'):
                with self.subTest(stage=stage, command=command):
                    with self.assertRaisesRegex(gcode.CommandError, BUSY):
                        rig.send(command)
            with self.assertRaisesRegex(box_api.APIError, BUSY):
                rig.box.api.require_manual_operation(needs_cfs=False)
            release.assert_not_called()
            self.assertEqual((rig.brush.stage, rig.heater.target, rig.moves),
                             (stage, target, []))

    def test_release_is_refused_while_the_head_moves_to_the_user(self):
        rig = self.rig()
        rig.brush.stage = 'moving'
        with self.assertRaisesRegex(gcode.CommandError, BUSY):
            rig.box.cmd_release(
                rig.gcode.create_gcode_command('BOX_RELEASE', '', {}))

    def test_brushing_is_refused_while_release_runs(self):
        rig = self.rig()
        rig.box.change_engine.running_operation = lambda: object()
        with self.assertRaisesRegex(gcode.CommandError, 'filament'):
            rig.send('NOZZLE_BRUSH')
        self.assertEqual((rig.moves, rig.heater.target), ([], 0.))

    def test_release_works_again_after_brushing(self):
        rig = self.rig()
        release = rig.box.change_engine.release = mock.Mock()
        rig.reach('brushing')
        rig.send('NOZZLE_BRUSH ACTION=CANCEL')
        rig.box.cmd_release(
            rig.gcode.create_gcode_command('BOX_RELEASE', '', {}))
        release.assert_called_once()

    def test_an_unfinished_cut_survives_brushing(self):
        rig = self.rig()
        rig.box.cut_unfinished = True
        rig.reach('hands_clear')
        rig.send('NOZZLE_BRUSH ACTION=CLEAN')
        self.assertTrue(rig.box.cut_unfinished)


if __name__ == '__main__':
    unittest.main()

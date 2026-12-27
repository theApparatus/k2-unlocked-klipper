# This file may be distributed under the terms of the GNU GPLv3 license.
"""Let a mocked toolhead follow the E moves given to a mocked gcode."""
import re
from unittest import mock

_E_MOVE = re.compile(r"^G1 E(-?[\d.]+)", re.MULTILINE)


def follow_extruder(toolhead, gcode):
    script = gcode.run_script_from_command
    original = script.side_effect
    position = toolhead.get_position
    start = position.return_value
    if not isinstance(start, (list, tuple)):
        start = [0., 0., 0., 0.]
    extruded = [0.]

    def run(text):
        result = mock.DEFAULT if original is None else original(text)
        extruded[0] += sum(map(float, _E_MOVE.findall(text)))
        return result

    script.side_effect = run
    position.side_effect = lambda: [*start[:3], start[3] + extruded[0]]

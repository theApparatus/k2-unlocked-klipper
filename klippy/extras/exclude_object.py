# Exclude moves toward and inside objects
#
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
# Copyright (C) 2021  Troy Jacobson <troy.d.jacobson@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
import json
import re

# Lines of a print file that place filament or change its coordinates. Only
# these belong to an object. Everything else a file calls, such as a filament
# change or a pause, moves the printer for its own reasons.
_PRINT_MOVE = re.compile(r"\s*(?:N\d+\s*)?G(?:[0-3]|10|11|92)(?![\d.])",
                         re.IGNORECASE).match
_UNICODE_ESCAPE = re.compile(r"(?:\\U[0-9A-F]{4})+")


class ExcludeObject:
    """Leave out the print file's moves inside skipped objects.

    While moves are left out, the file's position runs ahead of the
    toolhead. The file's XYZ is kept here in print_position, and
    gcode_move holds the toolhead's own position between file lines. Any
    other command therefore reads, saves and moves from where the toolhead
    really is, and the file continues from print_position afterwards.
    """
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode_move = self.printer.load_object(config, 'gcode_move')
        self.printer.register_event_handler('klippy:connect',
                                        self._handle_connect)
        self.printer.register_event_handler("virtual_sdcard:reset_file",
                                            self._reset_file)
        self.next_transform = None
        self.toolhead = self.v_sd = self.pause_resume = None

        self._reset_state()
        self.gcode.register_command(
            'EXCLUDE_OBJECT_START', self.cmd_EXCLUDE_OBJECT_START,
            desc=self.cmd_EXCLUDE_OBJECT_START_help)
        self.gcode.register_command(
            'EXCLUDE_OBJECT_END', self.cmd_EXCLUDE_OBJECT_END,
            desc=self.cmd_EXCLUDE_OBJECT_END_help)
        self.gcode.register_command(
            'EXCLUDE_OBJECT', self.cmd_EXCLUDE_OBJECT,
            desc=self.cmd_EXCLUDE_OBJECT_help)
        self.gcode.register_command(
            'EXCLUDE_OBJECT_DEFINE', self.cmd_EXCLUDE_OBJECT_DEFINE,
            desc=self.cmd_EXCLUDE_OBJECT_DEFINE_help)

    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.v_sd = self.printer.lookup_object('virtual_sdcard', None)
        self.pause_resume = self.printer.lookup_object('pause_resume', None)

    def _register_transform(self):
        if self.next_transform is not None:
            return
        tuning_tower = self.printer.lookup_object('tuning_tower')
        if tuning_tower.is_active():
            raise self.gcode.error(
                "Objects can't be skipped during a tuning tower. "
                "Nothing was skipped.")
        self.next_transform = self.gcode_move.set_move_transform(self,
                                                                 force=True)
        self.extrusion_offsets = {}
        self.initial_extrusion_moves = 5
        # Filament pulled back from the nozzle: really, and by the file
        self.retracted = self.print_retracted = 0.
        self.print_position = None
        self.print_base = [0., 0., 0.]
        self.in_print_line = False
        self.get_position()

    def _unregister_transform(self):
        if self.next_transform:
            tuning_tower = self.printer.lookup_object('tuning_tower')
            if tuning_tower.is_active():
                logging.error('The Exclude Object move transform was not '
                    'unregistered because it is not at the head of the '
                    'transform chain.')
                return

            self.gcode_move.set_move_transform(self.next_transform, force=True)
            self.next_transform = None
            self.gcode_move.reset_last_position()

    def _reset_state(self):
        self.objects = []
        self.excluded_objects = []
        self.skipped_objects = []
        self.current_object = None
        self.in_excluded_region = False

    def _reset_file(self):
        self._reset_state()
        self._unregister_transform()

    # Print file lines
    def run_print_line(self, line):
        """Run one line of the print file while objects can be skipped."""
        if _PRINT_MOVE(line) is None:
            self.gcode.run_script(line)
            return
        with self.gcode.get_mutex():
            self._begin_print_line()
            try:
                self.gcode.run_script_from_command(line)
            finally:
                self._end_print_line()

    def _begin_print_line(self):
        self.in_print_line = True
        if self.print_position is None:
            return
        # A Z offset changed since the last line moves the file's position
        base = self.gcode_move.base_position
        for i in range(3):
            self.print_position[i] += base[i] - self.print_base[i]
        self.gcode_move.last_position[:3] = self.print_position

    def _end_print_line(self):
        self.in_print_line = False
        if self.print_position is None:
            return
        self.print_base = list(self.gcode_move.base_position[:3])
        self.gcode_move.last_position[:3] = self.real_position

    def _is_print_move(self):
        if self.in_print_line:
            return True
        if self.v_sd is not None:
            return False
        # Without a print file, a move's origin is not known
        return self.pause_resume is None or not self.pause_resume.is_paused

    # Move transform
    def _get_extrusion_offset(self):
        ename = self.toolhead.get_extruder().get_name()
        return ename, self.extrusion_offsets.get(ename, 0.)

    def get_position(self):
        pos = list(self.next_transform.get_position())
        self.real_position = pos[:3]
        pos[3] += self._get_extrusion_offset()[1]
        self.last_extrusion = pos[3]
        if (self.print_position is not None
                and (self.in_print_line or self.v_sd is None)):
            pos[:3] = self.print_position
        return pos

    def move(self, newpos, speed):
        extruded = newpos[3] - self.last_extrusion
        is_print_move = self._is_print_move()
        if is_print_move and self._test_in_excluded_region():
            self._ignore_move(newpos, extruded)
            return
        if self.initial_extrusion_moves and extruded:
            # The transform is not loaded until there is a request to exclude
            # an object. Follow a few extrusions first to get the state of
            # the extruder.
            self.initial_extrusion_moves -= 1
        target = list(newpos)
        if is_print_move:
            self.in_excluded_region = False
            if self.print_position is not None:
                self._rejoin_print(target, extruded)
        elif self.v_sd is None:
            self.print_position = None
        self._real_move(target, extruded, speed)

    def _ignore_move(self, newpos, extruded):
        if not self.in_excluded_region:
            # A long skip can outlast queued moves. Re-prime timing on resume.
            self.toolhead.flush_step_generation()
            self.in_excluded_region = True
        if self.print_position is None:
            self.print_retracted = self.retracted
        self.print_position = list(newpos[:3])
        self.print_retracted = max(0., self.print_retracted - extruded)
        ename, offset = self._get_extrusion_offset()
        self.extrusion_offsets[ename] = offset + extruded
        self.last_extrusion = newpos[3]
        if self.current_object not in self.skipped_objects:
            self.skipped_objects = sorted(
                self.skipped_objects + [self.current_object])

    def _rejoin_print(self, target, extruded):
        # The toolhead is at the end of the last printed object and the file
        # is at the end of the last excluded object. Ideally, Z and E moves
        # come first. The rest is corrected on the first XY move.
        travels = target[:2] != self.print_position[:2]
        if travels:
            self.print_position = None
        else:
            keep_z = target[2] == self.print_position[2]
            self.print_position = target[:3]
            target[:2] = self.real_position[:2]
            if keep_z:
                target[2] = self.real_position[2]
        if travels or extruded:
            # Compensate for any retraction difference between the last
            # printed object and the excluded one.
            ename, offset = self._get_extrusion_offset()
            self.extrusion_offsets[ename] = (
                offset + self.print_retracted - self.retracted)
            self.retracted = self.print_retracted
            self.print_retracted = max(0., self.print_retracted - extruded)

    def _real_move(self, target, extruded, speed):
        real = list(target)
        real[3] -= self._get_extrusion_offset()[1]
        self.next_transform.move(real, speed)
        self.real_position = target[:3]
        self.retracted = max(0., self.retracted - extruded)
        self.last_extrusion = target[3]

    def _test_in_excluded_region(self):
        # Inside cancelled object
        return self.current_object in self.excluded_objects \
            and self.initial_extrusion_moves == 0

    def get_status(self, eventtime=None):
        return {
            "objects": self.objects,
            "excluded_objects": self.excluded_objects,
            "skipped_objects": self.skipped_objects,
            "current_object": self.current_object
        }

    cmd_EXCLUDE_OBJECT_START_help = "Marks the beginning the current object" \
                                    " as labeled"
    def cmd_EXCLUDE_OBJECT_START(self, gcmd):
        name = gcmd.get('NAME').upper()
        if not any(obj["name"] == name for obj in self.objects):
            self._add_object_definition({"name": name})
        self.current_object = name

    cmd_EXCLUDE_OBJECT_END_help = "Marks the end the current object"
    def cmd_EXCLUDE_OBJECT_END(self, gcmd):
        if self.current_object == None and self.next_transform:
            gcmd.respond_info("EXCLUDE_OBJECT_END called, but no object is"
                              " currently active")
            return
        name = gcmd.get('NAME', default=None)
        if name != None and name.upper() != self.current_object:
            gcmd.respond_info("EXCLUDE_OBJECT_END NAME=%s does not match the"
                              " current object NAME=%s" %
                              (name.upper(), self.current_object))

        self.current_object = None

    cmd_EXCLUDE_OBJECT_help = "Cancel moves inside a specified objects"
    def cmd_EXCLUDE_OBJECT(self, gcmd):
        reset = gcmd.get('RESET', None)
        current = gcmd.get('CURRENT', None)
        name = self._find_name(gcmd.get('NAME', ''))

        if reset:
            if name:
                self._unexclude_object(name)

            else:
                self.excluded_objects = []

        elif name:
            if name not in self.excluded_objects:
                self._exclude_object(name)

        elif current:
            if not self.current_object:
                raise self.gcode.error('There is no current object to cancel')

            elif self.current_object not in self.excluded_objects:
                self._exclude_object(self.current_object)

        else:
            self._list_excluded_objects(gcmd)

    cmd_EXCLUDE_OBJECT_DEFINE_help = "Provides a summary of an object"
    def cmd_EXCLUDE_OBJECT_DEFINE(self, gcmd):
        reset = gcmd.get('RESET', None)
        name = gcmd.get('NAME', '').upper()

        if reset:
            self._reset_file()

        elif name:
            parameters = gcmd.get_command_parameters().copy()
            parameters.pop('NAME')
            center = parameters.pop('CENTER', None)
            polygon = parameters.pop('POLYGON', None)

            obj = {"name": name.upper()}
            obj.update(parameters)

            if center != None:
                obj['center'] = json.loads('[%s]' % center)

            if polygon != None:
                obj['polygon'] = json.loads(polygon)

            self._add_object_definition(obj)

        else:
            self._list_objects(gcmd)

    def _add_object_definition(self, definition):
        self.objects = sorted(self.objects + [definition],
                              key=lambda o: o["name"])

    def _find_name(self, name):
        name = name.upper()
        if any(obj["name"] == name for obj in self.objects):
            return name
        # Some clients send letters outside ASCII as JSON escapes
        return _UNICODE_ESCAPE.sub(
            lambda match: json.loads(
                '"%s"' % match[0].replace("U", "u")), name).upper()

    def _exclude_object(self, name):
        known = set(obj["name"] for obj in self.objects)
        if name not in known:
            raise self.gcode.error(
                "This print has no object named %s. Nothing was skipped."
                % (name,))
        if self.v_sd is not None:
            if self.v_sd.current_file is None:
                raise self.gcode.error(
                    "Objects can only be skipped while a file is printing. "
                    "Nothing was skipped.")
            if not known - set(self.excluded_objects) - {name}:
                raise self.gcode.error(
                    "%s is the last object left, so it was not skipped. "
                    "Use Stop to end the print." % (name,))
        self._register_transform()
        self.excluded_objects = sorted(self.excluded_objects + [name])
        self.gcode.respond_info('Excluding object {}'.format(name))

    def _unexclude_object(self, name):
        self.gcode.respond_info('Unexcluding object {}'.format(name.upper()))
        if name in self.excluded_objects:
            excluded_objects = list(self.excluded_objects)
            excluded_objects.remove(name)
            self.excluded_objects = sorted(excluded_objects)

    def _list_objects(self, gcmd):
        if gcmd.get('JSON', None) is not None:
            object_list = json.dumps(self.objects)
        else:
            object_list = " ".join(obj['name'] for obj in self.objects)
        gcmd.respond_info('Known objects: {}'.format(object_list))

    def _list_excluded_objects(self, gcmd):
        object_list = " ".join(self.excluded_objects)
        gcmd.respond_info('Excluded objects: {}'.format(object_list))

def load_config(config):
    return ExcludeObject(config)

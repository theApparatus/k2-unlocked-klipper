# Guided nozzle cleaning with a hand-held brush.
# Copyright (C) 2026  K2 Unlocked contributors
# This file may be distributed under the terms of the GNU GPLv3 license.
"""NOZZLE_BRUSH: park, heat, then keep still while the user brushes.

The nozzle heater is on only in the "heating" stage. From the end of parking
until the cycle ends, G-code that could move or heat is refused, not queued.
"""

import logging
import math

from extras.k2_homing_sequence import bed_drop_speed

BRUSH_TIME = 300.
HANDS_CLEAR_TIME = 60.
FRONT_MARGIN = 20.  # Keeps the head off the front door.
TEMP_TOLERANCE = 2.
TICK = 1.
# Nothing here moves or heats. Shutdown-safe commands such as M112 and
# RESTART are always allowed too.
ALLOWED = ("NOZZLE_BRUSH", "M117", "SET_PIN", "TURN_OFF_HEATERS")
BUSY = ("Someone may have a hand at the nozzle. Finish or cancel the nozzle "
        "brushing first.")
SAFETY = ("Brush only the nozzle tip, with a brass brush, not steel. Keep "
          "the bristles off the wires, even with the heater off. Leave the "
          "silicone sock on.")


class NozzleBrush:
    def __init__(self, box, config):
        self.box = box
        self.printer = box.printer
        self.reactor = box.reactor
        self.gcode = box.gcode
        # By default: middle of X, near the front, bed at half height.
        self.park = [config.getfloat("brush_pos_" + axis, None)
                     for axis in "xyz"]
        self.stage = "idle"
        self.target = 0.
        self.deadline = None
        self.retracted = False
        self.result = self.message = ""
        self.timer = self.reactor.register_timer(self._tick)
        self.gcode.register_command(
            "NOZZLE_BRUSH", self.cmd_NOZZLE_BRUSH,
            desc="Park and heat the nozzle so you can brush it by hand")
        for event in ("klippy:shutdown", "klippy:disconnect"):
            self.printer.register_event_handler(event, self._stopped)

    def get_status(self, eventtime):
        remaining = None
        if self.deadline is not None:
            remaining = max(0, math.ceil(self.deadline - eventtime))
        return {"stage": self.stage, "target": self.target,
                "remaining": remaining, "result": self.result,
                "message": self.message}

    def cmd_NOZZLE_BRUSH(self, gcmd):
        action = gcmd.get("ACTION", "START").upper()
        if action == "START":
            self._start(gcmd)
        elif action == "CANCEL":
            if self.stage == "hands_clear":
                self._finish("done", "Nozzle brushing finished.")
            elif self.stage != "idle":
                self._finish("cancelled", "Nozzle brushing cancelled.")
        elif action == "DONE" and self.stage == "brushing":
            self._ask_hands_clear("Brushing done.")
        elif action == "REHEAT" and self.stage == "brushing":
            self._heat()
        elif action == "CLEAN" and self.stage == "hands_clear":
            self._clean()
        else:
            raise gcmd.error("NOZZLE_BRUSH ACTION=%s is not available now"
                             % action)

    # Stages

    def _start(self, gcmd):
        reason = self._blocked()
        if reason:
            raise gcmd.error(reason)
        heater = self._heater()
        engine = self.box.change_engine
        loaded = self.box.last_loaded_slot
        self.target = gcmd.get_float(
            "TEMP", engine._purge_temperature(loaded, None),
            minval=heater.min_extrude_temp, maxval=heater.max_temp)
        self.result = self.message = ""
        self.retracted = False
        self._enter("moving")
        try:
            self._move_to_user()
            self.gcode.restrict_commands(ALLOWED, self._refuse)
            self._heat()
        except Exception as exc:
            self._finish("failed", str(exc))
            raise
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    def _move_to_user(self):
        run = self.gcode.run_script_from_command
        # The part fan would cool the nozzle and blow hot plastic around.
        run("TURN_OFF_HEATERS\nM107")
        if self.printer.lookup_object("fan_generic auxiliary_fan", None):
            run("SET_FAN_SPEED FAN=auxiliary_fan SPEED=0")
        toolhead = self.printer.lookup_object("toolhead")
        # With unknown Z, these lower the bed to its bottom switches before
        # moving in XY. Printers without those switches need Z homed as well.
        sequence = self.printer.lookup_object("k2_homing_sequence", None)
        if sequence is not None:
            sequence.ensure_service_clearance()
        align = self.printer.lookup_object("z_align", None)
        run("HOME_IF_NEEDED AXIS=" + ("XYZ" if align is None else "XY"))
        status = toolhead.get_status(self.reactor.monotonic())
        low, high = status["axis_minimum"], status["axis_maximum"]
        x, y, z = self.park
        x = (low[0] + high[0]) / 2. if x is None else x
        y = low[1] + FRONT_MARGIN if y is None else y
        z = high[2] / 2. if z is None else z
        if "z" in status["homed_axes"]:
            # Only ever lower the bed: a finished print may still be on it.
            current = toolhead.get_position()[2]
            z = min(high[2], max(z, current + self.box.service_park_lift))
            if z > current:
                toolhead.manual_move([None, None, z],
                                     bed_drop_speed(self.printer))
        with self.box._clean_motion("_nozzle_brush"):
            self.box._zone().service_move(
                x=x, y=y, velocity=self.box.travel_velocity)
        toolhead.wait_moves()

    def _heat(self):
        self._heater().set_temp(self.target)
        self._enter("heating", self.box.change_engine.nozzle_wait_timeout)
        self._prompt("Heating to %.0f C. Keep your hands out for now."
                     % self.target, "Cancel|CANCEL|error")

    def _brush(self):
        self._retract()
        self._heater().set_temp(0.)
        self._enter("brushing", BRUSH_TIME)
        self._prompt(
            "HOT: about %.0f C. The nozzle heater is now off. %s Reheat if "
            "the plastic gets hard. This stops by itself after %d minutes."
            % (self.target, SAFETY, BRUSH_TIME / 60.),
            "Cancel|CANCEL|error", "Reheat|REHEAT", "Done|DONE|primary")

    def _retract(self):
        """Relieve the pressure once, so filament doesn't ooze on the user."""
        detected, _error = self.box.get_filament_sensor_state()
        if self.retracted or not detected:
            return
        self.retracted = True
        # The caller holds the G-code mutex, so nothing else gets in.
        self.gcode.unrestrict_commands()
        try:
            self.gcode.run_script_from_command(
                "SAVE_GCODE_STATE NAME=_nozzle_brush\nM83\nG1 E-%.3f F%.1f\n"
                "RESTORE_GCODE_STATE NAME=_nozzle_brush MOVE=0"
                % (self.box.pause_retract_length,
                   self.box.pause_retract_speed))
            self.printer.lookup_object("toolhead").wait_moves()
        finally:
            self.gcode.restrict_commands(ALLOWED, self._refuse)

    def _ask_hands_clear(self, reason):
        self._heater().set_temp(0.)
        self._enter("hands_clear", HANDS_CLEAR_TIME)
        self.message = reason
        self._prompt(
            reason + " Take your hand and the brush out. The nozzle is still "
            "hot. Clean and park moves the head.",
            "Stop here|CANCEL", "Clean and park|CLEAN|primary")

    def _clean(self):
        self._enter("cleaning")
        self.gcode.respond_raw("// action:prompt_end")
        self.gcode.unrestrict_commands()
        try:
            self.box.nozzle_clean()  # Ends parked over the chute.
        except Exception as exc:
            self._finish("failed", str(exc))
            raise
        self._finish("done", "Nozzle cleaned and parked.")

    def _finish(self, result, message):
        self._heater().set_temp(0.)
        self.gcode.unrestrict_commands()
        self._enter("idle")
        self.result, self.message = result, message
        self.gcode.respond_raw("// action:prompt_end")
        self.gcode.respond_info(message + " Nozzle heater off.")

    def _stopped(self):
        # Klipper turns the heaters off itself.
        if self.stage != "idle":
            self._enter("idle")
            self.result, self.message = "failed", "The printer stopped."

    # Helpers

    def _enter(self, stage, timeout=None):
        self.stage = stage
        self.deadline = None
        if timeout is not None:
            self.deadline = self.reactor.monotonic() + timeout
            # Restart the idle timeout, which would release the motors. If it
            # is shorter than this stage, its commands are refused.
            self.printer.lookup_object("toolhead").get_last_move_time()

    def _tick(self, eventtime):
        if self.deadline is not None and eventtime >= self.deadline:
            self._heater().set_temp(0.)  # Never wait for the mutex to do this.
        try:
            with self.gcode.get_mutex():
                self._advance(self.reactor.monotonic())
        except Exception as exc:
            # An exception from a timer would shut Klipper down.
            logging.exception("nozzle_brush: stopping")
            self._finish("failed", str(exc))
        if self.stage == "idle":
            return self.reactor.NEVER
        return self.reactor.monotonic() + TICK

    def _advance(self, now):
        if self.deadline is None:
            return
        expired = now >= self.deadline
        if self.stage == "heating":
            temperature, target = self._heater().get_temp(now)
            if expired:
                self._finish("failed", "The nozzle didn't heat up in time.")
            elif not target:
                self._finish("cancelled", "The heater was turned off.")
            elif temperature >= self.target - TEMP_TOLERANCE:
                self._brush()
        elif expired and self.stage == "brushing":
            self._ask_hands_clear("Time is up.")
        elif expired:
            self._finish("done", "Nozzle brushing finished.")

    def _blocked(self):
        """Why the cycle can't start, or an empty string."""
        if self.stage != "idle":
            return BUSY
        box, engine = self.box, self.box.change_engine
        # Includes a paused print, whose bed must stay hot and whose resume
        # position, nozzle temperature and filament state belong to PAUSE.
        if engine._is_print_active() or box.pause_resume.is_paused:
            return "Finish or cancel the print before brushing the nozzle."
        probe = self.printer.lookup_object("manual_probe", None)
        if box._homing() or (
                probe is not None
                and probe.get_status(self.reactor.monotonic())["is_active"]):
            return "Wait for homing or calibration to finish."
        if (box.operation_depth or engine.running_operation() is not None
                or box.api.active is not None
                or box.finish_unload_job is not None):
            return "Wait for the filament operation to finish."
        return ""

    def _refuse(self, gcmd):
        raise gcmd.error(BUSY)

    def _heater(self):
        return self.printer.lookup_object("heaters").lookup_heater("extruder")

    def _prompt(self, text, *buttons):
        lines = ["begin Clean nozzle by hand", "text " + text]
        for button in buttons:
            label, action, *style = button.split("|")
            lines.append("button " + "|".join(
                [label, "NOZZLE_BRUSH ACTION=" + action, *style]))
        for line in (*lines, "show"):
            self.gcode.respond_raw("// action:prompt_" + line)

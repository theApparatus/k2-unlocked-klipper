# The shared cable's flight recorder and its decoder.
# This file may be distributed under the terms of the GNU GPLv3 license.
import contextlib
import importlib.util
import io
import logging
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "klippy"))
from extras import serial_485, serial_485_recorder as recorder

SPEC = importlib.util.spec_from_file_location(
    "serial485_decode", ROOT / "scripts/serial485_decode.py")
decode = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(decode)

POLL = serial_485.build_485_frame(1, 0x0a, header_byte=0xff)
REPLY = serial_485.build_485_frame(1, 0x0a, bytes((30, 40, 0, 0, 1, 15)))
FLOOD = serial_485.build_485_frame(0x20, 0, bytes((1, 2, 3, 4)))


class RecorderTests(unittest.TestCase):
    def setUp(self):
        logging.disable(logging.CRITICAL)
        self.addCleanup(logging.disable, logging.NOTSET)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        for name, value in (("CHECK_INTERVAL", .05), ("AFTER_SECONDS", .15),
                            ("QUIET_SECONDS", .5)):
            patch = mock.patch.object(recorder, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        self.stats = dict(rx_bytes=0, rx_invalid_crc=0, timeouts=0)
        self.objects = {
            "print_stats": {"state": "printing"},
            "toolhead": {"position": [1, 2, 3, 4], "print_time": 9.,
                         "estimated_print_time": 8.},
            "extruder": {"temperature": 219.6, "target": 220.},
        }
        reactor = mock.Mock()
        reactor.monotonic.side_effect = time.monotonic
        counters = self.folder / "counters"
        counters.write_text("serinfo:1.0\n4: uart:x tx:1 rx:2\n"
                            "5: uart:x tx:9 rx:8 fe:220000 brk:173000\n")
        self.printer = SimpleNamespace(
            bglogger=SimpleNamespace(
                baseFilename=str(self.folder / "klippy.log")),
            get_reactor=lambda: reactor, lookup_object=self.lookup)
        self.recorder = recorder.Recorder(
            self.printer, self.stats, "/dev/ttyS5", 230400, str(counters))
        self.recorder.start()
        self.addCleanup(self.finish)

    def lookup(self, name):
        if name == "box":
            engine = mock.Mock()
            engine.operation_status.return_value = {"step": "unload"}
            return SimpleNamespace(change_engine=engine)
        return SimpleNamespace(get_status=lambda now: self.objects[name])

    def finish(self):
        self.recorder.finish()
        if self.recorder.thread is not None:
            self.recorder.thread.join(5.)

    def receive(self, data):
        self.recorder.rx(data)
        self.stats["rx_bytes"] += len(data)

    def exchange(self, count=1):
        for _ in range(count):
            self.recorder.tx(POLL, time.monotonic())
            self.receive(REPLY)
            time.sleep(.01)

    def flood(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.receive(FLOOD * 5)
            time.sleep(.002)

    def files(self, count):
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            found = sorted(self.folder.glob("serial485-fault-*.gz"))
            if len(found) >= count > 0:
                break
            time.sleep(.02)
        return found

    def explain(self, path):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            decode.report(*decode.load(path))
        return out.getvalue()

    def test_normal_traffic_saves_nothing_and_stays_bounded(self):
        self.exchange(20)
        self.finish()
        self.assertEqual(self.files(0), [])
        for _ in range(recorder.KEEP_CHUNKS + 50):
            self.recorder.tx(POLL, time.monotonic())
        self.assertLessEqual(len(self.recorder.chunks), recorder.KEEP_CHUNKS)
        for _ in range(40):
            self.recorder.tx(bytes(recorder.KEEP_BYTES // 20), 0.)
        self.assertLessEqual(self.recorder.bytes, recorder.KEEP_BYTES)

    def test_flood_is_saved_once_with_what_came_before(self):
        self.recorder._sample(0.)
        self.exchange(5)
        self.flood(.6)
        files = self.files(1)
        time.sleep(.3)
        self.assertEqual(self.files(1), files)
        header, chunks = decode.load(files[0])
        self.assertEqual(header["reason"], "flood")
        self.assertIn("fe:220000", header["kernel_after"][1])
        sent = [c for c in chunks if c[0] == "tx"]
        self.assertEqual([c[3] for c in sent], [POLL] * 5)
        self.assertEqual(chunks, sorted(chunks, key=lambda c: c[1]))
        self.assertGreater(chunks[-1][2], header["fault_between"][1])
        text = self.explain(files[0])
        for part in ("repeat every 10 bytes", "X and Y belt sensors",
                     "nobody asked for", "printing, moving", "unload",
                     "CFS Box 1 (0x01) BOX_STATE", "Runs over 32: 0"):
            self.assertIn(part, text)

    def test_decoder_shows_a_run_the_belt_units_cannot_hold(self):
        chunks, t = [], 100.
        for gap in (.2, .001, .001):  # one poll, then two back to back
            for direction, raw in (("tx", POLL), ("rx", REPLY)):
                chunks.append((direction, t, t + len(raw) / 23040., raw))
                t = chunks[-1][2] + .001
            t += gap
        found = list(decode.runs(chunks, 230400, t))
        self.assertEqual([len(run) for _t, run in found], [18, 36])

    def test_checksum_burst_and_silence_are_saved(self):
        self.exchange()
        self.stats["rx_invalid_crc"] += recorder.CRC_BURST
        self.assertEqual(decode.load(self.files(1)[0])[0]["reason"],
                         "bad checksums")
        for path in self.files(1):
            path.unlink()
        time.sleep(1.)
        self.stats["timeouts"] += recorder.SILENT_TIMEOUTS
        self.assertEqual(decode.load(self.files(1)[0])[0]["reason"],
                         "silence")

    def test_ending_klipper_saves_a_fault_under_way(self):
        with mock.patch.object(recorder, "AFTER_SECONDS", 60.):
            self.flood(.2)
            self.finish()
        self.assertEqual(len(self.files(1)), 1)

    def test_old_files_go_and_a_full_disk_is_harmless(self):
        for day in range(recorder.KEEP_FILES + 2):
            (self.folder / ("serial485-fault-2020010%d-000000.gz" % day)
             ).write_bytes(b"")
        self.recorder._prune()
        self.assertEqual(len(self.files(0)), recorder.KEEP_FILES)
        self.recorder.directory = str(self.folder / "missing")
        self.flood(.4)
        self.finish()
        self.assertFalse(self.recorder.thread.is_alive())

    def test_without_a_log_file_nothing_starts(self):
        for bglogger in (None, mock.Mock()):
            idle = recorder.Recorder(SimpleNamespace(bglogger=bglogger),
                                     self.stats, "/dev/ttyS5", 230400)
            idle.start()
            self.assertIsNone(idle.thread)


if __name__ == "__main__":
    unittest.main()

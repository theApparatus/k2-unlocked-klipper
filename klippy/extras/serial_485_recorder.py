# Flight recorder for the shared CFS and motor cable.
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Keep the last traffic in memory and save it once when the cable fails.

The transport's own threads only append to a bounded list. Detection and file
writing happen in a separate thread, so nothing here can delay the reactor or
a reply. Read the saved file with scripts/serial485_decode.py.
"""
import gzip
import json
import logging
import os
import threading
import time
from collections import deque

KEEP_SECONDS = 60.
KEEP_BYTES = 512 * 1024
KEEP_CHUNKS = 20000
CHUNK_BYTES = 128
CHUNK_GAP = .0005       # reads closer than this are one chunk
CHECK_INTERVAL = .5
AFTER_SECONDS = 5.
QUIET_SECONDS = 60.     # healthy time before another fault is saved
KEEP_FILES = 5
MAX_FILE_BYTES = 2 * 1024 * 1024
SAMPLE_INTERVAL = 1.
CRC_BURST = 5           # bad checksums in one check
FLOOD_SHARE = .25       # of the wire time in one check
SILENT_TIMEOUTS = 8     # unanswered requests without a single byte
KERNEL_COUNTERS = "/proc/tty/driver/serial"
PREFIX = "serial485-fault-"


class Recorder:
    def __init__(self, printer, stats, port, baud, counters=KERNEL_COUNTERS):
        self.printer = printer
        self.stats = stats
        self.port = port
        self.baud = baud
        self.counters = counters
        self.lock = threading.Lock()
        self.chunks = deque()
        self.bytes = 0
        self.last_rx = None
        self.samples = deque(maxlen=int(KEEP_SECONDS / SAMPLE_INTERVAL))
        self.stop = threading.Event()
        self.thread = None
        self.timer = None
        self.directory = None

    # Called by the transport's threads

    def rx(self, data):
        now = time.monotonic()
        with self.lock:
            last = self.last_rx
            if (last is not None and now - last[1] < CHUNK_GAP
                    and len(last[3]) < CHUNK_BYTES):
                last[1] = now
                last[3] += data
                self.bytes += len(data)
            else:
                self.last_rx = [now, now, "rx", bytearray(data)]
                self._append(self.last_rx)

    def tx(self, data, start):
        with self.lock:
            self.last_rx = None
            self._append([start, time.monotonic(), "tx", data])

    def _append(self, chunk):
        chunks = self.chunks
        chunks.append(chunk)
        self.bytes += len(chunk[3])
        while (self.bytes > KEEP_BYTES or len(chunks) > KEEP_CHUNKS
               or chunk[0] - chunks[0][0] > KEEP_SECONDS):
            self.bytes -= len(chunks.popleft()[3])

    # Reactor

    def start(self):
        if self.thread is not None and self.thread.is_alive():
            return
        log = getattr(getattr(self.printer, "bglogger", None),
                      "baseFilename", None)
        if not isinstance(log, str):
            return
        self.directory = os.path.dirname(log)
        reactor = self.printer.get_reactor()
        if self.timer is None:
            self.timer = reactor.register_timer(self._sample)
        reactor.update_timer(self.timer, reactor.monotonic() + SAMPLE_INTERVAL)
        self.stop = threading.Event()
        self.thread = threading.Thread(
            target=self._run, args=(self.stop,),
            name="serial485-recorder", daemon=True)
        self.thread.start()

    def finish(self):
        """Klipper is ending: save a fault under way without waiting."""
        self.stop.set()

    def _sample(self, eventtime):
        """What the printer is doing, cheap enough for once a second."""
        sample = {"t": round(time.monotonic(), 3)}

        def status(name, *keys):
            try:
                values = self.printer.lookup_object(name).get_status(eventtime)
                sample[name] = {key: values[key] for key in keys
                                if key in values}
            except Exception:
                pass

        status("print_stats", "state")
        status("toolhead", "position", "homed_axes", "print_time",
               "estimated_print_time")
        status("extruder", "temperature", "target")
        status("heater_bed", "temperature", "target")
        try:
            engine = self.printer.lookup_object("box").change_engine
            sample["filament_change"] = engine.operation_status(eventtime)
        except Exception:
            pass
        self.samples.append(sample)
        return eventtime + SAMPLE_INTERVAL

    # Recorder thread

    def _counters(self):
        """The kernel's framing and break counts for this port, if readable."""
        try:
            line = os.path.realpath(self.port).rpartition("ttyS")[2] + ":"
            with open(self.counters) as f:
                for text in f:
                    if text.strip().startswith(line):
                        return text.strip()
        except OSError as exc:
            return "unreadable: %s" % exc
        return "port not listed"

    def _fault(self, before, now, elapsed):
        def grew(name):
            return now[name] - before[name]

        if grew("rx_bytes") > FLOOD_SHARE * elapsed * self.baud / 10.:
            return "flood"
        if grew("rx_invalid_crc") >= CRC_BURST:
            return "bad checksums"
        return None

    def _run(self, stop):
        try:
            before, checked = dict(self.stats), time.monotonic()
            answered = before
            counters, counted = self._counters(), checked
            healthy = checked - QUIET_SECONDS
            while not stop.wait(CHECK_INTERVAL):
                stats, now = dict(self.stats), time.monotonic()
                reason = self._fault(before, stats, now - checked)
                if stats["rx_bytes"] != answered["rx_bytes"]:
                    answered = stats
                elif (stats["timeouts"] - answered["timeouts"]
                        >= SILENT_TIMEOUTS):
                    reason = reason or "silence"
                began, before, checked = checked, stats, now
                if reason is None:
                    if now - counted >= 10. and now - healthy >= 10.:
                        counters, counted = self._counters(), now
                    continue
                if now - healthy >= QUIET_SECONDS:
                    self._save(stop, reason, began, now, counters, counted)
                    before, checked = dict(self.stats), time.monotonic()
                healthy = time.monotonic()
        except Exception:
            logging.exception("serial_485: recorder stopped")

    def _snapshot(self, since=None):
        with self.lock:
            self.last_rx = None  # its bytes are read outside the lock
            chunks = list(self.chunks)
        return [c for c in chunks if since is None or c[0] > since]

    def _save(self, stop, reason, began, found, counters, counted):
        # Copy the lead-up first: a flood pushes it out within seconds.
        lead = self._snapshot()
        counters_found = self._counters()
        stop.wait(AFTER_SECONDS)
        after = self._snapshot(lead[-1][0] if lead else None)
        header = {
            "format": "serial485-fault-1", "reason": reason,
            "port": self.port, "baud": self.baud,
            # Add this to any "t" for the time of day.
            "wall_minus_t": round(time.time() - time.monotonic(), 3),
            "fault_between": [round(began, 4), round(found, 4)],
            "kernel_before": [round(counted, 1), counters],
            "kernel_at_fault": [round(found, 1), counters_found],
            "kernel_after": [round(time.monotonic(), 1), self._counters()],
            "stats": dict(self.stats),
            "printer": list(self.samples),
        }
        path = os.path.join(
            self.directory, PREFIX + time.strftime("%Y%m%d-%H%M%S.gz"))
        try:
            size = 0
            with open(path + ".tmp", "wb") as raw:
                with gzip.open(raw, "wt", compresslevel=1) as out:
                    out.write(json.dumps(header) + "\n")
                    for count, chunk in enumerate(lead + after):
                        start, end, direction, data = chunk
                        line = '["%s",%.5f,%.5f,"%s"]\n' % (
                            direction, start, end, bytes(data).hex())
                        size += len(line)
                        if size > MAX_FILE_BYTES:
                            out.write('["cut",%.5f]\n' % start)
                            break
                        out.write(line)
                        if count % 200 == 199:
                            time.sleep(.002)  # let the reactor run
                raw.flush()
                os.fsync(raw.fileno())  # a power cycle often comes next
            os.rename(path + ".tmp", path)
            self._prune()
        except OSError as exc:
            logging.warning("serial_485: could not save the fault: %s", exc)
            return
        logging.warning("serial_485: %s on the shared cable, traffic saved "
                        "to %s", reason, path)

    def _prune(self):
        names = sorted(name for name in os.listdir(self.directory)
                       if name.startswith(PREFIX))
        for name in names[:-KEEP_FILES]:
            os.unlink(os.path.join(self.directory, name))

"""Exercise CFS status parsing across a real local serial transport."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import select
import sys
import threading
import time
import unittest

from test_serial_485 import Config, Printer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "klippy"))
from extras.box_protocol import BoxDriver, UnsupportedBoxStatus
from extras.serial_485 import Serial_485_Wrapper


@unittest.skipUnless(hasattr(os, "openpty"), "requires pseudo-terminals")
def version(number):
    from extras.serial_485 import build_485_frame

    return build_485_frame(1, 0x14, number + b"0" * 19)


class CFSStatusTransportTest(unittest.TestCase):
    def setUp(self):
        self.master, slave = os.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, slave)
        self.bus = Serial_485_Wrapper(Config(Printer()))
        self.bus.serial_port = os.ttyname(slave)
        self.addCleanup(self.bus._handle_disconnect)
        self.bus._handle_connect()
        self.assertTrue(self.bus.get_status(0.)["connected"])
        self.driver = BoxDriver(self.bus, 1)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.addCleanup(self.worker.shutdown)

    def exchange(self, *responses):
        # Fixed synthetic frames keep the peer independent of the host codec.
        future = self.worker.submit(self.driver.query_box_state, timeout=.5)
        self.answer(b"\x0a", responses[0])
        for payload, response in responses[1:]:
            self.answer(payload, response)
        return future.result(timeout=4.)

    def answer(self, payload, response):
        from extras.serial_485 import build_485_frame

        expected = build_485_frame(1, payload[0], payload[1:], header_byte=255)
        deadline = time.monotonic() + 2.
        request = bytearray()
        while len(request) < len(expected):
            remaining = max(0., deadline - time.monotonic())
            ready, _, _ = select.select([self.master], [], [], remaining)
            self.assertTrue(ready, "no CFS request")
            part = os.read(self.master, len(expected) - len(request))
            self.assertTrue(part)
            request.extend(part)
        self.assertEqual(request, expected)
        if response is None:
            return
        frame = (bytes.fromhex(response) if isinstance(response, str)
                 else response)
        self.assertEqual(os.write(self.master, frame), len(frame))

    def test_short_status_then_slot_event_then_normal_poll(self):
        # Four bytes at status 0 lack the downstream lane mask. The next
        # poll may legitimately have four event bytes at status 0x30.
        with self.assertRaises(UnsupportedBoxStatus):
            self.exchange("f70107000a1b2a0000e7", (b"\x14", version(b"122")))
        event = self.exchange("f70107300a0001020323")
        self.assertEqual(event.slot_events, (0, 1, 2, 3))
        self.assertIsNone(event.downstream_mask)
        normal = self.exchange("f70109000a1b2a0000020fff")
        self.assertEqual((normal.temp_c, normal.humidity_pct), (27, 42))
        self.assertEqual(normal.downstream_mask, 2)
        self.assertIsNone(normal.slot_events)
        stats = self.bus.get_status(0.)
        self.assertEqual((stats["tx_frames"], stats["rx_frames"]), (4, 4))
        self.assertEqual((stats["crc_errors"], stats["timeouts"]), (0, 0))

    def test_sensor_timeout_blocks_an_ambiguous_second_request(self):
        from extras.serial_485 import build_485_frame

        for addr, selector in ((1, 0), (2, 1)):
            driver = BoxDriver(self.bus, addr)
            read = [driver.query_slot_mask, driver.query_hub_mask]
            first = self.worker.submit(read[selector], timeout=.2)
            expected = build_485_frame(addr, 8, [selector], header_byte=255)
            self.assertTrue(select.select([self.master], [], [], 1.)[0])
            self.assertEqual(os.read(self.master, 512), expected)
            self.assertIsNone(first.result(timeout=2.))

            # Deliver the missing reply while the next selector is requested.
            second = self.worker.submit(read[1 - selector], timeout=.5)
            sent = select.select([self.master], [], [], .1)[0]
            if sent:
                os.read(self.master, 512)
            os.write(self.master, build_485_frame(addr, 8, [1]))
            self.assertIsNone(second.result(timeout=2.))
            self.assertFalse(sent)
            self.assertIsNone(read[selector](timeout=.1))
        self.assertEqual(self.bus.get_status(0.)["tx_frames"], 2)
        self.assertEqual(self.bus.get_status(0.)["blocked_cfs_masks"], [1, 2])
        # A first status reply can itself be late. The second cannot, and
        # any earlier sensor reply has arrived before it.
        for blocked in ([1, 2], [2]):
            self.assertEqual(self.exchange("f70109000a1b2a0000020fff")
                             .downstream_mask, 2)
            self.assertEqual(
                self.bus.get_status(0.)["blocked_cfs_masks"], blocked)

    def test_overlapping_113_status_reads_both_succeed(self):
        # The status poll can resume while a tool change reads the state.
        from extras.serial_485 import build_485_frame

        replies = {
            b"\x0a": bytes.fromhex("f70107000a1b2a0000e7"),
            b"\x14": version(b"113"),
            b"\x08\x01": build_485_frame(1, 8, [2]),
        }
        done = threading.Event()
        data = bytearray()

        def controller():
            while not done.is_set():
                if select.select([self.master], [], [], .02)[0]:
                    data.extend(os.read(self.master, 512))
                while len(data) > 2 and len(data) >= data[2] + 3:
                    size = data[2] + 3
                    frame = bytes(data[:size])
                    del data[:size]
                    os.write(self.master, replies[frame[4:-1]])

        def read(_):
            return [self.driver.query_box_state(timeout=.5)
                    for _ in range(25)]

        thread = threading.Thread(target=controller)
        thread.start()
        try:
            with ThreadPoolExecutor(2) as readers:
                results = sum(readers.map(read, range(2)), [])
        finally:
            done.set()
            thread.join()
        self.assertEqual([r.downstream_mask if r else None for r in results],
                         [2] * 50)

    def test_113_status_survives_a_lost_lane_reply(self):
        from extras.serial_485 import build_485_frame

        lane = build_485_frame(1, 8, [2])
        short = "f70107000a1b2a0000e7"
        reply = self.exchange(
            short, (b"\x14", version(b"113")), (b"\x0a", short),
            (b"\x08\x01", None),
            (b"\x0a", short), (b"\x0a", short),
            (b"\x08\x01", lane), (b"\x08\x01", lane))
        self.assertEqual((reply.temp_c, reply.humidity_pct,
                          reply.downstream_mask), (27, 42, 2))
        self.assertTrue(self.driver.legacy)
        self.assertFalse(self.driver.reader_ready)
        self.assertEqual(self.bus.get_status(0.)["blocked_cfs_masks"], [])

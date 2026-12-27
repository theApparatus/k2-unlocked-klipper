"""Exercise Klippy's CFS polling through a local PTY and Unix socket.

Run with the hostsimulator dictionary built by Klipper CI. MCU traffic goes
to files. Only the CFS port uses a serial transport, backed by this test.
"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "klippy"))
from extras.serial_485 import build_485_frame, check_485_frame_crc


def require(condition, detail):
    if not condition:
        raise AssertionError(detail)


class VirtualCFS:
    """Four addressed controllers. Only idle operations are supported."""

    def __init__(self):
        self.short = True
        self.short_replies = 0
        self.verified = set()
        self.policies = set()
        self.lanes = {}
        self.pending = bytearray()

    def reply(self, frame):
        require(check_485_frame_crc(frame)[0], "invalid host frame")
        address, _, header, command = frame[1:5]
        require((address, command) != (0xfe, 0xa1),
                "unexpected rediscovery of a responding CFS")
        require(1 <= address <= 4, "unexpected address %d" % address)
        present = 1 << (address - 1)
        state = bytes((25 + address, 42, 0, 0))
        if address != 1 or not self.short:
            state += bytes((self.lanes.get(address, 0), present))
        elif command == 0x0a:
            self.short_replies += 1
        if command == 0x0a and len(state) == 6:
            self.verified.add(address)
        if command == 0x0d:
            require(len(self.verified) == 4, "reader write before status")
            require(address not in self.policies, "duplicate reader policy")
            self.policies.add(address)
        responses = {
            (0, 0xa2, b""): bytes((1, 0)) + bytes([address]) * 12,
            (255, 0x0d, bytes((0, 0))): b"",
            (255, 0x08, bytes((0,))): bytes([present]),
            (255, 0x0a, b""): state,
            (255, 0x05, b""): bytes([2]),
            (255, 0x14, b""): b"122" + b"0" * 19,
        }
        key = header, command, bytes(frame[5:-1])
        require(key in responses, "unexpected CFS request %r" % (key,))
        return build_485_frame(address, command, responses[key])

    def service(self, master):
        data = os.read(master, 1024)
        require(data, "CFS port closed")
        self.pending.extend(data)
        while len(self.pending) >= 3:
            size = self.pending[2] + 3
            if len(self.pending) < size:
                return
            frame = self.pending[:size]
            del self.pending[:size]
            reply = self.reply(frame)
            require(os.write(master, reply) == len(reply), "short PTY write")


@contextmanager
def klippy(directory, dictionary, slave):
    cfg = directory / "printer.cfg"
    template = Path(__file__).with_suffix(".cfg").read_text()
    cfg.write_text(template.format(port=os.ttyname(slave), gcodes=directory))
    api = directory / "klippy.sock"
    command = [
        sys.executable, str(ROOT / "klippy/klippy.py"), str(cfg),
        "-a", str(api), "-I", str(directory / "input"),
        "-o", str(directory / "output"), "-d", str(dictionary),
        "-d", "nozzle_mcu=" + str(dictionary),
    ]
    with tempfile.TemporaryFile() as log:
        process = subprocess.Popen(command, cwd=directory, stdout=log,
                                   stderr=subprocess.STDOUT)
        try:
            yield process, api
        except Exception:
            log.seek(0)
            print(log.read().decode(errors="replace")[-3000:], file=sys.stderr)
            raise
        finally:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def scenario():
    """Advance only on published snapshots, never on elapsed sleeps."""
    bus = VirtualCFS()
    box = yield bus
    while not any(u["fault"] for u in box["boxes"]):
        require(all(u["online"] for u in box["boxes"]),
                "responding CFS was marked offline")
        box = yield bus
    units = box["boxes"]
    require([u["address"] for u in units] == [1, 2, 3, 4], units)
    require(all(u["online"] for u in units), units)
    require(units[0]["status"] == "UNSUPPORTED_STATUS", units)
    require(units[0]["fault"]["status"] == "UNSUPPORTED_STATUS", units)
    require(all(u["temp_c"] == 25 + u["address"] for u in units[1:]), units)
    require(not box["data_ready"] and box["loaded_slot"] is None, box)
    # Maintain the short response across the normal offline threshold.
    while bus.short_replies < 3:
        box = yield bus
        require(not box["data_ready"] and box["boxes"][0]["online"], box)
    bus.short = False
    while not box["data_ready"] or len(bus.policies) != 4:
        box = yield bus
    require(all(u["fault"] is None for u in box["boxes"]), box["boxes"])
    present = [s["index"] for s in box["slots"]
               if s["present"] and not s["external"]]
    require(present == [0, 5, 10, 15], present)
    bus.lanes = {1: 1, 2: 4}
    while not any(u["fault"] for u in box["boxes"]):
        box = yield bus
    require(len(box["boxes"]) == 4, box)
    for unit in box["boxes"][:2]:
        require(unit["fault"]["status"] == "PATH_CONFLICT", unit)
    require(box["loaded_slot"] == -1, box)
    bus.lanes.clear()
    while any(u["fault"] for u in box["boxes"]):
        box = yield bus
    require(box["data_ready"] and box["loaded_slot"] == -1, box)
    require(len(box["boxes"]) == 4, box)
    require(all(u["online"] for u in box["boxes"]), box)


def observe(process, api, master, client):
    script = scenario()
    bus = next(script)
    deadline = time.monotonic() + 60.
    buffer = bytearray()
    connected = False
    pending = False
    next_query = 0.
    query = {"id": 1, "method": "objects/query",
             "params": {"objects": {"box": None, "webhooks": ["state"],
                                    "serial_485 serial485": None}}}
    while time.monotonic() < deadline:
        require(process.poll() is None, "Klippy exited")
        if not connected and api.exists():
            try:
                client.connect(str(api))
                connected = True
            except ConnectionRefusedError:
                pass
        if connected and not pending and time.monotonic() >= next_query:
            client.sendall(json.dumps(query).encode() + b"\x03")
            pending = True
        readers = [master, client] if connected else [master]
        ready, _, _ = select.select(readers, [], [], .05)
        if master in ready:
            bus.service(master)
        if client not in ready:
            continue
        data = client.recv(65536)
        require(data, "webhooks disconnected")
        buffer.extend(data)
        while 3 in buffer:
            raw, _, buffer = buffer.partition(b"\x03")
            response = json.loads(raw)
            require("error" not in response, response)
            pending = False
            next_query = time.monotonic() + .2
            status = response["result"]["status"]
            if status["webhooks"]["state"] == "startup":
                continue
            require(status["webhooks"]["state"] == "ready", status)
            serial = status["serial_485 serial485"]
            require(not serial["timeouts"] and not serial["crc_errors"], serial)
            try:
                script.send(status["box"])
            except StopIteration:
                return
    raise AssertionError("timed out waiting for CFS status transitions")


def flooded(process, api, master, client):
    """Start with one device repeating itself at full line rate."""
    noise = build_485_frame(0x22, 0x00, bytes(4)) * 400
    query = {"id": 1, "method": "objects/query",
             "params": {"objects": {"box": None, "webhooks": ["state"],
                                    "serial_485 serial485": None}}}
    require(select.select([master], [], [], 60.)[0], "no CFS request")
    os.set_blocking(master, False)
    deadline = time.monotonic() + 60.
    last = time.monotonic()
    buffer = bytearray()
    connected = pending = False
    measured = None
    while time.monotonic() < deadline:
        require(process.poll() is None, "Klippy exited")
        time.sleep(.005)
        now = time.monotonic()
        size, last = int((now - last) * 23040), now
        try:
            os.write(master, noise[:size])
        except BlockingIOError:
            pass
        try:
            os.read(master, 1024)
        except BlockingIOError:
            pass
        if not connected and api.exists():
            client.connect(str(api))
            connected = True
        if connected and not pending:
            client.sendall(json.dumps(query).encode() + b"\x03")
            pending = True
        if not connected or not select.select([client], [], [], 0.)[0]:
            continue
        buffer.extend(client.recv(65536))
        if 3 not in buffer:
            continue
        raw, _, buffer = buffer.partition(b"\x03")
        pending = False
        status = json.loads(raw)["result"]["status"]
        box = status["box"]
        if not box.get("driver_ready"):
            continue
        require(status["webhooks"]["state"] == "ready", status["webhooks"])
        require(status["serial_485 serial485"]["line_fault"] == "flooded",
                status["serial_485 serial485"])
        require(not box["cfs_ready"] and not box["cfs_manual_ready"], box)
        require("cable" in box["startup_error"], box["startup_error"])
        if measured is None:
            measured = now, process_seconds(process)
        elif now - measured[0] >= 5.:
            return (process_seconds(process) - measured[1]) / (
                now - measured[0])
    raise AssertionError("timed out waiting for the flooded cable")


def process_seconds(process):
    stat = Path("/proc/%d/stat" % process.pid).read_text().rpartition(")")[2]
    return sum(map(int, stat.split()[11:13])) / os.sysconf("SC_CLK_TCK")


def main(dictionary):
    run(dictionary, observe)
    print("PASS: four CFS units, short status, recovery and lane conflict")
    print("PASS: flooded cable is named and not ready, %.0f%% CPU"
          % (100. * run(dictionary, flooded)))


def run(dictionary, check):
    master, slave = os.openpty()
    try:
        with tempfile.TemporaryDirectory(dir="/tmp") as tmp:
            with klippy(Path(tmp), dictionary, slave) as (process, api):
                with socket.socket(socket.AF_UNIX) as client:
                    client.settimeout(2.)
                    return check(process, api, master, client)
    finally:
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(strict=True))

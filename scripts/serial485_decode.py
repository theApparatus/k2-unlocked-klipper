#!/usr/bin/env python3
"""Explain a serial485-fault-*.gz file saved by Klipper's bus recorder.

Usage: serial485_decode.py FILE [--all]     (--all lists every frame)
"""
import argparse
from collections import Counter
import gzip
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "klippy"))
from extras.serial_485 import (PACK_HEAD, check_485_frame_crc,
                               get_address_desc, get_func_desc)

# The belt sensors end a frame after 6 ms of silence and keep 32 bytes.
# Longer runs overwrite their own memory (firmware bet0_000_001).
BELT_GAP = .006
BELT_BUFFER = 32


def load(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt") as f:
        header = json.loads(f.readline())
        if header.get("format") != "serial485-fault-1":
            raise SystemExit("%s is not a bus recording" % path)
        chunks = []
        for line in f:
            row = json.loads(line)
            if row[0] == "cut":
                print("The file reached its size limit at t=%.3f." % row[1])
                break
            chunks.append((row[0], row[1], row[2], bytes.fromhex(row[3])))
    return header, chunks


def byte_times(chunk, baud):
    """When each byte was on the cable, as well as the reads can tell."""
    direction, start, end, raw = chunk
    step = 10. / baud
    if direction == "tx":
        return [start + step * i for i in range(len(raw))]
    return [end - step * (len(raw) - i) for i in range(len(raw))]


def frames(chunks, baud):
    """Yield (time, direction, frame) for everything with a good checksum."""
    data, times = bytearray(), []
    for chunk in chunks:
        direction, start, end, raw = chunk
        if direction == "tx":
            yield start, "tx", raw
            continue
        data += raw
        times += byte_times(chunk, baud)
        i = 0
        while i < len(data):
            if data[i] != PACK_HEAD:
                i += 1
                continue
            if len(data) - i < 3:
                break
            size = data[i + 2] + 3
            if size >= 6 and len(data) - i < size:
                if end - times[i] < .1:
                    break
            elif size >= 6 and check_485_frame_crc(data[i:i + size])[0]:
                yield times[i], "rx", bytes(data[i:i + size])
                i += size
                continue
            i += 1
        del data[:i], times[:i]


def describe(frame):
    return "%s (0x%02X) %s" % (get_address_desc(frame[1]), frame[1],
                               get_func_desc(frame[1], frame[4]))


def repetition(data, longest=300):
    """The shortest period in which nearly every byte repeats."""
    data = data[-6000:]
    for period in range(1, min(longest, len(data) // 3) + 1):
        same = sum(a == b for a, b in zip(data, data[period:]))
        if same >= .95 * (len(data) - period):
            return period, data[-period:]
    return None


def runs(chunks, baud, limit):
    """Yield (time, bytes) heard without a gap that ends a belt frame."""
    run, began, last = bytearray(), None, None
    for chunk in chunks:
        for t, byte in zip(byte_times(chunk, baud), chunk[3]):
            if t >= limit:
                break
            if last is None or t - last >= BELT_GAP:
                if run:
                    yield began, bytes(run)
                run, began = bytearray(), t
            run.append(byte)
            last = t
    if run:
        yield began, bytes(run)


def report(header, chunks, every=False):
    begin = header["fault_between"][0]
    wall = header["wall_minus_t"]

    def say(text, *args):
        print(text % args if args else text)

    say("%s on %s, first seen %s", header["reason"].capitalize(),
        header["port"], time.strftime(
            "%Y-%m-%d %H:%M:%S", time.localtime(begin + wall)))
    say("\nTimes below are seconds from the start of that check.")
    say("\nKernel counters (fe = framing errors, brk = breaks):")
    for name in ("kernel_before", "kernel_at_fault", "kernel_after"):
        say("  %+8.1f  %s", header[name][0] - begin, header[name][1])
    say("\nThe printer:")
    for sample in header["printer"][-12:]:
        sample = dict(sample)
        t = sample.pop("t") - begin
        head = sample.get("toolhead", {})
        moving = (head.get("print_time", 0.)
                  > head.get("estimated_print_time", 0.))
        change = sample.get("filament_change") or {}
        say("  %+8.1f  %s, %s, nozzle %s, bed %s, filament change %s", t,
            sample.get("print_stats", {}).get("state", "?"),
            "moving" if moving else "still",
            "%(temperature).0f/%(target).0f" % sample["extruder"]
            if sample.get("extruder") else "?",
            "%(temperature).0f/%(target).0f" % sample["heater_bed"]
            if sample.get("heater_bed") else "?",
            json.dumps(change) if change else "none")

    good = list(frames(chunks, header["baud"]))
    received = Counter()
    for direction, _start, end, raw in chunks:
        if direction == "rx":
            received[int((end - begin) // 1)] += len(raw)
    valid, sent, senders = Counter(), Counter(), {}
    for t, direction, frame in good:
        second = int((t - begin) // 1)
        if direction == "tx":
            sent[second] += 1
        else:
            valid[second] += len(frame)
            senders.setdefault(second, Counter())[frame[1]] += 1
    say("\nSecond  sent  bytes in  readable  senders")
    for second in sorted(set(received) | set(sent)):
        if second < -10 and not every:
            continue
        say("%+6d  %4d  %8d  %7.0f%%  %s", second, sent[second],
            received[second],
            100. * valid[second] / max(1, received[second]),
            ", ".join("0x%02X x%d" % item for item in senders.get(
                second, Counter()).most_common(4)))

    asked = None
    strange = None
    for t, direction, frame in good:
        if direction == "tx":
            asked = frame
        elif asked is None or frame[4] != asked[4] or (
                asked[1] < 0xFE and frame[1] != asked[1]):
            strange = t
            say("\nFirst frame nobody asked for: %+.4f  %s  %s", t - begin,
                describe(frame), frame.hex())
            break
    limit = strange if strange is not None else header["fault_between"][1]
    say("\nLast traffic before that:")
    for t, direction, frame in [g for g in good if g[0] < limit][-10:]:
        say("  %+9.4f  %s  %-34s %s", t - begin, direction, describe(frame),
            frame.hex())

    late = b"".join(c[3] for c in chunks if c[0] == "rx" and c[1] > begin)
    found = repetition(late) if len(late) >= 200 else None
    if found:
        say("\nThe bytes repeat every %d bytes: %s", found[0],
            found[1].hex())
    elif late:
        say("\nThe bytes after the fault began do not repeat.")
    total = sum((c for s, c in senders.items() if s >= 0), Counter())
    if total and total.most_common(1)[0][1] >= 20:
        address = total.most_common(1)[0][0]
        say("Most readable frames come from %s (0x%02X).",
            get_address_desc(address), address)
        if address == 0x20:
            say("No device uses 0x20. The X and Y belt sensors (0x21, 0x22) "
                "talking at once\nlook like this, because a 0 wins on the "
                "cable.")

    early = list(runs(chunks, header["baud"], limit))
    risky = [run for run in early if len(run[1]) > BELT_BUFFER]
    say("\nLongest run of bytes without a 6 ms gap before the fault: %d. "
        "Runs over %d: %d.", max([len(r[1]) for r in early] or [0]),
        BELT_BUFFER, len(risky))
    if risky:
        t, run = risky[-1]
        say("The belt sensors can only hold %d. The last such run began at "
            "%+.4f:\n  %s", BELT_BUFFER, t - begin, run.hex())
    if every:
        say("\nEvery readable frame:")
        for t, direction, frame in good:
            say("  %+9.4f  %s  %-34s %s", t - begin, direction,
                describe(frame), frame.hex())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("--all", action="store_true")
    args = parser.parse_args()
    report(*load(args.file), every=args.all)


if __name__ == "__main__":
    main()

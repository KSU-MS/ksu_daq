#!/usr/bin/env python3
"""Parity: the Python and C++ loggers record the same vcan0 traffic, and their recordings
must hold the same topics and, per topic, the same messages in the same order. Log times
are not compared: the Python logger stamps the write time, the C++ one the kernel receive
time.

The traffic is every frame of the vehicle's decoder test vectors (codegen/gen_test_vectors.py:
random, every multiplexer value, every choice, short frames), sent in order.

Usage (as root in a network namespace with vcan0 up, e.g. unshare -rn):
  parity.py <runner.py> <ksu_can.bin> <car.dbc> <ksu_daq binary> <decode_vectors.txt> <out dir>
"""
import asyncio
import signal
import sys
import time
from collections import defaultdict
from pathlib import Path

import can
from mcap.reader import make_reader

runner, schema, dbc, cpp, vectors, out = sys.argv[1:7]
out = Path(out)
RATE = 1000  # frames/s, well under what the Python logger keeps up with


def recording(directory: Path) -> dict[str, list[bytes]]:
    files = sorted(directory.glob("*.mcap"))
    assert len(files) == 1, f"{directory}: {files}"
    topics = defaultdict(list)
    with open(files[0], "rb") as f:
        for _, channel, message in make_reader(f).iter_messages(log_time_order=False):
            if channel.topic.endswith("_data"):
                topics[channel.topic].append(message.data)
    return topics


async def main():
    py_dir, cpp_dir = out / "python", out / "cpp"
    py_dir.mkdir(parents=True)
    cpp_dir.mkdir(parents=True)
    py = await asyncio.create_subprocess_exec(runner, "--schema", schema, "--dbc", dbc, "--recordings", str(py_dir),
                                              "--can-interface", "vcan0")
    cp = await asyncio.create_subprocess_exec(cpp, "-c", "vcan0", "-r", str(cpp_dir), "--port", "8766", "-s", "0")
    await asyncio.sleep(5)  # the Python logger takes a while to start

    bus = can.Bus(interface="socketcan", channel="vcan0")
    sent = 0
    start = time.monotonic()
    for line in open(vectors):
        key, data, _ = line.split()
        key = int(key, 16)
        bus.send(can.Message(arbitration_id=key & 0x1FFFFFFF, is_extended_id=bool(key >> 31),
                             data=b"" if data == "-" else bytes.fromhex(data)))
        sent += 1
        if (delay := start + sent / RATE - time.monotonic()) > 0:
            await asyncio.sleep(delay)
    bus.shutdown()
    print(f"sent {sent} frames in {time.monotonic() - start:.1f} s")
    await asyncio.sleep(3)

    for proc in (py, cp):
        proc.send_signal(signal.SIGINT)
    codes = [await asyncio.wait_for(p.wait(), 20) for p in (py, cp)]
    print(f"exit codes: python {codes[0]}, c++ {codes[1]}")

    python, cpp_topics = recording(py_dir), recording(cpp_dir)
    failures = 0
    for topic in sorted(set(python) | set(cpp_topics)):
        a, b = python.get(topic, []), cpp_topics.get(topic, [])
        if a != b:
            failures += 1
            first = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
            print(f"DIFFERS {topic}: python {len(a)}, c++ {len(b)} messages; first difference at #{first}")
    total = sum(len(v) for v in python.values())
    print(f"{len(python)} topics and {total} messages from the Python logger, "
          f"{len(cpp_topics)} topics and {sum(len(v) for v in cpp_topics.values())} from the C++ one")
    if failures or codes[1] != 0:
        print("FAIL")
        sys.exit(1)
    print("PASS")


asyncio.run(main())

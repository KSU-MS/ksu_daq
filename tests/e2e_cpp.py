#!/usr/bin/env python3
"""The C++ logger end to end on vcan0: CAN frames in; the Foxglove live view, the recording
services and the MCAP files out.

Usage (as root in a network namespace with vcan0 up, e.g. unshare -rn):
  e2e_cpp.py <ksu_daq binary> <car.dbc> <recordings dir>

Exits non-zero, saying why, on the first thing that's wrong.
"""
import asyncio
import json
import os
import signal
import struct
import sys
from pathlib import Path

import can
import cantools
import websockets
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
from mcap.reader import make_reader

binary, dbc_path, rec = sys.argv[1], sys.argv[2], Path(sys.argv[3])
db = cantools.database.load_file(dbc_path)
NAMES = ["vectornav_attitude", "vectornav_gyro", "vectornav_velocity"]
MESSAGES = [db.get_message_by_name(n) for n in NAMES]
UNKNOWN_ID = next(i for i in range(0x7FF, 0, -1) if all(m.frame_id != i for m in db.messages))


def check(ok, what):
    if not ok:
        print(f"FAIL: {what}")
        sys.exit(1)
    print(f"ok: {what}")


def sample(message, k):
    """Values on each signal's scale grid, different per k."""
    values = {}
    for s in message.signals:
        if s.choices:
            values[s.name] = list(s.choices.keys())[k % len(s.choices)]
        else:
            lo = s.minimum if s.minimum is not None else 0
            values[s.name] = lo + (k + 1) * 3 * (s.scale or 1)
    return values


class Client:
    """Just enough of the Foxglove WebSocket protocol."""

    def __init__(self, ws):
        self.ws, self.channels, self.services = ws, {}, {}
        self.subs, self.received, self.responses = {}, {}, {}

    async def pump(self, seconds):
        loop = asyncio.get_running_loop()
        end = loop.time() + seconds
        while (left := end - loop.time()) > 0:
            try:
                m = await asyncio.wait_for(self.ws.recv(), left)
            except asyncio.TimeoutError:
                break
            if isinstance(m, str):
                j = json.loads(m)
                if j["op"] == "advertise":
                    self.channels.update({c["topic"]: c for c in j["channels"]})
                elif j["op"] == "advertiseServices":
                    self.services.update({s["name"]: s["id"] for s in j["services"]})
            elif m[0] == 0x01:  # message data
                sub, _ = struct.unpack_from("<IQ", m, 1)
                self.received.setdefault(self.subs[sub], []).append(m[13:])
            elif m[0] == 0x03:  # service call response
                _, call, enc_len = struct.unpack_from("<III", m, 1)
                self.responses[call] = json.loads(m[13 + enc_len:])

    async def subscribe(self, topics):
        subs = []
        for topic in topics:
            sub = len(self.subs) + 1
            self.subs[sub] = topic
            subs.append({"id": sub, "channelId": self.channels[topic]["id"]})
        await self.ws.send(json.dumps({"op": "subscribe", "subscriptions": subs}))

    async def call(self, name, call_id):
        enc = b"json"
        await self.ws.send(struct.pack("<BIII", 0x02, self.services[name], call_id, len(enc)) + enc + b"{}")
        for _ in range(30):
            await self.pump(0.1)
            if call_id in self.responses:
                return self.responses[call_id]
        return None


def send(bus, k):
    for m in MESSAGES:
        bus.send(can.Message(arbitration_id=m.frame_id, data=m.encode(sample(m, k)), is_extended_id=False))
    bus.send(can.Message(arbitration_id=UNKNOWN_ID, data=bytes(8), is_extended_id=False))


async def main():
    proc = await asyncio.create_subprocess_exec(binary, "-c", "vcan0", "-r", str(rec), "-s", "0")
    await asyncio.sleep(1.5)
    ws = await websockets.connect("ws://127.0.0.1:8765", subprotocols=["foxglove.sdk.v1"], max_size=None)
    client = Client(ws)
    await client.pump(1.0)
    check(all(n + "_data" in client.channels for n in NAMES), f"{len(client.channels)} channels advertised")
    check({"/ksu_daq/start_recording", "/ksu_daq/stop_recording", "/ksu_daq/rotate"} <= set(client.services),
          "recording services advertised")
    await client.subscribe([n + "_data" for n in NAMES] + ["/ksu_daq/status"])
    await client.pump(0.3)

    bus = can.Bus(interface="socketcan", channel="vcan0")
    for k in range(5):
        send(bus, k)  # file 1
    await client.pump(0.5)
    r = await client.call("/ksu_daq/rotate", 1)
    check(r and r["success"], f"rotate: {r}")
    for k in range(5, 8):
        send(bus, k)  # file 2
    await client.pump(0.5)
    r = await client.call("/ksu_daq/stop_recording", 2)
    check(r and r["success"], f"stop_recording: {r}")
    for k in range(8, 10):
        send(bus, k)  # live only
    await client.pump(0.5)
    r = await client.call("/ksu_daq/start_recording", 3)
    check(r and r["success"], f"start_recording: {r}")
    for k in range(10, 12):
        send(bus, k)  # file 3
    await client.pump(1.5)  # a status tick

    for n in NAMES:
        check(len(client.received.get(n + "_data", [])) == 12, f"live {n}: {len(client.received.get(n + '_data', []))}/12")
    status = json.loads(client.received["/ksu_daq/status"][-1])
    print("status:", status)
    check(status["recording"] and status["vcan0_unknown_frames"] == 12, "status counts the unknown frames")

    await ws.close()
    bus.shutdown()
    proc.send_signal(signal.SIGINT)
    check(await asyncio.wait_for(proc.wait(), 10) == 0, "exits 0 on SIGINT")

    files = sorted(rec.glob("*.mcap"), key=os.path.getmtime)
    check(len(files) == 3, f"three recordings: {[f.name for f in files]}")
    expected = [range(0, 5), range(5, 8), range(10, 12)]
    for f, ks in zip(files, expected):
        with open(f, "rb") as fh:
            reader = make_reader(fh)
            summary = reader.get_summary()  # None if the file wasn't closed
            check(summary is not None, f"{f.name} has its summary and footer")
            metadata = {m.name: m.metadata for m in reader.iter_metadata()}
            check(metadata.get("ksu_daq", {}).get("vehicle") not in (None, ""), f"{f.name} metadata {metadata}")
            attachments = {a.name for a in reader.iter_attachments()}
            check(attachments == {"car.dbc", "ksu_can.proto"}, f"{f.name} attachments {attachments}")

            got = {}
            for schema, channel, message in reader.iter_messages(topics=[n + "_data" for n in NAMES]):
                fds = descriptor_pb2.FileDescriptorSet.FromString(schema.data)
                pool = descriptor_pool.DescriptorPool()
                for fd in fds.file:
                    pool.Add(fd)
                cls = message_factory.GetMessageClass(pool.FindMessageTypeByName(schema.name))
                got.setdefault(channel.topic[:-5], []).append(cls.FromString(message.data))
            for m in MESSAGES:
                msgs = got.get(m.name.lower(), [])
                check(len(msgs) == len(ks), f"{f.name} {m.name}: {len(msgs)} messages, want {len(ks)}")
                for pb, k in zip(msgs, ks):
                    want = m.decode(m.encode(sample(m, k)))
                    for s in m.signals:
                        g, w = getattr(pb, s.name), want[s.name]
                        if abs(float(g) - float(w)) > 1e-3 * max(1.0, abs(float(w))):
                            check(False, f"{m.name}.{s.name}: {g} != {w}")
    print("PASS")


asyncio.run(main())

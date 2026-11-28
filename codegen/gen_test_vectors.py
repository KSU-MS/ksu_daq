#!/usr/bin/env python3
"""Frames and what the Python logger makes of them, for checking the C++ decoders.

Usage: gen_test_vectors.py <car.dbc> <ksu_can.bin> <out.txt> [frames per message]

Each line: <frame key, hex> <data, hex> <serialized message, hex | DROP>. The key is the
frame ID, with bit 31 set for an extended ID. DROP means the Python logger drops the frame
(cantools or protobuf raised), and the C++ decoder must drop it too.

The expected message comes from the same steps as the Python logger: cantools
decode_message, then pack_protobuf_msg (copied below from py_data_acq
common/protobuf_helpers.py, which imports the default vehicle's module at load time).
"""
import random
import sys

import cantools
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory


def pack_protobuf_msg(cantools_dict: dict, msg_name: str, message_classes):
    # py_data_acq/py_data_acq/common/protobuf_helpers.py, unchanged but for the prints
    if msg_name in message_classes:
        pb_msg = message_classes[msg_name]()
    for key in cantools_dict.keys():
        try:
            setattr(pb_msg, key, cantools_dict[key])
        except TypeError:
            expected_type = type(getattr(pb_msg, key))
            try:
                converted_value = expected_type(cantools_dict[key])
                setattr(pb_msg, key, converted_value)
            except ValueError:
                pass
    return pb_msg


def message_classes(bin_path: str) -> dict:
    fds = descriptor_pb2.FileDescriptorSet.FromString(open(bin_path, "rb").read())
    pool = descriptor_pool.DescriptorPool()
    for file in fds.file:
        pool.Add(file)
    classes = {}
    for file in fds.file:
        for name in pool.FindFileByName(file.name).message_types_by_name:
            classes[name] = message_factory.GetMessageClass(pool.FindMessageTypeByName(name))
    return classes


def raw_value(rng: random.Random, signal) -> int:
    if signal.is_signed:
        return rng.randint(-(1 << (signal.length - 1)), (1 << (signal.length - 1)) - 1)
    return rng.randint(0, (1 << signal.length) - 1)


def frames(rng: random.Random, message, count: int):
    """Random bytes, plus frames encoded with every multiplexer value and every choice."""
    for _ in range(count):
        yield bytes(rng.getrandbits(8) for _ in range(message.length))

    mux_values = [None]
    for signal in message.signals:
        if signal.is_multiplexer:
            mux_values = sorted({i for s in message.signals for i in (s.multiplexer_ids or [])})
    for mux in mux_values:
        active = [s for s in message.signals
                  if not s.multiplexer_ids or mux in s.multiplexer_ids]
        choice_signals = [s for s in active if s.choices and not s.is_multiplexer]
        variants = [None] + [(s, k) for s in choice_signals for k in s.choices]
        for variant in variants:
            values = {}
            for s in active:
                if s.is_float:
                    values[s.name] = 0  # random float bit patterns are covered by the random bytes
                else:
                    values[s.name] = raw_value(rng, s)
            for s in active:
                if s.is_multiplexer:
                    values[s.name] = mux
            if variant:
                values[variant[0].name] = int(variant[1])
            yield message.encode(values, scaling=False, strict=False, padding=False)

    # Too short to decode
    if message.length > 0:
        yield bytes(message.length - 1)


def main() -> None:
    dbc_path, bin_path, out_path = sys.argv[1:4]
    count = int(sys.argv[4]) if len(sys.argv) > 4 else 50
    db = cantools.database.load_file(dbc_path)
    classes = message_classes(bin_path)
    rng = random.Random(1)  # fixed, so a failure reproduces

    lines, drops = 0, 0
    with open(out_path, "w") as out:
        for message in db.messages:
            key = message.frame_id | (0x80000000 if message.is_extended_frame else 0)
            for data in frames(rng, message, count):
                try:
                    decoded = db.decode_message(message.frame_id, data, decode_containers=True,
                                                force_extended_id=message.is_extended_frame)
                    expected = pack_protobuf_msg(decoded, message.name.lower(), classes).SerializeToString().hex()
                except Exception:
                    expected = "DROP"
                    drops += 1
                out.write(f"{key:08x} {data.hex() or '-'} {expected or '-'}\n")
                lines += 1
    print(f"{lines} frames from {len(db.messages)} messages, {drops} dropped by the Python logger")


if __name__ == "__main__":
    main()

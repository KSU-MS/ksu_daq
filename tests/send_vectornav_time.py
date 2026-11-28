#!/usr/bin/env python3
"""Sends vectornav_time frames saying the true time is the system time at start plus an
offset, advancing with the monotonic clock (so a clock that chrony steps doesn't move it).

Usage: send_vectornav_time.py <car.dbc> <interface> <offset seconds> <duration seconds> [unix|gps]
"""
import sys
import time

import can
import cantools

dbc, interface, offset, duration = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
gps = len(sys.argv) > 5 and sys.argv[5] == "gps"
message = cantools.database.load_file(dbc).get_message_by_name("vectornav_time")
bus = can.Bus(interface="socketcan", channel=interface)

start_true = time.time_ns() + int(offset * 1e9)
start_mono = time.monotonic_ns()
while time.monotonic_ns() - start_mono < duration * 1e9:
    now = start_true + time.monotonic_ns() - start_mono
    if gps:
        now = now - 315_964_800_000_000_000 + 18_000_000_000
    bus.send(can.Message(arbitration_id=message.frame_id, is_extended_id=False,
                         data=message.encode({"unix_time_ns": now})))
    time.sleep(0.1)
bus.shutdown()

#!/usr/bin/env python3
"""ksu_daq_control against the VCU's real supervisor logic: kms-vcu's SIL VCU (the firmware
as a Linux program, with the rest of the car faked healthy) on vcan buses that exist already.

Usage: control_sil.py <ksu_daq_control> <vcu sil program> <car.dbc> <acc> <inv> <daq>

Checks, from vcu_pi_status: the VCU takes the Pi's ceiling while the controller runs; a frame
with a bad CRC is rejected and control comes back after; killing the controller drops the VCU
to local control (silent); stopping it hands control back (not requested).
"""
import subprocess
import sys
import threading
import time

import can
import cantools

control, sil, dbc_path, acc, inv, daq = sys.argv[1:7]
db = cantools.database.load_file(dbc_path)
STATUS = db.get_message_by_name("vcu_pi_status")
COMMAND = db.get_message_by_name("pi_torque_command")

latest = {}
history = []  # (time, mode, reason) of every vcu_pi_status
lock = threading.Lock()
bus = can.Bus(interface="socketcan", channel=daq)


def listen():
    while True:
        m = bus.recv(timeout=0.5)
        if m is not None and m.arbitration_id == STATUS.frame_id and not m.is_extended_id:
            with lock:
                latest.clear()
                latest.update(STATUS.decode(m.data))
                latest["at"] = time.monotonic()
                history.append((latest["at"], str(latest["vcu_pi_mode"]), str(latest["vcu_pi_reason"])))


def status():
    with lock:
        return dict(latest)


def wait_for(what, check, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        s = status()
        if s and time.monotonic() - s["at"] < 0.1 and check(s):
            print(f"ok: {what}: {s}")
            return s
        time.sleep(0.005)
    sys.exit(f"FAIL: {what} within {timeout} s; last vcu_pi_status: {status()}")


def start_control(*args):
    return subprocess.Popen([control, "-c", daq, "-s", "1", *args])


threading.Thread(target=listen, daemon=True).start()
vcu = subprocess.Popen([sil, "--acc", acc, "--inv", inv, "--daq", daq, "--healthy-ts"])
try:
    wait_for("the VCU in local control, the Pi silent",
             lambda s: s["vcu_pi_mode"] == "local" and s["vcu_pi_reason"] == "silent", 5)

    pi = start_control("--ceiling", "100")
    wait_for("the Pi in control with its ceiling",
             lambda s: s["vcu_pi_mode"] == "pi" and abs(s["vcu_pi_ceiling"] - 100) < 0.05, 3)

    # One frame with a bad CRC, between the controller's own
    rejected = status()["vcu_pi_rejected_frames"]
    data = bytearray(COMMAND.encode({"pi_torque_ceiling": 100, "pi_engage": 1, "pi_counter": 0, "pi_checksum": 0}))
    data[7] = 0x5A
    bus.send(can.Message(arbitration_id=COMMAND.frame_id, data=bytes(data), is_extended_id=False))
    wait_for("the bad frame rejected, control local",
             lambda s: s["vcu_pi_rejected_frames"] > rejected and s["vcu_pi_mode"] == "local", 1)
    wait_for("control back with the Pi after its healthy time",
             lambda s: s["vcu_pi_mode"] == "pi", 3)

    pi.kill()
    pi.wait()
    killed = time.monotonic()
    wait_for("the controller killed: local control, silent",
             lambda s: s["vcu_pi_mode"] == "local" and s["vcu_pi_reason"] == "silent", 1)
    print(f"fell back {1000 * (time.monotonic() - killed):.0f} ms after the kill")

    # A restarted controller's counter starts afresh after the silence: not a rejection, but
    # it has to settle again before the VCU hands control back
    rejected = status()["vcu_pi_rejected_frames"]
    restarted = time.monotonic()
    pi = start_control("--ceiling", "100")
    wait_for("the Pi in control again", lambda s: s["vcu_pi_mode"] == "pi", 3)
    if status()["vcu_pi_rejected_frames"] != rejected:
        sys.exit(f"FAIL: the restart counted as rejected frames: {rejected} -> {status()['vcu_pi_rejected_frames']}")
    with lock:
        seen = [reason for at, mode, reason in history if at > restarted]
    settled = seen.index("ok")
    if "settling" not in seen[:settled]:
        sys.exit(f"FAIL: control came back without settling: {seen[:settled + 1]}")
    print(f"ok: restarted: no rejections, settled ({seen[:settled].count('settling')} frames) before control")
    stopped = time.monotonic()
    pi.terminate()
    if pi.wait(timeout=5) != 0:
        sys.exit("FAIL: ksu_daq_control didn't exit cleanly on SIGTERM")
    wait_for("then silent", lambda s: s["vcu_pi_reason"] == "silent", 1)
    # It says it's giving control back for a moment before going quiet
    with lock:
        after = [(mode, reason) for at, mode, reason in history if at > stopped and mode == "local"]
    if not after or after[0] != ("local", "not requested"):
        sys.exit(f"FAIL: the VCU didn't first see the Pi give control back: {after[:5]}")
    print(f"ok: the controller stopped: control handed back ({after.count(after[0])} frames not requested), then silent")
    print("PASS")
finally:
    vcu.terminate()
    vcu.wait(timeout=5)
    bus.shutdown()

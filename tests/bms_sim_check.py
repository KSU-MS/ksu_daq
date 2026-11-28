#!/usr/bin/env python3
"""ksu_daq_bms_sim end to end, on vcan interfaces that exist already: every cell's voltage
and temperature arrives on every bus it sends on, the Orion summary agrees with the cells,
identical cells drop exactly kmslap's pack resistance, and --current-from follows the
inverter's DC bus current.

Usage: bms_sim_check.py <ksu_daq_bms_sim> <car.dbc> <params.toml> <bus a> <bus b> <inverter bus>
"""
import subprocess
import sys
import time
import tomllib

import can
import cantools

sim, dbc_path, params_path, bus_a, bus_b, inv_bus = sys.argv[1:7]
db = cantools.database.load_file(dbc_path)
pack = tomllib.load(open(params_path, "rb"))["pack"]
series = int(pack["series"]["value"])
r_pack = pack["cell_resistance"]["value"] * series / pack["parallel"]["value"]  # at 25 C
VOLTS, TEMPS = db.get_message_by_name("bms_cell_voltages"), db.get_message_by_name("bms_cell_temps")
SUMMARY, CELLS = db.get_message_by_name("MSGID_0X6B1"), db.get_message_by_name("MSGID_0X6B2")


def record(seconds, *args):
    """Runs the sim for a while and returns what each bus got: {bus: [(id, decoded)]}"""
    buses = {name: can.Bus(interface="socketcan", channel=name) for name in (bus_a, bus_b)}
    p = subprocess.Popen([sim, "-c", bus_a, "-c", bus_b, "--params", params_path, *args])
    got = {name: [] for name in buses}
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for name, bus in buses.items():
            while (m := bus.recv(timeout=0)) is not None:
                try:
                    got[name].append((m.arbitration_id, db.decode_message(m.arbitration_id, m.data)))
                except KeyError:
                    pass
        time.sleep(0.001)
    p.terminate()
    if p.wait(timeout=5) != 0:
        sys.exit("FAIL: ksu_daq_bms_sim didn't exit cleanly")
    for bus in buses.values():
        bus.shutdown()
    return got


def latest(frames, message):
    return [d for i, d in frames if i == message.frame_id][-1]


def cells(frames):
    """The last voltage of every cell and reading of every sensor"""
    volts, temps = {}, {}
    for i, d in frames:
        if i == VOLTS.frame_id:
            g = d["bms_cell_voltages_group"]
            for k, s in enumerate("abc"):
                volts[3 * g + k] = d[f"bms_cell_voltage_{s}"]
        elif i == TEMPS.frame_id:
            g = d["bms_cell_temps_group"]
            for k, s in enumerate("abcdefg"):
                if 7 * g + k < series:
                    temps[7 * g + k] = d[f"bms_cell_temp_{s}"]
    return volts, temps


# Identical cells at 100 A
got = record(1.5, "--current", "100", "--no-spread", "--soc", "0.6")
for name, frames in got.items():
    volts, temps = cells(frames)
    if sorted(volts) != list(range(series)) or sorted(temps) != list(range(series)):
        sys.exit(f"FAIL: {name}: {len(volts)} cell voltages, {len(temps)} temperatures, want {series} each")
    summary, low = latest(frames, SUMMARY), latest(frames, CELLS)
    if abs(summary["Pack_Current"] - 100) > 0.05:
        sys.exit(f"FAIL: {name}: pack current {summary['Pack_Current']}")
    total = sum(volts.values())
    if abs(summary["Pack_Inst_Voltage"] - total) > 0.1 + series * 1e-4:
        sys.exit(f"FAIL: {name}: pack voltage {summary['Pack_Inst_Voltage']} V, cells add to {total:.2f} V")
    drop = summary["Pack_Open_Voltage"] - summary["Pack_Inst_Voltage"]
    if abs(drop - 100 * r_pack) > 0.3:
        sys.exit(f"FAIL: {name}: {drop:.2f} V drop at 100 A, kmslap's pack R says {100 * r_pack:.2f} V")
    # Frames go out over 200 ms, while the cells discharge: ~0.2 mV, plus 0.1 mV steps
    if max(volts.values()) - min(volts.values()) > 6e-4 or abs(low["Low_Cell_Voltage"] - min(volts.values())) > 6e-4:
        sys.exit(f"FAIL: {name}: identical cells differ: {min(volts.values())}-{max(volts.values())} V")
    print(f"ok: {name}: {series} cells and sensors, {summary['Pack_Inst_Voltage']:.1f} V at 100 A, "
          f"{drop:.2f} V drop (kmslap R {100 * r_pack:.2f} V), cells {min(volts.values()):.4f} V")

# Spread: the cells differ; the pack current follows the inverter's DC bus current
inverter = can.Bus(interface="socketcan", channel=inv_bus)
m166 = db.get_message_by_name("M166_Current_Info")
frame = can.Message(arbitration_id=m166.frame_id, is_extended_id=False,
                    data=m166.encode({"INV_DC_Bus_Current": 55.5, "INV_Phase_A_Current": 0,
                                      "INV_Phase_B_Current": 0, "INV_Phase_C_Current": 0}))
task = inverter.send_periodic(frame, 0.01)
got = record(1.5, "--current-from", inv_bus, "--soc", "0.6")
task.stop()
inverter.shutdown()
frames = got[bus_a]
volts, _ = cells(frames)
current = latest(frames, SUMMARY)["Pack_Current"]
if abs(current - 55.5) > 0.05:
    sys.exit(f"FAIL: --current-from: pack current {current}, the inverter said 55.5")
if max(volts.values()) - min(volts.values()) < 1e-3:
    sys.exit("FAIL: the cell spread made no difference")
print(f"ok: --current-from {inv_bus}: {current} A; with spread, cells {min(volts.values()):.4f}-"
      f"{max(volts.values()):.4f} V")
print("PASS")

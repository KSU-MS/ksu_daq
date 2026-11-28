#!/usr/bin/env python3
"""ksu_daq_plant closing the loop over CAN, on vcan interfaces that exist already: standing
in for the VCU, this sends the inverter a torque command; the plant drives off, and its
inverter, wheel-speed and VectorNav frames say so; ksu_daq_bms_sim follows its DC bus
current; its Foxglove server has the track, the car and the state.

Usage: plant_check.py <ksu_daq_plant> <ksu_daq_bms_sim> <car.dbc> <inverter bus> <DAQ bus> <BMS bus>
"""
import asyncio
import json
import math
import struct
import subprocess
import sys
import time

import can
import cantools
import websockets

plant_exe, bms_exe, dbc_path, inv, daq, bms = sys.argv[1:7]
db = cantools.database.load_file(dbc_path)
PORT = 8771


def check(ok, what):
    print(("ok: " if ok else "FAIL: ") + what)
    if not ok:
        sys.exit(1)


class Client:
    """Just enough of the Foxglove WebSocket protocol (as in e2e_cpp.py)."""

    def __init__(self, ws):
        self.ws, self.channels, self.subs, self.received = ws, {}, {}, {}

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
            elif m[0] == 0x01:
                sub, _ = struct.unpack_from("<IQ", m, 1)
                self.received.setdefault(self.subs[sub], []).append(m[13:])

    async def subscribe(self, topics):
        subs = []
        for topic in topics:
            sub = len(self.subs) + 1
            self.subs[sub] = topic
            subs.append({"id": sub, "channelId": self.channels[topic]["id"]})
        await self.ws.send(json.dumps({"op": "subscribe", "subscriptions": subs}))


def decode_last(frames, name):
    m = db.get_message_by_name(name)
    data = [f for f in frames if f.arbitration_id == m.frame_id]
    return m.decode(data[-1].data) if data else None


async def main():
    plant = subprocess.Popen([plant_exe, "--inv", inv, "--daq", daq, "-p", str(PORT)])
    sim = subprocess.Popen([bms_exe, "-c", bms, "--current-from", inv, "--no-spread"])
    inv_bus = can.Bus(interface="socketcan", channel=inv)
    daq_bus = can.Bus(interface="socketcan", channel=daq)
    bms_bus = can.Bus(interface="socketcan", channel=bms)
    try:
        await asyncio.sleep(1.0)
        ws = await websockets.connect(f"ws://127.0.0.1:{PORT}", subprotocols=["foxglove.sdk.v1"], max_size=None)
        client = Client(ws)
        await client.pump(1.0)
        topics = ["/plant/track", "/plant/car", "/tf", "/plant/state"]
        check(all(t in client.channels for t in topics), f"Foxglove advertises {topics}")
        await client.subscribe(topics)

        # The VCU: inverter enabled, 100 N m, at 100 Hz for 3 s
        m192 = db.get_message_by_name("M192_Command_Message")
        command = m192.encode({"VCU_INV_Torque_Command": 100, "VCU_INV_Speed_Command": 0,
                               "VCU_INV_Direction_Command": 1, "VCU_INV_Inverter_Enable": 1,
                               "VCU_INV_Inverter_Discharge": 0, "VCU_INV_Speed_Mode_Enable": 0,
                               "VCU_INV_Rolling_Counter": 0, "VCU_INV_Torque_Limit_Command": 0})
        task = inv_bus.send_periodic(can.Message(arbitration_id=m192.frame_id, data=command, is_extended_id=False), 0.01)
        await client.pump(2.7)
        # The sockets' queues filled long ago with the first frames: drop them, then take fresh ones
        buses = (("inv", inv_bus), ("daq", daq_bus), ("bms", bms_bus))
        for _, bus in buses:
            while bus.recv(timeout=0) is not None:
                pass
        await client.pump(0.3)
        frames = {name: [] for name, _ in buses}
        for name, bus in buses:
            while (f := bus.recv(timeout=0)) is not None:
                frames[name].append(f)
        task.stop()

        state = json.loads(client.received["/plant/state"][-1])
        check(state["vx"] > 5, f"after 3 s at 100 N m the car does {state['vx']:.1f} m/s "
                               f"(motor {state['motor_torque']:.0f} N m, {state['bus_i']:.0f} A)")
        check(state["vcu_frames"] > 200, f"{state['vcu_frames']} torque commands heard")
        check(len(client.received.get("/plant/track", [])) >= 1 and len(client.received.get("/plant/car", [])) >= 10
              and len(client.received.get("/tf", [])) >= 50, "the 3D scene: track, car and transforms")

        rpm = decode_last(frames["inv"], "M165_Motor_Position_Info")["INV_Motor_Speed"]
        current = decode_last(frames["inv"], "M166_Current_Info")["INV_DC_Bus_Current"]
        wheel = decode_last(frames["daq"], "an1_rl_wheelspeed")["wheel_rpm"]
        vel = decode_last(frames["daq"], "vectornav_velocity")
        speed = math.hypot(vel["vn_v_n"], vel["vn_v_e"])
        check(rpm > 1000 and current > 5, f"inverter: {rpm} rpm, {current} A")
        expected_wheel = state["vx"] / 0.229 * 60 / (2 * math.pi)
        check(abs(wheel - expected_wheel) < 0.1 * expected_wheel + 5, f"rear wheel {wheel} rpm (~{expected_wheel:.0f})")
        check(abs(speed - state["vx"]) < 0.5, f"VectorNav {speed:.2f} m/s")
        pack = decode_last(frames["bms"], "MSGID_0X6B1")
        check(pack is not None and pack["Pack_Current"] > 5,
              f"the BMS sim follows the plant: {pack and pack['Pack_Current']} A at {pack and pack['Pack_Inst_Voltage']} V")
        await ws.close()
    finally:
        for p in (plant, sim):
            p.terminate()
        for p in (plant, sim):
            if p.wait(timeout=5) != 0:
                print("FAIL: a sim didn't exit cleanly")
                sys.exit(1)
        for b in (inv_bus, daq_bus, bms_bus):
            b.shutdown()
    print("PASS")


asyncio.run(main())

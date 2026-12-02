# Base person usage:
1. Download foxglove studio at https://github.com/foxglove/studio/releases 
2. Connect to the Pi's network (KS7E)
3. Open foxglove studio 
4. Open a connection to the Pi's IP (192.168.1.8) on port 8765 IE ws://192.168.1.8:8765
   
6. Look at data

# The C++ logger (`ksu_daq`)

Replacing the Python one; see the [design doc](docs/design.md) for why and how. One build per vehicle in
ksu-ms-dbc's `vehicles.json`, with that vehicle's DBC and schema compiled in:

    nix build .#ksu_daq-4wd_dti        # .#ksu_daq is the default vehicle
    ./result/bin/ksu_daq -c can0 -r ./recordings

- Topics, schemas and file names are the Python logger's, so layouts and scripts carry over.
- Live view on port 8765. It speaks the Foxglove SDK's protocol (`foxglove.sdk.v1`): use a
  current Foxglove app. The archived Foxglove Studio can't connect.
- Recording is on from start. Foxglove's Service Call panel can call
  `/ksu_daq/stop_recording`, `/ksu_daq/start_recording` and `/ksu_daq/rotate`; the
  `/ksu_daq/status` topic shows the state and counters. A new file starts past 1 GiB
  (`--rotate-mib`) and when the clock is set.
- `--chrony-sock` passes the VectorNav's time to chrony; `services.ksu_daq` (cpp-module.nix)
  sets that up with `clockFromVectornav.enable`.

# The controller (`ksu_daq_control`)

The Pi's side of the VCU's supervisor (kms-vcu `docs/pi-supervisor.md`): sends the VCU a
torque ceiling, `pi_torque_command`, on the DAQ bus at 100 Hz with the rolling counter and
CRC it checks, and logs what the VCU makes of it (`vcu_pi_status`). The VCU commands the
lesser of the driver's request and the ceiling, and takes control back within 30 ms if the
frames stop or go wrong, so the Pi can only ever take torque away.

    ./result/bin/ksu_daq_control -c vcan_daq --ceiling 100     # beside kms-vcu's SIL VCU

- A process of its own, so a stuck logger can't starve it; `--rt-priority` makes its control
  loop (only) SCHED_FIFO. `services.ksu_daq_control` in cpp-module.nix runs it, off by default.
- The controller is a fixed ceiling for now; the default, 240 Nm, is the VCU's own maximum,
  so it takes nothing away. The real one plugs into the control loop in
  `ksu_daq_control_app/main.cpp`.
- Stopping it says so for 100 ms before going quiet, so the VCU's status shows why it took
  over.

# The virtual car

Everything but the hardware, on virtual CAN, driven with a gamepad and watched in Foxglove:

    sudo tools/sil/setup_vcan.sh      # in kms-vcu: vcan_acc, vcan_inv, vcan_daq
    nix run .#virtual-car             # -- --gamepad /dev/input/js1, --vcu, or --autodrive

- `ksu_daq_plant`: the physics, kmslap's double-track model as it exports it (CasADi C in
  `plant/`, checked against kmslap's own runs). It takes the VCU's torque command to the
  inverter and sends what the inverter, wheel-speed sensors and VectorNav would. Its
  Foxglove server (port 8770) shows the car on the track's cones in 3D (`/plant/car`,
  `/plant/track`, `/tf`) and its state (`/plant/state`). Without a VCU (`kms-vcu`'s SIL needs
  an external-car mode first), the gamepad's throttle goes through the VCU's pedal map.
- `ksu_daq_bms_sim`: the accumulator and its BMS, every cell from kmslap's pack model with
  some spread, following the plant's DC current; the Orion's frames and every cell voltage
  and temperature, on the accumulator and DAQ buses.
- `--autodrive`: kmslap's driver (its PathFollower with the LQR, ported) laps a lap plan
  kmslap exports (`plans/`, from `kmslap export-plan`): ac18 in 59.6 s without a cone, as
  kmslap's own run (the plan is 57.6 s). The racing line shows in the 3D view; lap times and
  cones go to the log and `/plant/state`. Measured as kmslap does (standing start, the flying
  second lap), it matches kmslap exactly: ac18 59.10 s (59.11), Michigan 2026 59.85 s with
  `--track .../michigan2026.json --lateral pid` (kmslap's LQR slides there).
- The logger records the DAQ bus as on the car (Foxglove on 8765).

The models and their data come from kmslap (python-data-analysis): `kmslap export-params`
and `kmslap export-plant --out .` write `vehicle_params/`, `plant/`, `tracks/` and
`tests/vectors/`, and the tests check this code against them. `ksu_daq_models`
(wheel loads, the pack) is also a Python module, `.#ksu_daq_models_py`.

Layout: `ksu_daq_core` (arguments, signals), `ksu_daq_comms` (SocketCAN, chrony),
`ksu_daq_logging` (queue, MCAP recorder, Foxglove server), `ksu_daq_control` (the
supervisor's frames), `ksu_daq_models` (vehicle models from kmslap), `ksu_daq_sim` (the plant,
tracks, gamepad), the `*_app` programs, and `codegen`, which
generates each vehicle's decoders from its DBC (`nix/vehicle-can.nix`).

Tests: `nix flake check` builds every vehicle with its unit tests, among them every frame
of the generated test vectors against what the Python logger makes of it, and runs
`checks.x86_64-linux.vm-test`: the SocketCAN reader, `tests/e2e_cpp.py`, parity with the
Python logger (`tests/parity.py`), the VectorNav clock and the controller against kms-vcu's
SIL VCU (`tests/control_sil.py`, and as a service), in a VM with vcan interfaces.

# dev usage: 

to get into a dev environment locally (on linux):
1. install nix:

```bash
sh <(curl -L https://nixos.org/nix/install) --daemon
```

2. enable flakes:
Add the following to `~/.config/nix/nix.conf` or `/etc/nix/nix.conf`:

```
experimental-features = nix-command flakes
```

3. run `nix develop` to enter dev shell

4. (optional) run upv.sh to start the virtual CAN-dapter for testing things or up.sh if you have an actual CAN-dapter plugged in

5. run `runner.py` for the local usb to CAN listener on host machine


usage notes:
- update to newest DBC:

`nix flake lock --update-input can_pkg_flake`

TODO:
- [ ] Update this readme with a new list of goals

```mermaid
flowchart TD

sym[PCAN symbol editor generation of `.sym` file] --> CI
subgraph user input
    sym
end

CI[remote CI generation and release of dbc / proto] --> pio[local built platformio util CAN lib]
CI --> np[local built nix proto gen lib]
CI --> bin[remote schema binary generation using ci devshell]
bin --> fg[foxglove webserver service]
np --> mc[mcap writer / CAN msg to protobuf service]
CI --> cantools[cantools dbc load]

```

## high level overview
input: 
- CAN -> protobuf stream

output: 
- saved files at time steps
- encoded websocket stream of data
- desired behavior for the data flow:
    - on hardware receive in the data_handler script data gets pushed into a container triggers both the webserver and the data writer to use that data
    - once both the data writer and the foxglove websocket have finished processing the data delete the data from the container
- a desired workflow is that it all we need to do to add a new input that we will be seeing over the wire is to add a .proto to a specific folder. No code changes should be required.

```mermaid
flowchart TD
    CAN[RPI CAN] --> py_async_q[encoded CAN data]
    py_async_q --> des[DBC based CAN parser] 
    des --> pb_pack[protobuf packet creation]
    
    pb_pack --> data_q1[webserver protobuf packet queue]
    pb_pack --> data_q2[MCAP file writer protobuf packet queue]
    subgraph websocket thread
        data_q1 --> enc[serialize into protobuf packet]
        enc --> py_foxglove[foxglove server websocket]
    end
    subgraph file writer thread
        data_q2 --> py_mcap[MCAP file writer]
    end
```

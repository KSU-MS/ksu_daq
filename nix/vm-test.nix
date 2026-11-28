# The tests that need real (virtual) CAN interfaces, which the build sandbox can't create:
# in a VM with the vcan module, the SocketCAN reader tests, the C++ logger end to end
# (live view, recording services, MCAP files), and parity with the Python logger on the
# default vehicle's traffic; and the clock set from the VectorNav through chrony, with the
# services.ksu_daq module; and the controller against the VCU's supervisor, kms-vcu's SIL VCU
# (the firmware as a Linux program), by itself and as services.ksu_daq_control; and the
# simulated BMS (ksu_daq_bms_sim), and the plant (ksu_daq_plant) closing the loop with it.
{ testers, python3, ksu_daq, ksu_can, ksu_can_default_vehicle, py_data_acq_pkg, proto_gen_pkg, can_pkg
, vcu-sil }:

let
  vehicle = ksu_can_default_vehicle;
  cpp = ksu_daq.${vehicle};
  can = ksu_can.${vehicle};
  python = python3.withPackages (ps: with ps; [ python-can cantools websockets mcap protobuf ]);
in
testers.runNixOSTest {
  name = "ksu-daq-cpp";

  nodes.machine = {
    imports = [ ../cpp-module.nix ];
    services.ksu_daq = {
      enable = true;
      canInterfaces = [ "vcan1" ];
      port = 8768;
      clockFromVectornav.enable = true;
      # as on the car, so the chrony socket has to be handed over
      user = "nixos";
    };
    services.ksu_daq_control = {
      enable = true;
      canInterface = "vcan_ctl";
      ceilingNm = 150;
    };

    users.users.nixos.isNormalUser = true;
    boot.kernelModules = [ "vcan" ];
    virtualisation.memorySize = 2048;
    virtualisation.cores = 2;
  };

  testScript = ''
    machine.wait_for_unit("multi-user.target")
    machine.succeed("ip link add vcan0 type vcan && ip link set vcan0 up")

    with subtest("SocketCAN reader"):
        machine.succeed("${cpp.tests}/bin/socket_can_test >&2")

    with subtest("end to end"):
        machine.succeed("${python}/bin/python ${../tests/e2e_cpp.py} ${cpp}/bin/ksu_daq ${can}/share/car.dbc /tmp/e2e >&2")

    with subtest("parity with the Python logger"):
        machine.succeed("cmp ${can_pkg}/car.dbc ${can}/share/car.dbc")
        machine.succeed(
            "${python}/bin/python ${../tests/parity.py} ${py_data_acq_pkg}/bin/runner.py"
            + " ${proto_gen_pkg}/bin/ksu_can.bin ${can_pkg}/car.dbc ${cpp}/bin/ksu_daq"
            + " ${can}/share/decode_vectors.txt /tmp/parity >&2"
        )

    with subtest("clock from the VectorNav"):
        # The service has been recording (from vcan1, empty) since boot; a VectorNav 5 s ahead
        # of the clock makes chrony step it, and the logger start a new file
        machine.wait_for_unit("chronyd.service")
        machine.wait_for_unit("ksu_daq.service")
        machine.succeed("ip link add vcan1 type vcan && ip link set vcan1 up")
        machine.succeed("${python}/bin/python ${../tests/send_vectornav_time.py} ${can}/share/car.dbc vcan1 5 20 >&2")
        machine.succeed("journalctl -u chronyd >&2")
        machine.succeed("journalctl -u chronyd | grep -q 'System clock was stepped by'")
        machine.succeed("journalctl -u ksu_daq | grep -q 'the clock moved by'")
        machine.succeed("test $(ls /var/lib/ksu_daq/*.mcap | wc -l) -ge 2")

    with subtest("the controller against the VCU's supervisor"):
        machine.succeed("for b in vcan_acc vcan_inv vcan_daq; do ip link add $b type vcan && ip link set $b up; done")
        machine.succeed(
            "${python}/bin/python ${../tests/control_sil.py} ${cpp}/bin/ksu_daq_control ${vcu-sil}/bin/vcu-sil"
            + " ${can}/share/car.dbc vcan_acc vcan_inv vcan_daq >&2"
        )

    with subtest("the controller as a service"):
        # Running since boot, as nixos, waiting for its bus
        machine.succeed("ip link add vcan_ctl type vcan && ip link set vcan_ctl up")
        machine.succeed("${vcu-sil}/bin/vcu-sil --daq vcan_ctl --healthy-ts >/tmp/sil.log 2>&1 &")
        machine.wait_until_succeeds(
            "journalctl -u ksu_daq_control | grep -q 'the Pi is in control, ceiling 150.0 Nm'", timeout=30
        )
        machine.succeed("journalctl -u ksu_daq_control >&2")
        machine.succeed("journalctl -u ksu_daq_control | grep -q 'control loop SCHED_FIFO 80'")
        machine.succeed("test $(ps -o user= -C ksu_daq_control) = nixos")
        # The control loop alone is real-time
        machine.succeed("ps -L -o cls=,rtprio= -C ksu_daq_control | grep -q 'FF *80'")

    with subtest("the BMS node"):
        machine.succeed("for b in vcan_bms vcan_bms2 vcan_binv; do ip link add $b type vcan && ip link set $b up; done")
        machine.succeed(
            "${python}/bin/python ${../tests/bms_sim_check.py} ${cpp}/bin/ksu_daq_bms_sim ${can}/share/car.dbc"
            + " ${cpp}/share/vehicle_params/${vehicle}.toml vcan_bms vcan_bms2 vcan_binv >&2"
        )

    with subtest("the plant closing the loop"):
        machine.succeed("for b in vcan_pinv vcan_pdaq vcan_pacc; do ip link add $b type vcan && ip link set $b up; done")
        machine.succeed(
            "${python}/bin/python ${../tests/plant_check.py} ${cpp}/bin/ksu_daq_plant ${cpp}/bin/ksu_daq_bms_sim"
            + " ${can}/share/car.dbc vcan_pinv vcan_pdaq vcan_pacc >&2"
        )
  '';
}

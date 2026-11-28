# The tests that need real (virtual) CAN interfaces, which the build sandbox can't create:
# in a VM with the vcan module, the SocketCAN reader tests, the C++ logger end to end
# (live view, recording services, MCAP files), and parity with the Python logger on the
# default vehicle's traffic; and the clock set from the VectorNav through chrony, with the
# services.ksu_daq module.
{ testers, python3, ksu_daq, ksu_can, ksu_can_default_vehicle, py_data_acq_pkg, proto_gen_pkg, can_pkg }:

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
  '';
}

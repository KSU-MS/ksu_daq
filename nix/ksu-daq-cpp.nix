# The C++ logger and controller for one vehicle. The checks run the unit tests (the SocketCAN ones skip in
# the sandbox, which can't create vcan interfaces) and the smoke test, which writes an MCAP
# with one channel per message of the vehicle's schema and checks it with the mcap CLI.
{ lib, stdenv, cmake, protobuf, foxglove-sdk, spdlog, gtest, tomlplusplus, nlohmann_json, mcap-cli, ksu_can, vehicle
, daqRev ? "unknown", dbcRev ? "unknown" }:

let
  can = ksu_can.${vehicle};
in
stdenv.mkDerivation {
  pname = "ksu-daq-${vehicle}";
  version = "0";

  src = lib.fileset.toSource {
    root = ../.;
    fileset = lib.fileset.unions [
      ../CMakeLists.txt
      ../ksu_daq_app
      ../ksu_daq_bms_sim_app
      ../ksu_daq_comms
      ../ksu_daq_control
      ../ksu_daq_control_app
      ../ksu_daq_core
      ../ksu_daq_logging
      ../ksu_daq_models
      ../ksu_daq_plant_app
      ../ksu_daq_sim
      ../plans
      ../plant
      ../tracks
      ../vehicle_params
      ../tests
    ];
  };

  nativeBuildInputs = [ cmake mcap-cli ];
  buildInputs = [ protobuf foxglove-sdk spdlog gtest tomlplusplus nlohmann_json ];

  cmakeFlags = [
    "-DKSU_CAN_DIR=${can}"
    "-DKSU_VEHICLE=${vehicle}"
    "-DKSU_DAQ_REV=${daqRev}"
    "-DKSU_DBC_REV=${dbcRev}"
  ];

  outputs = [ "out" "tests" ];

  doCheck = true;
  postCheck = ''
    want=$(grep -c '^message ' ${can}/share/ksu_can.proto)
    got=$(mcap list channels smoke.mcap | tail -n +2 | wc -l)
    echo "smoke.mcap: $got channels, $want messages in the schema"
    [ "$got" -eq "$want" ]
  '';

  # The SocketCAN tests, for the VM check (nix/vm-test.nix) that can create vcan interfaces
  postInstall = ''
    install -Dm755 socket_can_test $tests/bin/socket_can_test
    mkdir -p $out/share
    cp -r $src/vehicle_params $src/tracks $src/plans $out/share/
    mkdir -p $out/share/plant && cp $src/plant/*.json $out/share/plant/
  '';

  meta = {
    description = "KSU car computer logger, built for the ${vehicle} vehicle";
    mainProgram = "ksu_daq";
    platforms = lib.platforms.linux;
  };
}

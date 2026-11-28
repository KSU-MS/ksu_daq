# The C++ logger for one vehicle. For now: the build skeleton and its smoke test, which
# writes an MCAP with one channel per message of the vehicle's schema and checks it with
# the mcap CLI.
{ lib, stdenv, cmake, protobuf, foxglove-sdk, mcap-cli, ksu_can, vehicle }:

let
  can = ksu_can.${vehicle};
in
stdenv.mkDerivation {
  pname = "ksu-daq-${vehicle}";
  version = "0";

  src = lib.fileset.toSource {
    root = ../.;
    fileset = lib.fileset.unions [ ../CMakeLists.txt ../tests ];
  };

  nativeBuildInputs = [ cmake mcap-cli ];
  buildInputs = [ protobuf foxglove-sdk ];

  cmakeFlags = [ "-DKSU_CAN_DIR=${can}" ];

  doCheck = true;
  postCheck = ''
    want=$(grep -c '^message ' ${can}/share/ksu_can.proto)
    got=$(mcap list channels smoke.mcap | tail -n +2 | wc -l)
    echo "smoke.mcap: $got channels, $want messages in the schema"
    [ "$got" -eq "$want" ]
  '';

  installPhase = ''
    runHook preInstall
    install -Dm644 smoke.mcap $out/share/ksu_daq/smoke.mcap
    runHook postInstall
  '';
}

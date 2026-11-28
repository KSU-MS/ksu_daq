# One vehicle's CAN definitions as sources for the C++ logger: its DBC, the protobuf schema
# generated from it (the same ksu_can.proto the Python logger uses) as C++ classes and as a
# descriptor set, and cantools' C pack/unpack code for its frames.
{ stdenv, can_pkg, py_dbc_proto_gen_pkg, protobuf, python3Packages, vehicle }:

stdenv.mkDerivation {
  pname = "ksu-can-${vehicle}";
  version = "0";

  dontUnpack = true;

  nativeBuildInputs = [ py_dbc_proto_gen_pkg protobuf python3Packages.cantools ];

  buildPhase = ''
    runHook preBuild
    cp ${can_pkg}/vehicles/car_${vehicle}.dbc car.dbc
    dbc_to_proto.py car.dbc
    protoc --cpp_out=. --include_imports --descriptor_set_out=ksu_can.bin ksu_can.proto
    cantools generate_c_source --database-name can_frames car.dbc
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p $out/include $out/src $out/share
    cp ksu_can.pb.h can_frames.h $out/include/
    cp ksu_can.pb.cc can_frames.c $out/src/
    cp car.dbc ksu_can.proto ksu_can.bin $out/share/
    runHook postInstall
  '';
}

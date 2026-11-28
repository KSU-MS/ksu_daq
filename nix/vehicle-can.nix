# One vehicle's CAN definitions as sources for the C++ logger: its DBC, the protobuf schema
# generated from it (the same hytech.proto the Python logger uses) as C++ classes and as a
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
    protoc --cpp_out=. --include_imports --descriptor_set_out=hytech.bin hytech.proto
    cantools generate_c_source --database-name ksu_can car.dbc
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p $out/include $out/src $out/share
    cp hytech.pb.h ksu_can.h $out/include/
    cp hytech.pb.cc ksu_can.c $out/src/
    cp car.dbc hytech.proto hytech.bin $out/share/
    runHook postInstall
  '';
}

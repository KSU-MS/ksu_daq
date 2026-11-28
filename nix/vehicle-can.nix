# One vehicle's CAN definitions as sources for the C++ logger: its DBC, the protobuf schema
# generated from it (the same ksu_can.proto the Python logger uses) as C++ classes and as a
# descriptor set, cantools' C unpack code for its frames, the generated decoders from frames
# to messages, and test vectors of what the Python logger makes of sample frames.
{ lib, stdenv, can_pkg, py_dbc_proto_gen_pkg, protobuf, python3, vehicle }:

let
  python = python3.withPackages (ps: [ ps.cantools ps.protobuf ]);
  codegen = lib.fileset.toSource {
    root = ../codegen;
    fileset = ../codegen;
  };
in
stdenv.mkDerivation {
  pname = "ksu-can-${vehicle}";
  version = "0";

  dontUnpack = true;

  nativeBuildInputs = [ py_dbc_proto_gen_pkg protobuf python ];

  buildPhase = ''
    runHook preBuild
    cp ${can_pkg}/vehicles/car_${vehicle}.dbc car.dbc
    dbc_to_proto.py car.dbc
    protoc --cpp_out=. --include_imports --descriptor_set_out=ksu_can.bin ksu_can.proto
    cantools generate_c_source --database-name can_frames car.dbc
    python ${codegen}/gen_decoders.py car.dbc ksu_can.proto .
    python ${codegen}/gen_test_vectors.py car.dbc ksu_can.bin decode_vectors.txt
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p $out/include $out/src $out/share
    cp ksu_can.pb.h can_frames.h ksu_can_decode.hpp $out/include/
    cp ksu_can.pb.cc can_frames.c ksu_can_decode.cpp $out/src/
    cp car.dbc ksu_can.proto ksu_can.bin decode_vectors.txt $out/share/
    runHook postInstall
  '';
}

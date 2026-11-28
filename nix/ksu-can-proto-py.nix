# ksu_can.proto compiled for Python, importable as `from ksu_can_proto_py import ksu_can_pb2`
# (the module name nix-proto used to generate).
{ buildPythonPackage, python, protobuf, buildPackages, proto_gen_pkg }:

buildPythonPackage {
  pname = "ksu_can_proto_py";
  version = "1.0.0";
  format = "other";

  src = proto_gen_pkg + "/proto";
  nativeBuildInputs = [ buildPackages.protobuf ];
  dependencies = [ protobuf ];

  buildPhase = ''
    runHook preBuild
    mkdir ksu_can_proto_py
    touch ksu_can_proto_py/__init__.py
    protoc --python_out=ksu_can_proto_py ksu_can.proto
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p $out/${python.sitePackages}
    cp -r ksu_can_proto_py $out/${python.sitePackages}/
    runHook postInstall
  '';

  pythonImportsCheck = [ "ksu_can_proto_py.ksu_can_pb2" ];
}

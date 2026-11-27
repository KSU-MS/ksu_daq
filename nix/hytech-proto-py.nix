# hytech.proto compiled for Python, importable as `from hytech_np_proto_py import hytech_pb2`
# (the module name nix-proto used to generate).
{ buildPythonPackage, python, protobuf, buildPackages, proto_gen_pkg }:

buildPythonPackage {
  pname = "hytech_np_proto_py";
  version = "1.0.0";
  format = "other";

  src = proto_gen_pkg + "/proto";
  nativeBuildInputs = [ buildPackages.protobuf ];
  dependencies = [ protobuf ];

  buildPhase = ''
    runHook preBuild
    mkdir hytech_np_proto_py
    touch hytech_np_proto_py/__init__.py
    protoc --python_out=hytech_np_proto_py hytech.proto
    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall
    mkdir -p $out/${python.sitePackages}
    cp -r hytech_np_proto_py $out/${python.sitePackages}/
    runHook postInstall
  '';

  pythonImportsCheck = [ "hytech_np_proto_py.hytech_pb2" ];
}

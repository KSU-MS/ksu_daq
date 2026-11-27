{ lib, python3Packages }:

python3Packages.buildPythonApplication {
  pname = "py_dbc_proto_gen";
  version = "1.0.0";
  pyproject = true;

  build-system = [ python3Packages.setuptools ];
  dependencies = [ python3Packages.cantools python3Packages.protobuf python3Packages.requests ];

  src = ./py_dbc_proto_gen;
}

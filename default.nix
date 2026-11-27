{ lib
, python3Packages
}:

python3Packages.buildPythonApplication {
  pname = "py_data_acq";
  version = "1.0.1";
  pyproject = true;

  build-system = [ python3Packages.setuptools ];

  dependencies = with python3Packages; [
    cantools
    systemd-python
    websockets
    pprintpp
    python-can
    pyserial-asyncio
    asyncudp
    lz4
    zstandard
    foxglove-websocket
    protobuf
    mcap-protobuf-support
    mcap
    hytech_np_proto_py
  ];

  src = ./py_data_acq;
}

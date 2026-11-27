# Python packages the logger needs that nixpkgs doesn't have, at the revisions it was
# written against. Added to every Python package set by flake.nix.
{ fetchgit }:
pyfinal: pyprev:
let
  mcapSrc = fetchgit {
    url = "https://github.com/foxglove/mcap.git";
    rev = "675d0e4fd2c64ddd58aa9791854092ae9cb79750";
    sha256 = "sha256-mW3TCYcfTTEVWIFVcvrfBukjKCYZuz7bJy1XBAzbUyI=";
  };
  setuptoolsPackage = args:
    pyfinal.buildPythonPackage ({
      version = "0-unstable";
      pyproject = true;
      build-system = [ pyfinal.setuptools pyfinal.wheel ];
      doCheck = false;
    } // args);
in
{
  mcap = setuptoolsPackage {
    pname = "mcap";
    src = mcapSrc + "/python/mcap";
    dependencies = [ pyfinal.lz4 pyfinal.zstandard ];
    pythonImportsCheck = [ "mcap" ];
  };

  mcap-protobuf-support = setuptoolsPackage {
    pname = "mcap-protobuf-support";
    src = mcapSrc + "/python/mcap-protobuf-support";
    dependencies = [ pyfinal.mcap pyfinal.protobuf ];
    pythonImportsCheck = [ "mcap_protobuf" ];
  };

  foxglove-websocket = setuptoolsPackage {
    pname = "foxglove-websocket";
    src = (fetchgit {
      url = "https://github.com/foxglove/ws-protocol.git";
      rev = "50ed34ca7050aec35fbc45ff55d565d104e761db";
      sha256 = "sha256-YEsX8WA7cFg881joprDQigt6XZoekyQ9XR3cwGcCDbo=";
    }) + "/python";
    dependencies = [ pyfinal.websockets ];
    pythonImportsCheck = [ "foxglove_websocket" ];
  };

  asyncudp = setuptoolsPackage {
    pname = "asyncudp";
    src = fetchgit {
      url = "https://github.com/eerimoq/asyncudp.git";
      rev = "eaab80e5da7aac28a11c10db73e214a0c2903eca";
      sha256 = "sha256-mWKH8qLCXokK5cBE7PpbDltZ0Bu/UVXmNvi/V2tFWsQ=";
    };
    pythonImportsCheck = [ "asyncudp" ];
  };
}

# The Foxglove SDK for C++, laid out like the SDK's own redistributable ("dist", its
# cpp/Makefile build-dist): the Rust C library, the headers, the C++ wrapper sources and
# a CMake config. Consumers then
#   find_package(foxglove-sdk CONFIG REQUIRED)
#   foxglove_sdk_add_cpp_library(foxglove_cpp TYPE STATIC)
# and compile the wrapper with their own toolchain.
{ lib, rustPlatform, fetchFromGitHub }:

rustPlatform.buildRustPackage rec {
  pname = "foxglove-sdk";
  version = "0.31.0";

  src = fetchFromGitHub {
    owner = "foxglove";
    repo = "foxglove-sdk";
    rev = "sdk/v${version}";
    hash = "sha256-fR6tjfG6a2l8hgrzkqyO5A3QaBak9B+Ope5QlnFQo/k=";
  };

  cargoHash = "sha256-8U/73mUhEhJaWKYpDTU7hH3i5oR5YyJxh8WCfpWBOU0=";

  buildAndTestSubdir = "c";
  # websocket-tls is always on and needs a crypto backend: ring builds with just a C
  # compiler, where aws-lc-rs (the default) also needs cmake and clang.
  buildNoDefaultFeatures = true;
  buildFeatures = [ "ring" ];
  env.FOXGLOVE_SDK_LANGUAGE = "cpp";

  doCheck = false;

  installPhase = ''
    runHook preInstall
    rel=$(dirname "$(find target -path '*/release/libfoxglove.a' | head -n1)")
    sdk=$out/lib/cmake/foxglove-sdk
    mkdir -p $out/lib $out/include $out/src $sdk
    cp $rel/libfoxglove.a $rel/libfoxglove.so $out/lib/
    cp -R c/include/foxglove-c cpp/foxglove/include/foxglove $out/include/
    cp -R cpp/foxglove/src/* $out/src/
    cp cpp/cmake/foxglove-sdk-dist-config.cmake $sdk/foxglove-sdkConfig.cmake
    cp cpp/cmake/foxglove-c-imports.cmake cpp/cmake/foxglove-static-platform-links.cmake \
      cpp/cmake/foxglove-sources.cmake $sdk/
    echo "set(FOXGLOVE_SDK_CDYLIB_REMOTE_ACCESS OFF)" > $sdk/dist-flavor.cmake
    runHook postInstall
  '';

  meta = {
    description = "Foxglove SDK: live visualization and MCAP logging";
    homepage = "https://github.com/foxglove/foxglove-sdk";
    license = lib.licenses.mit;
    platforms = lib.platforms.linux;
  };
}

# ksu_daq_models as a Python module, for kmslap (python-data-analysis) to call the car
# computer's models beside its own Python versions:
#   python3.withPackages (ps: [ ksu_daq.packages.x86_64-linux.ksu_daq_models_py ])
{ lib, stdenv, cmake, python3, tomlplusplus }:

python3.pkgs.toPythonModule (stdenv.mkDerivation {
  pname = "ksu-daq-models-py";
  version = "0";

  src = lib.fileset.toSource {
    root = ../ksu_daq_models;
    fileset = ../ksu_daq_models;
  };

  nativeBuildInputs = [ cmake python3 ];
  buildInputs = [ tomlplusplus ];

  cmakeFlags = [
    "-DKSU_DAQ_MODELS_PYTHON=ON"
    "-DBUILD_TESTING=OFF"
    "-Dnanobind_DIR=${python3.pkgs.nanobind}/${python3.sitePackages}/nanobind/cmake"
    "-DKSU_DAQ_MODELS_PYTHON_DIR=${python3.sitePackages}"
  ];

  # The module imports, and agrees with the hand-checked case in models_test.cpp
  doInstallCheck = true;
  installCheckPhase = ''
    cat > params.toml <<TOML
    schema = 1
    vehicle = "check"
    [car.mass]
    value = 285.0
    [car.cg_height]
    value = 0.2751
    [car.wheelbase]
    value = 1.61544
    [car.front_weight]
    value = 0.5
    [car.track_front]
    value = 1.22
    [car.track_rear]
    value = 1.2
    [car.roll_stiffness_front]
    value = 0.5
    [car.rho]
    value = 1.226
    [car.cla]
    value = 1.69
    [car.aero_front]
    value = 0.45
    TOML
    PYTHONPATH=$out/${python3.sitePackages} ${python3.interpreter} -c '
    import ksu_daq_models as m
    p = m.VehicleParams.load("params.toml")
    fz = m.estimate_wheel_loads(m.WheelLoadParams.from_params(p), 0.0, 0.0, 0.0)
    assert all(abs(f - 285.0 * 9.81 / 4) < 1e-9 for f in fz), fz
    print("ksu_daq_models:", p["mass"], fz)
    '
  '';

  meta = {
    description = "ksu_daq's vehicle models and estimators, from Python";
    platforms = lib.platforms.linux;
  };
})

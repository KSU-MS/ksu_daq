# 🍳 cookin 👩‍🍳
{
  description = "python data aquisition flake";

  # Prebuilt logger, Python packages and car computer kernels (ksu_nixos cache-push.sh)
  nixConfig = {
    extra-substituters = [ "https://mathbrook.cachix.org" ];
    extra-trusted-public-keys = [
      "mathbrook.cachix.org-1:GH6dm1WHKRf7aFFUKHMTyXHPSiLO0QXR1kNKPKTGySI="
    ];
  };

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-26.05";

    # The DBC per vehicle (vehicles.json) is only on this branch until it merges to main.
    can_pkg_flake = {
      url = "github:KSU-MS/ksu-ms-dbc/vcu-traction-pi";
      inputs.nixpkgs.follows = "nixpkgs";
    };

    # The VCU firmware as a Linux program (its SIL), for checking the controller against
    # the VCU's supervisor in the VM test. On its own nixpkgs, the one it's tested with.
    kms-vcu.url = "github:KSU-MS/VCU/ota-sil";
  };

  outputs = { self, nixpkgs, can_pkg_flake, kms-vcu, ... }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" ];

      # The cars ksu-ms-dbc builds a DBC for (car_<vehicle>.dbc); one C++ logger build each.
      vehiclesJson = (builtins.fromJSON (builtins.readFile "${can_pkg_flake}/gen_tool/vehicles.json")).vehicles;
      vehicles = builtins.attrNames vehiclesJson;
      defaultVehicle = nixpkgs.lib.findFirst (v: vehiclesJson.${v}.default or false) (builtins.head vehicles) vehicles;
      perVehicle = f: nixpkgs.lib.genAttrs vehicles f;

      my_overlays = [
        (final: prev: {
          py_data_acq_pkg = final.callPackage ./default.nix { };
          py_dbc_proto_gen_pkg = final.callPackage ./dbc_proto_gen_script.nix { };
          proto_gen_pkg = final.callPackage ./dbc_proto_bin_gen.nix { };
          foxglove-sdk = final.callPackage ./nix/foxglove-sdk.nix { };
          ksu_can = perVehicle (vehicle: final.callPackage ./nix/vehicle-can.nix { inherit vehicle; });
          ksu_can_default_vehicle = defaultVehicle;
          ksu_daq = perVehicle (vehicle: final.callPackage ./nix/ksu-daq-cpp.nix {
            inherit vehicle;
            daqRev = self.shortRev or self.dirtyShortRev or "unknown";
            dbcRev = can_pkg_flake.shortRev or "unknown";
          });
          pythonPackagesExtensions = prev.pythonPackagesExtensions ++ [
            (import ./nix/python-packages.nix { inherit (final) fetchgit; })
            (pyfinal: pyprev: {
              ksu_can_proto_py = pyfinal.callPackage ./nix/ksu-can-proto-py.nix {
                inherit (final) proto_gen_pkg;
              };
            })
          ];
        })
        can_pkg_flake.overlays.default
      ];

      forAllSystems = f: nixpkgs.lib.genAttrs systems (system:
        f (import nixpkgs {
          inherit system;
          overlays = [ self.overlays.default ];
        }));
    in {

      overlays.default = nixpkgs.lib.composeManyExtensions my_overlays;

      # The loggers as systemd services (Python: data_writer, C++: ksu_daq); brings the overlay with it.
      nixosModules.default = {
        imports = [ ./module.nix ./cpp-module.nix ];
        nixpkgs.overlays = [ self.overlays.default ];
      };

      packages = forAllSystems (pkgs: {
        inherit (pkgs) py_data_acq_pkg py_dbc_proto_gen_pkg proto_gen_pkg can_pkg foxglove-sdk;
        ksu_can_proto_py = pkgs.python3Packages.ksu_can_proto_py;
        default = pkgs.py_data_acq_pkg;
        ksu_daq = pkgs.ksu_daq.${defaultVehicle};
        ksu_daq_models_py = pkgs.callPackage ./nix/ksu-daq-models-py.nix { };
        virtual-car = pkgs.callPackage ./nix/virtual-car.nix { ksu_daq = pkgs.ksu_daq.${defaultVehicle}; };
      }
      // nixpkgs.lib.mapAttrs' (vehicle: pkg: nixpkgs.lib.nameValuePair "ksu-can-${vehicle}" pkg) pkgs.ksu_can
      // nixpkgs.lib.mapAttrs' (vehicle: pkg: nixpkgs.lib.nameValuePair "ksu_daq-${vehicle}" pkg) pkgs.ksu_daq);

      # Every vehicle's build runs its unit tests; the VM test needs KVM, so only where the
      # laptops are
      checks = forAllSystems (pkgs:
        nixpkgs.lib.mapAttrs' (vehicle: pkg: nixpkgs.lib.nameValuePair "ksu_daq-${vehicle}" pkg) pkgs.ksu_daq
        // nixpkgs.lib.optionalAttrs (pkgs.stdenv.hostPlatform.system == "x86_64-linux") {
          vm-test = pkgs.callPackage ./nix/vm-test.nix { vcu-sil = kms-vcu.packages.x86_64-linux.sil; };
        });

      devShells = forAllSystems (pkgs: {
        default = pkgs.mkShell rec {
          # Update the name to something that suites your project.
          name = "ksu_daq";
          packages = with pkgs; [
            jq
            py_data_acq_pkg
            py_dbc_proto_gen_pkg
            proto_gen_pkg
            can_pkg
            cmake
            can-utils
          ];

          # Setting up the environment variables you need during development.
          shellHook = let icon = "f121";
          in ''
            path=${pkgs.proto_gen_pkg}
            bin_path=$path"/bin"
            dbc_path=${pkgs.can_pkg}
            export BIN_PATH=$bin_path
            export DBC_PATH=$dbc_path

            echo -e "PYTHONPATH=$PYTHONPATH\nBIN_PATH=$bin_path\nDBC_PATH=$dbc_path\n" > .env
            export PS1="$(echo -e '\u${icon}') {\[$(tput sgr0)\]\[\033[38;5;228m\]\w\[$(tput sgr0)\]\[\033[38;5;15m\]} (${name}) \\$ \[$(tput sgr0)\]"
          '';
        };

        ci = pkgs.mkShell {
          name = "ksu_daq";
          packages = with pkgs; [
            # Development Tools
            py_dbc_proto_gen_pkg
            proto_gen_pkg
            can_pkg
            protobuf
          ];

          shellHook = ''
            path=${pkgs.proto_gen_pkg}
            bin_path=$path"/bin"
            dbc_path=${pkgs.can_pkg}
            export BIN_PATH=$bin_path
            export DBC_PATH=$dbc_path
          '';
        };
      });
    };
}

# The C++ logger as a systemd service. Board-independent: the host says which vehicle, which
# CAN interfaces, where recordings go and who runs it. It can run beside the Python logger
# (services.data_writer) on the same bus, given its own port and recordings directory.
{ lib, pkgs, config, ... }:

let
  cfg = config.services.ksu_daq;
in
{
  options.services.ksu_daq = {
    enable = lib.mkEnableOption "the C++ CAN to MCAP/Foxglove logger";

    vehicle = lib.mkOption {
      type = lib.types.enum (builtins.attrNames pkgs.ksu_daq);
      default = pkgs.ksu_can_default_vehicle;
      defaultText = lib.literalMD "ksu-ms-dbc's default vehicle";
      description = "Vehicle from ksu-ms-dbc's vehicles.json: picks the build, and so the DBC and schema.";
    };

    package = lib.mkOption {
      type = lib.types.package;
      default = pkgs.ksu_daq.${cfg.vehicle};
      defaultText = lib.literalExpression "pkgs.ksu_daq.\${vehicle}";
    };

    canInterfaces = lib.mkOption {
      type = lib.types.nonEmptyListOf lib.types.str;
      default = [ "can0" ];
      description = "SocketCAN interfaces to read; each may come and go (a USB adapter).";
    };

    recordingsDir = lib.mkOption {
      type = lib.types.str;
      default = "/var/lib/ksu_daq";
    };

    recordOnStart = lib.mkOption {
      type = lib.types.bool;
      default = true;
      description = "Record from start; Foxglove's /ksu_daq/stop_recording and start_recording toggle it.";
    };

    rotateMiB = lib.mkOption {
      type = lib.types.ints.positive;
      default = 1024;
      description = "Start a new recording past this size.";
    };

    host = lib.mkOption {
      type = lib.types.str;
      default = "0.0.0.0";
    };

    port = lib.mkOption {
      type = lib.types.port;
      default = 8765;
      description = "Foxglove WebSocket port (the Python logger also defaults to 8765).";
    };

    user = lib.mkOption {
      type = lib.types.str;
      default = "root";
    };
  };

  config = lib.mkIf cfg.enable {
    systemd.tmpfiles.rules = [ "d ${cfg.recordingsDir} 0755 ${cfg.user} users -" ];

    systemd.services.ksu_daq = {
      wantedBy = [ "multi-user.target" ];
      after = [ "network.target" ];
      serviceConfig = {
        ExecStart = lib.escapeShellArgs ([
          (lib.getExe cfg.package)
          "--recordings" cfg.recordingsDir
          "--rotate-mib" (toString cfg.rotateMiB)
          "--host" cfg.host
          "--port" (toString cfg.port)
        ]
        ++ lib.concatMap (i: [ "--can-interface" i ]) cfg.canInterfaces
        ++ lib.optional (!cfg.recordOnStart) "--no-record");
        # Either closes the recording cleanly; SIGINT matches the Python logger
        KillSignal = "SIGINT";
        TimeoutStopSec = 15;
        User = cfg.user;
        Restart = "on-failure";
        RestartSec = 2;
      };
    };
  };
}

# The C++ logger as a systemd service. Board-independent: the host says which vehicle, which
# CAN interfaces, where recordings go and who runs it. It can run beside the Python logger
# (services.data_writer) on the same bus, given its own port and recordings directory.
{ lib, pkgs, config, ... }:

let
  cfg = config.services.ksu_daq;
  chronySock = "/run/ksu_daq/chrony.sock";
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

    clockFromVectornav = {
      enable = lib.mkEnableOption ''
        setting the system clock from the VectorNav's GPS time: the logger passes its
        vectornav_time frames to chrony, which steps the clock when it is off by more than a
        second (the first fix after a cold boot; the logger starts a new file then) and slews
        it otherwise
      '';

      epoch = lib.mkOption {
        type = lib.types.enum [ "unix" "gps" ];
        default = "unix";
        description = ''
          What vectornav_time's unix_time_ns counts from. Its DBC comment says 1980, the GPS
          epoch, despite the name: check on the bench (the logger warns, and ignores the time,
          while it isn't a plausible date).
        '';
      };
    };
  };

  config = lib.mkIf cfg.enable (lib.mkMerge [
    {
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
          ++ lib.optional (!cfg.recordOnStart) "--no-record"
          ++ lib.optionals cfg.clockFromVectornav.enable [
            "--chrony-sock" chronySock
            "--vectornav-epoch" cfg.clockFromVectornav.epoch
          ]);
          # Either closes the recording cleanly; SIGINT matches the Python logger
          KillSignal = "SIGINT";
          TimeoutStopSec = 15;
          User = cfg.user;
          Restart = "on-failure";
          RestartSec = 2;
        };
      };
    }

    (lib.mkIf cfg.clockFromVectornav.enable {
      services.timesyncd.enable = false;
      services.chrony = {
        enable = true;
        extraConfig = ''
          refclock SOCK ${chronySock} refid GPS poll 2 delay 0.01
          makestep 1 -1
        '';
      };
      # chronyd makes the socket root's, writable by nobody else; the logger may run as
      # another user, so hand it to that user once it's there
      systemd.tmpfiles.rules = [ "d ${dirOf chronySock} 0750 root root -" ];
      systemd.services.chronyd.serviceConfig.ExecStartPost = [
        "+${pkgs.writeShellScript "ksu-daq-chrony-sock" ''
          for _ in $(seq 100); do
            if [ -S ${chronySock} ]; then
              chown ${cfg.user} ${chronySock} ${dirOf chronySock}
              exit 0
            fi
            sleep 0.1
          done
          echo "chronyd didn't create ${chronySock}" >&2
        ''}"
      ];
    })
  ]);
}

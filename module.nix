# The logger as a systemd service. Board-independent: the host says which CAN
# interface, where recordings go and who runs it.
{ lib, pkgs, config, ... }:

let
  cfg = config.services.data_writer;
in
{
  options.services.data_writer = {
    enable = lib.mkEnableOption "the CAN to MCAP/Foxglove logger";

    package = lib.mkOption {
      type = lib.types.package;
      default = pkgs.py_data_acq_pkg;
      defaultText = lib.literalExpression "pkgs.py_data_acq_pkg";
    };

    dbc = lib.mkOption {
      type = lib.types.path;
      default = "${pkgs.can_pkg}/car.dbc";
      defaultText = lib.literalExpression ''"''${pkgs.can_pkg}/car.dbc"'';
      description = ''
        DBC to decode with. The protobuf schema is generated from car.dbc (the
        default vehicle), so another vehicle's DBC only decodes the frames they share.
      '';
    };

    schema = lib.mkOption {
      type = lib.types.path;
      default = "${pkgs.proto_gen_pkg}/bin/ksu_can.bin";
      defaultText = lib.literalExpression ''"''${pkgs.proto_gen_pkg}/bin/ksu_can.bin"'';
      description = "Protobuf descriptor set for Foxglove and the MCAP schemas.";
    };

    canInterface = lib.mkOption {
      type = lib.types.nullOr lib.types.str;
      default = null;
      example = "can0";
      description = "SocketCAN interface; null takes the first can* interface present.";
    };

    serialPort = lib.mkOption {
      type = lib.types.nullOr lib.types.str;
      default = null;
      example = "/dev/xboi";
      description = "Read frames from this serial port (the XBee link) instead of SocketCAN.";
    };

    recordingsDir = lib.mkOption {
      type = lib.types.str;
      default = "/var/lib/data_writer";
    };

    user = lib.mkOption {
      type = lib.types.str;
      default = "root";
    };
  };

  config = lib.mkIf cfg.enable {
    systemd.tmpfiles.rules = [ "d ${cfg.recordingsDir} 0755 ${cfg.user} users -" ];

    systemd.services.data_writer = {
      wantedBy = [ "multi-user.target" ];
      after = [ "network.target" ];
      serviceConfig = {
        ExecStart = lib.escapeShellArgs ([
          "${cfg.package}/bin/runner.py"
          "--schema" cfg.schema
          "--dbc" cfg.dbc
          "--recordings" cfg.recordingsDir
        ]
        ++ lib.optionals (cfg.canInterface != null) [ "--can-interface" cfg.canInterface ]
        ++ lib.optionals (cfg.serialPort != null) [ "--serial-port" cfg.serialPort ]);
        # SIGINT lets the MCAP writer finish the file.
        KillSignal = "SIGINT";
        User = cfg.user;
        SupplementaryGroups = [ "dialout" ];
        Restart = "on-failure";
        RestartSec = 2;
      };
    };
  };
}

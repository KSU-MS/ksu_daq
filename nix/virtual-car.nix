# The virtual car on a laptop, in one command: the plant (kmslap's double-track model, with a
# Foxglove 3D view), the BMS sim following its current, and the C++ logger recording the DAQ
# bus, on kms-vcu's virtual buses (its tools/sil/setup_vcan.sh makes them).
{ lib, writeShellApplication, iproute2, ksu_daq }:

writeShellApplication {
  name = "ksu-virtual-car";
  runtimeInputs = [ iproute2 ];
  text = ''
    usage() {
      cat >&2 <<EOF
    Usage: $0 [--gamepad DEV] [--vcu] [--autodrive]

      --gamepad DEV  drive with a gamepad (default /dev/input/js0 if it's there)
      --vcu          take the torque from a VCU on vcan_inv (kms-vcu's SIL) instead of the
                     gamepad's throttle through the VCU's pedal map
      --autodrive    lap ac18 on its own (kmslap's driver on its lap plan)

    Needs vcan_acc, vcan_inv and vcan_daq: sudo tools/sil/setup_vcan.sh in kms-vcu.
    Recordings go in \$KSU_VIRTUAL_DIR (default ~/.local/state/ksu-virtual-car).
    EOF
      exit 1
    }

    pad=/dev/input/js0
    vcu=0
    auto=0
    while (( $# )); do
      case "$1" in
        --gamepad) [[ $# -ge 2 ]] || usage; pad=$2; shift 2 ;;
        --vcu) vcu=1; shift ;;
        --autodrive) auto=1; shift ;;
        *) usage ;;
      esac
    done

    for bus in vcan_acc vcan_inv vcan_daq; do
      if ! ip link show "$bus" &>/dev/null; then
        echo "No $bus: run sudo tools/sil/setup_vcan.sh in kms-vcu" >&2
        exit 1
      fi
    done

    dir=''${KSU_VIRTUAL_DIR:-''${XDG_STATE_HOME:-$HOME/.local/state}/ksu-virtual-car}
    mkdir -p "$dir/recordings"

    plant_args=(--inv vcan_inv --daq vcan_daq)
    if (( auto )); then
      plant_args+=(--autodrive)
    elif [[ -e $pad ]]; then
      plant_args+=(--gamepad "$pad")
      (( vcu )) || plant_args+=(--torque-from-gamepad)
    else
      echo "No gamepad at $pad: the car only moves for a VCU (--vcu)" >&2
    fi

    trap 'kill 0' EXIT
    ${ksu_daq}/bin/ksu_daq_bms_sim -c vcan_acc -c vcan_daq --current-from vcan_inv &
    ${ksu_daq}/bin/ksu_daq -c vcan_daq -r "$dir/recordings" -s 0 &
    ${ksu_daq}/bin/ksu_daq_plant "''${plant_args[@]}" &

    cat >&2 <<EOF

    The virtual car is running. In Foxglove:
      ws://localhost:8770  the car in 3D (a 3D panel, display frame "car" or "world"), /plant/state
      ws://localhost:8765  the logger: everything on the DAQ bus, as on the car
    Gamepad: left stick steers, right trigger throttle, left trigger brake, B back to the start.
    Recordings: $dir/recordings. Ctrl-C stops it all.
    EOF
    wait
  '';
  meta.description = "The virtual car: plant, BMS and logger on virtual CAN";
}

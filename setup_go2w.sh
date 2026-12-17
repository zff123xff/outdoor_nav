#!/usr/bin/env bash
# Robot-internal Cyclone DDS is restricted to the wired Go2-W/MID360 interface.
# Wi-Fi/LAN is reserved for SSH and Foxglove WebSocket, not DDS participants.
set -eo pipefail
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/setup_hardware.sh"

if [ -z "${GO2W_NET_IFACE:-}" ] || [ ! -d "/sys/class/net/$GO2W_NET_IFACE" ]; then
    echo "[setup_go2w] ERROR: GO2W_NET_IFACE is unset or does not exist: ${GO2W_NET_IFACE:-<unset>}"
    return 1 2>/dev/null || exit 1
fi

if [[ "$RMW_IMPLEMENTATION" == rmw_cyclonedds_cpp ]]; then
    if [[ -n "${CYCLONEDDS_URI_OVERRIDE:-}" ]]; then
        export CYCLONEDDS_URI="$CYCLONEDDS_URI_OVERRIDE"
    else
        # Intentionally override any legacy dual-interface CYCLONEDDS_URI.
        export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$GO2W_NET_IFACE\" multicast=\"true\" /></Interfaces><AllowMulticast>spdp</AllowMulticast></General></Domain></CycloneDDS>"
    fi
fi

echo "[setup_go2w] Environment ready"
echo "  robot DDS interface: $GO2W_NET_IFACE"
echo "  operator LAN interface (WebSocket only): ${GO2W_LAN_IFACE:-not set}"
echo "  RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"

#!/usr/bin/env bash
# Real robot DDS is wired-only; Wi-Fi is reserved for SSH/WebSocket.
set -eo pipefail
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/setup_hardware.sh"
if [[ "$RMW_IMPLEMENTATION" != rmw_cyclonedds_cpp ]]; then
    echo '[setup_go2w] Real robot requires CycloneDDS' >&2
    return 1 2>/dev/null || exit 1
fi
if [[ -z "${GO2W_NET_IFACE:-}" || ! -d "/sys/class/net/$GO2W_NET_IFACE" ]]; then
    echo '[setup_go2w] Set GO2W_NET_IFACE to the wired robot interface' >&2
    return 1 2>/dev/null || exit 1
fi
if [[ -n "${CYCLONEDDS_URI_OVERRIDE:-}" ]]; then
    export CYCLONEDDS_URI="$CYCLONEDDS_URI_OVERRIDE"
else
    export CYCLONEDDS_URI="<CycloneDDS xmlns=\"https://cdds.io/config\"><Domain Id=\"any\"><General><Interfaces><NetworkInterface name=\"$GO2W_NET_IFACE\" multicast=\"true\"/></Interfaces><AllowMulticast>spdp</AllowMulticast></General></Domain></CycloneDDS>"
fi
echo "[setup_go2w] robot DDS interface: $GO2W_NET_IFACE"

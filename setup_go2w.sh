#!/usr/bin/env bash
# Local ROS DDS always uses loopback; the dedicated Go2-W NIC is optional.
# Wi-Fi/LAN (other than the configured robot NIC) remains SSH/WebSocket only.
set -eo pipefail
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/setup_hardware.sh"
if [[ "$RMW_IMPLEMENTATION" != rmw_cyclonedds_cpp ]]; then
    echo '[setup_go2w] Real robot requires CycloneDDS' >&2
    return 1 2>/dev/null || exit 1
fi

# This flag gates only the Go2-W driver, never the rest of the ROS stack.
export GO2W_DDS_AVAILABLE=false
robot_iface="${GO2W_NET_IFACE:-}"
interfaces='<NetworkInterface name="lo" multicast="true"/>'
if [[ "$robot_iface" =~ ^[a-zA-Z0-9_.:-]+$ && "$robot_iface" != lo ]]; then
    if ip -4 -o addr show dev "$robot_iface" scope global 2>/dev/null | grep -q 'inet ' &&
       ip -o link show dev "$robot_iface" 2>/dev/null | grep -q 'LOWER_UP'; then
        export GO2W_DDS_AVAILABLE=true
        # If the link disappears between this check and participant creation,
        # CycloneDDS 0.10.x can ignore the now-missing optional interface.
        interfaces+="<NetworkInterface name=\"$robot_iface\" multicast=\"true\" presence_required=\"false\"/>"
    fi
fi
if [[ -n "${CYCLONEDDS_URI_OVERRIDE:-}" ]]; then
    # An explicit deployment override is the administrator's responsibility.
    export CYCLONEDDS_URI="$CYCLONEDDS_URI_OVERRIDE"
else
    export CYCLONEDDS_URI="<CycloneDDS xmlns=\"https://cdds.io/config\"><Domain Id=\"any\"><General><Interfaces>$interfaces</Interfaces><AllowMulticast>spdp</AllowMulticast></General></Domain></CycloneDDS>"
fi
if [[ "$GO2W_DDS_AVAILABLE" == true ]]; then
    echo "[setup_go2w] robot DDS interface: $robot_iface (local DDS also on lo)"
else
    echo "[setup_go2w] Go2-W interface unavailable: ${robot_iface:-unset}; continuing with local DDS on lo" >&2
fi
unset robot_iface interfaces

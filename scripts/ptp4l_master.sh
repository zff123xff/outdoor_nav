#!/usr/bin/env bash
# Software-timestamp PTP master for the Orin NX on-board NIC.
#
# enP8p1s0 has no PTP Hardware Clock (`ethtool -T` reports
# "PTP Hardware Clock: none"), so hardware timestamping is impossible.
# The only supported mode is linuxptp software timestamping (-S).
# Do NOT replace -S with -H on this interface.
#
# Expected synchronization accuracy: ~0.3-2 ms (software timestamping).
# This project does not claim sub-millisecond synchronization.
#
# Usage:
#   sudo bash scripts/ptp4l_master.sh
#
# The same command is wrapped by deploy/nx/ptp4l-master.service.

set -euo pipefail

IFACE="${PTP_IFACE:-enP8p1s0}"
LOG_LEVEL="${PTP_LOG_LEVEL:-6}"

if ! command -v ptp4l >/dev/null 2>&1; then
    echo "ptp4l not found. Install linuxptp first: sudo apt-get install -y linuxptp" >&2
    exit 1
fi

if [[ ! -d "/sys/class/net/${IFACE}" ]]; then
    echo "Network interface ${IFACE} not found." >&2
    echo "Available interfaces:" >&2
    ls /sys/class/net >&2
    exit 1
fi

# Refuse to run with hardware timestamping on this NIC. It has no PHC and
# ptp4l -H would fail (or silently fall back, which would make the documented
# timestamp type wrong).
if ethtool -T "${IFACE}" 2>/dev/null | grep -q "PTP Hardware Clock: none"; then
    echo "[ptp4l_master] ${IFACE}: no PHC, using software timestamping (-S)"
fi

echo "[ptp4l_master] interface=${IFACE} mode=software(-S) log_level=${LOG_LEVEL}"
echo "[ptp4l_master] expected accuracy: ~0.3-2 ms; NOT sub-millisecond"

exec ptp4l -i "${IFACE}" -S -m -l "${LOG_LEVEL}"

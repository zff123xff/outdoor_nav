#!/usr/bin/env bash
set -euo pipefail
service_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "$EUID" != 0 ]]; then
    echo "Run with sudo: sudo bash $service_dir/install.sh" >&2
    exit 1
fi
# This unit is intentionally configured for the known remote deployment.
[[ "$service_dir" == /home/nhy/ww/outdoor_nav_1111/deploy/nx/autostart ]]
getent passwd nhy >/dev/null
[[ -r "$service_dir/robot.env" && -r "$service_dir/start.sh" ]]
install -m 644 "$service_dir/outdoor-real.service" /etc/systemd/system/outdoor-real.service
systemctl daemon-reload
systemctl enable outdoor-real.service
systemctl is-enabled outdoor-real.service
echo 'Enabled for next boot. Existing hardware processes have not been restarted.'

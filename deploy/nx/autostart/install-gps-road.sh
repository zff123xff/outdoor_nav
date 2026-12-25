#!/usr/bin/env bash
# Install a manually started service. Never enable or start any unit.
set -euo pipefail
service_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "$EUID" != 0 ]]; then
    echo "Run with sudo: sudo bash $service_dir/install-gps-road.sh" >&2
    exit 1
fi
[[ "$service_dir" == /home/nhy/ww/outdoor_nav_1111/deploy/nx/autostart ]]
getent passwd nhy >/dev/null
for file in robot.env gps-road.env.example start-gps-road.sh start_gps_road.py outdoor-gps-road.service; do
    [[ -r "$service_dir/$file" ]] || { echo "Missing $file" >&2; exit 1; }
done
if [[ ! -e "$service_dir/gps-road.env" ]]; then
    install -o nhy -g "$(id -gn nhy)" -m 640 "$service_dir/gps-road.env.example" "$service_dir/gps-road.env"
fi
install -m 644 "$service_dir/outdoor-gps-road.service" /etc/systemd/system/outdoor-gps-road.service
systemctl daemon-reload
echo "Installed only; edit $service_dir/gps-road.env before manually starting outdoor-gps-road.service."
echo "No service was enabled or started."

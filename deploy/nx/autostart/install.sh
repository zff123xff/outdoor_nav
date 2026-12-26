#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../../.." && pwd)"
[[ "$EUID" == 0 ]] || { echo "Run with sudo bash $0"; exit 1; }
user="${SUDO_USER:-}"
[[ -n "$user" && "$user" != root ]] || { echo 'Use sudo from the normal robot account'; exit 1; }
home="$(getent passwd "$user" | cut -d: -f6)"
[[ -n "$home" && -r "$here/robot.env" ]] || { echo 'Copy robot.env.example to robot.env and configure it'; exit 1; }
for role in hardware operator; do
    service=outdoor-real
    linkage=''
    if [[ "$role" == operator ]]; then
        service=outdoor-operator
        linkage=$'After=outdoor-real.service\nPartOf=outdoor-real.service\nRequires=outdoor-real.service'
    fi
    cat > "/etc/systemd/system/$service.service" <<UNIT
[Unit]
Description=Outdoor navigation $role
Wants=network-online.target
After=network-online.target
$linkage
StartLimitIntervalSec=120
StartLimitBurst=3
[Service]
Type=simple
User=$user
WorkingDirectory=$root
Environment=HOME=$home
EnvironmentFile=$here/robot.env
ExecStart=/bin/bash "$root/launch_real.sh" $role
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
KillMode=control-group
TimeoutStopSec=30
[Install]
WantedBy=multi-user.target
UNIT
done
systemctl daemon-reload
systemctl enable outdoor-real.service outdoor-operator.service
echo 'Enabled both services (no restart performed). Use service.sh start/restart/stop/status/logs.'

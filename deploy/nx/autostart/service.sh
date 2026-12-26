#!/usr/bin/env bash
set -euo pipefail
command="${1:-status}"
case "$command" in
  start) sudo systemctl start outdoor-real.service outdoor-operator.service;;
  stop) sudo systemctl stop outdoor-operator.service outdoor-real.service;;
  restart) sudo systemctl stop outdoor-operator.service outdoor-real.service
           sudo systemctl start outdoor-real.service outdoor-operator.service;;
  status) systemctl --no-pager status outdoor-real.service outdoor-operator.service;;
  logs) journalctl -u outdoor-real.service -u outdoor-operator.service -b -f;;
  *) echo 'Usage: service.sh start|stop|restart|status|logs' >&2; exit 2;;
esac

#!/bin/sh
set -eu
cd "$(dirname "$0")"
if [ -x /opt/isaac-sim-venv/bin/python ]; then
    exec /opt/isaac-sim-venv/bin/python flight_service.py "$@"
fi
exec python3 flight_service.py "$@"

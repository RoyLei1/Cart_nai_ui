#!/usr/bin/env bash
set -e
if ! command -v ros2 >/dev/null; then
  source /opt/ros/jazzy/setup.bash
fi
cd "$(dirname "${BASH_SOURCE[0]}")"
python=python3
if [[ -x .venv/bin/python ]]; then python=.venv/bin/python; fi
exec "$python" app.py --mode live --host 127.0.0.1 --port 18080 "$@"

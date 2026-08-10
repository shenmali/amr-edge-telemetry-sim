#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/humble/setup.bash
exec python3 main.py "$@"

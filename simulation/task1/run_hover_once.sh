#!/usr/bin/env bash
# One simulated hover; 60 seconds for QGC observation, then automatic landing.
set -e
script_dir="$(cd "$(dirname "$0")" && pwd)"
exec bash "$script_dir/run_task1.sh" --single --no-gazebo-gui --hold-seconds 60 "$@"

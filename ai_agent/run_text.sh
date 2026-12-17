#!/usr/bin/env bash
# Simulation-only default. Does not create or activate an Ollama model.
set -eo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "$DIR")"
source /opt/ros/humble/setup.bash
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "Chưa build/source workspace: $WS/install/setup.bash" >&2
  exit 1
fi
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=34 ROS_LOCALHOST_ONLY=1
exec /usr/bin/python3 "$DIR/qwen_navigation_agent.py" --workspace "$WS" "$@"

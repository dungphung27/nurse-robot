#!/usr/bin/env bash
# Audio Python venv and system ROS Python run in separate processes.
set -eo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "$DIR")"
source /opt/ros/humble/setup.bash
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "Chưa build workspace: $WS/install/setup.bash" >&2
  exit 1
fi
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=34 ROS_LOCALHOST_ONLY=1
VOICE_PYTHON="${NURSE_VOICE_PYTHON:-$HOME/tinyvoca_ws/venv/bin/python}"
if [[ ! -x "$VOICE_PYTHON" ]]; then
  echo "Không tìm thấy Python của venv TinyVoca: $VOICE_PYTHON" >&2
  echo "Hãy đặt NURSE_VOICE_PYTHON thành đường dẫn Python đã cài audio dependencies." >&2
  exit 1
fi
exec "$VOICE_PYTHON" "$DIR/voice_agent_v3_navigation.py" \
    --navigation --nav-workspace "$WS" --nav-agent-dir "$DIR" \
    --model qwen3:4b-instruct-2507-q4_K_M \
    --threads 1 --stt-threads 2 --vad-threads 1 --voice 2 \
    --vad-silence-ms 400 --comma-ms 140 --period-ms 300 \
    --audio-latency-ms 120 --session-timeout 15 "$@"

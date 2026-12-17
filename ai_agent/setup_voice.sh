#!/usr/bin/env bash
# Recreate Python environment, NOT a copy of the old venv.
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PYTHON="${NURSE_SETUP_PYTHON:-/usr/bin/python3}"
"$PYTHON" "$DIR/pack_voice_assets.py" --verify
"$PYTHON" - "$DIR/voice_assets_manifest.json" <<'PY'
import json, sys
from pathlib import Path
expected = json.loads(Path(sys.argv[1]).read_text())["python_version"].split(".")[:2]
actual = [str(n) for n in sys.version_info[:2]]
if expected != actual:
    sys.exit("Python major/minor không khớp môi trường cũ: " + ".".join(expected) + "; đặt NURSE_SETUP_PYTHON đúng phiên bản.")
PY
"$PYTHON" -m venv "$DIR/.venv"
"$DIR/.venv/bin/python" -m pip install -r "$DIR/requirements.txt"
"$DIR/.venv/bin/python" -m pip check
"$DIR/.venv/bin/python" - "$DIR" <<'PY'
import sys
from pathlib import Path
import numpy, onnxruntime, sherpa_onnx, sounddevice
sys.path.insert(0, str(Path(sys.argv[1]) / "vendor/tiny-voca-vi/src"))
from tiny_voca_vi.g2p import phonemize, stress_features
print("Audio dependencies import OK.")
PY

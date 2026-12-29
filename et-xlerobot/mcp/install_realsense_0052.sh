#!/usr/bin/env bash
# install_realsense_0052.sh — Install Intel RealSense D415 drivers on robot MacBook SH-0000-0052
# Do NOT run on work laptop SH-0000-0223 (brew is not installed there).
set -euo pipefail

echo "=== 1. Install librealsense via Homebrew ==="
if ! command -v brew >/dev/null 2>&1; then
  echo "ERROR: Homebrew not found on this machine." >&2
  exit 1
fi
brew install librealsense

echo "=== 2. Install pyrealsense2-macosx for Xcode Python 3.9 ==="
PY="/Applications/Xcode.app/Contents/Developer/Library/Frameworks/Python3.framework/Versions/3.9/Resources/Python.app/Contents/MacOS/Python"
if [ ! -x "$PY" ]; then
  PY="$(command -v python3)"
fi
"$PY" -m pip install --user --no-deps pyrealsense2-macosx

echo "=== 3. Verify module ==="
"$PY" ~/et_realsense.py
echo "Done. Set depth.enabled=true in ~/.et_camera.json when ready (note: macOS USB depth streaming may require root / sudo)."

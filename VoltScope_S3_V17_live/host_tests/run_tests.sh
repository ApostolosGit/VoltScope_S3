#!/usr/bin/env bash
# Host tests (PC, g++) — NOT for the ESP32. Mock ADC/WiFi/LittleFS/NVS, real sketch logic.
# Usage: bash run_tests.sh   (from any directory)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKETCH="$HERE/../VoltScope_S3_V17_live.ino"
BUILD="$(mktemp -d)"
trap 'rm -rf "$BUILD"' EXIT
cp "$SKETCH" "$BUILD/sketch.cpp"
cp "$HERE/e2e_live.cpp" "$BUILD/"
g++ -std=gnu++17 -O1 -pthread -I"$HERE" -I"$BUILD" -Wno-misleading-indentation \
    -o "$BUILD/e2e_live" "$BUILD/e2e_live.cpp"
( cd "$BUILD" && ./e2e_live )
python3 -I "$HERE/verify_pqe09.py" /tmp/e0001.pqe
( cd "$BUILD" && ./e2e_live autostart )
echo "ALL HOST TESTS OK"

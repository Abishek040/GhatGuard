#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [[ -z "${PICO_SDK_PATH:-}" && -d "$ROOT/third_party/pico-sdk" ]]; then
    export PICO_SDK_PATH="$ROOT/third_party/pico-sdk"
fi

cmake -S . -B build -G Ninja -DPICO_BOARD=pico -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
echo ""
echo "=== Built UF2 images ==="
ls -lh build/firmware/ghatguard_vehicle_a.uf2 build/firmware/ghatguard_vehicle_b.uf2
arm-none-eabi-size build/firmware/ghatguard_vehicle_a.elf build/firmware/ghatguard_vehicle_b.elf

#!/usr/bin/env fish
# GHATGUARD — Build both Vehicle A and Vehicle B UF2s on Arch Linux (Fish shell)
set ROOT (path resolve (status dirname)/..)
cd $ROOT

if not set -q PICO_SDK_PATH
    if test -d "$ROOT/third_party/pico-sdk"
        set -gx PICO_SDK_PATH "$ROOT/third_party/pico-sdk"
    end
end

cmake -S . -B build -G Ninja -DPICO_BOARD=pico -DCMAKE_BUILD_TYPE=Release
or exit 1
cmake --build build -j(nproc)
or exit 1

echo ""
echo "=== Built UF2 images ==="
ls -lh build/firmware/ghatguard_vehicle_a.uf2 build/firmware/ghatguard_vehicle_b.uf2
arm-none-eabi-size build/firmware/ghatguard_vehicle_a.elf build/firmware/ghatguard_vehicle_b.elf

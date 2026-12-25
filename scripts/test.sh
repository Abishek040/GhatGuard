#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

mkdir -p build
gcc -std=c11 -Wall -Wextra -Wshadow -DGG_HOST_TEST \
    -Ifirmware/config \
    -Ifirmware/core/protocol \
    -Ifirmware/core/collision \
    -Ifirmware/core/simulation \
    -Ifirmware/drivers/gps_neo6m \
    -Ifirmware/drivers/lora_sx1278 \
    firmware/tests/test_core.c \
    firmware/core/protocol/gg_packet.c \
    firmware/core/collision/gg_collision.c \
    firmware/core/simulation/gg_sim.c \
    firmware/drivers/gps_neo6m/neo6m.c \
    firmware/drivers/lora_sx1278/sx1278.c \
    -lm -o build/test_core

./build/test_core

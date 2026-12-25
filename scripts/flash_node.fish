#!/usr/bin/env fish
# Usage: ./scripts/flash_node.fish a  OR  ./scripts/flash_node.fish b
set ROOT (path resolve (status dirname)/..)
if test (count $argv) -ne 1
    echo "Usage: flash_node.fish <a|b>"
    exit 1
end

set NODE (string lower $argv[1])
if test "$NODE" != "a" -a "$NODE" != "b"
    echo "Error: node must be 'a' or 'b'"
    exit 1
end

set UF2 "$ROOT/build/firmware/ghatguard_vehicle_$NODE.uf2"
if not test -f "$UF2"
    echo "UF2 not found: $UF2. Run ./scripts/build.fish first."
    exit 1
end

set MNT ""
for cand in "/run/media/$USER/RPI-RP2" "/media/$USER/RPI-RP2" "/mnt/rpi-rp2"
    if test -d "$cand"
        set MNT "$cand"
        break
    end
end

if test -z "$MNT"
    echo "RPI-RP2 BOOTSEL drive not found."
    echo "Hold BOOTSEL on Pico H, plug in USB, mount it, then re-run."
    exit 1
end

echo "Copying $UF2 -> $MNT/"
cp "$UF2" "$MNT/"
sync
echo "Done! Vehicle "(string upper $NODE)" is rebooting."

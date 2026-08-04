#!/bin/bash
set -e
cd "$(dirname "$0")"
MODE=${1:-release}
UF2CONV="${UF2CONV:-uf2conv.py}"

echo "=== Building UF2 firmware ==="
cargo build --$MODE --no-default-features --features ble-gatt-server,nrf52840
arm-none-eabi-objcopy -O ihex target/thumbv7em-none-eabihf/$MODE/moto_bsd target/dfu_app.hex

if command -v "$UF2CONV" >/dev/null 2>&1 || [ -f "$UF2CONV" ]; then
    python3 "$UF2CONV" target/dfu_app.hex -c -f 0xADA52840 -b 0x27000 -o target/dfu_app.uf2
    echo ""
    echo "Done: target/dfu_app.uf2 ($(stat -c%s target/dfu_app.uf2) bytes)"
    echo ""
    echo "用法: 双击 Reset → 弹出 U 盘 → 拖入 dfu_app.uf2"
else
    echo "ERROR: uf2conv.py not found — install it on PATH or set UF2CONV=/path/to/uf2conv.py"
    exit 1
fi

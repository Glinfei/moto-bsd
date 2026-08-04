#!/bin/bash
set -e
cd "$(dirname "$0")"
MODE=${1:-release}

echo "=== Building firmware (no USB debug, size optimized) ==="
cargo build --$MODE --no-default-features --features ble-gatt-server,nrf52840
cargo objcopy --$MODE --bin moto_bsd -- -O ihex target/dfu_app.hex

# 生成 DFU zip 并提取 init/uf2
adafruit-nrfutil dfu genpkg \
    --dev-type 0x0052 \
    --dev-revision 0xFFFF \
    --sd-req 0x0123 \
    --application-version 0xFF \
    --application target/dfu_app.hex \
    target/dfu_update.zip

UF2CONV="${UF2CONV:-uf2conv.py}"
if command -v "$UF2CONV" >/dev/null 2>&1 || [ -f "$UF2CONV" ]; then
    python3 "$UF2CONV" target/dfu_app.hex -c -f 0xADA52840 -o target/dfu_app.uf2
fi

echo ""
echo "=== Output ==="
ls -lh target/dfu_app.hex target/dfu_app.uf2 target/dfu_update.zip 2>/dev/null
arm-none-eabi-size target/thumbv7em-none-eabihf/$MODE/moto_bsd
echo "Git: $(git describe --tags --always --dirty 2>/dev/null || echo 'no git')"
echo ""
echo "BLE DFU: nRF Connect → dfu_update.zip  (Device=0x0052, sd-req=0x0123, PRN≤8)"
echo "USB DFU: 双击Reset → 拖入 dfu_app.uf2"

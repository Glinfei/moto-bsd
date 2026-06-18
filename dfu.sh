#!/bin/bash
set -e
MODE=${1:-release}

cargo build --$MODE
cargo objcopy --$MODE --bin moto_bsd -- -O ihex target/dfu_app.hex
# Verify hex is not empty
HEX_SIZE=$(stat -c%s target/dfu_app.hex 2>/dev/null || echo 0)
echo "App hex size: $HEX_SIZE bytes"
if [ "$HEX_SIZE" -lt 100 ]; then
    echo "ERROR: hex file too small, build may have failed"
    exit 1
fi

adafruit-nrfutil dfu genpkg \
    --dev-type 0x0052 \
    --dev-revision 0xFFFF \
    --sd-req 0x0123 \
    --application-version 0xFF \
    --application target/dfu_app.hex \
    target/dfu_update.zip

echo "Done: target/dfu_update.zip ($(stat -c%s target/dfu_update.zip) bytes)"

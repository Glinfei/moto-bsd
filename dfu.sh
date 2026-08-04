#!/bin/bash
set -e
MODE=${1:-release}

cargo build --$MODE
cargo objcopy --$MODE --bin moto_bsd -- -O ihex target/dfu_app.hex

# DFU application-version: auto = 0x100 + git commit count, so every new build
# produces a strictly newer package than the previous one AND stays above the
# historical 0xFF used by older release packages (the bootloader may reject a
# package whose version is not newer). Override with `APP_VER=0x1234 ./dfu.sh`
# if the bootloader still rejects the package.
if APP_CNT=$(git rev-list --count HEAD 2>/dev/null); then
    APP_VER="${APP_VER:-$((0x100 + APP_CNT))}"
else
    APP_VER="${APP_VER:-0xFF}"
fi
echo "DFU application-version: $APP_VER (override with APP_VER=...)"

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
    --application-version "$APP_VER" \
    --application target/dfu_app.hex \
    target/dfu_update.zip

echo "Done: target/dfu_update.zip ($(stat -c%s target/dfu_update.zip) bytes)"

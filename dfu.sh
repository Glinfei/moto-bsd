#!/bin/bash
set -e
MODE=${1:-release}

cargo clean
cargo build --$MODE
cargo objcopy --$MODE --bin moto_bsd -- -O ihex target/dfu_app.hex
adafruit-nrfutil dfu genpkg \
    --dev-type 0x0052 \
    --dev-revision 0xFFFF \
    --sd-req 0x0123 \
    --application-version 0xFF \
    --application target/dfu_app.hex \
    target/dfu_update.zip

echo "Done: target/dfu_update.zip"

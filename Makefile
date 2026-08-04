DFU_ZIP := target/dfu_update.zip

all: build

build:
	cargo build --release

# Delegate to dfu.sh: it uses the correct DFU parameters (sd-req 0x0123 for
# S140 7.3.0) instead of the stale inline recipe.
dfu:
	./dfu.sh

clean:
	cargo clean
	rm -f $(DFU_ZIP)

.PHONY: all build dfu clean

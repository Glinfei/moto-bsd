DFU_ZIP := target/dfu_update.zip

all: build

build:
	cargo build --release

dfu: build
	arm-none-eabi-objcopy -O binary \
		target/thumbv7em-none-eabihf/release/moto_bsd \
		target/thumbv7em-none-eabihf/release/moto_bsd.bin
	nrfutil pkg generate \
		--hw-version 52 \
		--sd-req 0x0100 \
		--application target/thumbv7em-none-eabihf/release/moto_bsd.bin \
		$(DFU_ZIP)
	@echo "DFU package: $(DFU_ZIP)"

clean:
	cargo clean
	rm -f $(DFU_ZIP)

.PHONY: all build dfu clean

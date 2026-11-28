# Convenience targets; everything is plain cargo underneath.
ARM ?= arm-unknown-linux-gnueabihf
SST_8088_DIR ?= $(HOME)/sst/8088/v2

.PHONY: bios-demo rom-boot build test test-all clippy arm arm-test nostd sst sst-fetch bench trace serial fixtures doc

build:
	cargo build --all-features
test:
	cargo test
test-all:
	cargo test --all-features
clippy:
	cargo clippy --all-targets -- -D warnings
	cargo clippy --all-targets --all-features -- -D warnings
arm:            ## ARMv6 (Pi 1) library build; needs `rustup target add $(ARM)`
	cargo build --release --target $(ARM) --lib --all-features
arm-test:       ## run the test suite for ARMv6 under QEMU via cross-rs (needs Docker)
	cross test --release --target $(ARM) --features dos,uart
nostd:          ## prove the core builds without std; needs `rustup target add thumbv6m-none-eabi`
	cargo build --no-default-features --target thumbv6m-none-eabi --lib
	cargo build --no-default-features --features bios,uart,dos --target thumbv6m-none-eabi --lib
sst-fetch:      ## download the SingleStepTests 8088 v2 vectors (~730 MB) into SST_8088_DIR
	mkdir -p $(SST_8088_DIR)
	curl -s https://api.github.com/repos/SingleStepTests/8088/contents/v2 \
	  | python3 -c "import json,sys;[print(x['download_url']) for x in json.load(sys.stdin)]" \
	  | (cd $(SST_8088_DIR) && xargs -P 8 -n 1 curl -sSfLO)
sst:            ## opt-in conformance run (release build, all opcodes)
	SST_8088_DIR=$(SST_8088_DIR) cargo test --release --test singlestep_8088 -- --ignored --nocapture
bench:
	cargo run --release --example bench
trace:
	cargo run --example trace_fragment --features disasm
serial:
	cargo run --example serial_bridge --features uart
fixtures:       ## re-extract the EMP-30 test fragments: make fixtures LIB=.../EMP30LIB.DAT EXE=.../EMP30.EXE
	python3 tools/extract_emp30_fixtures.py $(LIB) $(EXE)
doc:
	cargo doc --all-features --no-deps
bios-demo:
	cargo run --features bios --example bios_demo
rom-boot:       ## make rom-boot ROM=path/to/BIOS.ROM  (a ROM you supply; never bundled)
	cargo run --release --features bios --example rom_boot -- $(ROM)

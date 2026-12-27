#!/usr/bin/env bash
# Full image: app + tables (slow; first bring-up or clean chip).
set -euo pipefail
cd "$(dirname "$0")/.."
FEATURES="${FEATURES:-bps-track,usb-cdc}"
ELF=target/thumbv8m.main-none-eabihf/release/bringup

cargo build --release --features "$FEATURES"
echo "Flashing full ELF (app + tables)…"
probe-rs download --chip RP235x --preverify "$ELF"
probe-rs reset --chip RP235x
echo "done."

#!/usr/bin/env bash
# Flash firmware code only — skip the multi‑MiB .flash_tables bank.
# Use after tables are already on the device (tools/flash_tables.sh once).
set -euo pipefail
cd "$(dirname "$0")/.."
# Add `psram-tables` to copy the table bank into PSRAM and run LDPC BP from SRAM.
FEATURES="${FEATURES:-bps-track,usb-cdc}"
ELF=target/thumbv8m.main-none-eabihf/release/bringup

cargo build --release --features "$FEATURES"
echo "Flashing APP only (skipping .flash_tables @ 0x10100000)…"
probe-rs download --chip RP235x \
  --preverify \
  --skip-section .flash_tables \
  "$ELF"
probe-rs reset --chip RP235x
echo "done."

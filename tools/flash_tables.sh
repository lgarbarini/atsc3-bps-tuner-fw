#!/usr/bin/env bash
# One-time (or after regenerating LDPC/OFDM tables): write the FLASH_TABLES bank.
# Normal iteration should use tools/flash_app.sh or `cargo run` (skip-section).
set -euo pipefail
cd "$(dirname "$0")/.."
FEATURES="${FEATURES:-bps-track,usb-cdc}"
ELF=target/thumbv8m.main-none-eabihf/release/bringup
OUT=target/flash_tables.bin
BASE=0x10100000

cargo build --release --features "$FEATURES"

# Prefer llvm-objcopy from the rust toolchain
OBJCOPY="$(rustc --print sysroot)/lib/rustlib/$(rustc -vV | sed -n 's/^host: //p')/bin/llvm-objcopy"
if [[ ! -x "$OBJCOPY" ]]; then
  OBJCOPY="$(command -v llvm-objcopy || command -v arm-none-eabi-objcopy || true)"
fi
if [[ -z "${OBJCOPY}" ]]; then
  echo "need llvm-objcopy or arm-none-eabi-objcopy" >&2
  exit 1
fi

"$OBJCOPY" -O binary -j .flash_tables "$ELF" "$OUT"
SIZE=$(wc -c < "$OUT")
echo "Flashing .flash_tables ($SIZE bytes) → $BASE …"
probe-rs download --chip RP235x \
  --binary-format bin \
  --base-address "$BASE" \
  --preverify \
  "$OUT"
echo "tables done. Use tools/flash_app.sh for subsequent app flashes."

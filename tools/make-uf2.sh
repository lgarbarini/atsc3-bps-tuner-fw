#!/usr/bin/env bash
# Build release firmware and emit a UF2 for BOOTSEL / drag-and-drop flash.
#
# Usage (from repo root):
#   ./tools/make-uf2.sh
#   FEATURES=bps-track,usb-cdc ./tools/make-uf2.sh
#   UF2_FAMILY=rp2350-arm-s ./tools/make-uf2.sh
#
# FEATURES / BIN / UF2_FAMILY are read from the environment (exported by
# flash_uf2.sh when it invokes this script).
#
# RP2350 (Pico 2) requires the correct UF2 family (default rp2350-arm-s). Older
# elf2uf2-rs defaulted to RP2040 — the file copies to the drive but the chip
# will not flash or reboot.
#
# Needs elf2uf2-rs 2.2+ with `convert` subcommand:
#   cargo install elf2uf2-rs
# or, if crates.io is still behind:
#   cargo install --git https://github.com/JoNil/elf2uf2-rs --branch master
#
# Note: UF2 flash only rewrites the image you convert (app ELF). The multi-MiB
# .flash_tables bank is part of the same ELF/link if tables are linked in;
# day-to-day probe flash still uses tools/flash_app.sh --skip-section.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

# Keep in sync with tools/flash_*.sh defaults.
FEATURES="${FEATURES:-bps-track,usb-cdc}"
BIN="${BIN:-bringup}"
FAMILY="${UF2_FAMILY:-rp2350-arm-s}"
TARGET=thumbv8m.main-none-eabihf
ELF="$ROOT/target/$TARGET/release/$BIN"
UF2="$ROOT/target/$TARGET/release/${BIN}.uf2"

command -v elf2uf2-rs >/dev/null || {
  echo "elf2uf2-rs not found; install with: cargo install elf2uf2-rs" >&2
  exit 1
}

if ! elf2uf2-rs --help 2>&1 | grep -qE 'Commands:|convert'; then
  # New CLI: "Commands:" + convert; also accept help that mentions convert.
  if ! elf2uf2-rs --help 2>&1 | grep -qi convert; then
    echo "elf2uf2-rs is too old (need \`convert\` + --family for RP2350). Try:" >&2
    echo "  cargo install elf2uf2-rs" >&2
    echo "or, if crates.io is still behind:" >&2
    echo "  cargo install --git https://github.com/JoNil/elf2uf2-rs --branch master" >&2
    exit 1
  fi
fi

echo "Building release features=$FEATURES bin=$BIN …"
cargo build --release --features "$FEATURES" --no-default-features

if [[ ! -f "$ELF" ]]; then
  echo "ELF not found: $ELF" >&2
  exit 1
fi

echo "Converting → $UF2 (family=$FAMILY) …"
if elf2uf2-rs --help 2>&1 | grep -q '^Commands:'; then
  elf2uf2-rs convert --family "$FAMILY" "$ELF" "$UF2"
elif elf2uf2-rs convert --help >/dev/null 2>&1; then
  elf2uf2-rs convert --family "$FAMILY" "$ELF" "$UF2"
else
  # Fallback: some builds take --family on the top-level command.
  elf2uf2-rs --family "$FAMILY" "$ELF" "$UF2" 2>/dev/null \
    || elf2uf2-rs "$ELF" "$UF2"
fi

echo "Wrote $UF2"
echo "Flash: hold BOOTSEL, plug in USB, copy UF2 to the Pico volume, then sync:"
echo "  cp \"$UF2\" /media/\$USER/RP2350/ && sync"
echo "Or reboot into UF2 mode from the app: AT+DFU"

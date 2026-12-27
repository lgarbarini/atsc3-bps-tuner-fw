#!/usr/bin/env bash
# Build (optional) + flash bringup UF2 to an RP2350 in BOOTSEL mass-storage mode.
#
# Safety: never writes a random /dev/sdX. The target must look like a Pico 2 /
# RP2350 UF2 boot volume (USB id, SCSI model, FAT label, INFO_UF2.TXT).
#
# Usage:
#   ./tools/flash_uf2.sh              # build UF2 then flash
#   ./tools/flash_uf2.sh --no-build   # flash existing UF2 only
#   FEATURES=bps-track,usb-cdc ./tools/flash_uf2.sh
#
# FEATURES / BIN / UF2_FAMILY are exported into tools/make-uf2.sh (not merely
# set in this shell — unexported vars do not reach the child).
#
# Prerequisites:
#   - Board in BOOTSEL (hold BOOTSEL while plugging USB, or AT+DFU from app)
#   - elf2uf2-rs 2.2+ with convert --family (see tools/make-uf2.sh)
#   - mtools (mcopy / mdir) for writing without mounting
#
# Crostini / containers: mount is often denied; mcopy -i /dev/sdXN works if
# the block device is visible and the volume is identified as RP2350.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

# Keep in sync with tools/make-uf2.sh / flash_app.sh.
FEATURES="${FEATURES:-bps-track,usb-cdc}"
BIN="${BIN:-bringup}"
FAMILY="${UF2_FAMILY:-rp2350-arm-s}"
export FEATURES BIN
export UF2_FAMILY="$FAMILY"
TARGET=thumbv8m.main-none-eabihf
ELF="$ROOT/target/$TARGET/release/$BIN"
UF2="$ROOT/target/$TARGET/release/${BIN}.uf2"
DO_BUILD=1

for arg in "$@"; do
  case "$arg" in
    --no-build) DO_BUILD=0 ;;
    -h|--help)
      sed -n '2,25p' "$0" | sed 's/^# \?//'
      exit 0
      ;;
    *)
      echo "unknown arg: $arg (try --help)" >&2
      exit 1
      ;;
  esac
done

die() { echo "error: $*" >&2; exit 1; }
info() { echo "$*"; }

# --- Identify RP2350 UF2 boot partition ------------------------------------
# Returns partition path on stdout (e.g. /dev/sda1). Empty if none.
#
# Checks (all that apply must be consistent):
#   1) SCSI model contains RP2350 (sysfs)
#   2) FAT volume label is RP2350 (file -s / mtools)
#   3) Root dir has INFO_UF2.TXT (mtools)
#   4) Optional: lsusb shows 2e8a:000f (RP2350 Boot) — warn if missing
find_rp2350_uf2_part() {
  local dev base part model label mdir_out
  local -a candidates=()

  # Prefer USB mass-storage disks with RP2350 in the model string.
  for dev in /dev/sd[a-z] /dev/sd[a-z][a-z]; do
    [[ -b "$dev" ]] || continue
    base=$(basename "$dev")
    model=""
    if [[ -r "/sys/block/$base/device/model" ]]; then
      model=$(tr -d ' ' <"/sys/block/$base/device/model" || true)
    fi
    # Accept only RP2350 model (Pico 2 BOOTSEL). Do not accept RP2 / blank.
    if [[ "$model" != *RP2350* ]]; then
      continue
    fi
    # First partition (UF2 volume is always p1 on these images).
    part="${dev}1"
    if [[ ! -b "$part" ]]; then
      # Some systems only expose the partition node.
      for part in "${dev}"1 "${dev}p1"; do
        [[ -b "$part" ]] && break
      done
    fi
    [[ -b "$part" ]] || continue
    candidates+=("$part|$model")
  done

  if ((${#candidates[@]} == 0)); then
    return 1
  fi
  if ((${#candidates[@]} > 1)); then
    echo "error: multiple RP2350 mass-storage devices found:" >&2
    printf '  %s\n' "${candidates[@]}" >&2
    echo "unplug extras or pass a single board" >&2
    return 1
  fi

  part=${candidates[0]%%|*}
  model=${candidates[0]#*|}

  # FAT label check via file(1) when available.
  if command -v file >/dev/null 2>&1; then
    label=$(file -s "$part" 2>/dev/null || true)
    if ! grep -qiE 'label:[[:space:]]*"?RP2350' <<<"$label"; then
      # Still allow if INFO_UF2.TXT is present (some file versions differ).
      if ! grep -qi 'RP2350' <<<"$label"; then
        die "partition $part model=$model but FAT label is not RP2350: $label"
      fi
    fi
  fi

  # mtools: must list INFO_UF2.TXT (Raspberry Pi UF2 boot volume signature).
  if ! command -v mdir >/dev/null 2>&1; then
    die "mdir (mtools) not found; install mtools to flash without mount"
  fi
  mdir_out=$(mdir -i "$part" :: 2>/dev/null || true)
  if ! grep -qi 'INFO_UF2' <<<"$mdir_out"; then
    die "partition $part lacks INFO_UF2.TXT (not a Pico UF2 volume):
$mdir_out"
  fi

  # USB id sanity (warn only — block node is already RP2350).
  if command -v lsusb >/dev/null 2>&1; then
    if ! lsusb 2>/dev/null | grep -qiE '2e8a:000f|RP2350 Boot'; then
      echo "warn: lsusb does not show 2e8a:000f (RP2350 Boot); continuing on model+INFO_UF2" >&2
    fi
  fi

  printf '%s\n' "$part"
}

# --- Build UF2 -------------------------------------------------------------
if [[ "$DO_BUILD" -eq 1 ]]; then
  info "Building UF2 (features=$FEATURES) …"
  "$ROOT/tools/make-uf2.sh"
else
  [[ -f "$UF2" ]] || die "UF2 missing: $UF2 (run without --no-build)"
fi
[[ -f "$UF2" ]] || die "UF2 not found after build: $UF2"
info "UF2: $UF2 ($(wc -c <"$UF2") bytes)"

# --- Mounted volume (desktop automount) ------------------------------------
# A desktop session mounts the BOOTSEL volume and leaves /dev/sdX1 readable
# only by root/disk, so the raw mtools path below cannot identify it. Accept a
# mount only when its source disk reports model RP2350 and it has INFO_UF2.TXT.
find_rp2350_mount() {
  local src mnt base model
  while read -r src mnt; do
    [[ -n "$mnt" && -f "$mnt/INFO_UF2.TXT" ]] || continue
    base=$(basename "$src"); base=${base%%[0-9]*}
    model=$(tr -d ' ' <"/sys/block/$base/device/model" 2>/dev/null || true)
    [[ "$model" == *RP2350* ]] || continue
    grep -qi 'RP2350' "$mnt/INFO_UF2.TXT" || continue
    printf '%s\n' "$mnt"
    return 0
  done < <(lsblk -rno PATH,MOUNTPOINT 2>/dev/null)
  return 1
}

if MNT=$(find_rp2350_mount); then
  info "Target volume (mounted): $MNT"
  info "Writing $(basename "$UF2") via cp …"
  cp "$UF2" "$MNT/"
  sync
  info "UF2 written; board should reboot into the app shortly."
  sleep 3
  if ls /dev/ttyACM* >/dev/null 2>&1; then
    info "Serial: $(ls /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
  fi
  info "done."
  exit 0
fi

# --- Locate device ---------------------------------------------------------
info "Looking for RP2350 BOOTSEL volume …"
PART=$(find_rp2350_uf2_part) || {
  echo "No RP2350 UF2 volume found." >&2
  echo "  1) Hold BOOTSEL, plug USB  (or send AT+DFU from running firmware)" >&2
  echo "  2) Confirm: lsusb | grep -i 2e8a" >&2
  echo "     expect: 2e8a:000f Raspberry Pi RP2350 Boot" >&2
  if command -v lsusb >/dev/null 2>&1; then
    lsusb 2>/dev/null | grep -iE '2e8a|pico|rp2' || lsusb 2>/dev/null | head -20
  fi
  exit 1
}

info "Target partition: $PART"
if command -v mdir >/dev/null 2>&1; then
  mdir -i "$PART" :: || true
fi

# --- Flash -----------------------------------------------------------------
command -v mcopy >/dev/null 2>&1 || die "mcopy (mtools) not found"
info "Writing $(basename "$UF2") via mcopy …"
mcopy -o -i "$PART" "$UF2" "::$(basename "$UF2")"
sync
info "UF2 written; board should reboot into the app shortly."
sleep 2

if command -v lsusb >/dev/null 2>&1; then
  info "USB after flash:"
  lsusb 2>/dev/null | grep -iE '2e8a|BPSTuner|RP2350' || lsusb 2>/dev/null | head -10
fi
if ls /dev/ttyACM* >/dev/null 2>&1; then
  info "Serial: $(ls /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
fi
info "done."

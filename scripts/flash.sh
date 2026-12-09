#!/usr/bin/env bash
set -euo pipefail

# Flash the XIAO nRF54L15 over its CMSIS-DAP probe with pyocd.
# Env: PROBE_UID selects a probe, ERASE=chip for a full erase, HEX picks an image.
# BOARD=xiao_ble/nrf52840/sense copies zephyr.uf2 to the bootloader drive
# (UF2_VOLUME, default /Volumes/XIAO-SENSE); double-tap reset first.
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BOARD="${BOARD:-xiao_nrf54l15/nrf54l15/cpuapp}"
case "$BOARD" in
  xiao_ble*) BUILD_DIR="${BUILD_DIR:-$REPO_ROOT/firmware/build-nrf52}" ;;
  *) BUILD_DIR="${BUILD_DIR:-$REPO_ROOT/firmware/build}" ;;
esac

case "$BOARD" in
  xiao_ble*)
    UF2="${UF2:-$BUILD_DIR/firmware/zephyr/zephyr.uf2}"
    UF2_VOLUME="${UF2_VOLUME:-/Volumes/XIAO-SENSE}"
    if [ ! -f "$UF2" ]; then
      echo "No UF2 at '$UF2' (run BOARD=$BOARD scripts/build.sh first)." >&2
      exit 1
    fi
    if [ ! -d "$UF2_VOLUME" ]; then
      echo "Bootloader drive '$UF2_VOLUME' not mounted. Double-tap the reset button." >&2
      exit 1
    fi
    echo "Copying $UF2 -> $UF2_VOLUME"
    if cp -X "$UF2" "$UF2_VOLUME/"; then
      exit 0
    fi
    # The bootloader often ejects the drive as soon as it has the image, which
    # makes cp fail at the end. That is success; a drive still there is not.
    sleep 2
    if [ -d "$UF2_VOLUME" ]; then
      echo "Copy to '$UF2_VOLUME' failed and the drive is still mounted: the firmware was not flashed." >&2
      exit 1
    fi
    echo "The drive ejected itself: the bootloader took the image."
    exit 0
    ;;
esac

PYOCD_TARGET="${PYOCD_TARGET:-nrf54l}"
ERASE="${ERASE:-sector}"

if ! command -v pyocd >/dev/null 2>&1; then
  echo "pyocd not found. Install it with: pipx install pyocd" >&2
  exit 1
fi

HEX="${HEX:-}"
if [ -z "$HEX" ]; then
  if [ -f "$BUILD_DIR/merged.hex" ]; then
    HEX="$BUILD_DIR/merged.hex"
  else
    HEX="$BUILD_DIR/zephyr/zephyr.hex"
  fi
fi
if [ ! -f "$HEX" ]; then
  echo "No flashable hex at '$HEX' (run scripts/build.sh first)." >&2
  exit 1
fi

PYOCD_ARGS=(-t "$PYOCD_TARGET" -e "$ERASE")

if [ -n "${PROBE_UID:-}" ]; then
  PYOCD_ARGS+=(--uid "$PROBE_UID")
else
  PROBE_COUNT="$(pyocd list 2>/dev/null | grep -cE '^[[:space:]]*[0-9]+[[:space:]]' || true)"
  if [ "${PROBE_COUNT:-0}" -gt 1 ]; then
    echo "Multiple CMSIS-DAP probes detected; set PROBE_UID=<uid>." >&2
    pyocd list >&2
    exit 1
  fi
fi

echo "Flashing $HEX -> target $PYOCD_TARGET (erase: $ERASE)"
exec pyocd flash "${PYOCD_ARGS[@]}" "$HEX"

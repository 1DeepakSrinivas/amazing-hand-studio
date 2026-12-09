#!/usr/bin/env bash
set -euo pipefail

# Build the firmware inside an nRF Connect SDK terminal (west on PATH).
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
APP_DIR="$REPO_ROOT/firmware"
BOARD="${BOARD:-xiao_nrf54l15/nrf54l15/cpuapp}"
case "$BOARD" in
  xiao_ble*) BUILD_DIR="${BUILD_DIR:-$APP_DIR/build-nrf52}" ;;
  *) BUILD_DIR="${BUILD_DIR:-$APP_DIR/build}" ;;
esac
if [ -z "${WEST_TOPDIR:-}" ]; then
  if [ -d "/opt/nordic/ncs/v3.2.0/.west" ]; then
    WEST_TOPDIR="/opt/nordic/ncs/v3.2.0"
  else
    # Newest SDK by version number (plain name order puts v3.10 before v3.9).
    WEST_TOPDIR="$(ls -d /opt/nordic/ncs/* 2>/dev/null | while read -r d; do [ -d "$d/.west" ] && echo "$d"; done | sort -V | tail -n 1 || true)"
  fi
fi

if [ -n "${WEST_TOPDIR:-}" ]; then
  cd "$WEST_TOPDIR"
else
  cd "$APP_DIR"
fi

west build -p always -b "$BOARD" -d "$BUILD_DIR" "$APP_DIR" "$@"

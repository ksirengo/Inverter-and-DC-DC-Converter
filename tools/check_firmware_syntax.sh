#!/usr/bin/env bash
# Syntax/API check of the firmware sources against the real C2000Ware headers
# using the host gcc. This catches misspelled DriverLib functions or enums,
# wrong argument types and missing includes WITHOUT the TI compiler.
# It is NOT a substitute for building with cl2000 (no C28x code generation).
#
# Usage: tools/check_firmware_syntax.sh /path/to/C2000Ware
set -euo pipefail

C2000WARE="${1:?usage: $0 /path/to/C2000Ware}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SHIM="$(mktemp)"
trap 'rm -f "$SHIM"' EXIT

# Stand-ins for TI C28x compiler keywords/intrinsics, enough for parsing.
cat > "$SHIM" <<'EOF'
#define __TMS320C28XX__ 1
#define __interrupt
#define interrupt
#define cregister
#define __cregister
extern void __eallow(void);
extern void __edis(void);
extern unsigned int __disable_interrupts(void);
extern unsigned int __enable_interrupts(void);
extern void __restore_interrupts(unsigned int);
EOF

FLAGS=(-fsyntax-only -std=gnu99 -Wall -Wextra
       -Werror=implicit-function-declaration -Wno-unknown-pragmas -Wno-main
       -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Wno-unused-parameter
       -include "$SHIM" -D_FLASH)

status=0
cd "$ROOT"
for board in f28379d f280049c; do
  case $board in
    f28379d)
      dev=f2837xd; bdef=BOARD_F28379D; bflags=(-DCPU1 -D_LAUNCHXL_F28379D)
      files=(src/main.c src/hal/board_f28379d.c) ;;
    f280049c)
      dev=f28004x; bdef=BOARD_F280049C_DRV8323RS; bflags=(-D_LAUNCHXL_F280049C)
      files=(src/main.c src/hal/board_f280049c_drv8323rs.c src/hal/drv8323.c) ;;
  esac
  INC=(-I"$C2000WARE/driverlib/$dev/driverlib"
       -I"$C2000WARE/device_support/$dev/common/include"
       -I"$ROOT/src")
  for app in APP_BUCK APP_INVERTER; do
    for mode in CTRL_OPEN_LOOP CTRL_CLOSED_LOOP; do
      for f in "${files[@]}"; do
        # Diagnostics inside C2000Ware headers come from host type sizes
        # (16-bit char on C28x) and TI-only syntax; report only our sources.
        out=$(gcc "${FLAGS[@]}" "${bflags[@]}" -DBOARD_SELECT=$bdef \
                  -DAPP_SELECT=$app -DCONTROL_MODE=$mode \
                  "${INC[@]}" "$f" 2>&1 | grep -E "^src/.*(error|warning)" || true)
        if [ -n "$out" ]; then
          echo "FAIL  $board $app $mode $f"; echo "$out"; status=1
        else
          echo "ok    $board $app $mode $f"
        fi
      done
    done
  done
done
exit $status

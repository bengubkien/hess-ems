#!/usr/bin/env bash
# Build, flash, and benchmark hess-ems firmware variants on NUCLEO-G474RE (Git Bash).
#
#   bash firmware/run_bench.sh [variant ...]      default: 1 2
#
# Variants:
#   1: NN weights in Flash (.rodata)
#   2: NN weights in zero-wait-state RAM (.data.nn)
#
# Commit first so the git revision stamped into the firmware is clean (no "-dirty").
set -euo pipefail
cd "$(dirname "$0")"

IDE="/c/Program Files/STMicroelectronics/STM32CubeIDE/STM32CubeIDE/plugins"
ARM_BIN="C:/Program Files/STMicroelectronics/STM32CubeIDE/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin"
MAKE="$IDE/com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200.202604021615/tools/bin/make.exe"
PROG="$IDE/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.500.202603051304/tools/bin/STM32_Programmer_CLI.exe"
PORT=COM3
BAUD=921600
OUT=../results/stage7

variants=("$@")
if [ ${#variants[@]} -eq 0 ]; then
    variants=(1 2)
fi
mkdir -p "$OUT"

capture() {
    powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$(cygpath -w ../host/capture_serial.ps1)" \
        -Port "$PORT" -Baud "$BAUD" "$@"
}

for v in "${variants[@]}"; do
    echo "=== build variant $v ==="
    "$MAKE" -j4 VARIANT="$v" ARM_BIN="$ARM_BIN"
done

for v in "${variants[@]}"; do
    echo "=== flash and benchmark variant $v ==="
    "$PROG" -c port=SWD mode=UR -w "build/v$v/hess_ems.elf" -v -rst
    sleep 2
    capture -Command b -OutFile "$(cygpath -w "$OUT/bench_v$v.txt")" -TimeoutSec 120
    cp "build/v$v/size.txt" "$OUT/size_v$v.txt"
done

rm -f "$OUT/clock.txt"
for run in 1 2 3; do
    capture -Command clock -Seconds 20 -OutFile "$(cygpath -w "$OUT/clock.txt")" -Append
done
echo "Results in results/stage7/"

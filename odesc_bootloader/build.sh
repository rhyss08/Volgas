#!/bin/bash
# Build the ODESC bootloader + our patched ODrive (linked at 0x08008000) and the images (run inside WSL).
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
TC=/opt/toolchain/gcc-arm-none-eabi-9-2019-q4-major/bin
ODRIVE=~/odrive-0.5.6/Firmware
OUT="$HERE/build"
mkdir -p "$OUT"

$TC/arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -Wall -Wextra -ffreestanding -nostdlib \
  -ffunction-sections -fdata-sections -Wl,--gc-sections -DSTM32F405xx \
  -I"$ODRIVE/ThirdParty/CMSIS/Include" -I"$ODRIVE/ThirdParty/CMSIS/Device/ST/STM32F4xx/Include" \
  -T"$HERE/bootloader.ld" -Wl,-Map="$OUT/bootloader.map" -o "$OUT/bootloader.elf" "$HERE/main.c"
$TC/arm-none-eabi-objcopy -O binary "$OUT/bootloader.elf" "$OUT/bootloader.bin"
$TC/arm-none-eabi-size "$OUT/bootloader.elf"

bash "$HERE/../wheelbase_firmware/odrive-0.5.6-uartfix/build_odrive.sh" > "$OUT/odrive-build.log" 2>&1 || { tail -30 "$OUT/odrive-build.log"; exit 1; }
tail -3 "$OUT/odrive-build.log"
cp "$ODRIVE/build/ODriveFirmware.bin" "$OUT/odrive.bin"
cp "$ODRIVE/build/ODriveFirmware.elf" "$OUT/odrive.elf"
python3 "$HERE/make_images.py" "$OUT/bootloader.bin" "$OUT/odrive.bin" "$OUT"

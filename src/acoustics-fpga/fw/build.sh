#!/bin/bash
# Builds fw/fw.elf with the MicroBlaze compiler that comes with Vivado. Plain MicroBlaze: no hardware multiplier,
# divider or barrel shifter assumed (the MCS default), little endian, no C library.
set -e
cd "$(dirname "$0")"
MB="${XILINX_VIVADO:-/tools/Xilinx/Vivado/2024.2}/gnu/microblaze/lin/bin"
"$MB/mb-gcc" -mcpu=v11.0 -mlittle-endian -mxl-soft-mul -mxl-soft-div -mno-xl-barrel-shift -Os -G 0 -ffreestanding \
  -nostdlib -nostartfiles -Wall -Wextra -T link.ld start.S main.c -lgcc -o fw.elf
"$MB/mb-size" fw.elf

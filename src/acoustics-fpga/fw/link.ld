/* 32 KB of block RAM at address 0 (MicroBlaze MCS); the bitstream holds the whole image, so .data needs no copy. */
MEMORY { bram : ORIGIN = 0x0, LENGTH = 0x8000 }
ENTRY(_reset)
SECTIONS {
  .vectors.reset 0x0 : { KEEP(*(.vectors.reset)) } > bram
  .text 0x50 : { *(.text*) } > bram
  .rodata : { *(.rodata*) } > bram
  .data : { *(.data*) *(.sdata*) } > bram
  .bss (NOLOAD) : { __bss_start = .; *(.bss*) *(.sbss*) *(COMMON) . = ALIGN(4); __bss_end = .; } > bram
  _stack_top = ORIGIN(bram) + LENGTH(bram) - 16;
}

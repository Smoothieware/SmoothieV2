/* Emulator-only address space. QEMU mps2-an500 `info mtree` reports mps.ssram23
 * at 0x20000000..0x203fffff (4 MiB). This does not establish Smoothieboard memory
 * fit. Linking the actual firmware and final size comparison remain required. */
ENTRY(reset)
MEMORY { ROM (rx) : ORIGIN = 0x00000000, LENGTH = 4M
         RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 4M }
SECTIONS {
 .vectors : { KEEP(*(.vectors)) } > ROM
 .text : { *(.text*) *(.rodata*) } > ROM
 .ARM.exidx : { *(.ARM.exidx*) } > ROM
 _sidata = LOADADDR(.data);
 .data : { _sdata = .; *(.data*) _edata = .; } > RAM AT > ROM
 .bss : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > RAM
 . = ALIGN(8);
 __HeapBase = .;
 __HeapTop = __HeapBase + 262144;
 ASSERT(__HeapTop < ORIGIN(RAM) + LENGTH(RAM) - 8192, "codec fixture heap/stack overlap")
}

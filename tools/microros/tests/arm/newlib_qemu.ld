ENTRY(reset)
MEMORY { ROM (rx) : ORIGIN = 0x00000000, LENGTH = 1M
         RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 64K }
SECTIONS {
 .vectors : { KEEP(*(.vectors)) } > ROM
 .text : { *(.text*) *(.rodata*) } > ROM
 .ARM.exidx : { *(.ARM.exidx*) } > ROM
 _sidata = LOADADDR(.data);
 .data : { _sdata = .; *(.data*) _edata = .; } > RAM AT > ROM
 .bss : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > RAM
 . = ALIGN(8);
 __HeapBase = .;
 __HeapTop = __HeapBase + 16384;
 ASSERT(__HeapTop < ORIGIN(RAM) + LENGTH(RAM) - 8192, "heap/stack overlap")
}

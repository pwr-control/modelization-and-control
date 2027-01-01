/* Board mps2-an505 of QEMU: Cortex-M33 with single precision unit */
ENTRY(start)
MEMORY
{
	CODE (rx)  : ORIGIN = 0x10000000, LENGTH = 4M
	DATA (rwx) : ORIGIN = 0x38000000, LENGTH = 4M
}
stack_top = ORIGIN(DATA) + LENGTH(DATA);
SECTIONS
{
	.text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) . = ALIGN(8); } > CODE
	data_load = LOADADDR(.data);
	.data : { data_start = .; *(.data*) . = ALIGN(4); data_end = .; } > DATA AT > CODE
	.bss (NOLOAD) : { bss_start = .; *(.bss*) *(COMMON) . = ALIGN(4); bss_end = .; } > DATA
}

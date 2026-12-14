ENTRY(Reset_Handler)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 16K - 32 }
SECTIONS
{
  .vectors : { KEEP(*(.vectors)) } > FLASH
  .text : { *(.text*) *(.rodata*) } > FLASH
  .ram : { *(.data*) *(.bss*) *(COMMON) } > FLASH
  ASSERT(SIZEOF(.ram) == 0, "boot has no RAM initializers")
}

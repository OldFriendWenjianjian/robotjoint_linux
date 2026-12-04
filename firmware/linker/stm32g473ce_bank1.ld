/* STM32G473CET6, dual-bank mode (OPTR DBANK=1, 2 KiB pages).
 *
 * The application image lives in bank 1 only. All of bank 2
 * (0x08040000..0x0807FFFF) is outside the FLASH region, which keeps the
 * image away from:
 *   0x0807A000..0x0807CFFF  this firmware's storage pages (see flash_layout.h)
 *   0x0807D000..0x0807FFFF  robot_joint3 data pages, reserved and never written
 *
 * The last 1 KiB of SRAM keeps the CPU fault record and its emergency stack
 * across a reset.
 */
ENTRY(Reset_Handler)

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 256K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 127K
  FAULT (rw)  : ORIGIN = 0x2001FC00, LENGTH = 1K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Stack_Size = 8K;

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } > FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
  } > FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
  .ARM.exidx :
  {
    __exidx_start = .;
    *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    __exidx_end = .;
  } > FLASH

  .preinit_array :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } > FLASH
  .init_array :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } > FLASH
  .fini_array :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } > FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT> FLASH

  _image_end = LOADADDR(.data) + SIZEOF(.data);

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
    end = .;
    _end = .;
  } > RAM

  .stack_reserve (NOLOAD) :
  {
    . = ALIGN(8);
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } > RAM

  .fault_record (NOLOAD) :
  {
    KEEP(*(.noinit.cpu_fault))
  } > FAULT
  .fault_stack 0x2001FE00 (NOLOAD) :
  {
    KEEP(*(.noinit.cpu_fault_stack))
  } > FAULT
}

ASSERT(_image_end <= 0x08040000, "Image must stay in flash bank 1")
ASSERT(_ebss + _Min_Stack_Size <= ORIGIN(RAM) + LENGTH(RAM), "RAM overflow")
ASSERT(SIZEOF(.fault_record) <= 512, "Fault record overflow")
ASSERT(SIZEOF(.fault_stack) <= 512, "Fault stack overflow")

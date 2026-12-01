/* The examples run from SRAM (1664 KB at 0x2200_0000); cortex-m-rt puts code in "FLASH" and data
   and stack in "RAM", both in SRAM. The M33 example (../ra8m2-m33) lives at 0x2210_0000; SHARED
   holds embassy-ra's state shared between the cores (-Tembassy-ra-shared.x), at the same address
   in both images. */
MEMORY
{
    FLASH  : ORIGIN = 0x22000000, LENGTH = 512K
    RAM    : ORIGIN = 0x22080000, LENGTH = 512K
    SHARED : ORIGIN = 0x22180000, LENGTH = 4K
}

/* RA8M2 user SRAM starts at 0x2200_0400 here (1664 KB at 0x2200_0000). The example runs from SRAM:
   cortex-m-rt puts code in "FLASH", data and stack in "RAM", both in SRAM. */
MEMORY
{
    FLASH : ORIGIN = 0x22000400, LENGTH = 511K
    RAM   : ORIGIN = 0x22080000, LENGTH = 1024K
    /* embassy-ra's state shared between the cores (-Tembassy-ra-shared.x). */
    SHARED : ORIGIN = 0x22180000, LENGTH = 4K
}

/* RA8M2 user SRAM starts at 0x2200_0000 (1664 KB). Tests run entirely from SRAM
   (link_ram.x places everything in RAM); FLASH is declared for cortex-m-rt only. */
MEMORY
{
    FLASH : ORIGIN = 0x22000400, LENGTH = 511K
    RAM   : ORIGIN = 0x22080000, LENGTH = 1024K
}

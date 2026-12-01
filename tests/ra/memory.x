/* The M85 test image, run from SRAM (link_ram.x places everything in RAM). The M33 half of the
   dual-core tests lives at 0x2210_0000 (tests/ra-m33/memory.x); SHARED and MAILBOX are common
   to both images. */
MEMORY
{
    RAM     : ORIGIN = 0x22000000, LENGTH = 1024K
    SHARED  : ORIGIN = 0x22180000, LENGTH = 4K
    MAILBOX : ORIGIN = 0x22181000, LENGTH = 4K
}

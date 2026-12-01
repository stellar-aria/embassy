/* The M33 half of the dual-core tests, in SRAM after the M85's 1024K. Its vector table is at
   ORIGIN(RAM), 0x2210_0000, which is 128-byte aligned as CPU1INITVTOR needs. SHARED and
   MAILBOX are common to both images. */
MEMORY
{
    RAM     : ORIGIN = 0x22100000, LENGTH = 512K
    SHARED  : ORIGIN = 0x22180000, LENGTH = 4K
    MAILBOX : ORIGIN = 0x22181000, LENGTH = 4K
}

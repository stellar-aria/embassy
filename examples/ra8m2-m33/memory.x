/* The M33 example image: code from 0x2210_0000 (the vector table there is 128-byte aligned, as
   CPU1INITVTOR needs), data and stack after it. SHARED matches the M85 example's. */
MEMORY
{
    FLASH  : ORIGIN = 0x22100000, LENGTH = 256K
    RAM    : ORIGIN = 0x22140000, LENGTH = 256K
    SHARED : ORIGIN = 0x22180000, LENGTH = 4K
}

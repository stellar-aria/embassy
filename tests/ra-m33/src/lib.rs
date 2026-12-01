#![no_std]

// Every M33 test links the HAL, which links the metapac's vector table and device.x.
use embassy_ra as _;

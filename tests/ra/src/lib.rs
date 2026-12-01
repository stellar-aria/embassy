#![no_std]

/// Ends a hardware test successfully: logs `Test OK`, then exits through semihosting
/// (a `bkpt 0xAB` SYS_EXIT) so `probe-rs run` returns 0. A panic ends in panic-probe's
/// plain `bkpt`, which `probe-rs run` reports as a failure.
pub fn pass() -> ! {
    defmt::info!("Test OK");
    cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);
    loop {
        cortex_m::asm::bkpt();
    }
}

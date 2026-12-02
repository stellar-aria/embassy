//! GPT32 register values shared by the GPT users (the time driver), as pure functions so host
//! tests can pin them.

use crate::pac::gpt32::regs::Gtcr;

/// GTCR (22.2.13) for the time driver: MD = 0 saw-wave PWM, TPCS = 0b0010 GTCLK/4, CST running
/// or not.
pub(crate) fn time_gtcr(run: bool) -> Gtcr {
    let mut v = Gtcr(0);
    v.set_md(0);
    v.set_tpcs(0b0010);
    v.set_cst(run);
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The value the bit-constant code before the PAC conversion wrote (TPCS 26:23 = 0b0010,
    /// CST 0).
    #[test]
    fn time_gtcr_values() {
        assert_eq!(time_gtcr(false).0, 0b0010 << 23);
        assert_eq!(time_gtcr(true).0, 0b0010 << 23 | 1);
    }
}

#![cfg_attr(not(test), no_std)]
#![allow(async_fn_in_trait)]
#![doc = include_str!("../README.md")]

//! ## Feature flags
//!
//! A chip feature (`r7ka8m2jf`) must be enabled.

// This must go FIRST so that all the other modules see its macros.
mod fmt;

#[cfg(not(feature = "r7ka8m2jf"))]
compile_error!("embassy-ra: enable a chip feature, e.g. `r7ka8m2jf`");

pub use embassy_hal_internal::{Peri, PeripheralType};
#[cfg(feature = "unstable-pac")]
pub use renesas_ra_metapac as pac;
#[cfg(not(feature = "unstable-pac"))]
#[cfg_attr(test, allow(unused_imports))]
pub(crate) use renesas_ra_metapac as pac;

// Generated from the metapac metadata: `peripherals!` and `foreach_pin!`. Before the modules
// that use its macros.
include!(concat!(env!("OUT_DIR"), "/_generated.rs"));

pub mod adc;
mod cache;
pub mod claim;
pub mod cpu;
pub mod dma;
pub mod dtc;
pub mod elc;
pub mod gpio;
#[cfg_attr(test, allow(dead_code))]
mod gpt;
pub mod i2c;
pub mod icu;
pub mod ipc;
pub mod mode;
mod mpu;
pub mod ospi;
pub mod usb;

// `interrupt`: the NVIC slots IEL0..IEL95 as types, for `bind_interrupts!`.
embassy_hal_internal::interrupt_mod!(
    IEL0, IEL1, IEL2, IEL3, IEL4, IEL5, IEL6, IEL7, IEL8, IEL9, IEL10, IEL11, IEL12, IEL13, IEL14, IEL15, IEL16, IEL17,
    IEL18, IEL19, IEL20, IEL21, IEL22, IEL23, IEL24, IEL25, IEL26, IEL27, IEL28, IEL29, IEL30, IEL31, IEL32, IEL33,
    IEL34, IEL35, IEL36, IEL37, IEL38, IEL39, IEL40, IEL41, IEL42, IEL43, IEL44, IEL45, IEL46, IEL47, IEL48, IEL49,
    IEL50, IEL51, IEL52, IEL53, IEL54, IEL55, IEL56, IEL57, IEL58, IEL59, IEL60, IEL61, IEL62, IEL63, IEL64, IEL65,
    IEL66, IEL67, IEL68, IEL69, IEL70, IEL71, IEL72, IEL73, IEL74, IEL75, IEL76, IEL77, IEL78, IEL79, IEL80, IEL81,
    IEL82, IEL83, IEL84, IEL85, IEL86, IEL87, IEL88, IEL89, IEL90, IEL91, IEL92, IEL93, IEL94, IEL95,
);

/// Bind interrupt handlers to NVIC slots, Embassy style:
///
/// ```ignore
/// embassy_ra::bind_interrupts!(struct Irqs {
///     IEL5 => embassy_ra::ipc::InterruptHandler;
/// });
/// ```
///
/// A driver taking `Irqs` binds its ICU event to that slot when it is created.
#[macro_export]
macro_rules! bind_interrupts {
    ($(#[$attr:meta])* $vis:vis struct $name:ident {
        $(
            $(#[cfg($cond_irq:meta)])?
            $irq:ident => $(
                $(#[cfg($cond_handler:meta)])?
                $handler:ty
            ),*;
        )*
    }) => {
        #[derive(Copy, Clone)]
        $(#[$attr])*
        $vis struct $name;

        $(
            #[allow(non_snake_case)]
            #[unsafe(no_mangle)]
            $(#[cfg($cond_irq)])?
            unsafe extern "C" fn $irq() {
                unsafe {
                    $(
                        $(#[cfg($cond_handler)])?
                        <$handler as $crate::interrupt::typelevel::Handler<$crate::interrupt::typelevel::$irq>>::on_interrupt();
                    )*
                }
            }

            $(#[cfg($cond_irq)])?
            $crate::bind_interrupts!(@inner
                $(
                    $(#[cfg($cond_handler)])?
                    unsafe impl $crate::interrupt::typelevel::Binding<$crate::interrupt::typelevel::$irq, $handler> for $name {}
                )*
            );
        )*
    };
    (@inner $($t:tt)*) => {
        $($t)*
    }
}
pub mod rcc;
pub mod sdram;
pub mod shared;
pub mod spi;
pub mod ssie;
pub mod time;
#[cfg(feature = "_time-driver")]
pub mod time_driver;

/// HAL configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    pub rcc: rcc::Config,
    /// NVIC priority of the time driver's interrupts (IEL0..IEL2). The default, P0, is the highest.
    pub time_interrupt_priority: interrupt::Priority,
}

impl Config {
    /// The default configuration with `rcc` replaced.
    pub const fn with_rcc(rcc: rcc::Config) -> Self {
        Self {
            rcc,
            time_interrupt_priority: interrupt::Priority::P0,
        }
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::with_rcc(rcc::Config::default())
    }
}

/// HAL configuration for the M33 ([`init_secondary_with`]). The clocks are the primary's.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct SecondaryConfig {
    /// NVIC priority of the time driver's interrupts (IEL0..IEL2 of the M33). The default, P0, is
    /// the highest.
    pub time_interrupt_priority: interrupt::Priority,
}

impl Default for SecondaryConfig {
    fn default() -> Self {
        Self {
            time_interrupt_priority: interrupt::Priority::P0,
        }
    }
}

/// Initialize the HAL on the primary core (the M85): bring up the clocks, initialize the state
/// shared with the M33, start the time driver, and return the peripheral singletons.
///
/// Start the M33 afterwards with [`cpu::start_secondary`]. Panics if called more than once, if
/// called on the M33, or if `config.rcc` is impossible (see [`rcc::plan`]).
#[cfg(not(test))]
pub fn init_primary(config: Config) -> Peripherals {
    assert!(
        cpu::Core::current() == cpu::Core::Cpu0,
        "embassy-ra: init_primary on the M33"
    );
    let p = Peripherals::take();
    let clocks = rcc::init(config.rcc);
    // A running M33 (a CPU0-only reset) is still using the shared state: don't rewrite it.
    assert!(
        !pac::CPU_CTRL.actcsr(1).read().act(),
        "embassy-ra: init_primary while the M33 is running"
    );
    shared::init_primary(clocks);
    #[cfg(feature = "_time-driver")]
    critical_section::with(|cs| time_driver::init(cs, config.time_interrupt_priority));
    p
}

/// Initialize the HAL on the secondary core (the M33), after the M85 has run [`init_primary`]
/// and started it: attach to the shared state, start the time driver, and return the peripheral
/// singletons. It never touches the clocks.
///
/// Panics if called more than once or on the M85, with `"embassy-ra: no primary"` if no primary
/// has initialized the shared state, and `"embassy-ra: layout mismatch"` if the primary was built
/// from a different HAL or chip layout.
#[cfg(not(test))]
pub fn init_secondary() -> Peripherals {
    init_secondary_with(SecondaryConfig::default())
}

/// [`init_secondary`] with a configuration.
#[cfg(not(test))]
pub fn init_secondary_with(config: SecondaryConfig) -> Peripherals {
    assert!(
        cpu::Core::current() == cpu::Core::Cpu1,
        "embassy-ra: init_secondary on the M85"
    );
    let p = Peripherals::take();
    match shared::attach() {
        Ok(()) => {}
        Err(shared::SharedError::NoPrimary) => panic!("embassy-ra: no primary"),
        Err(shared::SharedError::LayoutMismatch) => panic!("embassy-ra: layout mismatch"),
        Err(shared::SharedError::NotStarted) => panic!("embassy-ra: not started by start_secondary"),
    }
    #[cfg(feature = "_time-driver")]
    critical_section::with(|cs| time_driver::init(cs, config.time_interrupt_priority));
    p
}

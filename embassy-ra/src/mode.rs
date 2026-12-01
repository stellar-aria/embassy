//! Driver modes: [`Blocking`] or [`Async`].

mod sealed {
    pub trait Mode {}
}

/// A driver mode.
#[allow(private_bounds)]
pub trait Mode: sealed::Mode {}

/// Blocking operations only.
pub struct Blocking;
/// Async operations (and, where a driver offers them, blocking ones too).
pub struct Async;

impl sealed::Mode for Blocking {}
impl Mode for Blocking {}
impl sealed::Mode for Async {}
impl Mode for Async {}

//! Dynamics reflex interface (ABI v1).
//!
//! Defines the fixed buffer dimensions and the [`DynReflex`] trait for fast per-tick station reflexes. The Python
//! shim (`jl-py`) exports `abi_version()` and `Reflex` over any implementation returned by
//! `jl_skills::make_reflex`.

use std::fmt::Debug;

/// Current dynamics reflex ABI version exported by `jane_lib.abi_version()`.
pub const DYN_ABI_VERSION: u32 = 1;

/// Fixed length of the float64 observation slice passed into [`DynReflex::tick`].
pub const DYN_OBS_LEN: usize = 136;

/// Fixed length of the float64 command slice written by [`DynReflex::tick`].
pub const DYN_CMD_LEN: usize = 20;

/// Maximum number of tracker sightings packed into a single observation vector.
pub const DYN_MAX_SAMPLES: usize = 16;

/// A fast per-tick dynamics reflex driven by the station loop.
///
/// Implementations must be deterministic given the same settings, sequence number `n` passed to [`Self::reset`],
/// and observation stream, and must perform no heap allocations, I/O, or clock reads inside [`Self::tick`].
pub trait DynReflex: Send + Debug {
    /// Human-readable reflex name and version, recorded with the run.
    fn name(&self) -> &str;

    /// Clears internal state before a new attempt with sequence number `n`.
    fn reset(&mut self, n: u64);

    /// Computes one control tick from `obs` (length [`DYN_OBS_LEN`]) into `cmd` (length [`DYN_CMD_LEN`]).
    ///
    /// Returns `0` when a valid command was written, or a non-zero status to signal a missed tick.
    fn tick(&mut self, obs: &[f64], cmd: &mut [f64]) -> i32;
}

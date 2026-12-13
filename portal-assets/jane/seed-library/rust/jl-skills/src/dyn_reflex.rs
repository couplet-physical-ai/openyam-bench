//! Factory for station dynamics reflexes (`jl_core::DynReflex`).
//!
//! The default library ships no dynamics reflex and returns `Ok(None)`, causing the Python shim to raise
//! `NotImplementedError` so the station falls back to holding its park pose.

use jl_core::DynReflex;

/// Constructs a dynamics reflex for `kind` from its JSON configuration string.
///
/// Returns `Ok(None)` when the library provides no reflex for `kind`, or `Err(msg)` if the configuration is invalid.
///
/// # Errors
/// Returns an error description string if a reflex recognizes `kind` but cannot be constructed from `config_json`.
pub fn make_reflex(_kind: &str, _config_json: &str) -> Result<Option<Box<dyn DynReflex>>, String> {
    Ok(None)
}

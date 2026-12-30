//! Times of day as the operator reads them: on this computer's clock and in its time zone.

use std::time::SystemTime;

use jiff::Zoned;

/// `at` as a zoned time here; under test, a fixed minute, so that pictures stay the same.
fn here(at: SystemTime) -> Option<Zoned> {
    if cfg!(test) {
        return "2026-01-05T09:21:00[UTC]".parse().ok();
    }
    Zoned::try_from(at).ok()
}

/// `09:21`.
pub fn minute(at: SystemTime) -> String {
    here(at).map_or_else(String::new, |t| t.strftime("%H:%M").to_string())
}

/// `09:21:04`.
pub fn second(at: SystemTime) -> String {
    here(at).map_or_else(String::new, |t| t.strftime("%H:%M:%S").to_string())
}

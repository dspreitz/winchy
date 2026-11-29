//! GPS cold-start aiding of the u-blox 7 (UBX-AID-INI): the converged survey
//! position is cached in NVS and handed to the receiver at boot, the time
//! once the clock came from NTP. The cache is for aiding only: the winch
//! position sent to the rope always comes from the live survey.

use heapless::String;
use winchy_geo::{GeoPoint, horizontal_distance_m};
use winchy_gnss::survey::SurveyIn;
use winchy_gnss::time::ClockSource;

/// Accuracy claimed for the cached position (the winch may have moved), cm.
pub const POS_ACC_CM: u32 = 10_000;
/// Accuracy claimed for NTP time (incl. leap-second margin), ms.
pub const TIME_ACC_MS: u32 = 5_000;
/// Save the position at most this often (flash wear), ms.
pub const SAVE_INTERVAL_MS: u64 = 300_000;
/// Save only after moving this far from the cached position, m.
pub const MOVE_M: f64 = 10.0;
/// Plausible height range of a launch site, cm.
const ALT_RANGE_CM: core::ops::RangeInclusive<i32> = -43_000..=900_000;

/// Cached position for aiding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AidPosition {
    /// Latitude, 1e-7 deg.
    pub lat_e7: i32,
    /// Longitude, 1e-7 deg.
    pub lon_e7: i32,
    /// Height above mean sea level, cm.
    pub alt_cm: i32,
}

impl AidPosition {
    /// The survey mean, once converged.
    #[must_use]
    pub fn from_survey(survey: &SurveyIn) -> Option<Self> {
        if !survey.is_converged() {
            return None;
        }
        let (p, alt_m) = survey.position()?;
        let round = |v: f64| {
            let r = libm::round(v);
            // Guarded: |r| < i32::MAX.
            #[allow(clippy::cast_possible_truncation)]
            (r.abs() < f64::from(i32::MAX)).then_some(r as i32)
        };
        checked(Self {
            lat_e7: round(p.lat_deg * 1e7)?,
            lon_e7: round(p.lon_deg * 1e7)?,
            alt_cm: round(alt_m * 100.0)?,
        })
    }

    /// NVS form: `lat_e7,lon_e7,alt_cm`.
    #[must_use]
    pub fn to_text(&self) -> String<40> {
        let mut out = String::new();
        // 3 x 11 characters + 2 commas always fit.
        let _ = core::fmt::write(
            &mut out,
            format_args!("{},{},{}", self.lat_e7, self.lon_e7, self.alt_cm),
        );
        out
    }

    /// Parses the NVS form; None for garbage or implausible values.
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        let mut parts = text.split(',').map(|v| v.parse::<i32>().ok());
        let (Some(Some(lat_e7)), Some(Some(lon_e7)), Some(Some(alt_cm)), None) =
            (parts.next(), parts.next(), parts.next(), parts.next())
        else {
            return None;
        };
        checked(Self {
            lat_e7,
            lon_e7,
            alt_cm,
        })
    }

    /// As a point.
    #[must_use]
    pub fn point(&self) -> GeoPoint {
        GeoPoint::new(f64::from(self.lat_e7) * 1e-7, f64::from(self.lon_e7) * 1e-7)
    }
}

/// `pos` if it is on Earth at a plausible launch-site height.
fn checked(pos: AidPosition) -> Option<AidPosition> {
    let ok = pos.lat_e7.unsigned_abs() <= 900_000_000
        && pos.lon_e7.unsigned_abs() <= 1_800_000_000
        && ALT_RANGE_CM.contains(&pos.alt_cm);
    ok.then_some(pos)
}

/// Decides when to update the cache.
#[derive(Debug, Clone, Default)]
pub struct AidSaver {
    saved: Option<AidPosition>,
    last_ms: Option<u64>,
}

impl AidSaver {
    /// `saved` is what the cache holds now.
    #[must_use]
    pub fn new(saved: Option<AidPosition>) -> Self {
        Self {
            saved,
            last_ms: None,
        }
    }

    /// True if `pos` should be written now (and records it as saved).
    pub fn should_save(&mut self, now_ms: u64, pos: AidPosition) -> bool {
        let due = self
            .last_ms
            .is_none_or(|t| now_ms.saturating_sub(t) >= SAVE_INTERVAL_MS);
        let moved = self
            .saved
            .is_none_or(|s| horizontal_distance_m(s.point(), pos.point()) > MOVE_M);
        if due && moved {
            self.saved = Some(pos);
            self.last_ms = Some(now_ms);
            return true;
        }
        false
    }
}

/// True if the time should be handed to the receiver now: once, while it
/// has no fix, with a clock from NTP (a GNSS clock means it has the time).
#[must_use]
pub fn time_aid_due(clock: ClockSource, fix: bool, done: bool) -> bool {
    !done && !fix && clock == ClockSource::Ntp
}

#[cfg(test)]
mod tests;

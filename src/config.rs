//! S2-LP Configuration and Helpers
//!
//! Limits are taken from the ST S2-LP library (`S2LP_Radio.c`).
//!
//! Copyright 2018-2026 Ryan Kurte

/// VCO center frequency in Hz
pub const VCO_CENTER_FREQ: u32 = 3_600_000_000;

/// Band select factor for high band. Factor B in the equation 2
pub const HIGH_BAND_FACTOR: u32 = 4;
/// Band select factor for middle band. Factor B in the equation 2
pub const MIDDLE_BAND_FACTOR: u32 = 8;

/// Lower limit of the high band in Hz
pub const HIGH_BAND_LOWER_LIMIT: u32 = 825_900_000;
/// Upper limit of the high band in Hz
pub const HIGH_BAND_UPPER_LIMIT: u32 = 1_056_000_000;
/// Lower limit of the middle band in Hz
pub const MIDDLE_BAND_LOWER_LIMIT: u32 = 412_900_000;
/// Upper limit of the middle band in Hz
pub const MIDDLE_BAND_UPPER_LIMIT: u32 = 527_100_000;

/// Minimum datarate supported by S2LP 100 bps
pub const MINIMUM_DATARATE: u32 = 100;
/// Maximum datarate supported by S2LP 250 ksps
pub const MAXIMUM_DATARATE: u32 = 250_000;

/// A synthesizer frequency band
#[derive(Copy, Clone, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Band {
    /// Lower limit in Hz (inclusive)
    pub low: u32,
    /// Upper limit in Hz (inclusive)
    pub high: u32,
    /// Band select factor (synthesizer out-of-loop divider)
    pub factor: u32,
}

/// Supported frequency bands
pub const BANDS: [Band; 2] = [
    Band {
        low: MIDDLE_BAND_LOWER_LIMIT,
        high: MIDDLE_BAND_UPPER_LIMIT,
        factor: MIDDLE_BAND_FACTOR,
    },
    Band {
        low: HIGH_BAND_LOWER_LIMIT,
        high: HIGH_BAND_UPPER_LIMIT,
        factor: HIGH_BAND_FACTOR,
    },
];

/// Find the band containing a frequency in Hz
pub fn frequency_band(freq_hz: u32) -> Option<Band> {
    BANDS
        .iter()
        .find(|b| freq_hz >= b.low && freq_hz <= b.high)
        .copied()
}

/// Check if a frequency in Hz is in one of the supported bands
pub fn frequency_valid(freq_hz: u32) -> bool {
    frequency_band(freq_hz).is_some()
}

/// Clock Frequencies
#[derive(Copy, Clone, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockFreq {
    Clock24MHz,
    Clock25MHz,
    Clock26MHz,
    Clock48MHz,
    Clock50MHz,
}

impl ClockFreq {
    /// Clock frequency in Hz
    pub const fn hz(&self) -> u32 {
        match self {
            ClockFreq::Clock24MHz => 24_000_000,
            ClockFreq::Clock25MHz => 25_000_000,
            ClockFreq::Clock26MHz => 26_000_000,
            ClockFreq::Clock48MHz => 48_000_000,
            ClockFreq::Clock50MHz => 50_000_000,
        }
    }
}

/// S2lp configuration
///
/// Note that RF configuration is not yet implemented, the configuration is
/// validated and stored but not applied to the device.
#[derive(Copy, Clone, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Radio frequency for communication
    pub rf_freq_mhz: u16,
    /// Clock / Crystal frequency
    pub clock_freq: ClockFreq,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            rf_freq_mhz: 433,
            clock_freq: ClockFreq::Clock48MHz,
        }
    }
}

impl Config {
    /// Radio frequency in Hz
    pub const fn rf_freq_hz(&self) -> u32 {
        self.rf_freq_mhz as u32 * 1_000_000
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_limits_are_inclusive() {
        assert!(frequency_valid(MIDDLE_BAND_LOWER_LIMIT));
        assert!(frequency_valid(MIDDLE_BAND_UPPER_LIMIT));
        assert!(frequency_valid(HIGH_BAND_LOWER_LIMIT));
        assert!(frequency_valid(HIGH_BAND_UPPER_LIMIT));

        assert!(!frequency_valid(MIDDLE_BAND_LOWER_LIMIT - 1));
        assert!(!frequency_valid(MIDDLE_BAND_UPPER_LIMIT + 1));
        assert!(!frequency_valid(HIGH_BAND_UPPER_LIMIT + 1));
    }

    #[test]
    fn common_frequencies() {
        for mhz in [433, 470, 868, 915] {
            assert!(frequency_valid(mhz * 1_000_000), "{mhz} MHz");
        }
        for mhz in [169, 315, 600, 2400] {
            assert!(!frequency_valid(mhz * 1_000_000), "{mhz} MHz");
        }

        assert_eq!(
            frequency_band(868_000_000).map(|b| b.factor),
            Some(HIGH_BAND_FACTOR)
        );
        assert_eq!(
            frequency_band(433_000_000).map(|b| b.factor),
            Some(MIDDLE_BAND_FACTOR)
        );
    }

    #[test]
    fn default_config_is_valid() {
        assert!(frequency_valid(Config::default().rf_freq_hz()));
    }
}

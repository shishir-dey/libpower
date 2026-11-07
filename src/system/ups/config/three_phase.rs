//! Three-phase register-domain profiles. Parse once before running the supervisor.
use super::{ChargingSettings, ConfigError, require};
use crate::system::ups::Specification;
use serde::Deserialize;

#[derive(Clone, Copy, Debug)]
pub struct ThreePhaseConfig {
    pub(crate) settings: Settings,
    pub(crate) specification: Specification,
    pub(crate) online: bool,
}
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Settings {
    pub startup_frames: u16,
    pub transfer_point: u16,
    pub inverter_ticks: u16,
    pub mains_ticks: u16,
    pub switch_samples: u16,
    pub mains_low: u16,
    pub mains_high: u16,
    pub mains_band: u16,
    pub mains_fail: u16,
    pub mains_present: u16,
    pub mains_samples: u16,
    pub mains_fail_samples: u16,
    pub mains_recovery_samples: u16,
    pub output_target: u16,
    pub output_low: u16,
    pub output_high: u16,
    pub output_fail: u16,
    pub output_samples: u16,
    pub short_samples: u16,
    pub modulation_min: u16,
    pub modulation_max: u16,
    pub ramp_limit: u16,
    pub ramp_step: u16,
    pub error_medium: u16,
    pub error_large: u16,
    pub error_boost: u16,
    pub regulation_step: u16,
    pub medium_boost: u16,
    pub battery_low: u16,
    pub battery_warning: u16,
    pub battery_recovery: u16,
    pub battery_high: u16,
    pub battery_samples: u16,
    pub current_max: u16,
    pub current_recovery: u16,
    pub current_samples: u16,
    pub overload_levels: [u16; 6],
    pub overload_samples: [u16; 6],
    pub no_load: u16,
    pub no_load_samples: u16,
    pub temperature_warning: u16,
    pub temperature_recovery: u16,
    pub temperature_trip: u16,
    pub temperature_samples: u16,
    pub temperature_trip_samples: u16,
    pub bus_levels: [u16; 5],
    pub bus_weights: [u16; 5],
    pub bus_limit: u16,
    pub bus_recovery: u16,
    pub charger_recovery_samples: u16,
    pub charging: ChargingSettings,
}
impl ThreePhaseConfig {
    #[cfg(all(feature = "ups-offline", feature = "ups-off-grid"))]
    pub fn offline() -> Self {
        Self::offline_from_toml(include_str!("../params/offline_3ph_3ph_off_grid.toml"))
            .expect("valid three-phase profile")
    }
    #[cfg(all(feature = "ups-offline", feature = "ups-off-grid"))]
    pub fn offline_from_toml(source: &str) -> Result<Self, ConfigError> {
        Self::parse(source, Specification::OFFLINE_3PH_3PH_OFF_GRID, false)
    }
    #[cfg(all(feature = "ups-online", feature = "ups-grid-supplied"))]
    pub fn online() -> Self {
        Self::online_from_toml(include_str!("../params/online_3ph_3ph_grid_supplied.toml"))
            .expect("valid three-phase profile")
    }
    #[cfg(all(feature = "ups-online", feature = "ups-grid-supplied"))]
    pub fn online_from_toml(source: &str) -> Result<Self, ConfigError> {
        Self::parse(source, Specification::ONLINE_3PH_3PH_GRID_SUPPLIED, true)
    }
    pub fn charging(&self) -> &ChargingSettings {
        &self.settings.charging
    }
    pub fn specification(&self) -> Specification {
        self.specification
    }
    fn parse(
        source: &str,
        specification: Specification,
        online: bool,
    ) -> Result<Self, ConfigError> {
        let s: Settings = toml::from_str(source).map_err(ConfigError::Parse)?;
        require(
            [
                s.startup_frames,
                s.transfer_point,
                s.switch_samples,
                s.mains_samples,
                s.mains_fail_samples,
                s.mains_recovery_samples,
                s.output_samples,
                s.short_samples,
                s.ramp_step,
                s.regulation_step,
                s.battery_samples,
                s.current_samples,
                s.no_load_samples,
                s.temperature_samples,
                s.temperature_trip_samples,
                s.bus_limit,
                s.charger_recovery_samples,
            ]
            .iter()
            .all(|v| *v > 0),
            "three-phase counters must be positive",
        )?;
        require(
            s.transfer_point < s.inverter_ticks && s.transfer_point < s.mains_ticks,
            "transfer point must precede completion",
        )?;
        require(
            s.mains_fail < s.mains_present
                && s.mains_present < s.mains_low
                && s.mains_band > 0
                && u32::from(s.mains_low) + 2 * u32::from(s.mains_band) < u32::from(s.mains_high),
            "invalid mains thresholds",
        )?;
        require(
            s.output_fail < s.output_low
                && s.output_low < s.output_target
                && s.output_target < s.output_high,
            "invalid output thresholds",
        )?;
        require(
            s.modulation_min > 0
                && s.modulation_min <= s.ramp_limit
                && s.ramp_limit <= s.modulation_max
                && s.ramp_step <= s.ramp_limit
                && s.error_medium < s.error_large,
            "invalid modulation settings",
        )?;
        require(
            s.battery_low > 0
                && s.battery_low < s.battery_warning
                && s.battery_warning < s.battery_recovery
                && s.battery_recovery < s.battery_high,
            "invalid battery thresholds",
        )?;
        require(
            s.current_recovery < s.current_max
                && s.current_max == s.overload_levels[0]
                && s.no_load < s.current_recovery
                && s.overload_levels.windows(2).all(|v| v[0] < v[1])
                && s.overload_samples.iter().all(|v| *v > 0),
            "invalid overload settings",
        )?;
        require(
            s.temperature_trip < s.temperature_warning
                && s.temperature_warning < s.temperature_recovery,
            "invalid temperature thresholds",
        )?;
        require(
            s.bus_recovery < s.bus_levels[0]
                && s.bus_levels.windows(2).all(|v| v[0] < v[1])
                && s.bus_weights.iter().all(|v| *v > 0),
            "invalid bus protection",
        )?;
        s.charging.validate()?;
        Ok(Self {
            settings: s,
            specification,
            online,
        })
    }
}

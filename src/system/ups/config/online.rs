//! Online UPS profile; counters retain their firmware service units.
use super::{ChargingSettings, ConfigError, require};
use serde::Deserialize;
pub const DEFAULT_ONLINE_TOML: &str = include_str!("../params/online_1ph_1ph_grid_supplied.toml");
#[derive(Debug, Clone, Copy)]
pub struct OnlineConfig {
    pub(crate) startup: StartupSettings,
    pub(crate) mains: MainsSettings,
    pub(crate) battery: BatterySettings,
    pub(crate) protection: ProtectionSettings,
    pub(crate) modulation: ModulationSettings,
    pub(crate) charging: ChargingSettings,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawConfig {
    startup: StartupSettings,
    mains: MainsSettings,
    battery: BatterySettings,
    protection: ProtectionSettings,
    modulation: ModulationSettings,
    charging: ChargingSettings,
}
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct StartupSettings {
    pub press_samples: u16,
    pub release_samples: u16,
    pub reset_press_samples: u16,
    pub relay_ticks: u16,
    pub settle_ticks: u16,
}
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct MainsSettings {
    pub missing_adc: u16,
    pub present_adc: u16,
    pub missing_samples: u16,
    pub present_samples: u16,
    pub low_adc: u16,
    pub high_adc: u16,
    pub cut_samples: u16,
    pub recovery_low_adc: u16,
    pub recovery_high_adc: u16,
    pub recovery_samples: u16,
}
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct BatterySettings {
    pub warning_adc: u16,
    pub warning_samples: u16,
    pub low_adc: u16,
    pub low_samples: u16,
    pub recovery_adc: u16,
    pub recovery_ticks: u16,
    pub high_adc: u16,
    pub high_samples: u16,
    pub fast_high_adc: u16,
    pub fast_high_samples: u16,
}
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ProtectionSettings {
    pub output_low_adc: u16,
    pub output_low_samples: u16,
    pub output_high_adc: u16,
    pub output_high_samples: u16,
    pub overload_adc: u16,
    pub overload_count: u16,
    pub temperature_entry_adc: u16,
    pub temperature_trip_adc: u16,
    pub normal_weight: u16,
    pub hot_weight: u16,
    pub load_weights: [[u16; 2]; 7],
    pub fan_sensor_fault_adc: u16,
    pub fan_on_adc: u16,
    pub fan_off_adc: u16,
    pub fan_samples: u16,
}
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ModulationSettings {
    pub initial: u16,
    pub soft_step: u16,
    pub soft_limit: u16,
    pub soft_complete: u16,
    pub minimum: u16,
    pub maximum: u16,
    pub target_low: u16,
    pub target_high: u16,
    pub collapse_adc: u16,
    pub collapse_drive: u16,
    pub short_adc: u16,
    pub short_samples: u16,
    pub medium_error: u16,
    pub large_error: u16,
    pub small_step: u16,
    pub medium_step: u16,
}
impl Default for OnlineConfig {
    fn default() -> Self {
        Self::from_toml(DEFAULT_ONLINE_TOML).expect("valid online profile")
    }
}
impl OnlineConfig {
    pub fn charging(&self) -> &ChargingSettings {
        &self.charging
    }
    pub fn from_toml(source: &str) -> Result<Self, ConfigError> {
        let raw: RawConfig = toml::from_str(source).map_err(ConfigError::Parse)?;
        let config = Self {
            startup: raw.startup,
            mains: raw.mains,
            battery: raw.battery,
            protection: raw.protection,
            modulation: raw.modulation,
            charging: raw.charging,
        };
        config.validate()?;
        Ok(config)
    }
    fn validate(&self) -> Result<(), ConfigError> {
        require(
            [
                self.startup.press_samples,
                self.startup.release_samples,
                self.startup.reset_press_samples,
                self.startup.relay_ticks,
                self.startup.settle_ticks,
            ]
            .iter()
            .all(|v| *v > 0),
            "startup settings must be positive",
        )?;
        require(
            [
                self.mains.missing_adc,
                self.mains.present_adc,
                self.mains.missing_samples,
                self.mains.present_samples,
                self.mains.low_adc,
                self.mains.high_adc,
                self.mains.cut_samples,
                self.mains.recovery_low_adc,
                self.mains.recovery_high_adc,
                self.mains.recovery_samples,
            ]
            .iter()
            .all(|v| *v > 0),
            "mains settings must be positive",
        )?;
        require(
            [
                self.battery.warning_adc,
                self.battery.warning_samples,
                self.battery.low_adc,
                self.battery.low_samples,
                self.battery.recovery_adc,
                self.battery.recovery_ticks,
                self.battery.high_adc,
                self.battery.high_samples,
                self.battery.fast_high_adc,
                self.battery.fast_high_samples,
            ]
            .iter()
            .all(|v| *v > 0),
            "battery settings must be positive",
        )?;
        require(
            [
                self.protection.output_low_adc,
                self.protection.output_low_samples,
                self.protection.output_high_adc,
                self.protection.output_high_samples,
                self.protection.overload_adc,
                self.protection.overload_count,
                self.protection.temperature_entry_adc,
                self.protection.temperature_trip_adc,
                self.protection.normal_weight,
                self.protection.hot_weight,
                self.protection.fan_sensor_fault_adc,
                self.protection.fan_on_adc,
                self.protection.fan_off_adc,
                self.protection.fan_samples,
            ]
            .iter()
            .all(|v| *v > 0),
            "protection settings must be positive",
        )?;
        require(
            [
                self.modulation.initial,
                self.modulation.soft_step,
                self.modulation.soft_limit,
                self.modulation.soft_complete,
                self.modulation.minimum,
                self.modulation.maximum,
                self.modulation.target_low,
                self.modulation.target_high,
                self.modulation.collapse_adc,
                self.modulation.collapse_drive,
                self.modulation.short_adc,
                self.modulation.short_samples,
                self.modulation.medium_error,
                self.modulation.large_error,
                self.modulation.small_step,
                self.modulation.medium_step,
            ]
            .iter()
            .all(|v| *v > 0),
            "modulation settings must be positive",
        )?;

        let m = &self.mains;
        require(
            m.missing_adc < m.present_adc
                && m.present_adc < m.low_adc
                && m.low_adc < m.recovery_low_adc
                && m.recovery_low_adc < m.recovery_high_adc
                && m.recovery_high_adc < m.high_adc,
            "invalid mains hysteresis",
        )?;
        let b = &self.battery;
        require(
            b.low_adc < b.warning_adc
                && b.warning_adc < b.recovery_adc
                && b.recovery_adc < b.high_adc
                && b.high_adc < b.fast_high_adc,
            "invalid battery thresholds",
        )?;
        let p = &self.protection;
        require(
            p.output_low_adc < p.output_high_adc
                && p.fan_sensor_fault_adc < p.fan_off_adc
                && p.fan_off_adc < p.fan_on_adc
                && p.fan_on_adc < p.temperature_entry_adc
                && p.temperature_entry_adc < p.temperature_trip_adc,
            "invalid protection thresholds",
        )?;
        require(
            p.load_weights.windows(2).all(|w| w[0][0] < w[1][0])
                && p.load_weights.iter().all(|w| w[1] > 0),
            "invalid overload weights",
        )?;
        let r = &self.modulation;
        require(
            r.initial < r.soft_limit
                && r.minimum <= r.soft_limit
                && r.soft_limit <= r.soft_complete
                && r.soft_complete <= r.maximum
                && r.collapse_drive <= r.maximum
                && r.short_adc < r.collapse_adc
                && r.collapse_adc < r.target_low
                && r.target_low < r.target_high
                && r.medium_error < r.large_error,
            "invalid modulation settings",
        )?;
        self.charging.validate()
    }
}

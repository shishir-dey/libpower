//! Validated TOML configuration. Parse once during initialization; ticks do not parse or allocate.
use serde::Deserialize;

pub const DEFAULT_CONFIG_TOML: &str = include_str!("params/offline_1ph_1ph_off_grid.toml");

#[derive(Debug)]
pub enum ConfigError {
    Parse(toml::de::Error),
    Invalid(&'static str),
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Parse(e) => write!(f, "{e}"),
            Self::Invalid(e) => f.write_str(e),
        }
    }
}
impl core::error::Error for ConfigError {}

#[derive(Debug, Clone, Copy)]
pub struct Config {
    pub(crate) transfer: TransferSettings,
    pub(crate) mains: MainsSettings,
    pub(crate) temperature: TemperatureSettings,
    pub(crate) battery: BatterySettings,
    pub(crate) load: LoadSettings,
    pub(crate) modulation: ModulationSettings,
    pub(crate) fuse: FuseSettings,
    pub(crate) alarm: AlarmSettings,
    pub(crate) charging: ChargingSettings,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawConfig {
    pub(crate) transfer: TransferSettings,
    pub(crate) mains: MainsSettings,
    pub(crate) temperature: TemperatureSettings,
    pub(crate) battery: BatterySettings,
    pub(crate) load: LoadSettings,
    pub(crate) modulation: ModulationSettings,
    pub(crate) fuse: FuseSettings,
    pub(crate) alarm: AlarmSettings,
    pub(crate) charging: ChargingSettings,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TransferSettings {
    pub(crate) switch_samples: u16,
    pub(crate) inactive_ticks: u16,
    pub(crate) mains_relay_ticks: u16,
    pub(crate) mains_complete_ticks: u16,
    pub(crate) inverter_relay_ticks: u16,
    pub(crate) inverter_settle_ticks: u16,
    pub(crate) sag_settle_ticks: u16,
    pub(crate) fault_settle_ticks: u16,
    pub(crate) ups_settle_ticks: u16,
    pub(crate) retry_ticks: u16,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MainsSettings {
    pub(crate) low_adc: u16,
    pub(crate) high_adc: u16,
    pub(crate) low_samples: u16,
    pub(crate) high_samples: u16,
    pub(crate) recovery_samples: u16,
    pub(crate) frequency_samples: u16,
    pub(crate) sag_adc: u16,
    pub(crate) sag_samples: u16,
    pub(crate) recovery_voltage: [u16; 2],
    pub(crate) recovery_period: [u16; 2],
    pub(crate) cut_period: [u16; 2],
    pub(crate) low_phase: [u16; 2],
    pub(crate) transfer_phase: [u16; 2],
    pub(crate) sag_phase: [u16; 2],
    pub(crate) inverter_phase: [u16; 2],
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TemperatureSettings {
    pub(crate) shutdown_adc: u16,
    pub(crate) warning_adc: u16,
    pub(crate) recovery_adc: u16,
    pub(crate) fan_on_adc: u16,
    pub(crate) fan_off_adc: u16,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BatterySettings {
    pub(crate) high_recovery_adc: u16,
    pub(crate) high_recovery_samples: u16,
    pub(crate) high_adc: u16,
    pub(crate) high_samples: u16,
    pub(crate) warning_adc: u16,
    pub(crate) warning_samples: u16,
    pub(crate) low_adc: u16,
    pub(crate) low_samples: u16,
    pub(crate) fast_low_adc: u16,
    pub(crate) fast_low_samples: u16,
    pub(crate) recovery_adc: u16,
    pub(crate) recovery_samples: u16,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoadSettings {
    pub(crate) fan_on_adc: u16,
    pub(crate) fan_off_adc: u16,
    pub(crate) overload_adc: u16,
    pub(crate) clear_samples: u16,
    pub(crate) trip_count: u16,
    pub(crate) trip_attempts: u16,
    pub(crate) normal_increment: u16,
    pub(crate) hot_increment: u16,
    pub(crate) weights: [[u16; 2]; 8],
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModulationSettings {
    pub(crate) medium_step: u16,
    pub(crate) small_step: u16,
    pub(crate) initial: u16,
    pub(crate) step: u16,
    pub(crate) soft_limit: u16,
    pub(crate) soft_complete: u16,
    pub(crate) collapse_adc: u16,
    pub(crate) collapse_drive: u16,
    pub(crate) short_adc: u16,
    pub(crate) short_samples: u16,
    pub(crate) target_low: u16,
    pub(crate) target_high: u16,
    pub(crate) large_error: u16,
    pub(crate) medium_error: u16,
    pub(crate) maximum: u16,
    pub(crate) minimum: u16,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FuseSettings {
    pub(crate) recovery_voltage: u16,
    pub(crate) recovery_samples: u16,
    pub(crate) ups_adc: u16,
    pub(crate) inverter_voltage: u16,
    pub(crate) off_ticks: u16,
    pub(crate) ups_ticks: u16,
    pub(crate) inverter_ticks: u16,
    pub(crate) backup_loss_samples: u16,
    pub(crate) backup_samples: u16,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AlarmSettings {
    pub(crate) blink_mask: u16,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChargingSettings {
    pub(crate) max_charge_voltage: f32,
    pub(crate) max_charge_current: f32,
    pub(crate) max_discharge_current: f32,
    pub(crate) termination_current: f32,
    pub(crate) voltage_tolerance: f32,
    pub(crate) restart_drop: f32,
    pub(crate) termination_samples: u16,
    pub(crate) restart_samples: u16,
    pub(crate) timeout_samples: u32,
    pub(crate) current_ramp_amps: f32,
    pub(crate) duty_step: u16,
    pub(crate) thermal_duty: u16,
    pub(crate) mains_thresholds: [u16; 6],
    pub(crate) duty_limits: [u16; 7],
}

impl Default for Config {
    fn default() -> Self {
        Self::from_toml(DEFAULT_CONFIG_TOML).expect("bundled off-grid configuration must be valid")
    }
}
impl Config {
    pub fn from_toml(source: &str) -> Result<Self, ConfigError> {
        let raw: RawConfig = toml::from_str(source).map_err(ConfigError::Parse)?;
        let config = Self {
            transfer: raw.transfer,
            mains: raw.mains,
            temperature: raw.temperature,
            battery: raw.battery,
            load: raw.load,
            modulation: raw.modulation,
            fuse: raw.fuse,
            alarm: raw.alarm,
            charging: raw.charging,
        };
        config.validate()?;
        Ok(config)
    }
    pub fn charging(&self) -> &ChargingSettings {
        &self.charging
    }
    fn validate(&self) -> Result<(), ConfigError> {
        require(
            self.transfer.switch_samples > 0,
            "transfer.switch_samples must be positive",
        )?;
        require(
            self.transfer.inactive_ticks > 0,
            "transfer.inactive_ticks must be positive",
        )?;
        require(
            self.transfer.mains_relay_ticks > 0,
            "transfer.mains_relay_ticks must be positive",
        )?;
        require(
            self.transfer.mains_complete_ticks > 0,
            "transfer.mains_complete_ticks must be positive",
        )?;
        require(
            self.transfer.inverter_relay_ticks > 0,
            "transfer.inverter_relay_ticks must be positive",
        )?;
        require(
            self.transfer.inverter_settle_ticks > 0,
            "transfer.inverter_settle_ticks must be positive",
        )?;
        require(
            self.transfer.sag_settle_ticks > 0,
            "transfer.sag_settle_ticks must be positive",
        )?;
        require(
            self.transfer.fault_settle_ticks > 0,
            "transfer.fault_settle_ticks must be positive",
        )?;
        require(
            self.transfer.ups_settle_ticks > 0,
            "transfer.ups_settle_ticks must be positive",
        )?;
        require(
            self.transfer.retry_ticks > 0,
            "transfer.retry_ticks must be positive",
        )?;
        require(self.mains.low_adc > 0, "mains.low_adc must be positive")?;
        require(self.mains.high_adc > 0, "mains.high_adc must be positive")?;
        require(
            self.mains.low_samples > 0,
            "mains.low_samples must be positive",
        )?;
        require(
            self.mains.high_samples > 0,
            "mains.high_samples must be positive",
        )?;
        require(
            self.mains.recovery_samples > 0,
            "mains.recovery_samples must be positive",
        )?;
        require(
            self.mains.frequency_samples > 0,
            "mains.frequency_samples must be positive",
        )?;
        require(self.mains.sag_adc > 0, "mains.sag_adc must be positive")?;
        require(
            self.mains.sag_samples > 0,
            "mains.sag_samples must be positive",
        )?;
        require(
            self.mains.recovery_voltage[0] < self.mains.recovery_voltage[1],
            "mains.recovery_voltage must be an increasing half-open range",
        )?;
        require(
            self.mains.recovery_period[0] < self.mains.recovery_period[1],
            "mains.recovery_period must be an increasing half-open range",
        )?;
        require(
            self.mains.cut_period[0] < self.mains.cut_period[1],
            "mains.cut_period must be an increasing half-open range",
        )?;
        require(
            self.mains.low_phase[0] < self.mains.low_phase[1],
            "mains.low_phase must be an increasing half-open range",
        )?;
        require(
            self.mains.transfer_phase[0] < self.mains.transfer_phase[1],
            "mains.transfer_phase must be an increasing half-open range",
        )?;
        require(
            self.mains.sag_phase[0] < self.mains.sag_phase[1],
            "mains.sag_phase must be an increasing half-open range",
        )?;
        require(
            self.mains.inverter_phase[0] < self.mains.inverter_phase[1],
            "mains.inverter_phase must be an increasing half-open range",
        )?;
        require(
            self.temperature.shutdown_adc > 0,
            "temperature.shutdown_adc must be positive",
        )?;
        require(
            self.temperature.warning_adc > 0,
            "temperature.warning_adc must be positive",
        )?;
        require(
            self.temperature.recovery_adc > 0,
            "temperature.recovery_adc must be positive",
        )?;
        require(
            self.temperature.fan_on_adc > 0,
            "temperature.fan_on_adc must be positive",
        )?;
        require(
            self.temperature.fan_off_adc > 0,
            "temperature.fan_off_adc must be positive",
        )?;
        require(
            self.battery.high_recovery_adc > 0,
            "battery.high_recovery_adc must be positive",
        )?;
        require(
            self.battery.high_recovery_samples > 0,
            "battery.high_recovery_samples must be positive",
        )?;
        require(
            self.battery.high_adc > 0,
            "battery.high_adc must be positive",
        )?;
        require(
            self.battery.high_samples > 0,
            "battery.high_samples must be positive",
        )?;
        require(
            self.battery.warning_adc > 0,
            "battery.warning_adc must be positive",
        )?;
        require(
            self.battery.warning_samples > 0,
            "battery.warning_samples must be positive",
        )?;
        require(self.battery.low_adc > 0, "battery.low_adc must be positive")?;
        require(
            self.battery.low_samples > 0,
            "battery.low_samples must be positive",
        )?;
        require(
            self.battery.fast_low_adc > 0,
            "battery.fast_low_adc must be positive",
        )?;
        require(
            self.battery.fast_low_samples > 0,
            "battery.fast_low_samples must be positive",
        )?;
        require(
            self.battery.recovery_adc > 0,
            "battery.recovery_adc must be positive",
        )?;
        require(
            self.battery.recovery_samples > 0,
            "battery.recovery_samples must be positive",
        )?;
        require(self.load.fan_on_adc > 0, "load.fan_on_adc must be positive")?;
        require(
            self.load.fan_off_adc > 0,
            "load.fan_off_adc must be positive",
        )?;
        require(
            self.load.overload_adc > 0,
            "load.overload_adc must be positive",
        )?;
        require(
            self.load.clear_samples > 0,
            "load.clear_samples must be positive",
        )?;
        require(self.load.trip_count > 0, "load.trip_count must be positive")?;
        require(
            self.load.trip_attempts > 0,
            "load.trip_attempts must be positive",
        )?;
        require(
            self.load.normal_increment > 0,
            "load.normal_increment must be positive",
        )?;
        require(
            self.load.hot_increment > 0,
            "load.hot_increment must be positive",
        )?;
        require(
            self.modulation.initial > 0,
            "modulation.initial must be positive",
        )?;
        require(self.modulation.step > 0, "modulation.step must be positive")?;
        require(
            self.modulation.soft_limit > 0,
            "modulation.soft_limit must be positive",
        )?;
        require(
            self.modulation.soft_complete > 0,
            "modulation.soft_complete must be positive",
        )?;
        require(
            self.modulation.collapse_adc > 0,
            "modulation.collapse_adc must be positive",
        )?;
        require(
            self.modulation.collapse_drive > 0,
            "modulation.collapse_drive must be positive",
        )?;
        require(
            self.modulation.short_adc > 0,
            "modulation.short_adc must be positive",
        )?;
        require(
            self.modulation.short_samples > 0,
            "modulation.short_samples must be positive",
        )?;
        require(
            self.modulation.target_low > 0,
            "modulation.target_low must be positive",
        )?;
        require(
            self.modulation.target_high > 0,
            "modulation.target_high must be positive",
        )?;
        require(
            self.modulation.large_error > 0,
            "modulation.large_error must be positive",
        )?;
        require(
            self.modulation.medium_error > 0,
            "modulation.medium_error must be positive",
        )?;
        require(
            self.modulation.maximum > 0,
            "modulation.maximum must be positive",
        )?;
        require(
            self.modulation.minimum > 0,
            "modulation.minimum must be positive",
        )?;
        require(
            self.fuse.recovery_voltage > 0,
            "fuse.recovery_voltage must be positive",
        )?;
        require(
            self.fuse.recovery_samples > 0,
            "fuse.recovery_samples must be positive",
        )?;
        require(self.fuse.ups_adc > 0, "fuse.ups_adc must be positive")?;
        require(
            self.fuse.inverter_voltage > 0,
            "fuse.inverter_voltage must be positive",
        )?;
        require(self.fuse.off_ticks > 0, "fuse.off_ticks must be positive")?;
        require(self.fuse.ups_ticks > 0, "fuse.ups_ticks must be positive")?;
        require(
            self.fuse.inverter_ticks > 0,
            "fuse.inverter_ticks must be positive",
        )?;
        require(
            self.fuse.backup_loss_samples > 0,
            "fuse.backup_loss_samples must be positive",
        )?;
        require(
            self.fuse.backup_samples > 0,
            "fuse.backup_samples must be positive",
        )?;
        require(
            self.alarm.blink_mask > 0,
            "alarm.blink_mask must be positive",
        )?;

        require(
            self.modulation.medium_step > 0 && self.modulation.small_step > 0,
            "modulation steps must be positive",
        )?;
        let m = &self.mains;
        require(
            m.low_adc < m.recovery_voltage[0] && m.recovery_voltage[1] < m.high_adc,
            "mains voltage recovery must lie inside cut thresholds",
        )?;
        require(
            m.cut_period[0] < m.recovery_period[0] && m.recovery_period[1] < m.cut_period[1],
            "mains period recovery must lie inside cut thresholds",
        )?;
        require(
            self.transfer.mains_relay_ticks <= self.transfer.mains_complete_ticks,
            "mains relays must operate before transfer completes",
        )?;
        let b = &self.battery;
        require(
            b.fast_low_adc < b.low_adc
                && b.low_adc < b.warning_adc
                && b.warning_adc < b.recovery_adc
                && b.recovery_adc < b.high_recovery_adc
                && b.high_recovery_adc < b.high_adc,
            "battery thresholds must be ordered",
        )?;
        let t = &self.temperature;
        require(
            t.shutdown_adc < t.warning_adc
                && t.warning_adc < t.recovery_adc
                && t.recovery_adc < t.fan_on_adc
                && t.fan_on_adc < t.fan_off_adc,
            "temperature thresholds must be ordered for an NTC sensor",
        )?;
        require(
            self.load.fan_off_adc < self.load.fan_on_adc,
            "load fan hysteresis must be ordered",
        )?;
        require(
            self.load.weights.windows(2).all(|w| w[0][0] < w[1][0])
                && self.load.weights.iter().all(|w| w[1] > 0),
            "load weights must have increasing thresholds and positive increments",
        )?;
        let r = &self.modulation;
        require(
            r.short_adc < r.collapse_adc
                && r.collapse_adc < r.target_low
                && r.target_low < r.target_high,
            "output regulation thresholds must be ordered",
        )?;
        require(
            r.medium_error < r.large_error,
            "modulation error thresholds must be ordered",
        )?;
        require(
            r.initial < r.soft_limit
                && r.minimum <= r.soft_limit
                && r.soft_limit <= r.soft_complete
                && r.soft_complete <= r.maximum
                && r.collapse_drive <= r.maximum,
            "modulation limits must be ordered",
        )?;
        self.charging.validate()?;
        Ok(())
    }
}
fn require(condition: bool, message: &'static str) -> Result<(), ConfigError> {
    if condition {
        Ok(())
    } else {
        Err(ConfigError::Invalid(message))
    }
}
impl ChargingSettings {
    pub(crate) fn validate(&self) -> Result<(), ConfigError> {
        let c = self;
        require(
            [
                c.max_charge_voltage,
                c.max_charge_current,
                c.max_discharge_current,
                c.termination_current,
                c.voltage_tolerance,
                c.restart_drop,
                c.current_ramp_amps,
            ]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0),
            "LFP limits must be finite and positive",
        )?;
        require(
            c.termination_current < c.max_charge_current,
            "termination current must be below charge current",
        )?;
        require(
            c.voltage_tolerance < c.restart_drop && c.restart_drop < c.max_charge_voltage,
            "LFP restart drop must exceed voltage tolerance and remain below pack voltage",
        )?;
        require(
            c.termination_samples > 0
                && c.restart_samples > 0
                && c.timeout_samples > 0
                && c.duty_step > 0
                && c.thermal_duty > 0,
            "LFP counters and duty steps must be positive",
        )?;
        require(
            c.mains_thresholds.windows(2).all(|w| w[0] < w[1])
                && c.duty_limits.iter().all(|v| *v > 0),
            "invalid charging duty table",
        )?;
        Ok(())
    }

    pub fn mains_duty_limit(&self, voltage: u16) -> u16 {
        self.duty_limits[self
            .mains_thresholds
            .iter()
            .position(|v| voltage <= *v)
            .unwrap_or(self.mains_thresholds.len())]
    }
}

// Static LFP limits for simulations or a fixed BMS policy. A live BMS may provide
// its own ChargePolicy to Controller::tick_with_policy / Charger::update.
impl crate::system::bms::service::charge_policy::ChargePolicy for ChargingSettings {
    fn max_charge_voltage(&self) -> f32 {
        self.max_charge_voltage
    }
    fn max_charge_current(&self) -> f32 {
        self.max_charge_current
    }
    fn max_discharge_current(&self) -> f32 {
        self.max_discharge_current
    }
    fn charge_allowed(&self) -> bool {
        true
    }
    fn discharge_allowed(&self) -> bool {
        true
    }
}

#[cfg(all(
    feature = "ups-online",
    feature = "ups-input-1ph",
    feature = "ups-output-1ph",
    feature = "ups-grid-supplied"
))]
pub mod online;

#[cfg(all(
    feature = "ups-input-3ph",
    feature = "ups-output-3ph",
    any(
        all(feature = "ups-offline", feature = "ups-off-grid"),
        all(feature = "ups-online", feature = "ups-grid-supplied")
    )
))]
pub mod three_phase;

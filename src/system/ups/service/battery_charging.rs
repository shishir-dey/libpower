//! LFP-only CC/CV charging governed by the BMS ChargePolicy contract.
//! Measurements and policy limits use pack volts and amperes, not firmware ADC units.
use super::super::config::{ChargingSettings, Config};
use crate::system::bms::service::charge_policy::ChargePolicy;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ChargeStage {
    #[default]
    Disabled,
    ConstantCurrent,
    ConstantVoltage,
    Complete,
    TimedOut,
}

#[derive(Debug, Clone)]
pub struct Charger {
    config: ChargingSettings,
    stage: ChargeStage,
    qualification: u16,
    elapsed: u32,
    current_reference: f32,
    duty: u16,
    last_voltage_limit: f32,
    last_current_limit: f32,
}

impl Charger {
    pub(crate) fn configured(config: ChargingSettings) -> Self {
        Self {
            config,
            stage: ChargeStage::Disabled,
            qualification: 0,
            elapsed: 0,
            current_reference: 0.0,
            duty: 0,
            last_voltage_limit: 0.0,
            last_current_limit: 0.0,
        }
    }
    pub fn with_config(config: &Config) -> Self {
        Self::configured(config.charging)
    }
    pub fn stage(&self) -> ChargeStage {
        self.stage
    }
    pub fn duty(&self) -> u16 {
        self.duty
    }
    pub fn current_reference(&self) -> f32 {
        self.current_reference
    }
    pub fn fully_charged(&self) -> bool {
        self.stage == ChargeStage::Complete
    }
    pub fn reset(&mut self) {
        *self = Self::configured(self.config);
    }

    /// Called on every supervisor tick, so revoked permission or reduced limits
    /// cannot leave the previous PWM command active until the next service slot.
    pub fn enforce_policy<P: ChargePolicy + ?Sized>(&mut self, policy: &P) {
        let voltage = policy.max_charge_voltage();
        let current = policy.max_charge_current();
        if !policy.charge_allowed()
            || !voltage.is_finite()
            || voltage <= 0.0
            || !current.is_finite()
            || current <= 0.0
        {
            self.reset();
            return;
        }
        if voltage != self.last_voltage_limit || current != self.last_current_limit {
            self.qualification = 0;
            if voltage < self.last_voltage_limit || current < self.last_current_limit {
                self.duty = 0;
            }
        }
        self.current_reference = self.current_reference.min(current);
        self.last_voltage_limit = voltage;
        self.last_current_limit = current;
    }

    /// One scheduled charging sample (10 ms in the supervisor). No float,
    /// equalization, lead-acid absorption timer, or voltage-plateau completion.
    pub fn update<P: ChargePolicy + ?Sized>(&mut self, input: ChargeInput, policy: &P) {
        self.enforce_policy(policy);
        let voltage = self.last_voltage_limit;
        let current = self.last_current_limit;
        if !input.enabled
            || voltage <= self.config.restart_drop
            || current <= 0.0
            || !input.battery_voltage.is_finite()
            || input.battery_voltage <= 0.0
            || !input.charge_current.is_finite()
            || input.charge_current < 0.0
        {
            self.reset();
            return;
        }
        if self.stage == ChargeStage::TimedOut {
            self.duty = 0;
            return;
        }
        if self.stage == ChargeStage::Complete {
            self.duty = 0;
            if !count(
                &mut self.qualification,
                input.battery_voltage < voltage - self.config.restart_drop,
                self.config.restart_samples,
            ) {
                return;
            }
            self.reset();
            self.enforce_policy(policy);
        }
        if self.stage == ChargeStage::Disabled {
            self.stage = ChargeStage::ConstantCurrent;
        }
        self.elapsed = self.elapsed.saturating_add(1);
        if self.elapsed >= self.config.timeout_samples {
            self.stage = ChargeStage::TimedOut;
            self.duty = 0;
            self.current_reference = 0.0;
            return;
        }
        self.current_reference =
            (self.current_reference + self.config.current_ramp_amps).min(current);
        let near_target = input.battery_voltage >= voltage - self.config.voltage_tolerance;
        if near_target {
            self.stage = ChargeStage::ConstantVoltage;
        }
        // Completion requires a sustained taper near the voltage target. BMS
        // current derating below termination current is not evidence of full charge.
        if count(
            &mut self.qualification,
            self.stage == ChargeStage::ConstantVoltage
                && near_target
                && input.battery_voltage <= voltage
                && !input.overtemperature
                && current > self.config.termination_current
                && self.current_reference > self.config.termination_current
                && input.charge_current <= self.config.termination_current,
            self.config.termination_samples,
        ) {
            self.stage = ChargeStage::Complete;
            self.duty = 0;
            self.current_reference = 0.0;
            self.qualification = 0;
            return;
        }
        // A bounded discrete regulator, with both BMS limits applied in CC and CV.
        // Zero duty is always allowed; there is no minimum-duty clamp after inhibit.
        if input.battery_voltage > voltage || input.charge_current > current {
            self.duty = 0;
        } else if input.battery_voltage >= voltage || input.charge_current >= self.current_reference
        {
            self.duty = self.duty.saturating_sub(self.config.duty_step);
        } else {
            self.duty = self.duty.saturating_add(self.config.duty_step);
        }
        let limit = self.config.mains_duty_limit(input.mains_decivolts);
        self.duty = self.duty.min(if input.overtemperature {
            limit.min(self.config.thermal_duty)
        } else {
            limit
        });
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ChargeInput {
    pub enabled: bool,
    pub battery_voltage: f32,
    /// Positive charging current in amperes. Invalid/negative samples inhibit charging.
    pub charge_current: f32,
    pub mains_decivolts: u16,
    pub overtemperature: bool,
}

pub fn mains_duty_limit(voltage: u16) -> u16 {
    Config::default().charging().mains_duty_limit(voltage)
}

pub(crate) fn count(counter: &mut u16, condition: bool, limit: u16) -> bool {
    if condition {
        *counter = counter.saturating_add(1);
    } else {
        *counter = 0;
    }
    *counter >= limit
}
impl Default for Charger {
    fn default() -> Self {
        Self::configured(Config::default().charging)
    }
}

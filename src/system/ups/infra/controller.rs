//! Supervisory controller for offline, single-phase input/output, off-grid UPS systems.
//!
//! `tick` represents the firmware's 100 us main-loop acknowledgement. ADC/RMS
//! acquisition, edge capture and phase synchronization are supplied by the caller.
//! Slow services retain the W4 slots in PWM_LOAD (one invocation per 100 ticks).
//! See ../README.md for the source map and intentional hardware abstractions.

use super::super::config::Config;
use super::super::physical::display::DisplayMessage;
use super::super::service::battery_charging::{ChargeInput, Charger, count};
use crate::system::bms::service::charge_policy::ChargePolicy;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum OperatingMode {
    #[default]
    Ups,
    Inverter,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum MainsStatus {
    #[default]
    Missing,
    Healthy,
    Low,
    High,
    FrequencyFault,
    OutputSag,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    LowBattery,
    HighBattery,
    Overload,
    ShortCircuit,
    Overtemperature,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum PowerState {
    #[default]
    Off,
    ToInverter,
    SoftStart,
    Inverter,
    ToMains,
    Mains,
    RetryWait,
    Shutdown(Fault),
}

/// Raw ADC values use the original firmware scale, not volts or degrees Celsius.
/// Phase inputs replace the edge-capture/PLL registers; they must come from the
/// same sampled instant. `mains_period_ticks` corresponds to CTR_T (full period).
#[derive(Debug, Clone, Copy)]
pub struct Inputs {
    pub switch_on: bool,
    pub mode: OperatingMode,
    pub mains_present: bool,
    pub mains_adc: u16,
    pub mains_period_ticks: u16,
    pub mains_phase: u16,
    /// F_M_DEL: edge capture has qualified the mains waveform for sag checks.
    pub mains_sag_armed: bool,
    pub inverter_phase: u16,
    pub inverter_positive_half: bool,
    pub battery_adc: u16,
    /// Calibrated pack voltage for the LFP charger (volts).
    pub battery_voltage: f32,
    pub output_adc: u16,
    pub instant_output_adc: u16,
    pub output_voltage: u16,
    pub load_adc: u16,
    pub temperature_adc: u16,
    pub charge_current: f32,
    pub mains_decivolts: u16,
    /// Physical fault interrupt is sampled but SHORT_CKT returns immediately in
    /// this firmware. MODULATE's output-collapse detector remains active.
    pub short_circuit_pin: bool,
}

impl Default for Inputs {
    fn default() -> Self {
        Self {
            switch_on: false,
            mode: OperatingMode::Ups,
            mains_present: false,
            mains_adc: 400,
            mains_period_ticks: 200,
            mains_phase: 50,
            mains_sag_armed: false,
            inverter_phase: 45,
            inverter_positive_half: false,
            battery_adc: 760,
            battery_voltage: 100.0,
            output_adc: 460,
            instant_output_adc: 460,
            output_voltage: 230,
            load_adc: 0,
            temperature_adc: 650,
            charge_current: 0.0,
            mains_decivolts: 2300,
            short_circuit_pin: false,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum PwmCommand {
    #[default]
    Disabled,
    Inverter {
        modulation: u16,
    },
    Charger {
        duty: u16,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Outputs {
    /// Both relay coils: energized selects inverter; released selects mains.
    pub inverter_relays: bool,
    pub pwm: PwmCommand,
    pub fan: bool,
    pub buzzer: bool,
    pub display: DisplayMessage,
}

impl Default for Outputs {
    fn default() -> Self {
        Self {
            inverter_relays: false,
            pwm: PwmCommand::Disabled,
            fan: false,
            buzzer: false,
            display: DisplayMessage::MainsFailInvSwitchOff,
        }
    }
}

/// A hardware adapter must disable PWM before changing relay positions and only
/// then apply the requested PWM mode. A snapshot avoids MCU-specific pin ownership.
pub trait Hardware {
    fn sample(&mut self) -> Inputs;
    fn apply(&mut self, outputs: Outputs);
}

#[derive(Debug, Clone, Default)]
pub struct MockHardware {
    pub inputs: Inputs,
    pub outputs: Outputs,
    pub ticks: u64,
}
impl Hardware for MockHardware {
    fn sample(&mut self) -> Inputs {
        self.inputs
    }
    fn apply(&mut self, outputs: Outputs) {
        self.outputs = outputs;
        self.ticks += 1;
    }
}

/// Deterministic, allocation-free supervisor. No state setter bypasses transfer
/// interlocks. A fresh instance is a power-cycle; the debounced front switch clears
/// inverter faults, while mains bypass is available with the switch off.
#[derive(Debug, Clone)]
pub struct Controller {
    config: Config,
    state: PowerState,
    mains: MainsStatus,
    outputs: Outputs,
    charger: Charger,
    slot: u16,
    switch_on: bool,
    switch_counter: u16,
    transfer_counter: u16,
    relay_operated: bool,
    mains_recovery: u16,
    mains_low: u16,
    mains_high: u16,
    mains_frequency: u16,
    output_sag: u16,
    modulation: u16,
    soft_cycles: bool,
    low_warning: bool,
    low_warning_count: u16,
    low_count: u16,
    low_fast_count: u16,
    battery_recovery: u16,
    high_count: u16,
    high_recovery: u16,
    overload_count: u16,
    overload_clear: u16,
    overload_retries: u16,
    retry_count: u16,
    short_count: u16,
    hot: bool,
    thermal_shutdown: bool,
    alarm_counter: u16,
    fuse_blown: bool,
    fuse_count: u16,
    fuse_inverter: bool,
    fuse_backup_count: u16,
}

impl Controller {
    /// The only specification implemented by this control flow.
    pub const SPECIFICATION: super::super::Specification =
        super::super::Specification::OFFLINE_1PH_1PH_OFF_GRID;

    fn configured(config: Config) -> Self {
        Self {
            config,
            state: Default::default(),
            mains: Default::default(),
            outputs: Default::default(),
            charger: Charger::configured(config.charging),
            slot: Default::default(),
            switch_on: Default::default(),
            switch_counter: Default::default(),
            transfer_counter: Default::default(),
            relay_operated: Default::default(),
            mains_recovery: Default::default(),
            mains_low: Default::default(),
            mains_high: Default::default(),
            mains_frequency: Default::default(),
            output_sag: Default::default(),
            modulation: Default::default(),
            soft_cycles: Default::default(),
            low_warning: Default::default(),
            low_warning_count: Default::default(),
            low_count: Default::default(),
            low_fast_count: Default::default(),
            battery_recovery: Default::default(),
            high_count: Default::default(),
            high_recovery: Default::default(),
            overload_count: Default::default(),
            overload_clear: Default::default(),
            overload_retries: Default::default(),
            retry_count: Default::default(),
            short_count: Default::default(),
            hot: Default::default(),
            thermal_shutdown: Default::default(),
            alarm_counter: Default::default(),
            fuse_blown: Default::default(),
            fuse_count: Default::default(),
            fuse_inverter: Default::default(),
            fuse_backup_count: Default::default(),
        }
    }
    pub fn with_config(config: Config) -> Self {
        Self::configured(config)
    }
    pub fn config(&self) -> &Config {
        &self.config
    }

    pub fn new() -> Self {
        Self::default()
    }
    pub fn state(&self) -> PowerState {
        self.state
    }
    pub fn mains_status(&self) -> MainsStatus {
        self.mains
    }
    pub fn outputs(&self) -> Outputs {
        self.outputs
    }
    pub fn charger(&self) -> &Charger {
        &self.charger
    }
    pub fn switch_on(&self) -> bool {
        self.switch_on
    }
    pub fn fuse_blown(&self) -> bool {
        self.fuse_blown
    }
    pub fn low_battery_warning(&self) -> bool {
        self.low_warning
    }

    pub fn poll<H: Hardware>(&mut self, hardware: &mut H) {
        let inputs = hardware.sample();
        hardware.apply(self.tick(inputs));
    }

    pub fn poll_with_policy<H: Hardware, P: ChargePolicy + ?Sized>(
        &mut self,
        hardware: &mut H,
        policy: &P,
    ) {
        let inputs = hardware.sample();
        hardware.apply(self.tick_with_policy(inputs, policy));
    }

    /// Advance exactly one 100 us firmware loop. Slow counters count their
    /// scheduled service invocations, not milliseconds or calls to an OS clock.
    pub fn tick(&mut self, i: Inputs) -> Outputs {
        let policy = self.config.charging;
        self.tick_with_policy(i, &policy)
    }

    /// Use live BMS charging limits and permission. Discharge policy is handled
    /// by the BMS; this entry point governs the mains charger only.
    pub fn tick_with_policy<P: ChargePolicy + ?Sized>(&mut self, i: Inputs, policy: &P) -> Outputs {
        self.charger.enforce_policy(policy);
        self.slot = if self.slot == 0 { 99 } else { self.slot - 1 };
        self.alarm_counter = self.alarm_counter.wrapping_add(1);
        // MZ_CROSS: absence is immediate once the capture adapter times out.
        if !i.mains_present {
            self.mains = MainsStatus::Missing;
            self.mains_recovery = 0;
        }
        if self.slot > 12 && self.slot % 2 == 1 {
            self.sense_mains(i);
        }
        if self.slot > 12 && self.slot % 2 == 0 && self.state == PowerState::Mains {
            self.sense_sag(i);
        }
        // SW_ON_OFF is called for W4 = 1..4, giving 16 sampled disagreements.
        if (1..=4).contains(&self.slot) {
            self.front_switch(i.switch_on);
        }
        self.temperature(i);
        self.route(i);
        if self.slot == 75 {
            self.fan(i);
        }
        if self.slot == 6 {
            if self.state == PowerState::Mains {
                self.charge(i, policy);
            } else {
                self.fuse_backup(i);
            }
        }
        if self.slot == 4 {
            self.load(i);
        }
        if self.slot == 2 {
            self.battery(i);
        }
        if self.slot == 0 {
            self.modulate(i);
        }
        // Thermal shutdown is latched even while transfers proceed, and dominates
        // all actuator writes. This explicit interlock replaces PWM register clears.
        self.refresh_outputs();
        self.outputs
    }

    fn front_switch(&mut self, requested: bool) {
        if requested == self.switch_on {
            return;
        }
        self.switch_counter += 1;
        if self.switch_counter < self.config.transfer.switch_samples {
            return;
        }
        self.switch_counter = 0;
        self.switch_on = requested;
        if !requested {
            self.low_warning = false;
            self.fuse_blown = false;
            self.fuse_inverter = false;
            self.overload_retries = 0;
            self.low_count = 0;
            self.low_fast_count = 0;
            self.high_count = 0;
            self.short_count = 0;
            // Like CLR FLAG_I on inverter switch-off, this clears latched faults.
            if self.state != PowerState::Mains {
                self.thermal_shutdown = false;
                self.state = PowerState::Off;
                self.outputs.pwm = PwmCommand::Disabled;
                self.transfer_counter = 0;
                self.relay_operated = false;
            }
        } else if self.fuse_blown {
            self.fuse_inverter = true;
        }
    }

    fn sense_mains(&mut self, i: Inputs) {
        if !i.mains_present {
            return;
        }
        if self.mains != MainsStatus::Healthy {
            let voltage_ok = (self.config.mains.recovery_voltage[0]
                ..self.config.mains.recovery_voltage[1])
                .contains(&i.mains_adc);
            if !voltage_ok {
                self.mains_recovery = 0;
                return;
            }
            if count(
                &mut self.mains_recovery,
                (self.config.mains.recovery_period[0]..self.config.mains.recovery_period[1])
                    .contains(&i.mains_period_ticks),
                self.config.mains.recovery_samples,
            ) {
                self.mains = MainsStatus::Healthy;
                self.mains_recovery = 0;
                self.mains_low = 0;
                self.mains_high = 0;
                self.mains_frequency = 0;
            }
            return;
        }
        if i.mains_adc < self.config.mains.low_adc {
            self.mains_high = 0;
            if count(&mut self.mains_low, true, self.config.mains.low_samples)
                && (self.config.mains.low_phase[0]..self.config.mains.low_phase[1])
                    .contains(&i.mains_phase)
            {
                self.mains = MainsStatus::Low;
            }
        } else if i.mains_adc >= self.config.mains.high_adc {
            self.mains_low = 0;
            if count(&mut self.mains_high, true, self.config.mains.high_samples)
                && (self.config.mains.transfer_phase[0]..self.config.mains.transfer_phase[1])
                    .contains(&i.mains_phase)
            {
                self.mains = MainsStatus::High;
            }
        } else {
            self.mains_low = 0;
            self.mains_high = 0;
            if count(
                &mut self.mains_frequency,
                !(self.config.mains.cut_period[0]..self.config.mains.cut_period[1])
                    .contains(&i.mains_period_ticks),
                self.config.mains.frequency_samples,
            ) {
                self.mains = MainsStatus::FrequencyFault;
            }
        }
    }

    fn sense_sag(&mut self, i: Inputs) {
        if i.mode != OperatingMode::Ups
            || self.mains != MainsStatus::Healthy
            || self.fuse_blown
            || !i.mains_sag_armed
        {
            return;
        }
        // MAINS_ILP returns before its input-sag body. MAINS_OLP / MAIN_OL1P
        // remain reachable when the capture adapter supplies F_M_DEL.
        if count(
            &mut self.output_sag,
            i.instant_output_adc < self.config.mains.sag_adc,
            self.config.mains.sag_samples,
        ) && (self.config.mains.sag_phase[0]..self.config.mains.sag_phase[1])
            .contains(&i.mains_phase)
        {
            self.mains = MainsStatus::OutputSag;
        }
    }

    fn temperature(&mut self, i: Inputs) {
        if self.thermal_shutdown {
            return;
        }
        if i.temperature_adc < self.config.temperature.shutdown_adc {
            self.thermal_shutdown = true;
            self.trip(Fault::Overtemperature);
        } else if i.temperature_adc < self.config.temperature.warning_adc {
            self.hot = true;
        } else if i.temperature_adc > self.config.temperature.recovery_adc {
            self.hot = false;
        }
    }

    fn fan(&mut self, i: Inputs) {
        if i.temperature_adc < self.config.temperature.fan_on_adc {
            self.outputs.fan = true;
        } else if i.temperature_adc > self.config.temperature.fan_off_adc {
            self.outputs.fan = false;
        }
    }

    fn route(&mut self, i: Inputs) {
        let want_mains =
            (self.mains == MainsStatus::Healthy && !self.fuse_inverter) || !self.switch_on;
        if want_mains {
            if self.state == PowerState::Mains {
                self.detect_fuse(i);
                return;
            }
            if self.state != PowerState::ToMains {
                let running = matches!(self.state, PowerState::Inverter | PowerState::SoftStart);
                if running {
                    if i.inverter_positive_half
                        || !(self.config.mains.inverter_phase[0]
                            ..self.config.mains.inverter_phase[1])
                            .contains(&i.inverter_phase)
                    {
                        return;
                    }
                } else {
                    self.transfer_counter = self.transfer_counter.saturating_add(1);
                    if self.transfer_counter < self.config.transfer.inactive_ticks {
                        return;
                    }
                }
                if i.mains_present
                    && !(self.config.mains.transfer_phase[0]..self.config.mains.transfer_phase[1])
                        .contains(&i.mains_phase)
                {
                    return;
                }
                self.state = PowerState::ToMains;
                self.transfer_counter = 0;
                self.charger.reset();
                self.outputs.pwm = PwmCommand::Disabled;
                return;
            }
            self.transfer_counter += 1;
            if self.transfer_counter >= self.config.transfer.mains_relay_ticks {
                self.outputs.inverter_relays = false;
            }
            if self.transfer_counter >= self.config.transfer.mains_complete_ticks {
                self.state = if self.mains == MainsStatus::Healthy {
                    PowerState::Mains
                } else {
                    PowerState::Off
                };
                self.transfer_counter = 0;
                self.low_warning = false;
                self.overload_retries = 0;
                self.fuse_backup_count = 0;
            }
            return;
        }
        if self.state == PowerState::ToMains
            || self.state == PowerState::Mains
            || self.state == PowerState::Off
        {
            self.state = PowerState::ToInverter;
            self.transfer_counter = 0;
            self.relay_operated = false;
            self.charger.reset();
        }
        if self.state == PowerState::ToInverter {
            self.transfer_counter += 1;
            if !self.relay_operated {
                if self.transfer_counter >= self.config.transfer.inverter_relay_ticks {
                    self.outputs.pwm = PwmCommand::Disabled;
                    self.outputs.inverter_relays = true;
                    self.relay_operated = true;
                    self.transfer_counter = 0;
                }
                return;
            }
            let delay = match (i.mode, self.mains) {
                (OperatingMode::Inverter, _) => self.config.transfer.inverter_settle_ticks,
                (_, MainsStatus::OutputSag) => self.config.transfer.sag_settle_ticks,
                (_, MainsStatus::Low | MainsStatus::High | MainsStatus::FrequencyFault) => {
                    self.config.transfer.fault_settle_ticks
                }
                _ => self.config.transfer.ups_settle_ticks,
            };
            if self.transfer_counter >= delay {
                self.transfer_counter = 0;
                self.begin_soft_start(self.config.modulation.initial);
            }
        } else if self.state == PowerState::RetryWait {
            self.retry_count += 1;
            if self.retry_count >= self.config.transfer.retry_ticks {
                self.begin_soft_start(0);
            }
        }
    }

    fn begin_soft_start(&mut self, modulation: u16) {
        self.state = PowerState::SoftStart;
        self.modulation = modulation;
        self.soft_cycles = false;
        self.overload_count = 0;
        self.overload_clear = 0;
        self.low_count = 0;
        self.low_fast_count = 0;
        self.low_warning_count = 0;
        self.short_count = 0;
        self.retry_count = 0;
    }

    fn battery(&mut self, i: Inputs) {
        if self.state == PowerState::Shutdown(Fault::HighBattery) {
            if count(
                &mut self.high_recovery,
                i.battery_adc < self.config.battery.high_recovery_adc,
                self.config.battery.high_recovery_samples,
            ) {
                self.high_recovery = 0;
                self.high_count = 0;
                self.state = PowerState::Off;
            }
            return;
        }
        if !matches!(self.state, PowerState::SoftStart | PowerState::Inverter) {
            return;
        }
        if count(
            &mut self.high_count,
            i.battery_adc >= self.config.battery.high_adc,
            self.config.battery.high_samples,
        ) {
            self.trip(Fault::HighBattery);
            return;
        }
        if i.battery_adc < self.config.battery.warning_adc {
            self.battery_recovery = 0;
            if count(
                &mut self.low_warning_count,
                true,
                self.config.battery.warning_samples,
            ) {
                self.low_warning = true;
            }
            // The warning branch returns early until its 128-call qualification.
            if !self.low_warning {
                return;
            }
            let slow = count(
                &mut self.low_count,
                i.battery_adc < self.config.battery.low_adc,
                self.config.battery.low_samples,
            );
            let fast = count(
                &mut self.low_fast_count,
                i.battery_adc < self.config.battery.fast_low_adc,
                self.config.battery.fast_low_samples,
            );
            if slow || fast {
                self.trip(Fault::LowBattery);
            }
        } else {
            self.low_warning_count = 0;
            if count(
                &mut self.battery_recovery,
                i.battery_adc >= self.config.battery.recovery_adc,
                self.config.battery.recovery_samples,
            ) {
                self.low_warning = false;
                self.low_count = 0;
                self.low_fast_count = 0;
            }
        }
    }

    fn load(&mut self, i: Inputs) {
        if !matches!(self.state, PowerState::SoftStart | PowerState::Inverter) {
            return;
        }
        if i.load_adc >= self.config.load.fan_on_adc {
            self.outputs.fan = true;
        } else if i.load_adc <= self.config.load.fan_off_adc
            && i.temperature_adc > self.config.temperature.fan_off_adc
        {
            self.outputs.fan = false;
        }
        if i.load_adc < self.config.load.overload_adc {
            if count(
                &mut self.overload_clear,
                true,
                self.config.load.clear_samples,
            ) {
                self.overload_count = 0;
            }
            return;
        }
        self.overload_clear = 0;
        if self.overload_count >= self.config.load.trip_count {
            self.overload_retries = self.overload_retries.saturating_add(1);
            if self.overload_retries >= self.config.load.trip_attempts || self.hot {
                self.trip(Fault::Overload);
            } else {
                self.state = PowerState::RetryWait;
                self.retry_count = 0;
            }
            return;
        }
        let mut increment = if i.temperature_adc <= self.config.temperature.warning_adc {
            self.config.load.hot_increment
        } else {
            self.config.load.normal_increment
        };
        for [threshold, weight] in self.config.load.weights {
            if i.load_adc >= threshold {
                increment = increment.saturating_add(weight);
            }
        }
        self.overload_count = self.overload_count.saturating_add(increment);
    }

    fn modulate(&mut self, i: Inputs) {
        if self.state == PowerState::SoftStart {
            self.soft_cycles = !self.soft_cycles;
            if self.soft_cycles {
                self.modulation = self.modulation.saturating_add(self.config.modulation.step);
                if self.modulation >= self.config.modulation.soft_limit {
                    self.modulation = self.config.modulation.soft_complete;
                    self.state = PowerState::Inverter;
                }
            }
        } else if self.state == PowerState::Inverter {
            if i.output_adc < self.config.modulation.collapse_adc {
                self.modulation = self.config.modulation.collapse_drive;
                // The original counter is not reset in the 20..250 band.
                if i.output_adc < self.config.modulation.short_adc
                    && count(
                        &mut self.short_count,
                        true,
                        self.config.modulation.short_samples,
                    )
                {
                    self.trip(Fault::ShortCircuit);
                }
            } else {
                self.short_count = 0;
                if i.output_adc < self.config.modulation.target_low {
                    let error = self.config.modulation.target_low - i.output_adc;
                    let step = if error >= self.config.modulation.large_error {
                        error
                    } else if error >= self.config.modulation.medium_error {
                        self.config.modulation.medium_step
                    } else {
                        self.config.modulation.small_step
                    };
                    self.modulation = self
                        .modulation
                        .saturating_add(step)
                        .min(self.config.modulation.maximum);
                } else if i.output_adc >= self.config.modulation.target_high {
                    let error = i.output_adc - self.config.modulation.target_high;
                    let step = if error >= self.config.modulation.large_error {
                        error
                    } else if error >= self.config.modulation.medium_error {
                        self.config.modulation.medium_step
                    } else {
                        self.config.modulation.small_step
                    };
                    self.modulation = self
                        .modulation
                        .saturating_sub(step)
                        .max(self.config.modulation.minimum);
                }
            }
        }
    }

    fn charge<P: ChargePolicy + ?Sized>(&mut self, i: Inputs, policy: &P) {
        self.charger.update(
            ChargeInput {
                enabled: self.mains == MainsStatus::Healthy
                    && !self.fuse_blown
                    && !self.thermal_shutdown,
                battery_voltage: i.battery_voltage,
                charge_current: i.charge_current,
                mains_decivolts: i.mains_decivolts,
                overtemperature: self.hot,
            },
            policy,
        );
    }

    fn detect_fuse(&mut self, i: Inputs) {
        if self.mains != MainsStatus::Healthy {
            return;
        }
        if self.fuse_blown {
            if count(
                &mut self.fuse_count,
                i.output_voltage >= self.config.fuse.recovery_voltage,
                self.config.fuse.recovery_samples,
            ) {
                self.fuse_blown = false;
                self.fuse_inverter = false;
                self.fuse_count = 0;
            }
        } else {
            let missing = if i.mode == OperatingMode::Ups {
                i.instant_output_adc < self.config.fuse.ups_adc
            } else {
                i.output_voltage < self.config.fuse.inverter_voltage
            };
            let delay = if !self.switch_on {
                self.config.fuse.off_ticks
            } else if i.mode == OperatingMode::Ups {
                self.config.fuse.ups_ticks
            } else {
                self.config.fuse.inverter_ticks
            };
            if count(&mut self.fuse_count, missing, delay) {
                self.fuse_blown = true;
                self.fuse_count = 0;
                self.charger.reset();
            }
        }
    }

    fn fuse_backup(&mut self, i: Inputs) {
        if !self.fuse_inverter
            || !matches!(self.state, PowerState::Inverter | PowerState::SoftStart)
        {
            return;
        }
        self.fuse_backup_count += 1;
        if self.fuse_backup_count >= self.config.fuse.backup_loss_samples && !i.mains_present {
            self.fuse_inverter = false;
            self.fuse_blown = false;
            self.fuse_backup_count = 0;
        } else if self.fuse_backup_count >= self.config.fuse.backup_samples {
            self.fuse_inverter = false;
            self.state = PowerState::Off;
            self.fuse_backup_count = 0;
        }
    }

    fn trip(&mut self, fault: Fault) {
        self.state = PowerState::Shutdown(fault);
        self.fuse_inverter = false;
        self.charger.reset();
        self.outputs.pwm = PwmCommand::Disabled;
    }

    fn refresh_outputs(&mut self) {
        self.outputs.pwm = if self.thermal_shutdown {
            PwmCommand::Disabled
        } else {
            match self.state {
                PowerState::Inverter | PowerState::SoftStart => PwmCommand::Inverter {
                    modulation: self.modulation,
                },
                PowerState::Mains
                    if self.mains == MainsStatus::Healthy
                        && !self.fuse_blown
                        && self.charger.duty() > 0 =>
                {
                    PwmCommand::Charger {
                        duty: self.charger.duty(),
                    }
                }
                _ => PwmCommand::Disabled,
            }
        };
        let fault = if self.thermal_shutdown {
            Some(Fault::Overtemperature)
        } else if let PowerState::Shutdown(fault) = self.state {
            Some(fault)
        } else {
            None
        };
        self.outputs.buzzer = match fault {
            Some(Fault::Overtemperature) => false,
            Some(_) => true,
            None => {
                self.fuse_blown
                    || ((self.low_warning || self.hot || self.overload_count > 0)
                        && self.alarm_counter & self.config.alarm.blink_mask != 0)
            }
        };
        if self.thermal_shutdown {
            self.outputs.fan = false;
        }
        self.outputs.display = match fault {
            Some(Fault::LowBattery) => DisplayMessage::ProtectionLowBattShutdown,
            Some(Fault::HighBattery) => DisplayMessage::BatteryHighCut,
            Some(Fault::Overload) => DisplayMessage::ProtectionOverloadShutdown,
            Some(Fault::ShortCircuit) => DisplayMessage::ProtectionShort,
            Some(Fault::Overtemperature) => DisplayMessage::HighTemperatureShutdown,
            None if self.fuse_blown => DisplayMessage::McbTrip,
            None if self.hot => DisplayMessage::HighTemperature,
            None if self.low_warning => DisplayMessage::AttentionBatteryLow,
            None if self.overload_count > 0 || self.state == PowerState::RetryWait => {
                DisplayMessage::AttentionOverload
            }
            None => match self.state {
                PowerState::Mains => DisplayMessage::MainsPresent,
                PowerState::SoftStart | PowerState::Inverter => DisplayMessage::MainsFailInvOn,
                _ => DisplayMessage::MainsFailInvSwitchOff,
            },
        };
    }
}

impl Default for Controller {
    fn default() -> Self {
        Self::configured(Config::default())
    }
}

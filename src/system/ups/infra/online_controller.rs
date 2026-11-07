//! Single-phase online supervisor: continuous inverter output, independent mains
//! front end, no automatic bypass. One tick is 100 us; slow slots repeat at 100 ticks.
use crate::system::bms::service::charge_policy::ChargePolicy;
use crate::system::ups::Specification;
use crate::system::ups::config::online::OnlineConfig;
use crate::system::ups::service::battery_charging::{ChargeInput, Charger, count};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OnlineFault {
    LowBattery,
    HighBattery,
    Overload,
    Overtemperature,
    ShortCircuit,
    OutputOvervoltage,
    OutputUndervoltage,
    DischargeInhibited,
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum OnlineState {
    #[default]
    Off,
    Starting,
    SoftStart,
    Online,
    Battery,
    Shutdown(OnlineFault),
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum OnlineMains {
    #[default]
    Missing,
    Low,
    High,
    Healthy,
}

#[derive(Debug, Clone, Copy)]
pub struct OnlineInputs {
    pub power_button_pressed: bool,
    pub reset_button_pressed: bool,
    pub scroll_button_pressed: bool,
    pub mains_adc: u16,
    pub battery_adc: u16,
    /// Averaged waveform used by MODULATE (distinct from the output monitor).
    pub output_wave_adc: u16,
    /// AVR_RES7, used by outputOverVoltage/outputUndervoltage.
    pub output_monitor_adc: u16,
    pub load_adc: u16,
    /// This reference sensor's ADC increases with temperature.
    pub temperature_adc: u16,
    pub battery_voltage: f32,
    pub charge_current: f32,
    pub mains_decivolts: u16,
    /// SHORT_CKT returns immediately; collapse detection is the active protection.
    pub short_circuit_pin: bool,
}
impl Default for OnlineInputs {
    fn default() -> Self {
        Self {
            power_button_pressed: false,
            reset_button_pressed: false,
            scroll_button_pressed: false,
            mains_adc: 450,
            battery_adc: 680,
            output_wave_adc: 515,
            output_monitor_adc: 335,
            load_adc: 20,
            temperature_adc: 350,
            battery_voltage: 100.0,
            charge_current: 0.0,
            mains_decivolts: 2300,
            short_circuit_pin: false,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OnlineOutputs {
    pub inverter_enabled: bool,
    pub modulation: u16,
    /// Qualified mains front end supplying the DC bus; independent of inverter PWM.
    pub rectifier_enabled: bool,
    /// Command to the external charger adapter, concurrently with inverter output.
    pub charger_duty: u16,
    pub fan: bool,
    pub buzzer: bool,
    pub low_battery_warning: bool,
    pub overload_warning: bool,
    pub scroll_locked: bool,
}
pub trait OnlineHardware {
    fn sample(&mut self) -> OnlineInputs;
    fn apply(&mut self, outputs: OnlineOutputs);
}
#[derive(Debug, Clone, Default)]
pub struct OnlineMockHardware {
    pub inputs: OnlineInputs,
    pub outputs: OnlineOutputs,
    pub ticks: u64,
}
impl OnlineHardware for OnlineMockHardware {
    fn sample(&mut self) -> OnlineInputs {
        self.inputs
    }
    fn apply(&mut self, outputs: OnlineOutputs) {
        self.outputs = outputs;
        self.ticks += 1;
    }
}

#[derive(Debug, Clone, Default)]
struct Button {
    pressed: u16,
    released: u16,
    armed: bool,
}
impl Button {
    fn update(&mut self, pressed: bool, press_samples: u16, release_samples: u16) -> bool {
        if pressed {
            self.released = 0;
            if count(&mut self.pressed, true, press_samples) {
                self.armed = true;
            }
        } else {
            self.pressed = 0;
            if self.armed && count(&mut self.released, true, release_samples) {
                *self = Self::default();
                return true;
            }
        }
        false
    }
}
#[derive(Debug, Clone, Default)]
struct Counters {
    startup: u16,
    mains_missing: u16,
    mains_present: u16,
    mains_low: u16,
    mains_high: u16,
    mains_recovery: u16,
    low_warning: u16,
    low: u16,
    battery_recovery: u16,
    high: u16,
    fast_high: u16,
    overload: u16,
    output_high: u16,
    output_low: u16,
    short: u16,
    fan_on: u16,
    fan_off: u16,
}
#[derive(Debug, Clone)]
pub struct OnlineController {
    config: OnlineConfig,
    state: OnlineState,
    mains: OnlineMains,
    enabled: bool,
    slot: u16,
    settle: bool,
    soft_half: bool,
    modulation: u16,
    outputs: OnlineOutputs,
    counters: Counters,
    power: Button,
    reset_button: Button,
    scroll: Button,
    charger: Charger,
}
impl Default for OnlineController {
    fn default() -> Self {
        Self::with_config(OnlineConfig::default())
    }
}
impl OnlineController {
    pub const SPECIFICATION: Specification = Specification::ONLINE_1PH_1PH_GRID_SUPPLIED;
    pub fn new() -> Self {
        Self::default()
    }
    pub fn with_config(config: OnlineConfig) -> Self {
        Self {
            config,
            state: OnlineState::Off,
            mains: OnlineMains::Missing,
            enabled: false,
            slot: 0,
            settle: false,
            soft_half: false,
            modulation: 0,
            outputs: OnlineOutputs::default(),
            counters: Counters::default(),
            power: Button::default(),
            reset_button: Button::default(),
            scroll: Button::default(),
            charger: Charger::configured(config.charging),
        }
    }
    pub fn state(&self) -> OnlineState {
        self.state
    }
    pub fn mains_status(&self) -> OnlineMains {
        self.mains
    }
    pub fn outputs(&self) -> OnlineOutputs {
        self.outputs
    }
    pub fn charger(&self) -> &Charger {
        &self.charger
    }
    pub fn config(&self) -> &OnlineConfig {
        &self.config
    }
    pub fn poll<H: OnlineHardware>(&mut self, hardware: &mut H) {
        let i = hardware.sample();
        hardware.apply(self.tick(i));
    }
    pub fn poll_with_policy<H: OnlineHardware, P: ChargePolicy + ?Sized>(
        &mut self,
        hardware: &mut H,
        policy: &P,
    ) {
        let i = hardware.sample();
        hardware.apply(self.tick_with_policy(i, policy));
    }
    pub fn tick(&mut self, i: OnlineInputs) -> OnlineOutputs {
        let policy = self.config.charging;
        self.tick_with_policy(i, &policy)
    }
    pub fn tick_with_policy<P: ChargePolicy + ?Sized>(
        &mut self,
        i: OnlineInputs,
        policy: &P,
    ) -> OnlineOutputs {
        self.slot = if self.slot == 0 { 99 } else { self.slot - 1 };
        self.charger.enforce_policy(policy);
        if self.slot > 12 && self.slot % 2 == 1 {
            self.sense_mains(i);
        }
        if self.slot == 63 && self.buttons(i) {
            return self.outputs;
        }
        if self.slot == 65 {
            self.high_battery(i);
        }
        if self.slot == 67 {
            self.fan(i);
        }
        if self.enabled
            && self.state == OnlineState::Shutdown(OnlineFault::LowBattery)
            && count(
                &mut self.counters.battery_recovery,
                i.battery_adc >= self.config.battery.recovery_adc,
                self.config.battery.recovery_ticks,
            )
        {
            self.state = OnlineState::Off;
        }
        let discharge_allowed = policy.discharge_allowed()
            && policy.max_discharge_current().is_finite()
            && policy.max_discharge_current() > 0.0;
        if self.enabled
            && self.mains != OnlineMains::Healthy
            && !discharge_allowed
            && !matches!(self.state, OnlineState::Shutdown(_))
        {
            self.trip(OnlineFault::DischargeInhibited);
        }
        if self.state == OnlineState::Shutdown(OnlineFault::DischargeInhibited)
            && (discharge_allowed || self.mains == OnlineMains::Healthy)
        {
            self.state = OnlineState::Off;
        }
        self.startup();
        if self.slot == 60 {
            self.output_high(i);
        }
        if self.slot == 61 {
            self.output_low(i);
        }
        if self.slot == 4 {
            self.load(i);
        }
        if self.slot == 2 {
            self.low_battery(i);
        }
        if self.slot == 0 {
            self.regulate(i);
        }
        if self.slot == 6 {
            self.charger.update(
                ChargeInput {
                    enabled: self.charging_allowed(),
                    battery_voltage: i.battery_voltage,
                    charge_current: i.charge_current,
                    mains_decivolts: i.mains_decivolts,
                    overtemperature: i.temperature_adc
                        >= self.config.protection.temperature_entry_adc,
                },
                policy,
            );
        }
        if !self.charging_allowed() {
            self.charger.reset();
        }
        // Only the energy source changes on a grid event. PWM and modulation stay live.
        if matches!(self.state, OnlineState::Online | OnlineState::Battery) {
            self.state = if self.mains == OnlineMains::Healthy {
                OnlineState::Online
            } else {
                OnlineState::Battery
            };
        }
        self.outputs.inverter_enabled = self.running();
        self.outputs.modulation = if self.running() { self.modulation } else { 0 };
        self.outputs.rectifier_enabled = self.mains == OnlineMains::Healthy
            && !matches!(
                self.state,
                OnlineState::Shutdown(OnlineFault::HighBattery | OnlineFault::Overtemperature)
            );
        self.outputs.charger_duty = self.charger.duty();
        self.outputs.buzzer = matches!(self.state, OnlineState::Shutdown(_))
            || self.power.armed
            || self.reset_button.armed
            || self.scroll.armed
            || self.outputs.low_battery_warning
            || self.outputs.overload_warning;
        self.outputs
    }
    fn running(&self) -> bool {
        matches!(
            self.state,
            OnlineState::SoftStart | OnlineState::Online | OnlineState::Battery
        )
    }
    fn charging_allowed(&self) -> bool {
        self.mains == OnlineMains::Healthy
            && !matches!(
                self.state,
                OnlineState::Shutdown(OnlineFault::HighBattery | OnlineFault::Overtemperature)
            )
    }
    fn buttons(&mut self, i: OnlineInputs) -> bool {
        let c = self.config.startup;
        if self.reset_button.update(
            i.reset_button_pressed,
            c.reset_press_samples,
            c.release_samples,
        ) {
            *self = Self::with_config(self.config);
            return true;
        }
        if self
            .scroll
            .update(i.scroll_button_pressed, c.press_samples, c.release_samples)
        {
            self.outputs.scroll_locked = !self.outputs.scroll_locked;
        }
        if self
            .power
            .update(i.power_button_pressed, c.press_samples, c.release_samples)
        {
            self.enabled = !self.enabled;
            if !self.enabled {
                self.state = OnlineState::Off;
                self.counters = Counters::default();
                self.modulation = 0;
                self.outputs.low_battery_warning = false;
                self.outputs.overload_warning = false;
            }
        }
        false
    }
    fn startup(&mut self) {
        if !self.enabled {
            return;
        }
        if self.state == OnlineState::Off {
            self.state = OnlineState::Starting;
            self.settle = false;
            self.counters.startup = 0;
        }
        if self.state != OnlineState::Starting {
            return;
        }
        self.counters.startup += 1;
        let delay = if self.settle {
            self.config.startup.settle_ticks
        } else {
            self.config.startup.relay_ticks
        };
        if self.counters.startup >= delay {
            self.counters.startup = 0;
            if !self.settle {
                self.settle = true;
            } else {
                self.state = OnlineState::SoftStart;
                self.modulation = self.config.modulation.initial;
                self.soft_half = false;
                self.counters.low = 0;
                self.counters.short = 0;
                self.counters.overload = 0;
                self.counters.output_high = 0;
                self.counters.output_low = 0;
                self.outputs.low_battery_warning = false;
            }
        }
    }
    fn sense_mains(&mut self, i: OnlineInputs) {
        let c = self.config.mains;
        if count(
            &mut self.counters.mains_missing,
            i.mains_adc <= c.missing_adc,
            c.missing_samples,
        ) {
            self.mains = OnlineMains::Missing;
            self.counters.mains_recovery = 0;
        }
        if self.mains == OnlineMains::Missing {
            if count(
                &mut self.counters.mains_present,
                i.mains_adc >= c.present_adc,
                c.present_samples,
            ) {
                self.mains = OnlineMains::Low;
            }
        }
        if self.mains != OnlineMains::Healthy {
            if count(
                &mut self.counters.mains_recovery,
                (c.recovery_low_adc..c.recovery_high_adc).contains(&i.mains_adc),
                c.recovery_samples,
            ) {
                self.mains = OnlineMains::Healthy;
                self.counters.mains_low = 0;
                self.counters.mains_high = 0;
            }
        }
        if i.mains_adc < c.low_adc {
            self.counters.mains_high = 0;
            if self.mains != OnlineMains::Missing
                && count(&mut self.counters.mains_low, true, c.cut_samples)
            {
                self.mains = OnlineMains::Low;
            }
        } else if i.mains_adc >= c.high_adc {
            self.counters.mains_low = 0;
            if count(&mut self.counters.mains_high, true, c.cut_samples) {
                self.mains = OnlineMains::High;
            }
        } else {
            self.counters.mains_low = 0;
            self.counters.mains_high = 0;
        }
    }
    fn high_battery(&mut self, i: OnlineInputs) {
        if matches!(self.state, OnlineState::Shutdown(_)) {
            return;
        }
        let c = self.config.battery;
        let slow = count(
            &mut self.counters.high,
            i.battery_adc >= c.high_adc,
            c.high_samples,
        );
        let fast = count(
            &mut self.counters.fast_high,
            i.battery_adc >= c.fast_high_adc,
            c.fast_high_samples,
        );
        if slow || fast {
            self.trip(OnlineFault::HighBattery);
        }
    }
    fn low_battery(&mut self, i: OnlineInputs) {
        if !self.running() {
            return;
        }
        let c = self.config.battery;
        if count(
            &mut self.counters.low_warning,
            i.battery_adc < c.warning_adc,
            c.warning_samples,
        ) {
            self.outputs.low_battery_warning = true;
        } else if i.battery_adc >= c.warning_adc {
            self.outputs.low_battery_warning = false;
        }
        if count(
            &mut self.counters.low,
            i.battery_adc < c.low_adc,
            c.low_samples,
        ) {
            self.counters.battery_recovery = 0;
            self.trip(OnlineFault::LowBattery);
        }
    }
    fn output_high(&mut self, i: OnlineInputs) {
        if self.running()
            && count(
                &mut self.counters.output_high,
                i.output_monitor_adc >= self.config.protection.output_high_adc,
                self.config.protection.output_high_samples,
            )
        {
            self.trip(OnlineFault::OutputOvervoltage);
        }
    }
    fn output_low(&mut self, i: OnlineInputs) {
        if self.running()
            && count(
                &mut self.counters.output_low,
                i.output_monitor_adc <= self.config.protection.output_low_adc,
                self.config.protection.output_low_samples,
            )
        {
            self.trip(OnlineFault::OutputUndervoltage);
        }
    }
    fn load(&mut self, i: OnlineInputs) {
        if !self.running() {
            return;
        }
        let c = self.config.protection;
        if i.load_adc < c.overload_adc && i.temperature_adc < c.temperature_entry_adc {
            self.counters.overload = 0;
            self.outputs.overload_warning = false;
            return;
        }
        self.outputs.overload_warning = true;
        if self.counters.overload >= c.overload_count {
            self.trip(if i.temperature_adc >= c.temperature_trip_adc {
                OnlineFault::Overtemperature
            } else {
                OnlineFault::Overload
            });
            return;
        }
        let mut weight = if i.temperature_adc >= c.temperature_trip_adc {
            c.hot_weight
        } else {
            c.normal_weight
        };
        for [threshold, increment] in c.load_weights {
            if i.load_adc >= threshold {
                weight = weight.saturating_add(increment);
            }
        }
        self.counters.overload = self.counters.overload.saturating_add(weight);
    }
    fn fan(&mut self, i: OnlineInputs) {
        let c = self.config.protection;
        if i.temperature_adc <= c.fan_sensor_fault_adc {
            self.outputs.fan = true;
            return;
        }
        if i.temperature_adc >= c.fan_on_adc {
            self.counters.fan_off = 0;
            if count(&mut self.counters.fan_on, true, c.fan_samples) {
                self.outputs.fan = true;
            }
        } else if i.temperature_adc <= c.fan_off_adc {
            self.counters.fan_on = 0;
            if count(&mut self.counters.fan_off, true, c.fan_samples) {
                self.outputs.fan = false;
            }
        }
    }
    fn regulate(&mut self, i: OnlineInputs) {
        let c = self.config.modulation;
        if self.state == OnlineState::SoftStart {
            self.soft_half = !self.soft_half;
            if self.soft_half {
                self.modulation = self.modulation.saturating_add(c.soft_step);
                if self.modulation >= c.soft_limit {
                    self.modulation = c.soft_complete;
                    self.state = if self.mains == OnlineMains::Healthy {
                        OnlineState::Online
                    } else {
                        OnlineState::Battery
                    };
                }
            }
        } else if matches!(self.state, OnlineState::Online | OnlineState::Battery) {
            if i.output_wave_adc < c.collapse_adc {
                self.modulation = c.collapse_drive;
                if i.output_wave_adc < c.short_adc
                    && count(&mut self.counters.short, true, c.short_samples)
                {
                    self.trip(OnlineFault::ShortCircuit);
                }
            } else {
                self.counters.short = 0;
                let error = if i.output_wave_adc < c.target_low {
                    c.target_low - i.output_wave_adc
                } else {
                    i.output_wave_adc.saturating_sub(c.target_high)
                };
                let step = if error >= c.large_error {
                    error
                } else if error >= c.medium_error {
                    c.medium_step
                } else {
                    c.small_step
                };
                if i.output_wave_adc < c.target_low {
                    self.modulation = self.modulation.saturating_add(step).min(c.maximum);
                } else if i.output_wave_adc >= c.target_high {
                    self.modulation = self.modulation.saturating_sub(step).max(c.minimum);
                }
            }
        }
    }
    fn trip(&mut self, fault: OnlineFault) {
        self.state = OnlineState::Shutdown(fault);
        self.modulation = 0;
        self.outputs.inverter_enabled = false;
    }
}

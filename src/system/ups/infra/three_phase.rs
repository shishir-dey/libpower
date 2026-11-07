//! Shared three-phase supervisor. One tick is one PWM-loop iteration; a frame is
//! 120 ticks. ADC acquisition, RMS calculation and physical PWM are adapter work.
use crate::system::{
    bms::service::charge_policy::ChargePolicy,
    ups::{
        Specification,
        config::three_phase::ThreePhaseConfig,
        service::battery_charging::{ChargeInput, ChargeStage, Charger, count},
    },
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    R,
    Y,
    B,
}
const PHASES: [Phase; 3] = [Phase::R, Phase::Y, Phase::B];
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThreePhaseState {
    Initializing,
    Off,
    Mains,
    TransferToInverter,
    SoftStart,
    Inverter,
    TransferToMains,
    Fault,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThreePhaseFault {
    OutputHigh(Phase),
    OutputLow(Phase),
    ShortCircuit(Phase),
    Overload(Phase),
    BatteryLow,
    BatteryHigh,
    Overtemperature,
    NoLoad,
    DischargeDenied,
    HardwareTrip,
}
#[derive(Debug, Clone, Copy)]
pub struct ThreePhaseInputs {
    /// RMS registers in R/Y/B order, in reference ADC units (not volts/amps).
    pub mains: [u16; 3],
    pub output: [u16; 3],
    pub current: [u16; 3],
    pub battery_adc: u16,
    /// Thermistor register decreases as temperature rises.
    pub temperature_adc: u16,
    /// Physical units used only by the LFP charge policy.
    pub battery_voltage: f32,
    pub charge_current: f32,
    pub discharge_current: f32,
    pub mains_decivolts: u16,
    pub switch_on: bool,
    pub reset: bool,
    pub no_load_shutdown: bool,
    pub hardware_trip: bool,
}
impl Default for ThreePhaseInputs {
    fn default() -> Self {
        Self {
            mains: [0; 3],
            output: [0; 3],
            current: [0; 3],
            battery_adc: 0,
            temperature_adc: 0,
            battery_voltage: 0.0,
            charge_current: 0.0,
            discharge_current: 0.0,
            mains_decivolts: 0,
            switch_on: false,
            reset: false,
            no_load_shutdown: false,
            hardware_trip: false,
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ThreePhaseOutputs {
    pub state: ThreePhaseState,
    pub fault: Option<ThreePhaseFault>,
    pub inverter_enabled: bool,
    pub bypass_closed: bool,
    pub rectifier_enabled: bool,
    pub charger_enabled: bool,
    pub charger_duty: u16,
    pub charge_stage: ChargeStage,
    pub modulation: [u16; 3],
    /// Positions in a 120-sample cycle, 120 electrical degrees apart.
    pub phase_samples: [u16; 3],
    pub mains_healthy: bool,
    pub mains_high_phase: Option<Phase>,
    pub mains_low_phase: Option<Phase>,
    pub battery_warning: bool,
    pub overload_warning: bool,
    pub temperature_warning: bool,
}
pub trait ThreePhaseHardware {
    fn sample(&mut self) -> ThreePhaseInputs;
    fn apply(&mut self, outputs: ThreePhaseOutputs);
}
#[derive(Default)]
pub struct ThreePhaseMockHardware {
    pub inputs: ThreePhaseInputs,
    pub outputs: Option<ThreePhaseOutputs>,
    pub ticks: u64,
}
impl ThreePhaseHardware for ThreePhaseMockHardware {
    fn sample(&mut self) -> ThreePhaseInputs {
        self.inputs
    }
    fn apply(&mut self, outputs: ThreePhaseOutputs) {
        self.outputs = Some(outputs);
        self.ticks += 1;
    }
}
#[derive(Default)]
struct Counters {
    mains: [u16; 3],
    output: [u16; 3],
    battery: [u16; 3],
    current: u16,
    overload: [u16; 6],
    temperature: [u16; 2],
    no_load: u16,
    switch: u16,
    recovery: u16,
    qualification: u16,
    charger: u16,
}
/// Both topologies execute the same regulation, scheduling and protection core.
/// The validated configuration chooses only a compiled, implemented profile.
pub struct ThreePhaseController {
    config: ThreePhaseConfig,
    state: ThreePhaseState,
    fault: Option<ThreePhaseFault>,
    slot: u16,
    frames: u16,
    transfer: u16,
    phase: u16,
    modulation: [u16; 3],
    mains_faults: [bool; 3],
    mains_qualified: bool,
    mains_high_phase: Option<Phase>,
    mains_low_phase: Option<Phase>,
    battery_warning: bool,
    overload_warning: bool,
    temperature_warning: bool,
    bus_blocked: bool,
    bus_count: u16,
    counters: Counters,
    charger: Charger,
    last_reset: bool,
    transfer_pwm: bool,
}
impl ThreePhaseController {
    pub fn new(config: ThreePhaseConfig) -> Self {
        Self {
            config,
            state: ThreePhaseState::Initializing,
            fault: None,
            slot: 120,
            frames: 0,
            transfer: 0,
            phase: 0,
            modulation: [0; 3],
            mains_faults: [false; 3],
            mains_qualified: false,
            mains_high_phase: None,
            mains_low_phase: None,
            battery_warning: false,
            overload_warning: false,
            temperature_warning: false,
            bus_blocked: false,
            bus_count: 0,
            counters: Counters::default(),
            charger: Charger::configured(config.settings.charging),
            last_reset: false,
            transfer_pwm: false,
        }
    }
    pub fn specification(&self) -> Specification {
        self.config.specification
    }
    pub fn state(&self) -> ThreePhaseState {
        self.state
    }
    pub fn fault(&self) -> Option<ThreePhaseFault> {
        self.fault
    }
    pub fn charger(&self) -> &Charger {
        &self.charger
    }
    pub fn run_tick<H: ThreePhaseHardware, P: ChargePolicy + ?Sized>(
        &mut self,
        hardware: &mut H,
        policy: &P,
    ) {
        let i = hardware.sample();
        hardware.apply(self.tick(i, policy));
    }
    fn running(&self) -> bool {
        matches!(
            self.state,
            ThreePhaseState::SoftStart | ThreePhaseState::Inverter
        ) || (self.state == ThreePhaseState::TransferToMains
            && self.transfer_pwm
            && self.transfer < self.config.settings.transfer_point)
    }
    fn healthy(&self) -> bool {
        self.mains_qualified && !self.mains_faults.iter().any(|v| *v)
    }
    fn trip(&mut self, f: ThreePhaseFault) {
        if self.fault.is_none() {
            self.fault = Some(f);
        }
        self.state = ThreePhaseState::Fault;
        self.modulation = [0; 3];
        self.transfer = 0;
    }
    fn transition(&mut self, s: ThreePhaseState) {
        self.transfer_pwm = s == ThreePhaseState::TransferToMains && self.running();
        self.state = s;
        self.transfer = 0;
        if !self.transfer_pwm {
            self.modulation = [0; 3];
        }
    }
    pub fn tick<P: ChargePolicy + ?Sized>(
        &mut self,
        i: ThreePhaseInputs,
        p: &P,
    ) -> ThreePhaseOutputs {
        if i.reset && !self.last_reset {
            *self = Self::new(self.config);
        }
        self.last_reset = i.reset;
        self.charger.enforce_policy(p);
        let discharge = p.discharge_allowed()
            && p.max_discharge_current().is_finite()
            && p.max_discharge_current() > 0.0
            && i.discharge_current.is_finite()
            && i.discharge_current >= 0.0
            && i.discharge_current <= p.max_discharge_current();
        if i.hardware_trip {
            self.trip(ThreePhaseFault::HardwareTrip);
        }
        if (self.running() || self.state == ThreePhaseState::TransferToInverter) && !discharge {
            self.trip(ThreePhaseFault::DischargeDenied);
        }
        // A release cancels a pending start immediately; a trip cannot be cleared
        // by a still-asserted hardware input or BMS veto.
        if !i.switch_on && self.state == ThreePhaseState::TransferToInverter {
            self.transition(ThreePhaseState::Off);
        }
        self.transfer_tick(&i);
        self.slot = if self.slot == 0 { 119 } else { self.slot - 1 };
        self.phase = (self.phase + 1) % 120;
        match self.slot {
            119 | 59 => self.regulate(i.output),
            20 => self.output_protection(i.output),
            19 => self.current_protection(&i),
            18 => self.mains_protection(i.mains),
            118 if self.config.online => self.mains_protection(i.mains),
            17 => self.battery_protection(i.battery_adc),
            16 => self.commands(&i, discharge),
            15 if self.config.online => {
                if self.fault == Some(ThreePhaseFault::BatteryLow)
                    && count(
                        &mut self.counters.recovery,
                        i.battery_adc > self.config.settings.battery_recovery,
                        self.config.settings.battery_samples,
                    )
                {
                    self.fault = None;
                    self.transition(ThreePhaseState::Off);
                }
            }
            14 => self.temperature_protection(i.temperature_adc),
            4 => self.charge(&i, p),
            0 => {
                if self.frames < self.config.settings.startup_frames {
                    self.frames += 1;
                }
            }
            _ => {}
        }
        self.bus_protection(i.battery_adc);
        // Immediately remove charge drive when its source or permission disappears.
        if !self.charge_available() {
            self.charger.update(
                ChargeInput {
                    enabled: false,
                    battery_voltage: i.battery_voltage,
                    charge_current: i.charge_current,
                    mains_decivolts: i.mains_decivolts,
                    overtemperature: self.temperature_warning,
                },
                p,
            );
        }
        self.outputs()
    }
    fn transfer_tick(&mut self, i: &ThreePhaseInputs) {
        let s = self.config.settings;
        match self.state {
            ThreePhaseState::TransferToInverter => {
                self.transfer = self.transfer.saturating_add(1);
                if self.transfer >= s.inverter_ticks && i.switch_on {
                    self.modulation = [0; 3];
                    self.phase = 0;
                    self.state = ThreePhaseState::SoftStart;
                    self.counters.output = [0; 3];
                    self.counters.overload = [0; 6];
                }
            }
            ThreePhaseState::TransferToMains => {
                self.transfer = self.transfer.saturating_add(1);
                if self.transfer >= s.mains_ticks {
                    self.transition(if self.healthy() {
                        ThreePhaseState::Mains
                    } else {
                        ThreePhaseState::Off
                    });
                }
            }
            _ => {}
        }
    }
    fn commands(&mut self, i: &ThreePhaseInputs, discharge: bool) {
        if self.frames < self.config.settings.startup_frames {
            return;
        }
        if !i.switch_on {
            if count(
                &mut self.counters.switch,
                true,
                self.config.settings.switch_samples,
            ) {
                if !i.hardware_trip {
                    self.fault = None;
                    self.battery_warning = false;
                    self.overload_warning = false;
                    self.temperature_warning = false;
                    self.counters.output = [0; 3];
                    self.counters.battery = [0; 3];
                    self.counters.overload = [0; 6];
                    self.counters.temperature = [0; 2];
                    self.counters.current = 0;
                    self.counters.no_load = 0;
                }
                if self.fault.is_none()
                    && !matches!(
                        self.state,
                        ThreePhaseState::Mains | ThreePhaseState::TransferToMains
                    )
                {
                    self.transition(ThreePhaseState::Off);
                }
            }
        } else {
            self.counters.switch = 0;
        }
        if self.fault.is_some() {
            return;
        }
        if self.state == ThreePhaseState::Initializing {
            self.transition(ThreePhaseState::Off);
        }
        if !self.config.online && self.healthy() {
            if !matches!(
                self.state,
                ThreePhaseState::Mains | ThreePhaseState::TransferToMains
            ) {
                self.transition(ThreePhaseState::TransferToMains);
            }
        } else if i.switch_on
            && discharge
            && matches!(self.state, ThreePhaseState::Off | ThreePhaseState::Mains)
        {
            self.transition(ThreePhaseState::TransferToInverter);
        } else if !self.config.online && !self.healthy() && self.state == ThreePhaseState::Mains {
            self.transition(ThreePhaseState::Off);
        }
    }
    fn mains_protection(&mut self, v: [u16; 3]) {
        if self.frames < self.config.settings.startup_frames {
            return;
        }
        let s = self.config.settings;
        let (lo, lp) = extreme(v, false);
        let (hi, hp) = extreme(v, true);
        let bad = [hi > s.mains_high, lo < s.mains_low, lo < s.mains_fail];
        let good = [
            hi < s.mains_high - s.mains_band,
            lo > s.mains_low + s.mains_band,
            lo > s.mains_present,
        ];
        let limits = [s.mains_samples, s.mains_samples, s.mains_fail_samples];
        for n in 0..3 {
            let recovery = if self.config.online {
                s.mains_recovery_samples
            } else {
                limits[n]
            };
            if count(
                &mut self.counters.mains[n],
                if self.mains_faults[n] {
                    good[n]
                } else {
                    bad[n]
                },
                if self.mains_faults[n] {
                    recovery
                } else {
                    limits[n]
                },
            ) {
                self.mains_faults[n] = !self.mains_faults[n];
                self.counters.mains[n] = 0;
            }
        }
        // On reset, require healthy input before ever closing a source contactor.
        if !self.mains_qualified
            && count(
                &mut self.counters.qualification,
                good.iter().all(|v| *v),
                s.mains_recovery_samples,
            )
        {
            self.mains_qualified = true;
            self.counters.qualification = 0;
        }
        self.mains_high_phase = if self.mains_faults[0] { Some(hp) } else { None };
        self.mains_low_phase = if self.mains_faults[1] || self.mains_faults[2] {
            Some(lp)
        } else {
            None
        };
    }
    fn regulate(&mut self, v: [u16; 3]) {
        let s = self.config.settings;
        if self.state == ThreePhaseState::SoftStart {
            for m in &mut self.modulation {
                *m = m.saturating_add(s.ramp_step).min(s.ramp_limit);
            }
            if self.modulation[0] >= s.ramp_limit {
                self.state = ThreePhaseState::Inverter;
            }
        } else if self.state == ThreePhaseState::Inverter {
            for (m, voltage) in self.modulation.iter_mut().zip(v) {
                let error = voltage.abs_diff(s.output_target);
                let step = s
                    .regulation_step
                    .saturating_add(if error >= s.error_medium {
                        s.medium_boost
                    } else {
                        0
                    })
                    .saturating_add(if error >= s.error_large {
                        (error - s.error_large).saturating_add(s.error_boost)
                    } else {
                        0
                    });
                if voltage < s.output_target {
                    *m = m.saturating_add(step).min(s.modulation_max);
                }
                if voltage > s.output_target {
                    *m = m.saturating_sub(step).max(s.modulation_min);
                }
            }
        }
    }
    fn output_protection(&mut self, v: [u16; 3]) {
        if self.state != ThreePhaseState::Inverter {
            return;
        }
        let s = self.config.settings;
        let (lo, lp) = extreme(v, false);
        let (hi, hp) = extreme(v, true);
        if count(
            &mut self.counters.output[2],
            lo < s.output_fail,
            s.short_samples,
        ) {
            self.trip(ThreePhaseFault::ShortCircuit(lp));
        } else if count(
            &mut self.counters.output[0],
            hi > s.output_high,
            s.output_samples,
        ) {
            self.trip(ThreePhaseFault::OutputHigh(hp));
        } else if count(
            &mut self.counters.output[1],
            lo < s.output_low,
            s.output_samples,
        ) {
            self.trip(ThreePhaseFault::OutputLow(lp));
        }
    }
    fn current_protection(&mut self, i: &ThreePhaseInputs) {
        if self.state != ThreePhaseState::Inverter {
            return;
        }
        let s = self.config.settings;
        let (hi, phase) = extreme(i.current, true);
        if count(
            &mut self.counters.no_load,
            i.no_load_shutdown
                && i.current.iter().map(|v| u32::from(*v)).sum::<u32>() < u32::from(s.no_load),
            s.no_load_samples,
        ) {
            self.trip(ThreePhaseFault::NoLoad);
            return;
        }
        if !self.overload_warning {
            if count(
                &mut self.counters.current,
                hi > s.current_max,
                s.current_samples,
            ) {
                self.overload_warning = true;
                self.counters.current = 0;
            }
        } else {
            let tier = s
                .overload_levels
                .iter()
                .rposition(|v| hi >= *v)
                .unwrap_or(0);
            if count(
                &mut self.counters.overload[tier],
                true,
                s.overload_samples[tier],
            ) {
                self.trip(ThreePhaseFault::Overload(phase));
            }
            if count(
                &mut self.counters.current,
                hi < s.current_recovery,
                s.current_samples,
            ) {
                self.overload_warning = false;
                self.counters.current = 0;
                self.counters.overload = [0; 6];
            }
        }
    }
    fn battery_protection(&mut self, v: u16) {
        if self.state != ThreePhaseState::Inverter {
            return;
        }
        let s = self.config.settings;
        if count(
            &mut self.counters.battery[0],
            v > s.battery_high,
            s.battery_samples,
        ) {
            self.trip(ThreePhaseFault::BatteryHigh);
        } else if count(
            &mut self.counters.battery[1],
            v < s.battery_low,
            s.battery_samples,
        ) {
            self.trip(ThreePhaseFault::BatteryLow);
        }
        if count(
            &mut self.counters.battery[2],
            if self.battery_warning {
                v > s.battery_recovery
            } else {
                v < s.battery_warning
            },
            s.battery_samples,
        ) {
            self.battery_warning = !self.battery_warning;
            self.counters.battery[2] = 0;
        }
    }
    fn temperature_protection(&mut self, v: u16) {
        if !self.running() {
            return;
        }
        let s = self.config.settings;
        if self.temperature_warning
            && count(
                &mut self.counters.temperature[1],
                v < s.temperature_trip,
                s.temperature_trip_samples,
            )
        {
            self.trip(ThreePhaseFault::Overtemperature);
        }
        if count(
            &mut self.counters.temperature[0],
            if self.temperature_warning {
                v > s.temperature_recovery
            } else {
                v < s.temperature_warning
            },
            s.temperature_samples,
        ) {
            self.temperature_warning = !self.temperature_warning;
            self.counters.temperature[0] = 0;
        }
    }
    fn charge_available(&self) -> bool {
        self.frames >= self.config.settings.startup_frames
            && self.healthy()
            && !self.bus_blocked
            && (self.config.online || self.state == ThreePhaseState::Mains)
    }
    fn bus_protection(&mut self, v: u16) {
        let s = self.config.settings;
        if !self.bus_blocked && self.charge_available() {
            if let Some(n) = s.bus_levels.iter().rposition(|x| v >= *x) {
                self.bus_count = self.bus_count.saturating_add(s.bus_weights[n]);
                if self.bus_count >= s.bus_limit {
                    self.bus_blocked = true;
                    self.bus_count = 0;
                }
            } else {
                self.bus_count = 0;
            }
        } else if !self.charge_available() {
            self.bus_count = 0;
        }
    }
    fn charge<P: ChargePolicy + ?Sized>(&mut self, i: &ThreePhaseInputs, p: &P) {
        if self.bus_blocked
            && count(
                &mut self.counters.charger,
                i.battery_adc < self.config.settings.bus_recovery,
                self.config.settings.charger_recovery_samples,
            )
        {
            self.bus_blocked = false;
            self.counters.charger = 0;
        }
        self.charger.update(
            ChargeInput {
                enabled: self.charge_available(),
                battery_voltage: i.battery_voltage,
                charge_current: i.charge_current,
                mains_decivolts: i.mains_decivolts,
                overtemperature: self.temperature_warning,
            },
            p,
        );
    }
    pub fn outputs(&self) -> ThreePhaseOutputs {
        let running = self.running();
        let healthy = self.healthy();
        ThreePhaseOutputs {
            state: self.state,
            fault: self.fault,
            inverter_enabled: running,
            bypass_closed: !self.config.online
                && healthy
                && (self.state == ThreePhaseState::Mains
                    || (self.state == ThreePhaseState::TransferToInverter
                        && self.transfer < self.config.settings.transfer_point)),
            rectifier_enabled: healthy
                && self.frames >= self.config.settings.startup_frames
                && (self.config.online || self.state == ThreePhaseState::Mains),
            charger_enabled: self.charge_available() && self.charger.duty() > 0,
            charger_duty: self.charger.duty(),
            charge_stage: self.charger.stage(),
            modulation: if running { self.modulation } else { [0; 3] },
            phase_samples: [self.phase, (self.phase + 40) % 120, (self.phase + 80) % 120],
            mains_healthy: healthy,
            mains_high_phase: self.mains_high_phase,
            mains_low_phase: self.mains_low_phase,
            battery_warning: self.battery_warning,
            overload_warning: self.overload_warning,
            temperature_warning: self.temperature_warning,
        }
    }
}
fn extreme(v: [u16; 3], max: bool) -> (u16, Phase) {
    let mut n = 0;
    for j in 1..3 {
        if (max && v[j] > v[n]) || (!max && v[j] < v[n]) {
            n = j;
        }
    }
    (v[n], PHASES[n])
}

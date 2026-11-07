use libpower::system::ups::service::battery_charging::ChargeStage;
use libpower::system::ups::*;

fn advance(c: &mut Controller, h: &mut MockHardware, n: usize) {
    for _ in 0..n {
        let old = h.outputs;
        c.poll(h);
        // Every relay edge occurs with PWM disabled, including aborted transfers.
        if old.inverter_relays != h.outputs.inverter_relays {
            assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
        }
        match h.outputs.pwm {
            PwmCommand::Inverter { modulation } => {
                assert!(h.outputs.inverter_relays);
                assert!(modulation <= 780);
            }
            PwmCommand::Charger { duty } => {
                assert!(!h.outputs.inverter_relays);
                assert!((1..=1400).contains(&duty));
            }
            _ => {}
        }
    }
}
fn until(c: &mut Controller, h: &mut MockHardware, state: PowerState, budget: usize) {
    for _ in 0..budget {
        advance(c, h, 1);
        if c.state() == state {
            return;
        }
    }
    panic!("expected {state:?}, got {:?}", c.state());
}
fn inverter() -> (Controller, MockHardware) {
    let mut c = Controller::new();
    let mut h = MockHardware::default();
    h.inputs.switch_on = true;
    until(&mut c, &mut h, PowerState::Inverter, 3000);
    (c, h)
}
fn mains() -> (Controller, MockHardware) {
    let mut c = Controller::new();
    let mut h = MockHardware::default();
    h.inputs.mains_present = true;
    until(&mut c, &mut h, PowerState::Mains, 500_000);
    (c, h)
}

#[test]
fn startup_transfer_soft_start_and_switch_off() {
    let mut c = Controller::new();
    let mut h = MockHardware::default();
    h.inputs.switch_on = true;
    advance(&mut c, &mut h, 395);
    assert!(!c.switch_on());
    until(&mut c, &mut h, PowerState::ToInverter, 10);
    assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
    until(&mut c, &mut h, PowerState::SoftStart, 40);
    assert!(h.outputs.inverter_relays);
    until(&mut c, &mut h, PowerState::Inverter, 2100);
    h.inputs.switch_on = false;
    until(&mut c, &mut h, PowerState::Off, 500);
    assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
    advance(&mut c, &mut h, 600);
    assert!(!h.outputs.inverter_relays);
}

#[test]
fn mains_bypass_charges_with_switch_off_and_outage_transfers_back() {
    let (mut c, mut h) = mains();
    advance(&mut c, &mut h, 1000);
    assert!(!c.switch_on());
    assert_eq!(c.charger().stage(), ChargeStage::ConstantCurrent);
    assert!(matches!(h.outputs.pwm, PwmCommand::Charger { .. }));
    h.inputs.switch_on = true;
    advance(&mut c, &mut h, 500);
    h.inputs.mains_present = false;
    until(&mut c, &mut h, PowerState::SoftStart, 50);
    assert_eq!(c.charger().stage(), ChargeStage::Disabled);
    until(&mut c, &mut h, PowerState::Inverter, 2100);
    h.inputs.mains_present = true;
    h.inputs.inverter_positive_half = true;
    advance(&mut c, &mut h, 400_000);
    assert_eq!(c.mains_status(), MainsStatus::Healthy);
    assert_eq!(c.state(), PowerState::Inverter);
    h.inputs.inverter_positive_half = false;
    advance(&mut c, &mut h, 1);
    assert_eq!(c.state(), PowerState::ToMains);
    advance(&mut c, &mut h, 13);
    assert!(h.outputs.inverter_relays);
    advance(&mut c, &mut h, 1);
    assert!(!h.outputs.inverter_relays);
    until(&mut c, &mut h, PowerState::Mains, 18);
}

#[test]
fn interrupted_transfer_never_energizes_both_power_modes() {
    let (mut c, mut h) = inverter();
    h.inputs.mains_present = true;
    until(&mut c, &mut h, PowerState::ToMains, 500_000);
    advance(&mut c, &mut h, 15);
    h.inputs.mains_present = false;
    until(&mut c, &mut h, PowerState::Inverter, 2500);
    assert!(h.outputs.inverter_relays);
}

#[test]
fn battery_low_is_latched_until_switch_cycle_and_high_recovers() {
    let (mut c, mut h) = inverter();
    h.inputs.battery_adc = 599;
    until(
        &mut c,
        &mut h,
        PowerState::Shutdown(Fault::LowBattery),
        40_000,
    );
    assert!(h.outputs.buzzer);
    h.inputs.battery_adc = 760;
    advance(&mut c, &mut h, 120_000);
    assert_eq!(c.state(), PowerState::Shutdown(Fault::LowBattery));
    h.inputs.switch_on = false;
    until(&mut c, &mut h, PowerState::Off, 500);
    h.inputs.switch_on = true;
    until(&mut c, &mut h, PowerState::Inverter, 3000);
    h.inputs.battery_adc = 936;
    until(
        &mut c,
        &mut h,
        PowerState::Shutdown(Fault::HighBattery),
        103_000,
    );
    h.inputs.battery_adc = 906;
    advance(&mut c, &mut h, 103_000);
    assert_eq!(c.state(), PowerState::Shutdown(Fault::HighBattery));
    h.inputs.battery_adc = 905;
    until(&mut c, &mut h, PowerState::Inverter, 106_000);
}

#[test]
fn short_pin_is_disabled_but_output_collapse_latches_shutdown() {
    let (mut c, mut h) = inverter();
    h.inputs.short_circuit_pin = true;
    advance(&mut c, &mut h, 13_000);
    assert_eq!(c.state(), PowerState::Inverter);
    h.inputs.output_adc = 19;
    until(
        &mut c,
        &mut h,
        PowerState::Shutdown(Fault::ShortCircuit),
        12_800,
    );
    assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
    advance(&mut c, &mut h, 40_000);
    assert_eq!(c.state(), PowerState::Shutdown(Fault::ShortCircuit));
}

#[test]
fn overload_retries_once_then_latches() {
    let (mut c, mut h) = inverter();
    h.inputs.load_adc = 500;
    until(&mut c, &mut h, PowerState::RetryWait, 20_000);
    assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
    advance(&mut c, &mut h, 32767);
    assert_eq!(c.state(), PowerState::RetryWait);
    advance(&mut c, &mut h, 1);
    assert_eq!(c.state(), PowerState::SoftStart);
    until(
        &mut c,
        &mut h,
        PowerState::Shutdown(Fault::Overload),
        25_000,
    );
}

#[test]
fn thermal_hysteresis_and_shutdown_dominate_mains_and_inverter() {
    for (mut c, mut h) in [inverter(), mains()] {
        h.inputs.temperature_adc = 280;
        advance(&mut c, &mut h, 100);
        assert!(h.outputs.fan);
        h.inputs.temperature_adc = 400;
        advance(&mut c, &mut h, 100);
        assert_eq!(
            h.outputs.display,
            libpower::system::ups::physical::display::DisplayMessage::HighTemperature
        );
        h.inputs.temperature_adc = 268;
        advance(&mut c, &mut h, 1000);
        assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
        assert!(!h.outputs.fan);
        h.inputs.temperature_adc = 650;
        advance(&mut c, &mut h, 1000);
        assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
    }
}

#[test]
fn mains_voltage_frequency_hysteresis_and_phase_gates() {
    for (adc, period, phase, expected, limit) in [
        (234, 200, 75, MainsStatus::Low, 1000),
        (482, 200, 50, MainsStatus::High, 200),
        (400, 226, 50, MainsStatus::FrequencyFault, 3000),
        (400, 169, 50, MainsStatus::FrequencyFault, 3000),
    ] {
        let (mut c, mut h) = mains();
        h.inputs.switch_on = true;
        advance(&mut c, &mut h, 500);
        h.inputs.mains_adc = adc;
        h.inputs.mains_period_ticks = period;
        h.inputs.mains_phase = phase;
        advance(&mut c, &mut h, limit);
        assert_eq!(c.mains_status(), expected);
        until(&mut c, &mut h, PowerState::Inverter, 2500);
        h.inputs.mains_adc = 254;
        h.inputs.mains_period_ticks = 200;
        advance(&mut c, &mut h, 400_000);
        assert_ne!(c.mains_status(), MainsStatus::Healthy);
        h.inputs.mains_adc = 400;
        h.inputs.mains_phase = 50;
        until(&mut c, &mut h, PowerState::Mains, 500_000);
    }
}

#[test]
fn fuse_loss_stops_charging_and_recovers_after_qualified_output() {
    let (mut c, mut h) = mains();
    h.inputs.instant_output_adc = 0;
    h.inputs.output_voltage = 0;
    advance(&mut c, &mut h, 1138);
    assert!(c.fuse_blown());
    assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
    h.inputs.output_voltage = 80;
    h.inputs.instant_output_adc = 460;
    advance(&mut c, &mut h, 1023);
    assert!(c.fuse_blown());
    advance(&mut c, &mut h, 1);
    assert!(!c.fuse_blown());
    advance(&mut c, &mut h, 100);
    assert!(matches!(h.outputs.pwm, PwmCommand::Charger { .. }));
}

#[test]
fn warning_recovers_without_shutdown_and_low_cut_uses_slow_timer() {
    let (mut c, mut h) = inverter();
    h.inputs.battery_adc = 650;
    advance(&mut c, &mut h, 12_800);
    assert!(c.low_battery_warning());
    assert_eq!(c.state(), PowerState::Inverter);
    h.inputs.battery_adc = 681;
    advance(&mut c, &mut h, 30_000);
    assert!(c.low_battery_warning());
    h.inputs.battery_adc = 682;
    advance(&mut c, &mut h, 30_000);
    assert!(!c.low_battery_warning());
    h.inputs.battery_adc = 646;
    advance(&mut c, &mut h, 40_000);
    assert_eq!(c.state(), PowerState::Inverter);
    until(
        &mut c,
        &mut h,
        PowerState::Shutdown(Fault::LowBattery),
        80_000,
    );
    h.inputs.mains_present = true;
    until(&mut c, &mut h, PowerState::Mains, 500_000);
    advance(&mut c, &mut h, 100);
    assert!(matches!(h.outputs.pwm, PwmCommand::Charger { .. }));
}

#[test]
fn fuse_backup_requires_switch_on_and_expires() {
    let (mut c, mut h) = mains();
    h.inputs.instant_output_adc = 0;
    h.inputs.output_voltage = 0;
    advance(&mut c, &mut h, 1140);
    assert!(c.fuse_blown());
    h.inputs.switch_on = true;
    until(&mut c, &mut h, PowerState::Inverter, 3000);
    until(&mut c, &mut h, PowerState::Mains, 110_000);
    assert!(c.fuse_blown());
    assert_eq!(h.outputs.pwm, PwmCommand::Disabled);
}

#[test]
fn output_sag_is_qualified_and_inverter_mode_uses_longer_transfer() {
    let (mut c, mut h) = mains();
    h.inputs.switch_on = true;
    advance(&mut c, &mut h, 500);
    h.inputs.mains_sag_armed = true;
    h.inputs.mains_phase = 65;
    h.inputs.instant_output_adc = 480;
    advance(&mut c, &mut h, 300);
    assert_eq!(c.mains_status(), MainsStatus::OutputSag);
    until(&mut c, &mut h, PowerState::Inverter, 2500);

    let mut c = Controller::new();
    let mut h = MockHardware::default();
    h.inputs.switch_on = true;
    h.inputs.mode = OperatingMode::Inverter;
    until(&mut c, &mut h, PowerState::ToInverter, 500);
    advance(&mut c, &mut h, 77);
    assert_eq!(c.state(), PowerState::ToInverter);
    advance(&mut c, &mut h, 1);
    assert_eq!(c.state(), PowerState::SoftStart);
}

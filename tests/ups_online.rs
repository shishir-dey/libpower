use libpower::system::bms::service::charge_policy::ChargePolicy;
use libpower::system::ups::config::online::DEFAULT_ONLINE_TOML;
use libpower::system::ups::infra::online_controller::OnlineMains;
use libpower::system::ups::*;

fn advance(c: &mut OnlineController, h: &mut OnlineMockHardware, n: usize) {
    for _ in 0..n {
        c.poll(h);
        assert_eq!(
            h.outputs.inverter_enabled,
            matches!(
                c.state(),
                OnlineState::Online | OnlineState::Battery | OnlineState::SoftStart
            )
        );
        if !h.outputs.inverter_enabled {
            assert_eq!(h.outputs.modulation, 0);
        }
        if !h.outputs.rectifier_enabled {
            assert_eq!(h.outputs.charger_duty, 0);
        }
        assert!(h.outputs.modulation <= 750);
    }
}
fn until(c: &mut OnlineController, h: &mut OnlineMockHardware, expected: OnlineState, n: usize) {
    for _ in 0..n {
        advance(c, h, 1);
        if c.state() == expected {
            return;
        }
    }
    panic!("expected {expected:?}, got {:?}", c.state());
}
fn press(c: &mut OnlineController, h: &mut OnlineMockHardware) {
    h.inputs.power_button_pressed = true;
    advance(c, h, 10_000);
    h.inputs.power_button_pressed = false;
    advance(c, h, 2_000);
}
fn running(mains: bool) -> (OnlineController, OnlineMockHardware) {
    let mut c = OnlineController::new();
    let mut h = OnlineMockHardware::default();
    if !mains {
        h.inputs.mains_adc = 0;
    }
    press(&mut c, &mut h);
    until(
        &mut c,
        &mut h,
        if mains {
            OnlineState::Online
        } else {
            OnlineState::Battery
        },
        5000,
    );
    (c, h)
}
#[test]
fn cold_start_requires_qualified_press_release_and_delays() {
    let mut c = OnlineController::new();
    let mut h = OnlineMockHardware::default();
    h.inputs.power_button_pressed = true;
    advance(&mut c, &mut h, 9900);
    h.inputs.power_button_pressed = false;
    advance(&mut c, &mut h, 2000);
    assert_eq!(c.state(), OnlineState::Off);
    h.inputs.power_button_pressed = true;
    advance(&mut c, &mut h, 10_000);
    assert_eq!(c.state(), OnlineState::Off);
    h.inputs.power_button_pressed = false;
    until(&mut c, &mut h, OnlineState::Starting, 2000);
    advance(&mut c, &mut h, 402);
    assert_eq!(c.state(), OnlineState::Starting);
    advance(&mut c, &mut h, 1);
    assert_eq!(c.state(), OnlineState::SoftStart);
    assert_eq!(h.outputs.modulation, 8);
    until(&mut c, &mut h, OnlineState::Online, 3500);
}
#[test]
fn mains_loss_and_return_do_not_interrupt_inverter() {
    let (mut c, mut h) = running(true);
    let modulation = h.outputs.modulation;
    assert!(h.outputs.rectifier_enabled);
    h.inputs.mains_adc = 0;
    for _ in 0..1000 {
        advance(&mut c, &mut h, 1);
        assert!(h.outputs.inverter_enabled);
        assert_eq!(h.outputs.modulation, modulation);
    }
    assert_eq!(c.state(), OnlineState::Battery);
    assert!(!h.outputs.rectifier_enabled);
    assert_eq!(c.mains_status(), OnlineMains::Missing);
    h.inputs.mains_adc = 450;
    for _ in 0..10_000 {
        advance(&mut c, &mut h, 1);
        assert!(h.outputs.inverter_enabled);
    }
    assert_eq!(c.state(), OnlineState::Online);
    assert!(h.outputs.charger_duty > 0);
}
#[test]
fn switch_off_stops_output_but_mains_can_charge() {
    let (mut c, mut h) = running(true);
    press(&mut c, &mut h);
    assert_eq!(c.state(), OnlineState::Off);
    assert!(!h.outputs.inverter_enabled);
    assert!(h.outputs.rectifier_enabled);
    assert!(h.outputs.charger_duty > 0);
}
#[test]
fn battery_low_recovers_automatically_but_high_is_latched() {
    let (mut c, mut h) = running(false);
    h.inputs.battery_adc = 551;
    until(
        &mut c,
        &mut h,
        OnlineState::Shutdown(OnlineFault::LowBattery),
        205_000,
    );
    h.inputs.battery_adc = 653;
    advance(&mut c, &mut h, 1000);
    assert_eq!(c.state(), OnlineState::Shutdown(OnlineFault::LowBattery));
    h.inputs.battery_adc = 654;
    advance(&mut c, &mut h, 511);
    assert_eq!(c.state(), OnlineState::Shutdown(OnlineFault::LowBattery));
    until(&mut c, &mut h, OnlineState::Battery, 5000);
    h.inputs.battery_adc = 783;
    until(
        &mut c,
        &mut h,
        OnlineState::Shutdown(OnlineFault::HighBattery),
        12800,
    );
    h.inputs.battery_adc = 680;
    advance(&mut c, &mut h, 60_000);
    assert_eq!(c.state(), OnlineState::Shutdown(OnlineFault::HighBattery));
    press(&mut c, &mut h); // off resets latch
    assert_eq!(c.state(), OnlineState::Off);
    press(&mut c, &mut h);
    until(&mut c, &mut h, OnlineState::Battery, 5000);
}
#[test]
fn output_protections_and_overload_latch() {
    for (fault, monitor, load, budget) in [
        (OnlineFault::OutputOvervoltage, 376, 20, 1000),
        (OnlineFault::OutputUndervoltage, 300, 20, 100_000),
        (OnlineFault::Overload, 335, 235, 2000),
    ] {
        let (mut c, mut h) = running(true);
        h.inputs.output_monitor_adc = monitor;
        h.inputs.load_adc = load;
        until(&mut c, &mut h, OnlineState::Shutdown(fault), budget);
        h.inputs = OnlineInputs::default();
        advance(&mut c, &mut h, 70_000);
        assert_eq!(c.state(), OnlineState::Shutdown(fault));
    }
}
#[test]
fn output_collapse_is_active_and_short_pin_is_not() {
    let (mut c, mut h) = running(false);
    h.inputs.short_circuit_pin = true;
    advance(&mut c, &mut h, 13_000);
    assert_eq!(c.state(), OnlineState::Battery);
    h.inputs.output_wave_adc = 19;
    until(
        &mut c,
        &mut h,
        OnlineState::Shutdown(OnlineFault::ShortCircuit),
        12800,
    );
}
#[test]
fn temperature_fault_and_fan_hysteresis() {
    let (mut c, mut h) = running(true);
    h.inputs.temperature_adc = 649;
    advance(&mut c, &mut h, 250_000);
    assert!(h.outputs.fan);
    h.inputs.temperature_adc = 500;
    advance(&mut c, &mut h, 1000);
    assert!(h.outputs.fan);
    h.inputs.temperature_adc = 400;
    advance(&mut c, &mut h, 250_000);
    assert!(!h.outputs.fan);
    h.inputs.temperature_adc = 50;
    advance(&mut c, &mut h, 100);
    assert!(h.outputs.fan);
    h.inputs.temperature_adc = 860;
    h.inputs.load_adc = 235;
    until(
        &mut c,
        &mut h,
        OnlineState::Shutdown(OnlineFault::Overtemperature),
        2000,
    );
    assert!(!h.outputs.rectifier_enabled);
    assert_eq!(h.outputs.charger_duty, 0);
}
#[test]
fn reset_button_returns_to_off_and_scroll_is_independent() {
    let (mut c, mut h) = running(true);
    h.inputs.scroll_button_pressed = true;
    advance(&mut c, &mut h, 10000);
    h.inputs.scroll_button_pressed = false;
    advance(&mut c, &mut h, 2000);
    assert!(h.outputs.scroll_locked);
    assert_eq!(c.state(), OnlineState::Online);
    h.inputs.reset_button_pressed = true;
    advance(&mut c, &mut h, 100_000);
    h.inputs.reset_button_pressed = false;
    advance(&mut c, &mut h, 2000);
    assert_eq!(c.state(), OnlineState::Off);
    assert!(!h.outputs.scroll_locked);
}
#[test]
fn mains_cut_hysteresis_and_recovery() {
    for adc in [304, 560] {
        let (mut c, mut h) = running(true);
        h.inputs.mains_adc = adc;
        advance(&mut c, &mut h, 100);
        assert_eq!(c.state(), OnlineState::Battery);
        h.inputs.mains_adc = 335;
        advance(&mut c, &mut h, 10000);
        assert_eq!(c.state(), OnlineState::Battery);
        h.inputs.mains_adc = 450;
        until(&mut c, &mut h, OnlineState::Online, 10000);
    }
}
struct Policy {
    charge: bool,
    discharge: bool,
}
impl ChargePolicy for Policy {
    fn charge_allowed(&self) -> bool {
        self.charge
    }
    fn discharge_allowed(&self) -> bool {
        self.discharge
    }
    fn max_charge_voltage(&self) -> f32 {
        109.5
    }
    fn max_charge_current(&self) -> f32 {
        20.0
    }
    fn max_discharge_current(&self) -> f32 {
        100.0
    }
}
#[test]
fn bms_permissions_control_independent_power_paths() {
    let (mut c, mut h) = running(true);
    let mut p = Policy {
        charge: false,
        discharge: false,
    };
    c.poll_with_policy(&mut h, &p);
    assert!(h.outputs.inverter_enabled); // mains supplies the DC bus
    assert_eq!(h.outputs.charger_duty, 0);
    h.inputs.mains_adc = 0;
    for _ in 0..1000 {
        c.poll_with_policy(&mut h, &p);
    }
    assert_eq!(
        c.state(),
        OnlineState::Shutdown(OnlineFault::DischargeInhibited)
    );
    p.discharge = true;
    for _ in 0..5000 {
        c.poll_with_policy(&mut h, &p);
    }
    assert_eq!(c.state(), OnlineState::Battery);
}
#[test]
fn profile_validation_and_feature_specification() {
    assert!(OnlineController::SPECIFICATION.has_controller());
    assert_eq!(OnlineController::SPECIFICATION.topology, Topology::Online);
    assert_eq!(
        OnlineController::SPECIFICATION.grid_mode,
        GridMode::GridSupplied
    );
    for (old, new) in [
        ("settle_ticks = 400", "settle_ticks = 0"),
        ("recovery_low_adc = 336", "recovery_low_adc = 560"),
        ("termination_current = 1.0", "termination_current = 30.0"),
        ("fast_high_adc = 783", "fast_high_adc = 700"),
    ] {
        assert!(DEFAULT_ONLINE_TOML.contains(old));
        assert!(OnlineConfig::from_toml(&DEFAULT_ONLINE_TOML.replace(old, new)).is_err());
    }
    let config = OnlineConfig::from_toml(
        &DEFAULT_ONLINE_TOML.replace("settle_ticks = 400", "settle_ticks = 2"),
    )
    .unwrap();
    let mut c = OnlineController::with_config(config);
    let mut h = OnlineMockHardware::default();
    press(&mut c, &mut h);
    assert_eq!(c.state(), OnlineState::SoftStart);
}

#[test]
fn lfp_completion_stops_charging_without_stopping_online_output() {
    use libpower::system::ups::service::battery_charging::ChargeStage;
    let (mut c, mut h) = running(true);
    h.inputs.battery_voltage = 109.3;
    h.inputs.charge_current = 0.8;
    for _ in 0..60_000 {
        advance(&mut c, &mut h, 1);
        assert!(h.outputs.inverter_enabled);
        assert!(h.outputs.rectifier_enabled);
    }
    assert_eq!(c.charger().stage(), ChargeStage::Complete);
    assert_eq!(h.outputs.charger_duty, 0);
    assert_eq!(c.state(), OnlineState::Online);
}

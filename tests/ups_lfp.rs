use libpower::system::bms::service::charge_policy::ChargePolicy;
use libpower::system::ups::service::battery_charging::{ChargeInput, ChargeStage, Charger};
use libpower::system::ups::{
    Config, Controller, DEFAULT_CONFIG_TOML, Inputs, PowerState, PwmCommand,
};

#[derive(Clone, Copy)]
struct Bms {
    voltage: f32,
    current: f32,
    allowed: bool,
}
impl Default for Bms {
    fn default() -> Self {
        Self {
            voltage: 109.5,
            current: 20.0,
            allowed: true,
        }
    }
}
impl ChargePolicy for Bms {
    fn max_charge_voltage(&self) -> f32 {
        self.voltage
    }
    fn max_charge_current(&self) -> f32 {
        self.current
    }
    fn max_discharge_current(&self) -> f32 {
        150.0
    }
    fn charge_allowed(&self) -> bool {
        self.allowed
    }
    fn discharge_allowed(&self) -> bool {
        true
    }
}
fn input() -> ChargeInput {
    ChargeInput {
        enabled: true,
        battery_voltage: 100.0,
        charge_current: 5.0,
        mains_decivolts: 2300,
        overtemperature: false,
    }
}
fn run(c: &mut Charger, i: ChargeInput, p: &Bms, samples: usize) {
    for _ in 0..samples {
        c.update(i, p);
    }
}
fn ready() -> (Charger, ChargeInput, Bms) {
    let mut c = Charger::default();
    let i = input();
    let p = Bms::default();
    run(&mut c, i, &p, 300);
    assert_eq!(c.stage(), ChargeStage::ConstantCurrent);
    assert!(c.duty() > 0);
    (c, i, p)
}
#[test]
fn cc_cv_termination_and_qualified_restart_without_float() {
    let (mut c, mut i, p) = ready();
    i.battery_voltage = 109.3;
    c.update(i, &p);
    assert_eq!(c.stage(), ChargeStage::ConstantVoltage);
    i.charge_current = 0.8;
    run(&mut c, i, &p, 299);
    assert!(!c.fully_charged());
    c.update(i, &p);
    assert_eq!(c.stage(), ChargeStage::Complete);
    assert_eq!(c.duty(), 0);
    assert_eq!(c.current_reference(), 0.0);
    run(&mut c, i, &p, 1000);
    assert_eq!(c.stage(), ChargeStage::Complete);
    i.battery_voltage = 103.5;
    run(&mut c, i, &p, 300);
    assert!(c.fully_charged());
    i.battery_voltage = 103.4;
    run(&mut c, i, &p, 299);
    assert!(c.fully_charged());
    c.update(i, &p);
    assert_eq!(c.stage(), ChargeStage::ConstantCurrent);
}
#[test]
fn interrupted_taper_and_derating_do_not_report_full() {
    let (mut c, mut i, mut p) = ready();
    i.battery_voltage = 109.3;
    i.charge_current = 0.8;
    run(&mut c, i, &p, 299);
    i.charge_current = 2.0;
    c.update(i, &p);
    i.charge_current = 0.8;
    c.update(i, &p);
    assert!(!c.fully_charged());
    p.current = 0.5;
    i.charge_current = 0.4;
    run(&mut c, i, &p, 400);
    assert!(!c.fully_charged());
    assert!(c.current_reference() <= 0.5);
    p.current = 20.0;
    i.overtemperature = true;
    run(&mut c, i, &p, 400);
    assert!(!c.fully_charged());
    assert!(c.duty() <= 25);
}
#[test]
fn limits_and_revoked_permission_cut_output_immediately() {
    let (mut c, i, mut p) = ready();
    p.current = 3.0;
    c.enforce_policy(&p);
    assert_eq!(c.duty(), 0);
    assert!(c.current_reference() <= 3.0);
    c.update(i, &p); // measured current exceeds BMS cap
    assert_eq!(c.duty(), 0);
    p.voltage = 99.0;
    c.update(i, &p);
    assert_eq!(c.duty(), 0);
    p.allowed = false;
    c.enforce_policy(&p);
    assert_eq!(c.stage(), ChargeStage::Disabled);
    assert_eq!(c.current_reference(), 0.0);
}
#[test]
fn invalid_limits_and_measurements_inhibit() {
    for value in [f32::NAN, f32::INFINITY, -1.0, 0.0] {
        let (mut c, i, mut p) = ready();
        p.voltage = value;
        c.update(i, &p);
        assert_eq!(c.duty(), 0);
        p = Bms::default();
        p.current = value;
        c.update(i, &p);
        assert_eq!(c.duty(), 0);
    }
    for value in [f32::NAN, f32::INFINITY, -1.0] {
        let (mut c, mut i, p) = ready();
        i.charge_current = value;
        c.update(i, &p);
        assert_eq!(c.stage(), ChargeStage::Disabled);
        i = input();
        i.battery_voltage = value;
        c.update(i, &p);
        assert_eq!(c.duty(), 0);
    }
}
#[test]
fn custom_timeout_latches_and_reset_preserves_settings() {
    let source = DEFAULT_CONFIG_TOML.replace("timeout_samples = 1440000", "timeout_samples = 3");
    let config = Config::from_toml(&source).unwrap();
    let mut c = Charger::with_config(&config);
    let p = Bms::default();
    run(&mut c, input(), &p, 3);
    assert_eq!(c.stage(), ChargeStage::TimedOut);
    run(&mut c, input(), &p, 10);
    assert_eq!(c.duty(), 0);
    c.reset();
    run(&mut c, input(), &p, 3);
    assert_eq!(c.stage(), ChargeStage::TimedOut);
    c.update(
        ChargeInput {
            enabled: false,
            ..input()
        },
        &p,
    );
    assert_eq!(c.stage(), ChargeStage::Disabled);
}
#[test]
fn supervisor_checks_permission_between_charging_slots() {
    let mut c = Controller::new();
    let i = Inputs {
        mains_present: true,
        ..Inputs::default()
    };
    let mut p = Bms::default();
    for _ in 0..500_000 {
        c.tick_with_policy(i, &p);
        if matches!(c.outputs().pwm, PwmCommand::Charger { .. }) {
            break;
        }
    }
    assert_eq!(c.state(), PowerState::Mains);
    assert!(matches!(c.outputs().pwm, PwmCommand::Charger { .. }));
    p.allowed = false;
    c.tick_with_policy(i, &p); // very next tick, not next 10 ms service
    assert_eq!(c.outputs().pwm, PwmCommand::Disabled);
    assert_eq!(c.charger().stage(), ChargeStage::Disabled);
}
#[test]
fn lead_acid_settings_and_invalid_lfp_profiles_are_rejected() {
    for suffix in [
        "\nfloat_adc = 787",
        "\nbulk_nc = 808",
        "\nabsorption_samples = 100",
    ] {
        assert!(Config::from_toml(&(DEFAULT_CONFIG_TOML.to_owned() + suffix)).is_err());
    }
    for (old, new) in [
        ("max_charge_voltage = 109.5", "max_charge_voltage = nan"),
        ("termination_current = 1.0", "termination_current = 20.0"),
        ("restart_drop = 6.0", "restart_drop = 0.1"),
    ] {
        assert!(Config::from_toml(&DEFAULT_CONFIG_TOML.replace(old, new)).is_err());
    }
}

use libpower::system::ups::{
    Config, ConfigError, Controller, DEFAULT_CONFIG_TOML, Inputs, PowerState, PwmCommand,
};

#[test]
fn custom_toml_changes_transfer_timing_and_modulation() {
    let source = DEFAULT_CONFIG_TOML
        .replace("switch_samples = 16", "switch_samples = 1")
        .replace("inverter_relay_ticks = 4", "inverter_relay_ticks = 2")
        .replace("ups_settle_ticks = 30", "ups_settle_ticks = 5")
        .replace("initial = 210", "initial = 220");
    let mut c = Controller::with_config(Config::from_toml(&source).unwrap());
    let i = Inputs {
        switch_on: true,
        ..Inputs::default()
    };
    for _ in 0..96 {
        c.tick(i);
    }
    assert_eq!(c.state(), PowerState::ToInverter);
    c.tick(i);
    assert!(c.outputs().inverter_relays);
    assert_eq!(c.outputs().pwm, PwmCommand::Disabled);
    for _ in 0..4 {
        c.tick(i);
    }
    assert_eq!(c.state(), PowerState::ToInverter);
    c.tick(i);
    assert_eq!(c.state(), PowerState::SoftStart);
    assert_eq!(c.outputs().pwm, PwmCommand::Inverter { modulation: 220 });
}

#[test]
fn malformed_incomplete_and_unknown_settings_are_rejected() {
    for source in [
        String::from("not toml"),
        DEFAULT_CONFIG_TOML.replace("switch_samples = 16", "switch_samples = -1"),
        DEFAULT_CONFIG_TOML.replace("switch_samples = 16", "switch_sample = 16"),
        DEFAULT_CONFIG_TOML.replace("switch_samples = 16", ""),
        DEFAULT_CONFIG_TOML.replace("switch_samples = 16", "switch_samples = 65536"),
        DEFAULT_CONFIG_TOML.replace(
            "mains_thresholds = [1800, 2100, 2300, 2500, 2600, 2700]",
            "mains_thresholds = [1800]",
        ),
    ] {
        assert!(matches!(
            Config::from_toml(&source),
            Err(ConfigError::Parse(_))
        ));
    }
}

#[test]
fn unsafe_threshold_order_and_zero_counters_are_rejected() {
    for (old, new) in [
        ("switch_samples = 16", "switch_samples = 0"),
        ("mains_relay_ticks = 14", "mains_relay_ticks = 33"),
        ("termination_samples = 300", "termination_samples = 0"),
        (
            "recovery_voltage = [255, 464]",
            "recovery_voltage = [464, 255]",
        ),
        ("fast_low_adc = 600", "fast_low_adc = 650"),
        ("shutdown_adc = 269", "shutdown_adc = 295"),
        ("max_charge_current = 20.0", "max_charge_current = 0.5"),
        (
            "mains_thresholds = [1800, 2100, 2300, 2500, 2600, 2700]",
            "mains_thresholds = [2100, 1800, 2300, 2500, 2600, 2700]",
        ),
    ] {
        assert!(DEFAULT_CONFIG_TOML.contains(old));
        let source = DEFAULT_CONFIG_TOML.replace(old, new);
        assert!(
            matches!(Config::from_toml(&source), Err(ConfigError::Invalid(_))),
            "accepted {new}"
        );
    }
}

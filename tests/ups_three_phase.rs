#![cfg(all(
    feature = "ups-input-3ph",
    feature = "ups-output-3ph",
    any(
        all(feature = "ups-offline", feature = "ups-off-grid"),
        all(feature = "ups-online", feature = "ups-grid-supplied")
    )
))]
use libpower::system::bms::service::charge_policy::ChargePolicy;
use libpower::system::ups::*;
fn profiles() -> Vec<(bool, ThreePhaseConfig)> {
    let mut v = Vec::new();
    #[cfg(all(feature = "ups-offline", feature = "ups-off-grid"))]
    v.push((false, ThreePhaseConfig::offline()));
    #[cfg(all(feature = "ups-online", feature = "ups-grid-supplied"))]
    v.push((true, ThreePhaseConfig::online()));
    v
}
fn input() -> ThreePhaseInputs {
    ThreePhaseInputs {
        switch_on: true,
        output: [1083; 3],
        current: [1000; 3],
        battery_adc: 400,
        temperature_adc: 800,
        battery_voltage: 380.0,
        mains_decivolts: 2300,
        ..Default::default()
    }
}
fn advance(
    c: &mut ThreePhaseController,
    i: ThreePhaseInputs,
    p: &impl ChargePolicy,
    n: usize,
) -> ThreePhaseOutputs {
    let mut out = c.outputs();
    for _ in 0..n {
        out = c.tick(i, p);
        assert!(!(out.inverter_enabled && out.bypass_closed));
    }
    out
}
fn running(config: ThreePhaseConfig) -> ThreePhaseController {
    let mut c = ThreePhaseController::new(config);
    advance(&mut c, input(), config.charging(), 150_000);
    assert_eq!(c.state(), ThreePhaseState::Inverter);
    c
}
#[test]
fn startup_delays_and_independent_phase_regulation() {
    for (_, config) in profiles() {
        assert!(config.specification().has_controller());
        let mut c = ThreePhaseController::new(config);
        let p = config.charging();
        assert_eq!(
            advance(&mut c, input(), p, 119_999).state,
            ThreePhaseState::Initializing
        );
        let mut c = running(config);
        let before = c.outputs().modulation;
        let mut i = input();
        i.output = [1000, 1083, 1200];
        let out = advance(&mut c, i, p, 120);
        assert!(out.modulation[0] > before[0]);
        assert_eq!(out.modulation[1], before[1]);
        assert!(out.modulation[2] < before[2]);
        assert_eq!(
            (out.phase_samples[1] + 120 - out.phase_samples[0]) % 120,
            40
        );
        assert_eq!(
            (out.phase_samples[2] + 120 - out.phase_samples[0]) % 120,
            80
        );
    }
}
#[test]
fn grid_loss_and_recovery_follow_topology_on_each_phase() {
    for (online, config) in profiles() {
        for phase in 0..3 {
            let p = config.charging();
            let mut c = ThreePhaseController::new(config);
            let mut i = input();
            i.mains = [1085; 3];
            let out = advance(&mut c, i, p, 200_000);
            assert_eq!(
                out.state,
                if online {
                    ThreePhaseState::Inverter
                } else {
                    ThreePhaseState::Mains
                }
            );
            i.mains[phase] = 0;
            let out = advance(&mut c, i, p, 40_000);
            assert!(out.inverter_enabled);
            assert!(!out.rectifier_enabled);
            assert!(!out.charger_enabled);
            assert_eq!(
                out.mains_low_phase,
                Some([Phase::R, Phase::Y, Phase::B][phase])
            );
            i.mains = [1085; 3];
            for _ in 0..50_000 {
                let out = c.tick(i, p);
                if online {
                    assert!(out.inverter_enabled);
                    assert!(!out.bypass_closed);
                }
                assert!(!(out.bypass_closed && out.inverter_enabled));
            }
            assert_eq!(
                c.state(),
                if online {
                    ThreePhaseState::Inverter
                } else {
                    ThreePhaseState::Mains
                }
            );
        }
    }
}
#[test]
fn every_output_phase_can_trip_and_fault_latches() {
    for (_, config) in profiles() {
        for phase in 0..3 {
            for voltage in [0, 500, 1600] {
                let mut c = running(config);
                let mut i = input();
                i.output[phase] = voltage;
                let out = advance(&mut c, i, config.charging(), 7_000);
                let phase = [Phase::R, Phase::Y, Phase::B][phase];
                assert_eq!(
                    out.fault,
                    Some(match voltage {
                        0 => ThreePhaseFault::ShortCircuit(phase),
                        500 => ThreePhaseFault::OutputLow(phase),
                        _ => ThreePhaseFault::OutputHigh(phase),
                    })
                );
                assert!(!advance(&mut c, input(), config.charging(), 1_000).inverter_enabled);
                i = input();
                i.switch_on = false;
                advance(&mut c, i, config.charging(), 500);
                assert_eq!(c.fault(), None);
            }
        }
    }
}
#[test]
fn overload_warning_then_timed_fault_and_recovery() {
    for (online, config) in profiles() {
        let mut c = running(config);
        let mut i = input();
        i.current[1] = if online { 15000 } else { 30000 };
        let out = advance(&mut c, i, config.charging(), 12_120);
        assert!(out.overload_warning);
        assert!(out.inverter_enabled);
        assert_eq!(
            advance(&mut c, i, config.charging(), 6_000).fault,
            Some(ThreePhaseFault::Overload(Phase::Y))
        );
        let mut c = running(config);
        advance(&mut c, i, config.charging(), 12_120);
        assert!(!advance(&mut c, input(), config.charging(), 12_120).overload_warning);
    }
}
#[test]
fn battery_low_auto_recovers_only_online_and_high_latches() {
    for (online, config) in profiles() {
        let p = config.charging();
        let mut c = running(config);
        let mut i = input();
        i.battery_adc = 330;
        assert_eq!(
            advance(&mut c, i, p, 12_120).fault,
            Some(ThreePhaseFault::BatteryLow)
        );
        let out = advance(&mut c, input(), p, 40_000);
        assert_eq!(out.inverter_enabled, online);
        let mut c = running(config);
        i.battery_adc = 480;
        assert_eq!(
            advance(&mut c, i, p, 12_120).fault,
            Some(ThreePhaseFault::BatteryHigh)
        );
        assert_eq!(
            advance(&mut c, input(), p, 40_000).fault,
            Some(ThreePhaseFault::BatteryHigh)
        );
    }
}
#[test]
fn thermal_shutdown_and_optional_no_load_shutdown() {
    for (_, config) in profiles() {
        let mut c = running(config);
        let mut i = input();
        i.temperature_adc = 100;
        assert_eq!(
            advance(&mut c, i, config.charging(), 31_000).fault,
            Some(ThreePhaseFault::Overtemperature)
        );
        let mut c = running(config);
        i = input();
        i.current = [0; 3];
        assert!(advance(&mut c, i, config.charging(), 730_000).inverter_enabled);
        i.no_load_shutdown = true;
        assert_eq!(
            advance(&mut c, i, config.charging(), 720_120).fault,
            Some(ThreePhaseFault::NoLoad)
        );
    }
}
struct Policy {
    charge: bool,
    discharge: bool,
}
impl ChargePolicy for Policy {
    fn max_charge_voltage(&self) -> f32 {
        408.8
    }
    fn max_charge_current(&self) -> f32 {
        20.0
    }
    fn max_discharge_current(&self) -> f32 {
        150.0
    }
    fn charge_allowed(&self) -> bool {
        self.charge
    }
    fn discharge_allowed(&self) -> bool {
        self.discharge
    }
}
#[test]
fn policy_vetoes_and_hardware_trip_are_immediate() {
    for (_, config) in profiles() {
        let mut c = running(config);
        let out = c.tick(
            input(),
            &Policy {
                charge: true,
                discharge: false,
            },
        );
        assert_eq!(out.fault, Some(ThreePhaseFault::DischargeDenied));
        assert!(!out.inverter_enabled);
        let mut c = running(config);
        let mut h = ThreePhaseMockHardware {
            inputs: input(),
            ..Default::default()
        };
        h.inputs.hardware_trip = true;
        c.run_tick(&mut h, config.charging());
        assert_eq!(
            h.outputs.unwrap().fault,
            Some(ThreePhaseFault::HardwareTrip)
        );
        assert_eq!(h.ticks, 1);
        h.inputs.switch_on = false;
        for _ in 0..500 {
            c.run_tick(&mut h, config.charging());
        }
        assert_eq!(c.fault(), Some(ThreePhaseFault::HardwareTrip));
    }
}
#[test]
fn charging_and_dc_bus_protection_do_not_interrupt_online_output() {
    for (_, config) in profiles() {
        let mut c = ThreePhaseController::new(config);
        let mut i = input();
        i.mains = [1085; 3];
        let p = config.charging();
        assert!(advance(&mut c, i, p, 220_000).charger_enabled);
        let out = c.tick(
            i,
            &Policy {
                charge: false,
                discharge: true,
            },
        );
        assert_eq!(out.charger_duty, 0);
        advance(&mut c, i, p, 1_000);
        i.battery_adc = 520;
        assert!(!advance(&mut c, i, p, 6).charger_enabled);
        i.battery_adc = 400;
        assert!(advance(&mut c, i, p, 13_000).charger_enabled);
    }
}
#[test]
fn reset_and_release_cancel_pending_start() {
    for (_, config) in profiles() {
        let mut c = ThreePhaseController::new(config);
        let mut i = input();
        advance(&mut c, i, config.charging(), 121_000);
        assert_eq!(c.state(), ThreePhaseState::TransferToInverter);
        i.switch_on = false;
        assert!(!c.tick(i, config.charging()).inverter_enabled);
        assert_eq!(c.state(), ThreePhaseState::Off);
        let mut c = running(config);
        i = input();
        i.reset = true;
        assert_eq!(
            c.tick(i, config.charging()).state,
            ThreePhaseState::Initializing
        );
    }
}
#[test]
fn invalid_toml_is_rejected() {
    #[cfg(all(feature = "ups-offline", feature = "ups-off-grid"))]
    {
        let s = include_str!("../src/system/ups/params/offline_3ph_3ph_off_grid.toml");
        for bad in [
            s.replace("startup_frames = 1000", "startup_frames = 0"),
            s.replace("mains_band = 40", "mains_band = 65535"),
            s.replace("ramp_limit = 920", "ramp_limit = 65535"),
            format!("unknown = 1\n{s}"),
        ] {
            assert!(ThreePhaseConfig::offline_from_toml(&bad).is_err());
        }
    }
    #[cfg(all(feature = "ups-online", feature = "ups-grid-supplied"))]
    {
        let s = include_str!("../src/system/ups/params/online_3ph_3ph_grid_supplied.toml");
        assert!(
            ThreePhaseConfig::online_from_toml(
                &s.replace("mains_ticks = 4000", "mains_ticks = 10")
            )
            .is_err()
        );
    }
}

#[test]
fn off_switch_allows_charging_and_grid_hysteresis_rejects_chatter() {
    for (online, config) in profiles() {
        let mut c = ThreePhaseController::new(config);
        let mut i = input();
        i.switch_on = false;
        i.mains = [1085; 3];
        let p = config.charging();
        let out = advance(&mut c, i, p, 220_000);
        assert!(out.charger_enabled);
        assert!(!out.inverter_enabled);
        assert_eq!(out.bypass_closed, !online);
        i.mains[2] = 1500;
        let out = advance(&mut c, i, p, 25_000);
        assert!(!out.mains_healthy);
        assert_eq!(out.mains_high_phase, Some(Phase::B));
        i.mains[2] = 1370; // below cut, above recovery
        assert!(!advance(&mut c, i, p, 50_000).mains_healthy);
        i.mains[2] = 1085;
        assert!(advance(&mut c, i, p, 50_000).mains_healthy);
    }
}

#[test]
fn transfer_to_mains_has_break_before_make_delay() {
    for (online, config) in profiles() {
        if online {
            continue;
        }
        let mut c = running(config);
        let mut i = input();
        i.mains = [1085; 3];
        for _ in 0..20_000 {
            c.tick(i, config.charging());
            if c.state() == ThreePhaseState::TransferToMains {
                break;
            }
        }
        assert_eq!(c.state(), ThreePhaseState::TransferToMains);
        assert!(c.outputs().inverter_enabled);
        assert!(!c.outputs().bypass_closed);
        let out = advance(&mut c, i, config.charging(), 50);
        assert!(!out.inverter_enabled && !out.bypass_closed);
        let out = advance(&mut c, i, config.charging(), 3950);
        assert!(out.bypass_closed && !out.inverter_enabled);
    }
}

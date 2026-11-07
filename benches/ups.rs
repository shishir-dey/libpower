use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use libpower::system::ups::service::battery_charging::{ChargeInput, ChargeStage, Charger};
use libpower::system::ups::*;
use std::hint::black_box;

fn running(mains: bool) -> (Controller, Inputs) {
    let mut c = Controller::new();
    let i = Inputs {
        switch_on: true,
        mains_present: mains,
        ..Inputs::default()
    };
    let target = if mains {
        PowerState::Mains
    } else {
        PowerState::Inverter
    };
    for _ in 0..500_000 {
        c.tick(i);
        if c.state() == target {
            return (c, i);
        }
    }
    panic!("controller did not reach benchmark precondition");
}
fn benches(c: &mut Criterion) {
    for (name, mains) in [
        ("inverter_100_ticks", false),
        ("mains_charging_100_ticks", true),
    ] {
        let (ready, input) = running(mains);
        c.bench_function(name, |b| {
            b.iter_batched(
                || ready.clone(),
                |mut controller| {
                    for _ in 0..100 {
                        black_box(controller.tick(black_box(input)));
                    }
                },
                BatchSize::SmallInput,
            )
        });
    }
    let config = Config::default();
    let policy = config.charging();
    let mut charger = Charger::with_config(&config);
    let cc = ChargeInput {
        enabled: true,
        battery_voltage: 100.0,
        charge_current: 5.0,
        mains_decivolts: 2300,
        overtemperature: false,
    };
    for _ in 0..300 {
        charger.update(cc, policy);
    }
    let cv = ChargeInput {
        battery_voltage: 109.3,
        charge_current: 0.8,
        ..cc
    };
    c.bench_function("lfp_cv_termination", |b| {
        b.iter_batched(
            || charger.clone(),
            |mut charger| {
                for _ in 0..300 {
                    charger.update(black_box(cv), black_box(policy));
                }
                assert_eq!(charger.stage(), ChargeStage::Complete);
                black_box(charger.duty());
            },
            BatchSize::SmallInput,
        )
    });
    let (ready, input) = running(true);
    c.bench_function("mains_loss_to_inverter", |b| {
        b.iter_batched(
            || {
                (
                    ready.clone(),
                    Inputs {
                        mains_present: false,
                        ..input
                    },
                )
            },
            |(mut controller, input)| {
                for _ in 0..2200 {
                    black_box(controller.tick(black_box(input)));
                }
                assert_eq!(controller.state(), PowerState::Inverter);
            },
            BatchSize::SmallInput,
        )
    });
    let (ready, input) = running(false);
    c.bench_function("short_circuit_shutdown", |b| {
        b.iter_batched(
            || {
                (
                    ready.clone(),
                    Inputs {
                        output_adc: 0,
                        ..input
                    },
                )
            },
            |(mut controller, input)| {
                for _ in 0..12800 {
                    black_box(controller.tick(black_box(input)));
                }
                assert_eq!(
                    controller.state(),
                    PowerState::Shutdown(Fault::ShortCircuit)
                );
            },
            BatchSize::SmallInput,
        )
    });
}
criterion_group!(benches_group, benches);
criterion_main!(benches_group);

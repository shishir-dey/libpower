use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use libpower::system::ups::*;
use std::hint::black_box;
fn ready() -> (OnlineController, OnlineInputs) {
    let mut c = OnlineController::new();
    let mut i = OnlineInputs {
        power_button_pressed: true,
        ..OnlineInputs::default()
    };
    for _ in 0..10000 {
        c.tick(i);
    }
    i.power_button_pressed = false;
    for _ in 0..7000 {
        c.tick(i);
    }
    assert_eq!(c.state(), OnlineState::Online);
    (c, i)
}
fn benches(c: &mut Criterion) {
    let (ready, input) = ready();
    for (name, ticks, input) in [
        ("online_service_frame", 100, input),
        (
            "online_mains_loss",
            1000,
            OnlineInputs {
                mains_adc: 0,
                ..input
            },
        ),
        (
            "online_output_collapse",
            12800,
            OnlineInputs {
                output_wave_adc: 0,
                ..input
            },
        ),
    ] {
        c.bench_function(name, |b| {
            b.iter_batched(
                || ready.clone(),
                |mut controller| {
                    for _ in 0..ticks {
                        black_box(controller.tick(black_box(input)));
                    }
                    if input.output_wave_adc == 0 {
                        assert_eq!(
                            controller.state(),
                            OnlineState::Shutdown(OnlineFault::ShortCircuit)
                        );
                    } else if input.mains_adc == 0 {
                        assert_eq!(controller.state(), OnlineState::Battery);
                        assert!(controller.outputs().inverter_enabled);
                    }
                },
                BatchSize::SmallInput,
            )
        });
    }
}
criterion_group!(online, benches);
criterion_main!(online);

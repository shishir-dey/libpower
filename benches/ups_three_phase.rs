#[cfg(all(
    feature = "ups-input-3ph",
    feature = "ups-output-3ph",
    any(
        all(feature = "ups-offline", feature = "ups-off-grid"),
        all(feature = "ups-online", feature = "ups-grid-supplied")
    )
))]
fn main() {
    use criterion::{Criterion, black_box};
    use libpower::system::ups::*;
    let mut criterion = Criterion::default().configure_from_args();
    let mut profiles = Vec::new();
    #[cfg(all(feature = "ups-offline", feature = "ups-off-grid"))]
    profiles.push(("offline", ThreePhaseConfig::offline()));
    #[cfg(all(feature = "ups-online", feature = "ups-grid-supplied"))]
    profiles.push(("online", ThreePhaseConfig::online()));
    for (name, config) in profiles {
        let policy = *config.charging();
        let input = ThreePhaseInputs {
            switch_on: true,
            output: [1083; 3],
            current: [1000; 3],
            battery_adc: 400,
            temperature_adc: 800,
            battery_voltage: 380.0,
            mains_decivolts: 2300,
            ..Default::default()
        };
        let mut controller = ThreePhaseController::new(config);
        for _ in 0..200_000 {
            controller.tick(input, &policy);
        }
        assert_eq!(controller.state(), ThreePhaseState::Inverter);
        criterion.bench_function(&format!("three_phase/{name}/running_frame"), |b| {
            b.iter(|| {
                for _ in 0..120 {
                    black_box(controller.tick(black_box(input), black_box(&policy)));
                }
            })
        });
        criterion.bench_function(&format!("three_phase/{name}/cold_start"), |b| {
            b.iter(|| {
                let mut controller = ThreePhaseController::new(config);
                for _ in 0..150_000 {
                    black_box(controller.tick(black_box(input), black_box(&policy)));
                }
            })
        });
    }
    criterion.final_summary();
}
#[cfg(not(all(
    feature = "ups-input-3ph",
    feature = "ups-output-3ph",
    any(
        all(feature = "ups-offline", feature = "ups-off-grid"),
        all(feature = "ups-online", feature = "ups-grid-supplied")
    )
)))]
fn main() {}

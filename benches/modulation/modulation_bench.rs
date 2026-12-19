extern crate test; // Import the built-in test crate for benchmarks

use libpower::modulation::modulation::*;
use test::Bencher;
use uom::si::electric_potential::volt;
use uom::si::f32::ElectricPotential; // Import ElectricPotential from the uom crate for benchmarking

#[bench]
fn flat60_benchmark(b: &mut Bencher) {
    // Initialize test voltages
    let v_bus = ElectricPotential::new::<volt>(12.0);
    let v_phases = [
        ElectricPotential::new::<volt>(1.0),
        ElectricPotential::new::<volt>(-5.0),
        ElectricPotential::new::<volt>(3.0),
    ];

    // Benchmark the `update` method
    b.iter(|| flat60(v_bus, v_phases));
}

#[bench]
fn center_benchmark(b: &mut Bencher) {
    // Initialize test voltages
    let v_bus = ElectricPotential::new::<volt>(12.0);
    let v_phases = [
        ElectricPotential::new::<volt>(1.0),
        ElectricPotential::new::<volt>(-5.0),
        ElectricPotential::new::<volt>(3.0),
    ];

    // Benchmark the `update` method
    b.iter(|| center(v_bus, v_phases));
}

#[bench]
fn flat120_benchmark(b: &mut Bencher) {
    // Initialize test voltages
    let v_phases = [
        ElectricPotential::new::<volt>(1.0),
        ElectricPotential::new::<volt>(-5.0),
        ElectricPotential::new::<volt>(3.0),
    ];

    // Benchmark the `update` method
    b.iter(|| flat120(v_phases));
}

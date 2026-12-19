extern crate uom;

#[cfg(test)]
mod tests {
    mod modulation {
        use assert_float_eq::*;
        use libpower::modulation::modulation;
        use uom::si::electric_potential::volt;
        use uom::si::f32::ElectricPotential;

        #[test]
        fn center() {
            let v_bus = ElectricPotential::new::<volt>(12.);
            let v_phases = [
                ElectricPotential::new::<volt>(1.),
                ElectricPotential::new::<volt>(2.),
                ElectricPotential::new::<volt>(-3.),
            ];

            let res = modulation::center(v_bus, v_phases);

            assert_float_absolute_eq!(res[0].get::<volt>(), 7., 1e-6);
            assert_float_absolute_eq!(res[1].get::<volt>(), 8., 1e-6);
            assert_float_absolute_eq!(res[2].get::<volt>(), 3., 1e-6);
        }

        #[test]
        fn flat120() {
            let v_phases = [
                ElectricPotential::new::<volt>(1.),
                ElectricPotential::new::<volt>(-5.),
                ElectricPotential::new::<volt>(3.),
            ];

            let res = modulation::flat120(v_phases);

            assert_float_absolute_eq!(res[0].get::<volt>(), 6., 1e-6);
            assert_float_absolute_eq!(res[1].get::<volt>(), 0., 1e-6);
            assert_float_absolute_eq!(res[2].get::<volt>(), 8., 1e-6);
        }

        #[test]
        fn flat60() {
            let v_bus = ElectricPotential::new::<volt>(12.);

            // negative dominant voltage
            let v_phases = [
                ElectricPotential::new::<volt>(1.),
                ElectricPotential::new::<volt>(-5.),
                ElectricPotential::new::<volt>(3.),
            ];

            let res = modulation::flat60(v_bus, v_phases);

            assert_float_absolute_eq!(res[0].get::<volt>(), 6., 1e-6);
            assert_float_absolute_eq!(res[1].get::<volt>(), 0., 1e-6);
            assert_float_absolute_eq!(res[2].get::<volt>(), 8., 1e-6);

            // positive dominant voltage
            let v_phases = [
                ElectricPotential::new::<volt>(1.),
                ElectricPotential::new::<volt>(5.),
                ElectricPotential::new::<volt>(3.),
            ];

            let res = modulation::flat60(v_bus, v_phases);

            assert_float_absolute_eq!(res[0].get::<volt>(), 8., 1e-6);
            assert_float_absolute_eq!(res[1].get::<volt>(), 12., 1e-6);
            assert_float_absolute_eq!(res[2].get::<volt>(), 10., 1e-6);
        }
    }
}

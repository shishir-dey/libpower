extern crate uom;

#[cfg(test)]
mod tests {
    mod perturb_and_observe_tests {
        use libpower::mppt::perturb_and_observe::MPPT;
        use uom::si::electric_current::ampere;
        use uom::si::electric_potential::volt;
        use uom::si::f32::{ElectricCurrent, ElectricPotential, Power};
        use uom::si::power::watt;

        #[test]
        fn test_new_mppt_initialization() {
            let mppt = MPPT::new();
            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(0.0));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(0.0));
            assert_eq!(mppt.get_pv_power(), Power::new::<watt>(0.0));
            assert_eq!(mppt.get_mppt_v_out(), ElectricPotential::new::<volt>(0.0));
        }

        #[test]
        fn test_first_calculation() {
            let mut mppt = MPPT::new();
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.0),
                ElectricPotential::new::<volt>(2.0),
            );

            // First calculation should store and return the values immediately
            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(1.0));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(2.0));
            assert_eq!(mppt.get_pv_power(), Power::new::<watt>(2.0));
        }

        #[test]
        fn test_power_increase_voltage_increase() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.0),
                ElectricPotential::new::<volt>(10.0),
            );

            // Second call with increased voltage and power
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.5),
                ElectricPotential::new::<volt>(12.0),
            );

            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(1.5));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(12.0));
            assert_eq!(mppt.get_pv_power(), Power::new::<watt>(18.0));
        }

        #[test]
        fn test_power_increase_voltage_decrease() {
            let mut mppt = MPPT::new();
            // Initial call to set previous values
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.0),
                ElectricPotential::new::<volt>(10.0),
            );

            // Second call with decreased voltage but increased power
            mppt.calculate(
                ElectricCurrent::new::<ampere>(2.0),
                ElectricPotential::new::<volt>(8.0),
            );

            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(2.0));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(8.0));
            assert_eq!(mppt.get_pv_power(), Power::new::<watt>(16.0));
        }
    }

    mod incremental_conductance_tests {
        use libpower::mppt::incremental_conductance::MPPT;
        use uom::si::electric_current::ampere;
        use uom::si::electric_potential::volt;
        use uom::si::f32::{ElectricCurrent, ElectricPotential};

        #[test]
        fn test_new_mppt_initialization() {
            let mppt = MPPT::new();
            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(0.0));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(0.0));
            assert_eq!(mppt.get_mppt_v_out(), ElectricPotential::new::<volt>(0.0));
        }

        #[test]
        fn test_first_calculation() {
            let mut mppt = MPPT::new();
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.0),
                ElectricPotential::new::<volt>(2.0),
            );

            // First calculation should store and return the values immediately
            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(1.0));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(2.0));
        }

        #[test]
        fn test_positive_delta_v_positive_delta_i() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.0),
                ElectricPotential::new::<volt>(10.0),
            );

            // Second call with increased voltage and current
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.5),
                ElectricPotential::new::<volt>(12.0),
            );

            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(1.5));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(12.0));
        }

        #[test]
        fn test_positive_delta_v_negative_delta_i() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(
                ElectricCurrent::new::<ampere>(2.0),
                ElectricPotential::new::<volt>(10.0),
            );

            // Second call with increased voltage but decreased current
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.5),
                ElectricPotential::new::<volt>(12.0),
            );

            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(1.5));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(12.0));
        }

        #[test]
        fn test_negative_delta_v_positive_delta_i() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.0),
                ElectricPotential::new::<volt>(12.0),
            );

            // Second call with decreased voltage but increased current
            mppt.calculate(
                ElectricCurrent::new::<ampere>(1.5),
                ElectricPotential::new::<volt>(10.0),
            );

            assert_eq!(mppt.get_pv_i(), ElectricCurrent::new::<ampere>(1.5));
            assert_eq!(mppt.get_pv_v(), ElectricPotential::new::<volt>(10.0));
        }
    }
}

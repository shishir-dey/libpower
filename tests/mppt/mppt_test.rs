#[cfg(test)]
mod tests {
    mod perturb_and_observe_tests {
        use libpower::mppt::perturb_and_observe::MPPT;

        #[test]
        fn test_new_mppt_initialization() {
            let mppt = MPPT::new();
            assert_eq!(mppt.get_pv_i(), 0.0 * ampere);
            assert_eq!(mppt.get_pv_v(), 0.0 * volt);
            assert_eq!(mppt.get_pv_power(), 0.0 * watt);
            assert_eq!(mppt.get_mppt_v_out(), 0.0 * volt);
        }

        #[test]
        fn test_first_calculation() {
            let mut mppt = MPPT::new();
            mppt.calculate(1.0 * ampere, 2.0 * volt);

            // First calculation should store and return the values immediately
            assert_eq!(mppt.get_pv_i(), 1.0 * ampere);
            assert_eq!(mppt.get_pv_v(), 2.0 * volt);
            assert_eq!(mppt.get_pv_power(), 2.0 * watt);
        }

        #[test]
        fn test_power_increase_voltage_increase() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(1.0 * ampere, 10.0 * volt);

            // Second call with increased voltage and power
            mppt.calculate(1.5 * ampere, 12.0 * volt);

            assert_eq!(mppt.get_pv_i(), 1.5 * ampere);
            assert_eq!(mppt.get_pv_v(), 12.0 * volt);
            assert_eq!(mppt.get_pv_power(), 18.0 * watt);
        }

        #[test]
        fn test_power_increase_voltage_decrease() {
            let mut mppt = MPPT::new();
            // Initial call to set previous values
            mppt.calculate(1.0 * ampere, 10.0 * volt);

            // Second call with decreased voltage but increased power
            mppt.calculate(2.0 * ampere, 8.0 * volt);

            assert_eq!(mppt.get_pv_i(), 2.0 * ampere);
            assert_eq!(mppt.get_pv_v(), 8.0 * volt);
            assert_eq!(mppt.get_pv_power(), 16.0 * watt);
        }
    }

    mod incremental_conductance_tests {
        use libpower::mppt::incremental_conductance::MPPT;

        #[test]
        fn test_new_mppt_initialization() {
            let mppt = MPPT::new();
            assert_eq!(mppt.get_pv_i(), 0.0 * ampere);
            assert_eq!(mppt.get_pv_v(), 0.0 * volt);
            assert_eq!(mppt.get_mppt_v_out(), 0.0 * volt);
        }

        #[test]
        fn test_first_calculation() {
            let mut mppt = MPPT::new();
            mppt.calculate(1.0 * ampere, 2.0 * volt);

            // First calculation should store and return the values immediately
            assert_eq!(mppt.get_pv_i(), 1.0 * ampere);
            assert_eq!(mppt.get_pv_v(), 2.0 * volt);
        }

        #[test]
        fn test_positive_delta_v_positive_delta_i() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(1.0, 10.0);

            // Second call with increased voltage and current
            mppt.calculate(1.5, 12.0);

            assert_eq!(mppt.get_pv_i(), 1.5 * ampere);
            assert_eq!(mppt.get_pv_v(), 12.0 * volt);
        }

        #[test]
        fn test_positive_delta_v_negative_delta_i() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(2.0 * ampere, 10.0 * volt);

            // Second call with increased voltage but decreased current
            mppt.calculate(1.5 * ampere, 12.0 * volt);

            assert_eq!(mppt.get_pv_i(), 1.5 * ampere);
            assert_eq!(mppt.get_pv_v(), 12.0 * volt);
        }

        #[test]
        fn test_negative_delta_v_positive_delta_i() {
            let mut mppt = MPPT::new();

            // Initial call to set previous values
            mppt.calculate(1.0 * ampere, 12.0 * volt);

            // Second call with decreased voltage but increased current
            mppt.calculate(1.5 * ampere, 10.0 * volt);

            assert_eq!(mppt.get_pv_i(), 1.5 * ampere);
            assert_eq!(mppt.get_pv_v(), 10.0 * volt);
        }
    }
}

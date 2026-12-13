#[cfg(test)]

mod tests {
    use assert_float_eq::*;
    use libpower::transform::transfn::*;
    use uom::si::angle::radian;
    use uom::si::f32::Angle;

    #[test]
    fn abc2ab_test() {
        let input = [
            (0.0, 0.87, -0.87),
            (0.1, 0.81, -0.91),
            (1.0, -0.44, -0.56),
            (0.04, -0.89, 0.84),
            (-1.0, 0.57, 0.42),
            (-0.08, 0.90, -0.82),
        ];

        let ans = [
            (0.0, 1.0),
            (0.1, 1.0),
            (1.0, 0.07),
            (0.04, -1.0),
            (-1.0, 0.09),
            (-0.08, 1.0),
        ];

        for ((a, b, c), (ans1, ans2)) in input.iter().zip(ans.iter()) {
            let (res1, res2) = abc2ab(*a, *b, *c);
            assert_float_absolute_eq!(res1, *ans1, 0.01 as f32);
            assert_float_absolute_eq!(res2, *ans2, 0.01 as f32);
        }
    }

    #[test]
    fn ab2abc_test() {
        let input = [
            (0.0, 1.0),
            (0.1, 1.0),
            (1.0, 0.07),
            (0.04, -1.0),
            (-1.0, 0.09),
            (-0.08, 1.0),
        ];

        let ans = [
            (0.0, 0.87, -0.87),
            (0.1, 0.81, -0.91),
            (1.0, -0.44, -0.56),
            (0.04, -0.89, 0.84),
            (-1.0, 0.57, 0.42),
            (-0.08, 0.90, -0.82),
        ];

        for ((alpha, beta), (ans1, ans2, ans3)) in input.iter().zip(ans.iter()) {
            let (res1, res2, res3) = ab2abc(*alpha, *beta);
            assert_float_absolute_eq!(res1, *ans1, 0.01 as f32);
            assert_float_absolute_eq!(res2, *ans2, 0.01 as f32);
            assert_float_absolute_eq!(res3, *ans3, 0.01 as f32);
        }
    }

    #[test]
    fn abc2ab2abc_test() {
        let (alpha, beta) = abc2ab(1.0, -0.44, -0.56);
        let (a, b, c) = ab2abc(alpha, beta);
        assert_float_absolute_eq!(a, 1.0, 1e-3);
        assert_float_absolute_eq!(b, -0.44, 1e-3);
        assert_float_absolute_eq!(c, -0.56, 1e-3);
    }

    #[test]
    fn ab2dq_test_neutral() {
        let (d, q) = ab2dq(1.0, 0.0, Angle::new::<radian>(0.0));
        assert_float_absolute_eq!(d, 1.0, 1e-3);
        assert_float_absolute_eq!(q, 0.0, 1e-3);
    }

    #[test]
    fn ab2dq_test_90deg() {
        let (d, q) = ab2dq(1.0, 0.0, Angle::new::<radian>(std::f32::consts::FRAC_PI_2));
        assert_float_absolute_eq!(d, 0.0, 1e-3);
        assert_float_absolute_eq!(q, -1.0, 1e-3);
    }

    #[test]
    fn ab2dq2ab_test() {
        let (alpha, beta) = ab2dq(1.0, 0.0, Angle::new::<radian>(0.0));
        let (alpha2, beta2) = dq2ab(alpha, beta, Angle::new::<radian>(0.0));
        assert_float_absolute_eq!(alpha, alpha2, 1e-3);
        assert_float_absolute_eq!(beta, beta2, 1e-3);
    }

    #[test]
    fn dq2ab_test() {
        let (alpha, beta) = dq2ab(1.0, 0.0, Angle::new::<radian>(0.0));
        assert_float_absolute_eq!(alpha, 1.0, 1e-3);
        assert_float_absolute_eq!(beta, 0.0, 1e-3);
    }

    #[test]
    fn abc2abg_test() {
        let (alpha, beta, gamma) = abc2abg(1., 0., 0.);
        assert_float_absolute_eq!(alpha, 2. / 3., 1e-6);
        assert_float_absolute_eq!(beta, 0., 1e-6);
        assert_float_absolute_eq!(gamma, 1. / 3., 1e-6);
    }

    #[test]
    fn abg2abc_test() {
        let (a, b, c) = abg2abc(1., 0., 0.);
        assert_float_absolute_eq!(a, 1., 1e-6);
        assert_float_absolute_eq!(b, -0.5, 1e-6);
        assert_float_absolute_eq!(c, -0.5, 1e-6);
    }
}

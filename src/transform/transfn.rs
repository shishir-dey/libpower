//! # transformation functions without state
//!
//! instead of stateful transformation functions like described in the other
//! modules we provide here a set of stateless transformation functions that
//! can be used to transform data without maintaining any internal state.
//! These functions are designed to be pure and deterministic, meaning
//! that given the same input, they will always produce the same output
//! without side effects.
//!
//! My personal opinion: things get clearer if we're not using invenvtor names
//! as descriptors. I always need to look up if park or clarke transformation
//! was the rotation one. Instaed we use names like abc2ab which should be self explanatory.
//!
//! Transformation functions should work on different Quantities like voltage and current.
//! To still maintain type and quantity safety we use uom as generics.
//!
//!
//!

extern crate uom;

use micromath::F32Ext;
use uom::si::f32::Angle;

const SQRT_3: f32 = 1.7320508075688772;

/// symmetric clarke transformation from abc to alpha-beta
/// transforming a 3 phase system to a 2 dimensional plane.
pub fn abc2ab(a: f32, b: f32, _c: f32) -> (f32, f32) {
    let alpha: f32 = a;
    let beta: f32 = a / SQRT_3 + 2. * b / SQRT_3;

    (alpha, beta)
}

/// symmetric clarke transformation from alpha-beta to abc
/// transforming a 2 dimensional plane back to a 3 phase system.
pub fn ab2abc(alpha: f32, beta: f32) -> (f32, f32, f32) {
    let a: f32 = alpha;
    let b: f32 = -0.5 * alpha + SQRT_3 / 2. * beta;
    let c: f32 = -0.5 * alpha - SQRT_3 / 2. * beta;
    (a, b, c)
}

/// symmetric park transformation from alpha-beta to d-q. this is a rotation of the alpha-beta plane by theta.
pub fn ab2dq(alpha: f32, beta: f32, theta: Angle) -> (f32, f32) {
    let (theta_sin, theta_cos) = <f32 as F32Ext>::sin_cos(theta.get::<uom::si::angle::radian>());

    let d: f32 = alpha * theta_cos + beta * theta_sin;
    let q: f32 = -alpha * theta_sin + beta * theta_cos;
    (d, q)
}

/// symmetric park transformation from d-q to alpha-beta. this is the inverse of the ab2dq transformation.
pub fn dq2ab(d: f32, q: f32, theta: Angle) -> (f32, f32) {
    // don't reinvent the wheel
    ab2dq(d, q, -theta)
}

/// convenience function to transform from abc to d-q. this is a combination of the abc2ab and ab2dq transformations.
pub fn abc2dq(a: f32, b: f32, c: f32, theta: Angle) -> (f32, f32) {
    let (alpha, beta) = abc2ab(a, b, c);
    ab2dq(alpha, beta, theta)
}

/// convenience function to transform from d-q to abc. this is a combination of the dq2ab and ab2abc transformations.
pub fn dq2abc(d: f32, q: f32, theta: Angle) -> (f32, f32, f32) {
    let (alpha, beta) = dq2ab(d, q, theta);
    ab2abc(alpha, beta)
}

/// clarke transformation for asymmetric systems (not adding up to 0).
/// this transformation is used to transform a 3 phase system to a 2
/// dimensional plane while maintaining the average value of the input signals.
pub fn abc2abg(a: f32, b: f32, c: f32) -> (f32, f32, f32) {
    let alpha: f32 = (a - b / 2. - c / 2.) * 2. / 3.;
    let beta: f32 = (b - c) * SQRT_3 / 3.;
    let gamma: f32 = (a + b + c) / 3.;

    (alpha, beta, gamma)
}

/// inverse clarke transformation for asymmetric systems (not adding up to 0).
/// this transformation is used to transform a 2 dimensional plane back to a
/// 3 phase system while maintaining the average value of the input signals.
pub fn abg2abc(alpha: f32, beta: f32, gamma: f32) -> (f32, f32, f32) {
    let a: f32 = alpha + gamma;
    let b: f32 = -0.5 * alpha + SQRT_3 / 2. * beta + gamma;
    let c: f32 = -0.5 * alpha - SQRT_3 / 2. * beta + gamma;

    (a, b, c)
}

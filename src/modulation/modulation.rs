//! # modulation functions without state
//!
//! modulation describes (usually) the transformation of output voltages
//! which can represent negative values to a positive potential.
//! This is important since most motor applications need AC output
//! and all B6 bridges I've seen so far are positive only.
//!
//! There's multiple ways to get there. All methods exploit the fact that
//! voltages on motor phases are usually isolated from ground an can therefor
//! play in any voltage domains as long as the potential differences between
//! phases remain the same.
//!
//! The difference we all want to archive here are bound to
//! - power loss avoidance in your switches
//! - EMI concerns
//! - thermal management
//! - ease to compute
//! - bus voltage exploitation
//!
//! most of the time your modulation type will to the same thing and you won't
//! notive a great deal. If you want to give it a shot, dial through them,
//! observe switch temperatures under load and - if you happen to be rich enough -
//! you EMI spectrum and pic your favorite.
//!

extern crate uom;

use uom::si::electric_potential::volt;
use uom::si::f32::ElectricPotential;

/// find minimal voltage in a voltage array. helper function for others
fn min_voltage(voltages: [ElectricPotential; 3]) -> ElectricPotential {
    let mut min = voltages[0];
    for v in &voltages[1..] {
        if *v < min {
            min = *v;
        }
    }
    min
}

fn abs_max_voltage(voltages: [ElectricPotential; 3]) -> ElectricPotential {
    let vals: [f32; 3] = [
        voltages[0].get::<volt>(),
        voltages[1].get::<volt>(),
        voltages[2].get::<volt>(),
    ];
    let absvals = [vals[0].abs(), vals[1].abs(), vals[2].abs()];

    let v_max = absvals
        .into_iter()
        .fold(0.0_f32, |a, b| if b > a { b } else { a });

    let index = absvals.iter().position(|&value| v_max == value).unwrap();

    voltages[index]
}

/// centers the phase voltages to the middle of your bus voltage.
/// this plays well with EMI (as I was told, YMMV), but will limit your
/// voltage output per phase to only half your bus voltage. So if you're
/// running on a 12V battery, your phase voltages on your motor are capped
/// at +-6V before you'll suffer signal deformation due to clipping
/// (don't go there son)
///
/// example
///
/// ```rust
/// use uom::si::f32::ElectricPotential;
/// use uom::si::electric_potential::volt;
/// use libpower::modulation::*;
///
/// fn compute_b6()
/// {
///    let vbus = ElectricPotential::new::<volt>(12.);
///    let vmot = [ElectricPotential::new::<volt>(1.), ElectricPotential::new::<volt>(-5.), ElectricPotential::new::<volt>(3.)];
///  
///    let res = modulation::center(vbus, vmot);
///
///    // res should contain voltages between 0V and 12V - as they are accepted by a b6 inverter.
///    //
///    // feed it to your inverter
///    // inverter.set_output(res);
///    
/// }
/// ```
///
pub fn center(
    v_bus: ElectricPotential,
    v_phases: [ElectricPotential; 3],
) -> [ElectricPotential; 3] {
    let vbus_half = v_bus / 2.;

    [
        v_phases[0] + vbus_half,
        v_phases[1] + vbus_half,
        v_phases[2] + vbus_half,
    ]
}

/// flat120 modulates sets the dominant potential to 0V (for comparison, center's dominant
/// potential is V_bus / 2). this is advantageous for 2 reasons:
/// - one of the 3 half bridges your b6 inverter consists of does not have switching losses
/// - you do not need to feed V_bus back because the dominat voltage is a constant (0V)
/// - your motor phase voltages can be 2/3 of V_bus (instead of V_bus / 2 with center)
/// example
///
/// ```rust
/// use uom::si::f32::ElectricPotential;
/// use uom::si::electric_potential::volt;
/// use libpower::modulation::*;
///
/// fn compute_b6()
/// {
///    let vmot = [ElectricPotential::new::<volt>(1.), ElectricPotential::new::<volt>(-5.), ElectricPotential::new::<volt>(3.)];
///  
///    let res = modulation::flat120(vmot);
///
///    // res should contain voltages between 0V and 12V - as they are accepted by a b6 inverter.
///    //
///    // feed it to your inverter
///    // inverter.set_output(res);
///    
/// }
/// ```
pub fn flat120(v_phases: [ElectricPotential; 3]) -> [ElectricPotential; 3] {
    // find minimum voltage in motor phases
    let v_min = min_voltage(v_phases);

    [
        v_phases[0] - v_min,
        v_phases[1] - v_min,
        v_phases[2] - v_min,
    ]
}

/// flat60 behaves somewhat like flat120, but flips the dominant potential from 0 to V_bus depending
/// on phase volage is highest positive or negative. this is an improvement over flat120 in that
/// conduction losses are equally distributed over high side and low side MOSFETs, instead of only
/// heating low side with it. It is told that this modulation has EMI issues. If you find out something
/// about it, mail me.
///
/// example
///
/// ```rust
/// use uom::si::f32::ElectricPotential;
/// use uom::si::electric_potential::volt;
/// use libpower::modulation::*;
///
/// fn compute_b6()
/// {
///    let vmot = [ElectricPotential::new::<volt>(1.), ElectricPotential::new::<volt>(-5.), ElectricPotential::new::<volt>(3.)];
///  
///    let res = modulation::flat60(ElectricPotential::new::<volt>(12.), vmot);
///
///    // res should contain voltages between 0V and 12V - as they are accepted by a b6 inverter.
///    //
///    // feed it to your inverter
///    // inverter.set_output(res);
///    
/// }
/// ```
pub fn flat60(
    v_bus: ElectricPotential,
    v_phases: [ElectricPotential; 3],
) -> [ElectricPotential; 3] {
    // find voltage with hightest absolute voltage. preserve sign.
    let v_abs_max = abs_max_voltage(v_phases);

    if v_abs_max.value.is_sign_negative() {
        // behave like flat120
        [
            v_phases[0] - v_abs_max,
            v_phases[1] - v_abs_max,
            v_phases[2] - v_abs_max,
        ]
    } else {
        // clamp voltages to v_bus
        [
            v_phases[0] - v_abs_max + v_bus,
            v_phases[1] - v_abs_max + v_bus,
            v_phases[2] - v_abs_max + v_bus,
        ]
    }
}

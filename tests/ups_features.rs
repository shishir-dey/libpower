use libpower::system::ups::UPS;

#[test]
fn shared_ups_handle_is_available_without_a_controller() {
    let ups = UPS::new(None, None, None, None, None);
    assert!(ups.mains().is_none());
}

#[cfg(all(
    feature = "ups-offline",
    feature = "ups-input-1ph",
    feature = "ups-output-1ph",
    feature = "ups-off-grid"
))]
#[test]
fn existing_controller_has_exact_specification() {
    use libpower::system::ups::*;
    let spec = Controller::SPECIFICATION;
    assert_eq!(
        spec,
        Specification {
            topology: Topology::Offline,
            input: InputPhase::SinglePhase,
            output: OutputPhase::SinglePhase,
            grid_mode: GridMode::OffGrid
        }
    );
    assert!(spec.has_controller());
}

#[cfg(all(
    feature = "ups-online",
    feature = "ups-input-3ph",
    feature = "ups-output-dc",
    feature = "ups-grid-interactive"
))]
#[test]
fn alternative_capabilities_do_not_claim_the_single_phase_controller() {
    use libpower::system::ups::*;
    let spec = Specification {
        topology: Topology::Online,
        input: InputPhase::ThreePhase,
        output: OutputPhase::Dc,
        grid_mode: GridMode::GridInteractive,
    };
    assert!(!spec.has_controller());
}

#[cfg(all(
    feature = "ups-line-interactive",
    feature = "ups-input-1ph",
    feature = "ups-output-3ph",
    feature = "ups-grid-supplied"
))]
#[test]
fn line_interactive_three_phase_output_is_an_independent_specification() {
    use libpower::system::ups::*;
    let spec = Specification {
        topology: Topology::LineInteractive,
        input: InputPhase::SinglePhase,
        output: OutputPhase::ThreePhase,
        grid_mode: GridMode::GridSupplied,
    };
    assert!(!spec.has_controller());
}

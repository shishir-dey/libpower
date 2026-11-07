#[cfg(all(
    feature = "ups-offline",
    feature = "ups-input-1ph",
    feature = "ups-output-1ph",
    feature = "ups-off-grid"
))]
pub mod controller;
pub mod event;
pub mod state_machine;

#[cfg(all(
    feature = "ups-online",
    feature = "ups-input-1ph",
    feature = "ups-output-1ph",
    feature = "ups-grid-supplied"
))]
pub mod online_controller;

#[cfg(all(
    feature = "ups-input-3ph",
    feature = "ups-output-3ph",
    any(
        all(feature = "ups-offline", feature = "ups-off-grid"),
        all(feature = "ups-online", feature = "ups-grid-supplied")
    )
))]
pub mod three_phase;

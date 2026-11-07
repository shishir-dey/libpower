//! Shared UPS interfaces and feature-gated hardware specifications.
//! Cargo features enable capabilities; they do not select a single global mode.
//! Offline and online single/three-phase controllers declare their exact Specifications.
pub mod specification;
pub use specification::{GridMode, InputPhase, OutputPhase, Specification, Topology};

#[cfg(any(
    all(
        feature = "ups-input-3ph",
        feature = "ups-output-3ph",
        any(
            all(feature = "ups-offline", feature = "ups-off-grid"),
            all(feature = "ups-online", feature = "ups-grid-supplied")
        )
    ),
    all(
        feature = "ups-offline",
        feature = "ups-input-1ph",
        feature = "ups-output-1ph",
        feature = "ups-off-grid"
    ),
    all(
        feature = "ups-online",
        feature = "ups-input-1ph",
        feature = "ups-output-1ph",
        feature = "ups-grid-supplied"
    )
))]
pub mod config;
#[cfg(any(
    all(
        feature = "ups-input-3ph",
        feature = "ups-output-3ph",
        any(
            all(feature = "ups-offline", feature = "ups-off-grid"),
            all(feature = "ups-online", feature = "ups-grid-supplied")
        )
    ),
    all(
        feature = "ups-offline",
        feature = "ups-input-1ph",
        feature = "ups-output-1ph",
        feature = "ups-off-grid"
    ),
    all(
        feature = "ups-online",
        feature = "ups-input-1ph",
        feature = "ups-output-1ph",
        feature = "ups-grid-supplied"
    )
))]
pub use config::{Config, ConfigError, DEFAULT_CONFIG_TOML};
pub mod infra;
pub mod physical;
pub mod service;

use crate::signal::signal::Signal;

/// UPS handle with power interfaces for various components.
pub struct UPS<'a> {
    mains: Option<&'a Signal<'a>>,
    battery: Option<&'a Signal<'a>>,
    solar: Option<&'a Signal<'a>>,
    load: Option<&'a Signal<'a>>,
    output: Option<&'a Signal<'a>>,
}

impl<'a> UPS<'a> {
    /// Create a new UPS handle with the given power interfaces.
    pub fn new(
        mains: Option<&'a Signal<'a>>,
        battery: Option<&'a Signal<'a>>,
        solar: Option<&'a Signal<'a>>,
        load: Option<&'a Signal<'a>>,
        output: Option<&'a Signal<'a>>,
    ) -> Self {
        Self {
            mains,
            battery,
            solar,
            load,
            output,
        }
    }

    /* ---------------- Getters ---------------- */

    pub fn mains(&self) -> Option<&'a Signal<'a>> {
        self.mains
    }

    pub fn battery(&self) -> Option<&'a Signal<'a>> {
        self.battery
    }

    pub fn solar(&self) -> Option<&'a Signal<'a>> {
        self.solar
    }

    pub fn load(&self) -> Option<&'a Signal<'a>> {
        self.load
    }

    pub fn output(&self) -> Option<&'a Signal<'a>> {
        self.output
    }

    /* ---------------- Setters ---------------- */

    pub fn set_mains(&mut self, mains: Option<&'a Signal<'a>>) {
        self.mains = mains;
    }

    pub fn set_battery(&mut self, battery: Option<&'a Signal<'a>>) {
        self.battery = battery;
    }

    pub fn set_solar(&mut self, solar: Option<&'a Signal<'a>>) {
        self.solar = solar;
    }

    pub fn set_load(&mut self, load: Option<&'a Signal<'a>>) {
        self.load = load;
    }

    pub fn set_output(&mut self, output: Option<&'a Signal<'a>>) {
        self.output = output;
    }

    /* -------- Builder-style convenience -------- */

    pub fn with_mains(mut self, mains: &'a Signal<'a>) -> Self {
        self.mains = Some(mains);
        self
    }

    pub fn with_battery(mut self, battery: &'a Signal<'a>) -> Self {
        self.battery = Some(battery);
        self
    }

    pub fn with_solar(mut self, solar: &'a Signal<'a>) -> Self {
        self.solar = Some(solar);
        self
    }

    pub fn with_load(mut self, load: &'a Signal<'a>) -> Self {
        self.load = Some(load);
        self
    }

    pub fn with_output(mut self, output: &'a Signal<'a>) -> Self {
        self.output = Some(output);
        self
    }
}

#[cfg(all(
    feature = "ups-offline",
    feature = "ups-input-1ph",
    feature = "ups-output-1ph",
    feature = "ups-off-grid"
))]
pub use infra::controller::{
    Controller, Fault, Hardware, Inputs, MainsStatus, MockHardware, OperatingMode, Outputs,
    PowerState, PwmCommand,
};

#[cfg(all(
    feature = "ups-online",
    feature = "ups-input-1ph",
    feature = "ups-output-1ph",
    feature = "ups-grid-supplied"
))]
pub use config::online::OnlineConfig;
#[cfg(all(
    feature = "ups-online",
    feature = "ups-input-1ph",
    feature = "ups-output-1ph",
    feature = "ups-grid-supplied"
))]
pub use infra::online_controller::{
    OnlineController, OnlineFault, OnlineHardware, OnlineInputs, OnlineMockHardware, OnlineOutputs,
    OnlineState,
};

#[cfg(all(
    feature = "ups-input-3ph",
    feature = "ups-output-3ph",
    any(
        all(feature = "ups-offline", feature = "ups-off-grid"),
        all(feature = "ups-online", feature = "ups-grid-supplied")
    )
))]
pub use config::three_phase::ThreePhaseConfig;
#[cfg(all(
    feature = "ups-input-3ph",
    feature = "ups-output-3ph",
    any(
        all(feature = "ups-offline", feature = "ups-off-grid"),
        all(feature = "ups-online", feature = "ups-grid-supplied")
    )
))]
pub use infra::three_phase::*;

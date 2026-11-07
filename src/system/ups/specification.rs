//! Independent, additive Cargo capability gates for UPS specifications.
//! Enabling a capability exposes its enum variant; it does not implement a new
//! power-stage controller. Shared interfaces remain available with no features.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Topology {
    #[cfg(feature = "ups-offline")]
    Offline,
    #[cfg(feature = "ups-line-interactive")]
    LineInteractive,
    #[cfg(feature = "ups-online")]
    Online,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputPhase {
    #[cfg(feature = "ups-input-1ph")]
    SinglePhase,
    #[cfg(feature = "ups-input-3ph")]
    ThreePhase,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputPhase {
    #[cfg(feature = "ups-output-1ph")]
    SinglePhase,
    #[cfg(feature = "ups-output-3ph")]
    ThreePhase,
    #[cfg(feature = "ups-output-dc")]
    Dc,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GridMode {
    #[cfg(feature = "ups-grid-supplied")]
    GridSupplied,
    #[cfg(feature = "ups-off-grid")]
    OffGrid,
    #[cfg(feature = "ups-grid-interactive")]
    GridInteractive,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Specification {
    pub topology: Topology,
    pub input: InputPhase,
    pub output: OutputPhase,
    pub grid_mode: GridMode,
}

impl Specification {
    #[cfg(all(
        feature = "ups-input-3ph",
        feature = "ups-output-3ph",
        feature = "ups-offline",
        feature = "ups-off-grid"
    ))]
    pub const OFFLINE_3PH_3PH_OFF_GRID: Self = Self {
        topology: Topology::Offline,
        input: InputPhase::ThreePhase,
        output: OutputPhase::ThreePhase,
        grid_mode: GridMode::OffGrid,
    };
    #[cfg(all(
        feature = "ups-input-3ph",
        feature = "ups-output-3ph",
        feature = "ups-online",
        feature = "ups-grid-supplied"
    ))]
    pub const ONLINE_3PH_3PH_GRID_SUPPLIED: Self = Self {
        topology: Topology::Online,
        input: InputPhase::ThreePhase,
        output: OutputPhase::ThreePhase,
        grid_mode: GridMode::GridSupplied,
    };

    #[cfg(all(
        feature = "ups-online",
        feature = "ups-input-1ph",
        feature = "ups-output-1ph",
        feature = "ups-grid-supplied"
    ))]
    pub const ONLINE_1PH_1PH_GRID_SUPPLIED: Self = Self {
        topology: Topology::Online,
        input: InputPhase::SinglePhase,
        output: OutputPhase::SinglePhase,
        grid_mode: GridMode::GridSupplied,
    };

    #[cfg(all(
        feature = "ups-offline",
        feature = "ups-input-1ph",
        feature = "ups-output-1ph",
        feature = "ups-off-grid"
    ))]
    pub const OFFLINE_1PH_1PH_OFF_GRID: Self = Self {
        topology: Topology::Offline,
        input: InputPhase::SinglePhase,
        output: OutputPhase::SinglePhase,
        grid_mode: GridMode::OffGrid,
    };

    /// True only when an executable controller for this specification is present.
    /// Other feature-gated combinations describe capabilities, not implementations.
    pub fn has_controller(&self) -> bool {
        #[cfg(all(
            feature = "ups-input-3ph",
            feature = "ups-output-3ph",
            feature = "ups-offline",
            feature = "ups-off-grid"
        ))]
        if *self == Self::OFFLINE_3PH_3PH_OFF_GRID {
            return true;
        }
        #[cfg(all(
            feature = "ups-input-3ph",
            feature = "ups-output-3ph",
            feature = "ups-online",
            feature = "ups-grid-supplied"
        ))]
        if *self == Self::ONLINE_3PH_3PH_GRID_SUPPLIED {
            return true;
        }

        #[cfg(all(
            feature = "ups-offline",
            feature = "ups-input-1ph",
            feature = "ups-output-1ph",
            feature = "ups-off-grid"
        ))]
        if *self == Self::OFFLINE_1PH_1PH_OFF_GRID {
            return true;
        }
        #[cfg(all(
            feature = "ups-online",
            feature = "ups-input-1ph",
            feature = "ups-output-1ph",
            feature = "ups-grid-supplied"
        ))]
        if *self == Self::ONLINE_1PH_1PH_GRID_SUPPLIED {
            return true;
        }
        false
    }
}

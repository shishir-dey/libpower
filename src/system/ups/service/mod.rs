/// Service framework for UPS system services.
///
/// This module defines the common interface for all UPS services.

/// Common trait for UPS services that need periodic updates.
pub trait Service {
    /// Update the service state.
    ///
    /// This method should be called periodically to allow the service
    /// to perform its logic, such as monitoring sensors and controlling actuators.
    fn update(&mut self);
}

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
pub mod battery_charging;
pub mod battery_monitoring;
pub mod energy_metering;
pub mod load_balancing;
pub mod modbus_master;
pub mod temperature_monitoring;
pub use battery_monitoring::*;
pub use energy_metering::*;
pub use modbus_master::*;
pub use temperature_monitoring::*;

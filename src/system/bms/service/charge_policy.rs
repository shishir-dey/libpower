/// BMS limits and permissions for a battery pack.
///
/// Voltage is measured in volts and current in amperes (positive magnitudes).
/// Consumers must inhibit charging when permission is false or charge limits
/// are non-finite/non-positive. Implementations may change limits as the pack's
/// cell voltages, temperatures, and state of charge change.
pub trait ChargePolicy {
    fn max_charge_voltage(&self) -> f32;
    fn max_charge_current(&self) -> f32;

    fn max_discharge_current(&self) -> f32;

    fn charge_allowed(&self) -> bool;
    fn discharge_allowed(&self) -> bool;
}

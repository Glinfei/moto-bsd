#![no_std]

pub mod bsd;
pub mod device;
pub mod error;
pub mod led;
pub mod radar;

// ble module depends on nrf-softdevice proc macros, not suitable for lib-level testing.
// It's used from the binary crate directly.
#[cfg(feature = "ble-gatt-server")]
pub mod ble;

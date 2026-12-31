//! Drive a Revopoint Dual Axis Turntable over Bluetooth LE.
//!
//! [`table::Table`] is the place to start. [`protocol`] holds the wire format and
//! [`sim::SimTable`] stands in for the hardware. [`control`] is the shared
//! actor behind the `web` page and the `ui` window.

pub mod ble;
pub mod control;
pub mod gui;
pub mod protocol;
pub mod sim;
pub mod sweep;
pub mod table;
pub mod transport;
pub mod web;

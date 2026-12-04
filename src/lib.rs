//! An ESP32-C6 emulator on [rax](https://github.com/HexRaysSA/rax)'s RISC-V
//! core: the high-power core (RV32IMAC) with the chip's memory map, the
//! flash behind its MMU, the ROM, and models of its peripherals; virtual
//! time in picoseconds.
//!
//! [`Esp32c6::new`] loads a firmware's ELF as the second-stage boot loader
//! would (its RAM segments copied, its flash segments in the flash and
//! mapped through the MMU) and starts it at its entry; [`Esp32c6::run_for`]
//! runs it. A board around the chip drives its pins, takes what its SPI
//! controller and RMT send, and reads what the firmware prints on the USB
//! Serial/JTAG port (see [`devices`]).

pub mod devices;
pub mod machine;

pub use machine::{Config, Esp32c6, Event};

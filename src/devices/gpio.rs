//! GPIO (0x6009_1000) and IO MUX (0x6009_0000): the 31 pads GPIO0 to
//! GPIO30.
//!
//! A pad's output is enabled by GPIO_ENABLE (or by the peripheral its
//! GPIO_FUNCn_OUT_SEL_CFG selects, OEN_SEL clear) and driven by GPIO_OUT
//! when FUNCn_OUT_SEL selects the GPIO (128), by a peripheral's signal
//! otherwise ([`Gpio::levels`] gives those signals' idle levels: the chip
//! selects high, the others low; what a peripheral sends goes to the board
//! through the peripheral). A pad reads what the board drives on it
//! ([`Gpio::set_input`]), else its own output, else its pull-up or
//! pull-down (IO MUX FUN_WPU, FUN_WPD), else low.
//!
//! Each pad's interrupt (GPIO_PINn INT_TYPE: 1 rising, 2 falling, 3 any
//! edge, 4 low level, 5 high level) sets its bit in GPIO_STATUS; the GPIO
//! interrupt source is high while a pad with INT_ENA's CPU bit has its
//! status bit set.

use super::regfile::RegFile;

pub const PINS: usize = 31;
const ALL: u32 = (1 << PINS) - 1;

const OUT: u32 = 0x04;
const OUT_W1TS: u32 = 0x08;
const OUT_W1TC: u32 = 0x0C;
const ENABLE: u32 = 0x20;
const ENABLE_W1TS: u32 = 0x24;
const ENABLE_W1TC: u32 = 0x28;
const STRAP: u32 = 0x38;
const IN: u32 = 0x3C;
const STATUS: u32 = 0x44;
const STATUS_W1TS: u32 = 0x48;
const STATUS_W1TC: u32 = 0x4C;
const PCPU_INT: u32 = 0x5C;
const PCPU_NMI_INT: u32 = 0x60;
const PIN0: u32 = 0x74;
const PIN_END: u32 = PIN0 + 4 * PINS as u32;
const STATUS_NEXT: u32 = 0x14C;
const FUNC_OUT0: u32 = 0x554;
const DATE: u32 = 0x6FC;

/// Output signals.
pub mod signal {
    pub const FSPICLK: u32 = 63;
    pub const FSPID: u32 = 65;
    pub const FSPICS0: u32 = 68;
    pub const RMT_SIG_0: u32 = 71;
    pub const RMT_SIG_1: u32 = 72;
    pub const GPIO: u32 = 128;
    /// The chip selects: FSPICS0, FSPICS1 to FSPICS5.
    pub fn is_chip_select(s: u32) -> bool {
        s == FSPICS0 || (101..=105).contains(&s)
    }
}

pub struct Gpio {
    out: u32,
    enable: u32,
    status: u32,
    pin: [u32; PINS],
    func_out: [u32; PINS],
    iomux: [u32; PINS],
    /// What the board drives on each pad.
    inputs: [Option<bool>; PINS],
    /// The pads' input levels when last sampled.
    sampled: u32,
    strap: u32,
    regs: RegFile,
    iomux_regs: RegFile,
}

impl Default for Gpio {
    fn default() -> Self {
        Self::new()
    }
}

impl Gpio {
    pub fn new() -> Self {
        let mut g = Self {
            out: 0,
            enable: 0,
            status: 0,
            pin: [0; PINS],
            func_out: [signal::GPIO; PINS],
            iomux: [0x0800; PINS],
            inputs: [None; PINS],
            sampled: 0,
            // the strapping pins as for a boot from the flash
            strap: 0x0C,
            regs: RegFile::default(),
            iomux_regs: RegFile::default(),
        };
        g.sampled = g.input_levels();
        g
    }

    /// A chip reset: the board's side stays.
    pub fn reset(&mut self) {
        let inputs = self.inputs;
        *self = Self::new();
        self.inputs = inputs;
        self.sampled = self.input_levels();
    }

    /// Drives pad `pin` from the board (`None`: releases it).
    pub fn set_input(&mut self, pin: usize, level: Option<bool>) {
        if pin < PINS {
            self.inputs[pin] = level;
            self.sample();
        }
    }

    /// The output signal on pad `pin`.
    pub fn output_signal(&self, pin: usize) -> u32 {
        self.func_out[pin] & 0xFF
    }

    /// The pads whose output is enabled.
    pub fn output_enabled(&self) -> u32 {
        let mut enabled = 0;
        for p in 0..PINS {
            // OEN_SEL (bit 9) set: GPIO_ENABLE decides; clear: the peripheral
            let by_gpio = self.func_out[p] & 0x200 != 0 || self.func_out[p] & 0xFF == signal::GPIO;
            let on = if by_gpio {
                self.enable & (1 << p) != 0
            } else {
                true
            };
            if on {
                enabled |= 1 << p;
            }
        }
        enabled & ALL
    }

    /// The level each pad drives (where its output is enabled): GPIO_OUT
    /// for the GPIO, a peripheral signal's idle level otherwise.
    pub fn levels(&self) -> u32 {
        let mut levels = 0;
        for p in 0..PINS {
            let sel = self.func_out[p] & 0xFF;
            let mut level = if sel == signal::GPIO {
                self.out & (1 << p) != 0
            } else {
                signal::is_chip_select(sel)
            };
            if self.func_out[p] & 0x100 != 0 {
                level = !level;
            }
            if level {
                levels |= 1 << p;
            }
        }
        levels & self.output_enabled()
    }

    /// The pads carrying output signal `sig`.
    pub fn pins_of(&self, sig: u32) -> u32 {
        (0..PINS)
            .filter(|&p| self.func_out[p] & 0xFF == sig)
            .fold(0, |acc, p| acc | 1 << p)
    }

    /// What each pad reads.
    pub fn input_levels(&self) -> u32 {
        let driven = self.levels();
        let enabled = self.output_enabled();
        let mut levels = 0;
        for p in 0..PINS {
            let level = match self.inputs[p] {
                Some(level) => level,
                None if enabled & (1 << p) != 0 => driven & (1 << p) != 0,
                // FUN_WPU (8), FUN_WPD (7)
                None => self.iomux[p] & (1 << 8) != 0,
            };
            if level {
                levels |= 1 << p;
            }
        }
        levels
    }

    /// Samples the pads: their interrupts on the edges and levels seen.
    fn sample(&mut self) {
        let now = self.input_levels();
        let rose = now & !self.sampled;
        let fell = !now & self.sampled;
        self.sampled = now;
        for p in 0..PINS {
            let bit = 1 << p;
            let hit = match (self.pin[p] >> 7) & 7 {
                1 => rose & bit != 0,
                2 => fell & bit != 0,
                3 => (rose | fell) & bit != 0,
                4 => now & bit == 0,
                5 => now & bit != 0,
                _ => false,
            };
            if hit {
                self.status |= bit;
            }
        }
    }

    /// The pads interrupting the CPU (INT_ENA bit 13).
    fn cpu_enabled(&self) -> u32 {
        (0..PINS)
            .filter(|&p| self.pin[p] & (1 << 13) != 0)
            .fold(0, |acc, p| acc | 1 << p)
    }

    pub fn irq(&self) -> bool {
        self.status & self.cpu_enabled() != 0
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            OUT | OUT_W1TS | OUT_W1TC => self.out,
            ENABLE | ENABLE_W1TS | ENABLE_W1TC => self.enable,
            STRAP => self.strap,
            IN => self.sampled,
            STATUS | STATUS_W1TS | STATUS_W1TC => self.status,
            PCPU_INT => self.status & self.cpu_enabled(),
            PCPU_NMI_INT => 0,
            o @ PIN0..PIN_END => self.pin[((o - PIN0) / 4) as usize],
            STATUS_NEXT => self.status,
            o @ FUNC_OUT0..0x5D0 => self.func_out[((o - FUNC_OUT0) / 4) as usize],
            DATE => 0x0220_1170,
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            OUT => self.out = value & ALL,
            OUT_W1TS => self.out |= value & ALL,
            OUT_W1TC => self.out &= !value,
            ENABLE => self.enable = value & ALL,
            ENABLE_W1TS => self.enable |= value & ALL,
            ENABLE_W1TC => self.enable &= !value,
            STATUS => self.status = value & ALL,
            STATUS_W1TS => self.status |= value & ALL,
            STATUS_W1TC => self.status &= !value,
            o @ PIN0..PIN_END => self.pin[((o - PIN0) / 4) as usize] = value,
            o @ FUNC_OUT0..0x5D0 => self.func_out[((o - FUNC_OUT0) / 4) as usize] = value & 0x7FF,
            IN | STRAP | PCPU_INT | PCPU_NMI_INT | STATUS_NEXT | DATE => {}
            o => self.regs.set(o, value),
        }
        // a level interrupt cleared while its level holds comes back
        self.sample();
    }

    /// IO MUX: the pads' registers from 0x04.
    pub fn iomux_read(&self, offset: u32) -> u32 {
        match offset {
            o @ 0x04..0x80 => self.iomux[((o - 4) / 4) as usize],
            0xFC => 0x0220_7202,
            o => self.iomux_regs.get(o),
        }
    }

    pub fn iomux_write(&mut self, offset: u32, value: u32) {
        match offset {
            o @ 0x04..0x80 => self.iomux[((o - 4) / 4) as usize] = value,
            0xFC => {}
            o => self.iomux_regs.set(o, value),
        }
        self.sample();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_falling_edge_on_a_pulled_up_button_interrupts() {
        let mut g = Gpio::new();
        // GPIO9: pull-up, input enable; falling edge, CPU interrupt
        g.iomux_write(4 + 4 * 9, (1 << 8) | (1 << 9));
        g.write(PIN0 + 4 * 9, (2 << 7) | (1 << 13));
        assert!(!g.irq());
        g.set_input(9, Some(false));
        assert!(g.irq());
        assert_eq!(g.read(PCPU_INT), 1 << 9);
        g.write(STATUS_W1TC, 1 << 9);
        assert!(!g.irq());
    }

    #[test]
    fn gpio_outputs_drive_their_pads() {
        let mut g = Gpio::new();
        g.write(ENABLE_W1TS, 1 << 15);
        g.write(OUT_W1TS, 1 << 15);
        assert_eq!(g.levels() & (1 << 15), 1 << 15);
        assert_eq!(g.read(IN) & (1 << 15), 1 << 15);
        // a pad given to SPI2's chip select idles high
        g.write(FUNC_OUT0 + 4 * 14, signal::FSPICS0);
        assert_eq!(g.levels() & (1 << 14), 1 << 14);
        assert_eq!(g.pins_of(signal::FSPICS0), 1 << 14);
    }
}

//! The interrupts: the interrupt matrix (INTERRUPT_CORE0, 0x6001_0000), which
//! routes each of the 77 peripheral sources to one of the CPU's 32 interrupt
//! lines; the PLIC_MX registers (0x2000_1000), which enable each line, set
//! its type, priority and the threshold; and INTPRI (0x600C_5000), whose
//! CPU_INTR_FROM_CPU registers raise sources 22 to 25 by software.
//!
//! A line is pending while it is enabled, its priority is at least the
//! threshold, and one of the sources mapped to it is high (a level line) or
//! went high since the line was last cleared through MXINT_CLEAR (an edge
//! line). Line 0 is no line: a source mapped to 0 is disconnected. The core
//! takes the pending line of the highest priority, the lowest of them on a
//! tie, with mcause = 0x8000_0000 | line (see [`crate::machine`]).

use super::regfile::RegFile;

pub const SOURCES: usize = 77;
pub const LINES: usize = 32;

/// The software interrupt sources (FROM_CPU_INTR0..3).
const FROM_CPU_SOURCE: u32 = 22;

pub struct Intc {
    /// Source to line.
    map: [u8; SOURCES],
    enable: u32,
    edge: u32,
    priority: [u8; LINES],
    threshold: u8,
    /// Edge lines latched since cleared.
    latched: u32,
    /// Line levels at the last [`Intc::update`].
    levels: u32,
    from_cpu: [bool; 4],
    matrix_regs: RegFile,
    intpri_regs: RegFile,
    plic_regs: RegFile,
}

impl Default for Intc {
    fn default() -> Self {
        Self::new()
    }
}

impl Intc {
    pub fn new() -> Self {
        Self {
            map: [0; SOURCES],
            enable: 0,
            edge: 0,
            priority: [0; LINES],
            threshold: 0,
            latched: 0,
            levels: 0,
            from_cpu: [false; 4],
            matrix_regs: RegFile::with(&[(0x7FC, 0x0220_1090)]),
            intpri_regs: RegFile::with(&[(0xA0, 0x0221_0220)]),
            plic_regs: RegFile::default(),
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// The sources INTPRI raises by software (bits 22 to 25).
    pub fn software_sources(&self) -> u128 {
        self.from_cpu
            .iter()
            .enumerate()
            .filter(|(_, on)| **on)
            .fold(0, |acc, (i, _)| acc | 1u128 << (FROM_CPU_SOURCE + i as u32))
    }

    /// The level of each line given the sources' levels.
    fn line_levels(&self, sources: u128) -> u32 {
        let mut levels = 0;
        for (source, &line) in self.map.iter().enumerate() {
            if line != 0 && sources & (1 << source) != 0 {
                levels |= 1 << line;
            }
        }
        levels
    }

    /// Takes the sources' levels: latches the edge lines that rose.
    pub fn update(&mut self, sources: u128) {
        let levels = self.line_levels(sources);
        self.latched |= levels & !self.levels & self.edge;
        self.levels = levels;
    }

    /// The lines asking for the core (EIP_STATUS).
    fn asserted(&self) -> u32 {
        (self.levels & !self.edge) | (self.latched & self.edge)
    }

    /// The line the core would take now, if any.
    pub fn pending(&self) -> Option<u32> {
        let candidates = self.asserted() & self.enable & !1;
        let mut best: Option<(u8, u32)> = None;
        for line in 1..LINES as u32 {
            if candidates & (1 << line) == 0 {
                continue;
            }
            let priority = self.priority[line as usize];
            if priority == 0 || priority < self.threshold {
                continue;
            }
            if best.is_none_or(|(p, _)| priority > p) {
                best = Some((priority, line));
            }
        }
        best.map(|(_, line)| line)
    }

    /// INTERRUPT_CORE0.
    pub fn matrix_read(&self, offset: u32, sources: u128) -> u32 {
        match offset {
            o if o < 4 * SOURCES as u32 => u32::from(self.map[(o / 4) as usize]),
            0x134 | 0x138 | 0x13C => (sources >> (8 * (offset - 0x134))) as u32,
            o => self.matrix_regs.get(o),
        }
    }

    pub fn matrix_write(&mut self, offset: u32, value: u32) {
        match offset {
            o if o < 4 * SOURCES as u32 => self.map[(o / 4) as usize] = (value & 0x1F) as u8,
            0x134..=0x13C => {}
            o => self.matrix_regs.set(o, value),
        }
    }

    /// PLIC_MX.
    pub fn plic_read(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.enable,
            0x04 => self.edge,
            0x08 => 0,
            0x0C => self.asserted() & self.enable,
            o @ 0x10..0x90 => u32::from(self.priority[((o - 0x10) / 4) as usize]),
            0x90 => u32::from(self.threshold),
            o => self.plic_regs.get(o),
        }
    }

    pub fn plic_write(&mut self, offset: u32, value: u32) {
        match offset {
            0x00 => self.enable = value,
            0x04 => self.edge = value,
            0x08 => self.latched &= !value,
            0x0C => {}
            o @ 0x10..0x90 => self.priority[((o - 0x10) / 4) as usize] = (value & 0xF) as u8,
            0x90 => self.threshold = (value & 0xFF) as u8,
            o => self.plic_regs.set(o, value),
        }
    }

    /// INTPRI: its CPU_INTR_FROM_CPU registers; the rest keeps what is
    /// written.
    pub fn intpri_read(&self, offset: u32) -> u32 {
        match offset {
            o @ 0x90..0xA0 => u32::from(self.from_cpu[((o - 0x90) / 4) as usize]),
            o => self.intpri_regs.get(o),
        }
    }

    pub fn intpri_write(&mut self, offset: u32, value: u32) {
        match offset {
            o @ 0x90..0xA0 => self.from_cpu[((o - 0x90) / 4) as usize] = value & 1 != 0,
            o => self.intpri_regs.set(o, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mapped_enabled_source_above_the_threshold_is_pending() {
        let mut intc = Intc::new();
        intc.matrix_write(4 * 51, 5);
        intc.plic_write(0x00, 1 << 5);
        intc.plic_write(0x10 + 4 * 5, 3);
        intc.plic_write(0x90, 2);
        intc.update(1 << 51);
        assert_eq!(intc.pending(), Some(5));
        intc.plic_write(0x90, 4);
        assert_eq!(intc.pending(), None);
    }

    #[test]
    fn an_edge_line_stays_pending_until_cleared() {
        let mut intc = Intc::new();
        intc.matrix_write(4 * 30, 7);
        intc.plic_write(0x00, 1 << 7);
        intc.plic_write(0x04, 1 << 7);
        intc.plic_write(0x10 + 4 * 7, 1);
        intc.update(1 << 30);
        intc.update(0);
        assert_eq!(intc.pending(), Some(7));
        intc.plic_write(0x08, 1 << 7);
        assert_eq!(intc.pending(), None);
    }

    #[test]
    fn the_highest_priority_line_wins() {
        let mut intc = Intc::new();
        intc.matrix_write(4 * 22, 1);
        intc.matrix_write(4 * 57, 2);
        intc.plic_write(0x00, 0b110);
        intc.plic_write(0x10 + 4, 1);
        intc.plic_write(0x10 + 8, 2);
        intc.intpri_write(0x90, 1);
        let sources = intc.software_sources() | 1 << 57;
        intc.update(sources);
        assert_eq!(intc.pending(), Some(2));
    }
}

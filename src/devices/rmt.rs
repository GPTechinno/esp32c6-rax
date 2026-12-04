//! The RMT (0x6000_6000), transmit channels 0 and 1: TX_START sends the
//! pulse codes of the channel's memory (0x6000_6400, 48 words a channel)
//! up to the first code with a zero duration; the channel then raises
//! TX_END once they have gone out at its tick (the RMT clock, PCR's
//! selection and divider, divided by its DIV_CNT). A code is two pulses:
//! DURATION0 (14:0) at LEVEL0 (15), DURATION1 (30:16) at LEVEL1 (31).
//!
//! The pulses go to the board ([`Rmt::take_transmissions`]) when sent.
//! Channels 2 and 3 (receive) keep their registers and never receive; a
//! transmission longer than its memory (wrapping, refilled by threshold
//! events) ends at the memory's end.

use super::regfile::RegFile;

pub const RAM_OFFSET: u32 = 0x400;
pub const CHANNEL_WORDS: usize = 48;
const RAM_WORDS: usize = 4 * CHANNEL_WORDS;

const TX_CONF0: u32 = 0x10;
const INT_RAW: u32 = 0x38;
const INT_ST: u32 = 0x3C;
const INT_ENA: u32 = 0x40;
const INT_CLR: u32 = 0x44;
const SYS_CONF: u32 = 0x68;
const DATE: u32 = 0xCC;

const TX_START: u32 = 1 << 0;
const TX_STOP: u32 = 1 << 7;
const CONF_UPDATE: u32 = 1 << 24;

/// A transmission: the pulses (level, duration in picoseconds) a channel
/// sent from `start`.
#[derive(Debug, Clone)]
pub struct Transmission {
    pub channel: usize,
    pub start: u64,
    pub pulses: Vec<(bool, u64)>,
}

pub struct Rmt {
    ram: [u32; RAM_WORDS],
    tx_conf0: [u32; 2],
    int_raw: u32,
    int_ena: u32,
    /// The channels' transmissions in progress, by their end time.
    busy: [Option<u64>; 2],
    sent: Vec<Transmission>,
    regs: RegFile,
}

impl Default for Rmt {
    fn default() -> Self {
        Self::new()
    }
}

impl Rmt {
    pub fn new() -> Self {
        Self {
            ram: [0; RAM_WORDS],
            tx_conf0: [0x0071_0200; 2],
            int_raw: 0,
            int_ena: 0,
            busy: [None; 2],
            sent: Vec::new(),
            regs: RegFile::with(&[(SYS_CONF, 0x0500_0010), (DATE, 0x0220_1010)]),
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub fn irq(&self) -> bool {
        self.int_raw & self.int_ena != 0
    }

    /// The transmissions sent since the last call.
    pub fn take_transmissions(&mut self) -> Vec<Transmission> {
        std::mem::take(&mut self.sent)
    }

    pub fn next_event(&self) -> Option<u64> {
        self.busy.iter().flatten().copied().min()
    }

    /// Ends the transmissions due by `now`.
    pub fn update(&mut self, now: u64) {
        for ch in 0..2 {
            if self.busy[ch].is_some_and(|end| end <= now) {
                self.busy[ch] = None;
                self.int_raw |= 1 << ch;
            }
        }
    }

    /// Starts channel `ch`'s transmission at `now`, with the RMT clock at
    /// `clock` Hz.
    fn start(&mut self, ch: usize, now: u64, clock: u64) {
        let conf = self.tx_conf0[ch];
        let div = match (conf >> 8) & 0xFF {
            0 => 256,
            d => u64::from(d),
        };
        let tick = super::PS_PER_S * div / clock.max(1);
        let blocks = (((conf >> 16) & 7).max(1) as usize).min(4 - ch);
        let words = &self.ram[ch * CHANNEL_WORDS..(ch + blocks) * CHANNEL_WORDS];
        let mut pulses = Vec::new();
        'codes: for &code in words {
            for half in [code & 0xFFFF, code >> 16] {
                let duration = u64::from(half & 0x7FFF);
                if duration == 0 {
                    break 'codes;
                }
                pulses.push((half & 0x8000 != 0, duration * tick));
            }
        }
        let total: u64 = pulses.iter().map(|p| p.1).sum();
        self.busy[ch] = Some(now + total.max(1));
        self.sent.push(Transmission {
            channel: ch,
            start: now,
            pulses,
        });
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            o @ TX_CONF0..0x18 => self.tx_conf0[((o - TX_CONF0) / 4) as usize],
            INT_RAW => self.int_raw,
            INT_ST => self.int_raw & self.int_ena,
            INT_ENA => self.int_ena,
            o if o >= RAM_OFFSET && o < RAM_OFFSET + 4 * RAM_WORDS as u32 => {
                self.ram[((o - RAM_OFFSET) / 4) as usize]
            }
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, clock: u64) {
        match offset {
            o @ TX_CONF0..0x18 => {
                let ch = ((o - TX_CONF0) / 4) as usize;
                // TX_START, MEM_RD_RST, APB_MEM_RST, TX_STOP and CONF_UPDATE
                // act and read back zero
                self.tx_conf0[ch] = value & !(TX_START | 0b110 | TX_STOP | CONF_UPDATE);
                if value & TX_STOP != 0 {
                    self.busy[ch] = None;
                }
                if value & TX_START != 0 {
                    self.start(ch, now, clock);
                }
            }
            INT_ENA => self.int_ena = value,
            INT_CLR => self.int_raw &= !value,
            INT_RAW | INT_ST | DATE => {}
            o if o >= RAM_OFFSET && o < RAM_OFFSET + 4 * RAM_WORDS as u32 => {
                self.ram[((o - RAM_OFFSET) / 4) as usize] = value;
            }
            o => self.regs.set(o, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_codes_go_out_up_to_the_end_marker() {
        let mut rmt = Rmt::new();
        // 80 MHz, DIV_CNT 1: 12.5 ns a tick; a 1 then the end
        rmt.write(RAM_OFFSET, 64 | 0x8000 | (36 << 16), 0, 80_000_000);
        rmt.write(RAM_OFFSET + 4, 0, 0, 80_000_000);
        rmt.write(INT_ENA, 1, 0, 80_000_000);
        rmt.write(TX_CONF0, (1 << 8) | (1 << 16) | TX_START, 0, 80_000_000);
        let t = rmt.take_transmissions();
        assert_eq!(t[0].pulses, [(true, 800_000), (false, 450_000)]);
        assert_eq!(rmt.next_event(), Some(1_250_000));
        rmt.update(1_250_000);
        assert!(rmt.irq());
    }
}

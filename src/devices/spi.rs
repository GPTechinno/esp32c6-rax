//! SPI2 (0x6008_1000), the general-purpose SPI controller, as a master: a
//! transfer that the firmware starts (CMD's USR) sends its command, address
//! and data phases to the board's device on the bus ([`SpiDevice`]) at once,
//! with the pads' levels then (the chip select SPI2 drives low), and ends
//! after its bits at the SPI clock: USR then clears and TRANS_DONE rises.
//!
//! The data sent comes from the GDMA channel serving SPI2 when DMA_TX_ENA
//! is set, from W0-W15 otherwise; what the device answers goes to the GDMA
//! channel when DMA_RX_ENA is set (and one is armed), to W0-W15 otherwise.
//! The command phase sends USER2's value (its bit length from USER2), low
//! byte first; the address phase ADDR's high bits, high byte first.

use super::regfile::RegFile;

/// A device on SPI2's bus.
pub trait SpiDevice: Send {
    /// A transfer: `mosi` sent while the pads were at `pins`; the bytes the
    /// device answers on MISO, as many, or none.
    fn transaction(&mut self, at: u64, mosi: &[u8], pins: u32) -> Vec<u8>;
}

pub const CMD: u32 = 0x00;
const ADDR: u32 = 0x04;
const CLOCK: u32 = 0x0C;
const USER: u32 = 0x10;
const USER1: u32 = 0x14;
const USER2: u32 = 0x18;
const MS_DLEN: u32 = 0x1C;
const DMA_CONF: u32 = 0x30;
const DMA_INT_ENA: u32 = 0x34;
const DMA_INT_CLR: u32 = 0x38;
const DMA_INT_RAW: u32 = 0x3C;
const DMA_INT_ST: u32 = 0x40;
const DMA_INT_SET: u32 = 0x44;
const W0: u32 = 0x98;
const W_END: u32 = 0xD8;
const DATE: u32 = 0xF0;

const USR: u32 = 1 << 24;
const UPDATE: u32 = 1 << 23;
const TRANS_DONE: u32 = 1 << 12;

const USR_COMMAND: u32 = 1 << 31;
const USR_ADDR: u32 = 1 << 30;
const USR_DUMMY: u32 = 1 << 29;
const USR_MISO: u32 = 1 << 28;
const USR_MOSI: u32 = 1 << 27;
const USR_MOSI_HIGHPART: u32 = 1 << 25;
const USR_MISO_HIGHPART: u32 = 1 << 24;

const DMA_RX_ENA: u32 = 1 << 27;
const DMA_TX_ENA: u32 = 1 << 28;

/// What a transfer needs at its start.
#[derive(Debug, Clone, Copy)]
pub struct Plan {
    /// The data phase's bits less one (MS_DLEN).
    pub data_bits: u32,
    pub from_dma: bool,
    pub to_dma: bool,
    pub miso: bool,
    pub mosi: bool,
}

pub struct Spi {
    cmd: u32,
    w: [u32; 16],
    int_raw: u32,
    int_ena: u32,
    regs: RegFile,
    /// USR was set: the transfer starts at the next service.
    pub start_requested: bool,
    /// When the transfer in progress ends.
    pub busy_until: Option<u64>,
}

impl Default for Spi {
    fn default() -> Self {
        Self::new()
    }
}

impl Spi {
    pub fn new() -> Self {
        Self {
            cmd: 0,
            w: [0; 16],
            int_raw: 0,
            int_ena: 0,
            regs: RegFile::with(&[
                (CLOCK, 0x8000_3043),
                (USER, 0x8000_00C0),
                (DATE, 0x0220_7202),
            ]),
            start_requested: false,
            busy_until: None,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub fn irq(&self) -> bool {
        self.int_raw & self.int_ena != 0
    }

    /// The SPI clock from its source `source` (Hz).
    pub fn bit_rate(&self, source: u64) -> u64 {
        let clock = self.regs.get(CLOCK);
        if clock & (1 << 31) != 0 {
            return source;
        }
        let pre = u64::from((clock >> 18) & 0xF) + 1;
        let n = u64::from((clock >> 12) & 0x3F) + 1;
        (source / (pre * n)).max(1)
    }

    /// The transfer's phases.
    pub fn plan(&self) -> Plan {
        let user = self.regs.get(USER);
        let dma = self.regs.get(DMA_CONF);
        Plan {
            data_bits: self.regs.get(MS_DLEN) & 0x3_FFFF,
            from_dma: dma & DMA_TX_ENA != 0,
            to_dma: dma & DMA_RX_ENA != 0,
            miso: user & USR_MISO != 0,
            mosi: user & USR_MOSI != 0,
        }
    }

    /// The command and address bytes, and the bits of all phases before the
    /// data (dummy cycles included).
    pub fn preamble(&self) -> (Vec<u8>, u64) {
        let user = self.regs.get(USER);
        let mut bytes = Vec::new();
        let mut bits = 0u64;
        if user & USR_COMMAND != 0 {
            let user2 = self.regs.get(USER2);
            let n = (user2 >> 28) + 1;
            bits += u64::from(n);
            let value = user2 & 0xFFFF;
            bytes.extend_from_slice(&value.to_le_bytes()[..n.div_ceil(8) as usize]);
        }
        if user & USR_ADDR != 0 {
            let n = (self.regs.get(USER1) >> 27) + 1;
            bits += u64::from(n);
            let addr = self.regs.get(ADDR);
            bytes.extend_from_slice(&addr.to_be_bytes()[..n.div_ceil(8) as usize]);
        }
        if user & USR_DUMMY != 0 {
            bits += u64::from(self.regs.get(USER1) & 0xFF) + 1;
        }
        (bytes, bits)
    }

    /// `len` bytes of W0-W15 (from W8 when USR_MOSI_HIGHPART is set).
    pub fn buffer(&self, len: usize) -> Vec<u8> {
        let start = if self.regs.get(USER) & USR_MOSI_HIGHPART != 0 {
            32
        } else {
            0
        };
        let bytes: Vec<u8> = self.w.iter().flat_map(|w| w.to_le_bytes()).collect();
        bytes[start..].iter().copied().cycle().take(len).collect()
    }

    /// Received bytes into W0-W15 (from W8 when USR_MISO_HIGHPART is set).
    pub fn fill_buffer(&mut self, data: &[u8]) {
        let start = if self.regs.get(USER) & USR_MISO_HIGHPART != 0 {
            32
        } else {
            0
        };
        let mut bytes: Vec<u8> = self.w.iter().flat_map(|w| w.to_le_bytes()).collect();
        for (i, &b) in data.iter().enumerate().take(64 - start) {
            bytes[start + i] = b;
        }
        for (i, w) in self.w.iter_mut().enumerate() {
            *w = u32::from_le_bytes(bytes[4 * i..4 * i + 4].try_into().unwrap_or([0; 4]));
        }
    }

    /// The transfer started, ending at `end`.
    pub fn started(&mut self, end: u64) {
        self.start_requested = false;
        self.busy_until = Some(end);
    }

    /// The transfer ended.
    pub fn finish(&mut self) {
        self.busy_until = None;
        self.cmd &= !USR;
        self.int_raw |= TRANS_DONE;
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            CMD => self.cmd,
            DMA_INT_RAW => self.int_raw,
            DMA_INT_ST => self.int_raw & self.int_ena,
            DMA_INT_ENA => self.int_ena,
            o @ W0..W_END => self.w[((o - W0) / 4) as usize],
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            CMD => {
                // UPDATE applies the configuration at once
                self.cmd = value & !UPDATE;
                if value & USR != 0 && self.busy_until.is_none() {
                    self.start_requested = true;
                }
            }
            DMA_INT_ENA => self.int_ena = value,
            DMA_INT_CLR => self.int_raw &= !value,
            DMA_INT_SET => self.int_raw |= value,
            DMA_INT_RAW | DMA_INT_ST | DATE => {}
            o @ W0..W_END => self.w[((o - W0) / 4) as usize] = value,
            o => self.regs.set(o, value),
        }
    }
}

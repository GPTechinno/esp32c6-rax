//! The UARTs (UART0 0x6000_0000, UART1 0x6000_1000), transmit side: what the
//! firmware writes to the FIFO goes out at once ([`Uart::take_output`]); the
//! FIFO never fills, nothing is received.

use super::regfile::RegFile;

const FIFO: u32 = 0x00;
const STATUS: u32 = 0x1C;
const DATE: u32 = 0x8C;

pub struct Uart {
    output: Vec<u8>,
    regs: RegFile,
}

impl Default for Uart {
    fn default() -> Self {
        Self::new()
    }
}

impl Uart {
    pub fn new() -> Self {
        Self {
            output: Vec::new(),
            regs: RegFile::default(),
        }
    }

    pub fn reset(&mut self) {
        self.regs = RegFile::default();
    }

    pub fn take_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.output)
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            FIFO => 0,
            // TXFIFO_CNT (25:16) and RXFIFO_CNT (9:0) zero; the lines idle
            // high (RXD 15, CTSN 14, DSRN 13, TXD 31, RTSN 30, DTRN 29)
            STATUS => (1 << 15) | (1 << 14) | (1 << 13) | (1 << 31) | (1 << 30) | (1 << 29),
            DATE => 0x0220_0505,
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            FIFO => self.output.push(value as u8),
            STATUS | DATE => {}
            o => self.regs.set(o, value),
        }
    }
}

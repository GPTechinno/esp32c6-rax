//! The I2C controller (I2C0 at 0x6000_4000), master mode, with the devices
//! on its bus.
//!
//! The firmware fills the TX FIFO (DATA, or the TX FIFO window from 0x100)
//! and the command list (COMD0..7, 0x58..0x74: BYTE_NUM bits 7:0,
//! ACK_CHECK_EN 8, ACK_EXP 9, ACK_VALUE 10, OPCODE 13:11 (1 WRITE, 2 STOP,
//! 3 READ, 4 END, 6 RSTART), COMMAND_DONE 31) and sets CTR.TRANS_START. The
//! controller runs the commands against the devices on its bus at once,
//! each command it ran marked done; the bytes read wait in the RX FIFO
//! (DATA); the interrupts (TRANS_COMPLETE after a STOP, END_DETECT after an
//! END, NACK when an acknowledge check fails, which ends the transfer with a
//! STOP) rise when the bus time of the transfer has elapsed: 9 bits a byte,
//! 2 for a START or a STOP, a bit lasting the sum of SCL_LOW_PERIOD plus
//! one, SCL_HIGH_PERIOD and SCL_WAIT_HIGH_PERIOD in cycles of the
//! controller's clock (PCR's I2C_SCLK_CONF). SR.BUS_BUSY holds meanwhile;
//! SR.RESP_REC is set by a transfer that ended without a NACK.
//! FIFO_ST's pointers count the bytes through each FIFO since its reset: the
//! TX read pointer tells an address NACK (1) from a data NACK.
//!
//! An address with no device does not acknowledge. SCL_SP_CONF's
//! SCL_RST_SLV_EN (the pulses that free a stuck bus) clears at once; FSM_RST
//! and CONF_UPGATE are taken at once. Not modelled: slave mode, the timeouts
//! (no device stretches the clock), arbitration, the FIFO watermarks beyond
//! their raw bits, 10-bit addresses, the low-power I2C (LP_I2C0).

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex};

use super::PS_PER_S;
use super::regfile::RegFile;

/// A device on the I2C bus, as the controller sees it: the trait of the `i2c-target` crate, which
/// the device models of driver crates implement.
pub use i2c_target::I2cTarget as I2cDevice;

/// What went on the bus, for a board to show.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum I2cEvent {
    /// A START (or repeated START) and its address byte, acknowledged or not.
    Start {
        address: u8,
        read: bool,
        ack: bool,
    },
    /// A byte the master wrote, and the device's acknowledge.
    Write {
        byte: u8,
        ack: bool,
    },
    /// A byte the master read, and the master's acknowledge.
    Read {
        byte: u8,
        ack: bool,
    },
    Stop,
}

const SCL_LOW_PERIOD: u32 = 0x00;
const CTR: u32 = 0x04;
const SR: u32 = 0x08;
const TO: u32 = 0x0C;
const FIFO_ST: u32 = 0x14;
const FIFO_CONF: u32 = 0x18;
const DATA: u32 = 0x1C;
const INT_RAW: u32 = 0x20;
const INT_CLR: u32 = 0x24;
const INT_ENA: u32 = 0x28;
const INT_STATUS: u32 = 0x2C;
const SCL_HIGH_PERIOD: u32 = 0x38;
const FILTER_CFG: u32 = 0x50;
const COMD0: u32 = 0x58;
const COMMANDS: u32 = 8;
const SCL_ST_TIME_OUT: u32 = 0x78;
const SCL_MAIN_ST_TIME_OUT: u32 = 0x7C;
const SCL_SP_CONF: u32 = 0x80;
const TXFIFO_START: u32 = 0x100;
const RXFIFO_START: u32 = 0x180;
const FIFO_END: u32 = 0x200;

/// The FIFOs' depth.
pub const FIFO_SIZE: usize = 32;

const CTR_TRANS_START: u32 = 1 << 5;
const CTR_FSM_RST: u32 = 1 << 10;
const CTR_CONF_UPGATE: u32 = 1 << 11;
const FIFO_CONF_RX_RST: u32 = 1 << 12;
const FIFO_CONF_TX_RST: u32 = 1 << 13;
const SCL_RST_SLV_EN: u32 = 1 << 0;

const SR_RESP_REC: u32 = 1 << 0;
const SR_BUS_BUSY: u32 = 1 << 4;
/// SR's bits 15:14 as they read at reset.
const SR_IDLE: u32 = 0xC000;

pub const INT_RXFIFO_WM: u32 = 1 << 0;
pub const INT_TXFIFO_WM: u32 = 1 << 1;
pub const INT_END_DETECT: u32 = 1 << 3;
pub const INT_BYTE_TRANS_DONE: u32 = 1 << 4;
pub const INT_TRANS_COMPLETE: u32 = 1 << 7;
pub const INT_TRANS_START: u32 = 1 << 9;
pub const INT_NACK: u32 = 1 << 10;

pub const OP_WRITE: u32 = 1;
pub const OP_STOP: u32 = 2;
pub const OP_READ: u32 = 3;
pub const OP_END: u32 = 4;
pub const OP_RSTART: u32 = 6;

const CMD_DONE: u32 = 1 << 31;

fn resets() -> RegFile {
    RegFile::with(&[
        (CTR, 0x0208),
        (TO, 0x10),
        (FIFO_CONF, 0x408B),
        (INT_RAW, INT_TXFIFO_WM),
        (0x40, 0x08),
        (0x44, 0x08),
        (0x48, 0x08),
        (0x4C, 0x08),
        (FILTER_CFG, 0x0300),
        (0x54, 0x0020_0000),
        (SCL_ST_TIME_OUT, 0x10),
        (SCL_MAIN_ST_TIME_OUT, 0x10),
    ])
}

pub struct I2c {
    regs: RegFile,
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    /// The bytes through each FIFO since its reset: TX written, TX read, RX
    /// written, RX read (FIFO_ST's pointers).
    tx_in: u32,
    tx_out: u32,
    rx_in: u32,
    rx_out: u32,
    devices: BTreeMap<u8, Box<dyn I2cDevice>>,
    /// The device addressed, between a START and a STOP.
    selected: Option<u8>,
    /// The next byte written is an address byte.
    expect_address: bool,
    /// A START went out since the last STOP.
    open: bool,
    /// The interrupt bits the running transfer raises, and when.
    pending: Option<(u64, u32)>,
    busy: bool,
    resp_rec: bool,
    /// The controller's clock, Hz.
    sclk: u64,
    /// What went on the bus, when recorded.
    pub log: Option<Vec<I2cEvent>>,
}

impl Default for I2c {
    fn default() -> Self {
        Self::new()
    }
}

impl I2c {
    pub fn new() -> Self {
        Self {
            regs: resets(),
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            tx_in: 0,
            tx_out: 0,
            rx_in: 0,
            rx_out: 0,
            devices: BTreeMap::new(),
            selected: None,
            expect_address: false,
            open: false,
            pending: None,
            busy: false,
            resp_rec: false,
            sclk: super::clocks::XTAL_HZ,
            log: None,
        }
    }

    /// The controller back to its reset state; the devices stay, a transfer
    /// under way ends with a STOP for its device.
    pub fn reset(&mut self) {
        self.release();
        self.regs = resets();
        self.tx.clear();
        self.rx.clear();
        (self.tx_in, self.tx_out, self.rx_in, self.rx_out) = (0, 0, 0, 0);
        self.pending = None;
        self.busy = false;
        self.resp_rec = false;
    }

    /// Puts `device` on the bus at the 7-bit `address`.
    pub fn attach(&mut self, address: u8, device: Box<dyn I2cDevice>) {
        self.devices.insert(address & 0x7F, device);
    }

    /// The controller's clock, Hz.
    pub fn set_clock(&mut self, hz: u64) {
        self.sclk = hz.max(1);
    }

    pub fn irq(&self) -> bool {
        self.regs.get(INT_RAW) & self.regs.get(INT_ENA) != 0
    }

    /// When the running transfer ends.
    pub fn next_event(&self) -> Option<u64> {
        self.pending.map(|(t, _)| t)
    }

    /// Ends the running transfer if its time has come; whether it did.
    pub fn update(&mut self, now: u64) -> bool {
        match self.pending {
            Some((t, bits)) if now >= t => {
                self.pending = None;
                self.busy = false;
                self.raise(bits);
                true
            }
            _ => false,
        }
    }

    fn raise(&mut self, bits: u32) {
        let raw = self.regs.get(INT_RAW) | bits;
        self.regs.set(INT_RAW, raw);
    }

    pub fn read(&mut self, offset: u32) -> u32 {
        match offset {
            SR => {
                let mut sr = SR_IDLE
                    | ((self.rx.len() as u32 & 0x3F) << 8)
                    | ((self.tx.len() as u32 & 0x3F) << 18);
                if self.resp_rec {
                    sr |= SR_RESP_REC;
                }
                if self.busy {
                    sr |= SR_BUS_BUSY;
                }
                sr
            }
            FIFO_ST => {
                let p = |n: u32| n % FIFO_SIZE as u32;
                p(self.rx_out)
                    | (p(self.rx_in) << 5)
                    | (p(self.tx_out) << 10)
                    | (p(self.tx_in) << 15)
            }
            DATA => self.pop_rx(),
            INT_STATUS => self.regs.get(INT_RAW) & self.regs.get(INT_ENA),
            o if (RXFIFO_START..FIFO_END).contains(&o) => self.pop_rx(),
            o if o < FIFO_END => self.regs.get(o),
            _ => 0,
        }
    }

    fn pop_rx(&mut self) -> u32 {
        match self.rx.pop_front() {
            Some(b) => {
                self.rx_out += 1;
                u32::from(b)
            }
            None => 0,
        }
    }

    fn push_tx(&mut self, byte: u8) {
        if self.tx.len() < FIFO_SIZE {
            self.tx.push_back(byte);
            self.tx_in += 1;
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64) {
        match offset {
            CTR => {
                self.regs.set(
                    CTR,
                    value & !(CTR_TRANS_START | CTR_FSM_RST | CTR_CONF_UPGATE),
                );
                if value & CTR_FSM_RST != 0 {
                    self.release();
                    self.busy = false;
                    self.pending = None;
                }
                if value & CTR_TRANS_START != 0 {
                    self.run(now);
                }
            }
            FIFO_CONF => {
                if value & FIFO_CONF_RX_RST != 0 {
                    self.rx.clear();
                    (self.rx_in, self.rx_out) = (0, 0);
                }
                if value & FIFO_CONF_TX_RST != 0 {
                    self.tx.clear();
                    (self.tx_in, self.tx_out) = (0, 0);
                }
                self.regs.set(FIFO_CONF, value);
            }
            DATA => self.push_tx(value as u8),
            o if (TXFIFO_START..RXFIFO_START).contains(&o) => self.push_tx(value as u8),
            INT_CLR => {
                let raw = self.regs.get(INT_RAW) & !value;
                self.regs.set(INT_RAW, raw);
            }
            // the pulses that free the bus take no time
            SCL_SP_CONF => self.regs.set(SCL_SP_CONF, value & !SCL_RST_SLV_EN),
            SR | FIFO_ST | INT_RAW | INT_STATUS => {}
            o if o < RXFIFO_START => self.regs.set(o, value),
            _ => {}
        }
    }

    /// One bit on the bus, picoseconds.
    fn bit_time(&self) -> u64 {
        let low = u64::from(self.regs.get(SCL_LOW_PERIOD) & 0x1FF) + 1;
        let high = self.regs.get(SCL_HIGH_PERIOD);
        let cycles = low + u64::from(high & 0x1FF) + u64::from((high >> 9) & 0x7F);
        (cycles.max(8) * PS_PER_S / self.sclk).max(PS_PER_S / 5_000_000)
    }

    fn note(&mut self, event: I2cEvent) {
        if let Some(log) = self.log.as_mut() {
            log.push(event);
        }
    }

    /// Runs the command list from COMD0 until an END, a STOP or a NACK.
    fn run(&mut self, now: u64) {
        let mut bits: u64 = 0;
        let mut raise = INT_TRANS_START;
        let mut nack = false;
        for i in 0..COMMANDS {
            let at = COMD0 + 4 * i;
            let cmd = self.regs.get(at);
            let op = (cmd >> 11) & 7;
            let count = match op {
                OP_WRITE | OP_READ => (cmd & 0xFF).max(1),
                _ => 0,
            };
            let ack_check = cmd & (1 << 8) != 0;
            let ack_exp = cmd & (1 << 9) != 0;
            let ack_value = cmd & (1 << 10) != 0;
            self.regs.set(at, cmd | CMD_DONE);
            match op {
                OP_RSTART => {
                    self.expect_address = true;
                    bits += 2;
                }
                OP_WRITE => {
                    for _ in 0..count {
                        let byte = self.tx.pop_front().unwrap_or(0xFF);
                        self.tx_out += 1;
                        bits += 9;
                        let acked = if self.expect_address {
                            self.address(byte)
                        } else {
                            let acked = match self.selected {
                                Some(a) => self.devices.get_mut(&a).is_some_and(|d| d.write(byte)),
                                None => false,
                            };
                            self.note(I2cEvent::Write { byte, ack: acked });
                            acked
                        };
                        // the acknowledge bit is low when the device acknowledges
                        if ack_check && !acked != ack_exp {
                            nack = true;
                            break;
                        }
                    }
                    raise |= INT_BYTE_TRANS_DONE;
                    if nack {
                        raise |= INT_NACK;
                        bits += 2;
                        self.release();
                        break;
                    }
                }
                OP_READ => {
                    // ACK_VALUE is the master's acknowledge of every byte
                    let ack = !ack_value;
                    for _ in 0..count {
                        bits += 9;
                        let byte = match self.selected {
                            Some(a) => self.devices.get_mut(&a).map_or(0xFF, |d| d.read(ack)),
                            None => 0xFF,
                        };
                        self.note(I2cEvent::Read { byte, ack });
                        if self.rx.len() < FIFO_SIZE {
                            self.rx.push_back(byte);
                            self.rx_in += 1;
                        }
                    }
                    raise |= INT_BYTE_TRANS_DONE | INT_RXFIFO_WM;
                }
                OP_STOP => {
                    bits += 2;
                    self.release();
                    raise |= INT_TRANS_COMPLETE;
                    break;
                }
                OP_END => {
                    raise |= INT_END_DETECT;
                    break;
                }
                _ => {}
            }
        }
        if self.tx.len() <= ((self.regs.get(FIFO_CONF) >> 5) & 0x1F) as usize {
            raise |= INT_TXFIFO_WM;
        }
        self.resp_rec = !nack;
        self.busy = true;
        self.pending = Some((now + bits.max(1) * self.bit_time(), raise));
    }

    /// An address byte after a START: the device at that address, if any,
    /// takes the transfer. Returns its acknowledge.
    fn address(&mut self, byte: u8) -> bool {
        self.expect_address = false;
        self.open = true;
        let (address, read) = (byte >> 1, byte & 1 != 0);
        let ack = match self.devices.get_mut(&address) {
            Some(d) => {
                self.selected = Some(address);
                d.start(read)
            }
            None => {
                self.selected = None;
                false
            }
        };
        self.note(I2cEvent::Start { address, read, ack });
        ack
    }

    /// A STOP: the device addressed lets go.
    fn release(&mut self) {
        if let Some(a) = self.selected.take()
            && let Some(d) = self.devices.get_mut(&a)
        {
            d.stop();
        }
        if std::mem::take(&mut self.open) {
            self.note(I2cEvent::Stop);
        }
        self.expect_address = false;
    }
}

/// A device of 256 byte registers, as most register devices are: the first
/// byte written after a START sets the register pointer, the next ones are
/// written from it on, and reads go from it on, the pointer moving one
/// register a byte (from 0xFF back to 0x00).
pub struct Registers {
    regs: Arc<Mutex<[u8; 256]>>,
    pointer: u8,
    /// The next byte written is the pointer.
    first: bool,
}

impl Default for Registers {
    fn default() -> Self {
        Self::new()
    }
}

impl Registers {
    pub fn new() -> Self {
        Self {
            regs: Arc::new(Mutex::new([0; 256])),
            pointer: 0,
            first: false,
        }
    }

    /// The registers, shared with the device.
    pub fn memory(&self) -> Arc<Mutex<[u8; 256]>> {
        self.regs.clone()
    }
}

impl I2cDevice for Registers {
    fn start(&mut self, read: bool) -> bool {
        self.first = !read;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.first {
            self.first = false;
            self.pointer = byte;
        } else {
            let mut regs = self.regs.lock().unwrap_or_else(|e| e.into_inner());
            regs[usize::from(self.pointer)] = byte;
            self.pointer = self.pointer.wrapping_add(1);
        }
        true
    }

    fn read(&mut self, _ack: bool) -> u8 {
        let byte = self.regs.lock().unwrap_or_else(|e| e.into_inner())[usize::from(self.pointer)];
        self.pointer = self.pointer.wrapping_add(1);
        byte
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PS_PER_US: u64 = 1_000_000;

    /// A command word.
    fn cmd(op: u32, count: u32, ack_check: bool, ack_value: bool) -> u32 {
        (op << 11) | (u32::from(ack_value) << 10) | (u32::from(ack_check) << 8) | count
    }

    /// The controller at 100 kHz from a 40 MHz clock, as esp-hal sets it,
    /// with a register device at 0x50.
    fn bus() -> (I2c, Arc<Mutex<[u8; 256]>>) {
        let mut i2c = I2c::new();
        i2c.write(SCL_LOW_PERIOD, 199, 0);
        i2c.write(SCL_HIGH_PERIOD, (98 << 9) | 102, 0);
        let dev = Registers::new();
        let regs = dev.memory();
        i2c.attach(0x50, Box::new(dev));
        (i2c, regs)
    }

    fn program(i2c: &mut I2c, commands: &[u32], tx: &[u8]) {
        i2c.write(FIFO_CONF, FIFO_CONF_RX_RST | FIFO_CONF_TX_RST, 0);
        i2c.write(FIFO_CONF, 0x408B, 0);
        i2c.write(INT_CLR, 0x7_FFFF, 0);
        for i in 0..COMMANDS {
            i2c.write(COMD0 + 4 * i, 0, 0);
        }
        for (i, &c) in commands.iter().enumerate() {
            i2c.write(COMD0 + 4 * i as u32, c, 0);
        }
        for &b in tx {
            i2c.write(DATA, u32::from(b), 0);
        }
    }

    /// Starts the transfer at `now`, runs it to its end; the interrupts it
    /// raised.
    fn transfer(i2c: &mut I2c, now: u64) -> u32 {
        i2c.write(CTR, 0x0213 | CTR_TRANS_START, now);
        assert_ne!(i2c.read(SR) & SR_BUS_BUSY, 0);
        let end = i2c.next_event().expect("a transfer under way");
        assert!(!i2c.update(end - 1));
        assert!(i2c.update(end));
        assert_eq!(i2c.read(SR) & SR_BUS_BUSY, 0);
        i2c.read(INT_RAW)
    }

    #[test]
    fn a_write_then_a_write_read_go_to_the_registers() {
        let (mut i2c, regs) = bus();
        // START, address + register + two bytes, STOP
        program(
            &mut i2c,
            &[
                cmd(OP_RSTART, 0, false, false),
                cmd(OP_WRITE, 4, true, false),
                cmd(OP_STOP, 0, false, false),
            ],
            &[0x50 << 1, 0x10, 0xAB, 0xCD],
        );
        let raised = transfer(&mut i2c, 0);
        assert_ne!(raised & INT_TRANS_COMPLETE, 0);
        assert_eq!(raised & INT_NACK, 0);
        assert_ne!(i2c.read(SR) & SR_RESP_REC, 0);
        assert_eq!(regs.lock().unwrap()[0x10..0x12], [0xAB, 0xCD]);
        for i in 0..3 {
            assert_ne!(i2c.read(COMD0 + 4 * i) & CMD_DONE, 0);
        }

        // START, address + register, END; then START, address to read, two
        // bytes (the last one not acknowledged), STOP
        program(
            &mut i2c,
            &[
                cmd(OP_RSTART, 0, false, false),
                cmd(OP_WRITE, 2, true, false),
                cmd(OP_END, 0, false, false),
            ],
            &[0x50 << 1, 0x10],
        );
        let raised = transfer(&mut i2c, 0);
        assert_ne!(raised & INT_END_DETECT, 0);
        assert_eq!(raised & INT_TRANS_COMPLETE, 0);
        program(
            &mut i2c,
            &[
                cmd(OP_RSTART, 0, false, false),
                cmd(OP_WRITE, 1, true, false),
                cmd(OP_READ, 1, false, false),
                cmd(OP_READ, 1, false, true),
                cmd(OP_STOP, 0, false, false),
            ],
            &[(0x50 << 1) | 1],
        );
        let raised = transfer(&mut i2c, 0);
        assert_ne!(raised & INT_TRANS_COMPLETE, 0);
        assert_eq!((i2c.read(SR) >> 8) & 0x3F, 2);
        assert_eq!([i2c.read(DATA), i2c.read(DATA)], [0xAB, 0xCD]);
        assert_eq!(i2c.read(FIFO_ST) & 0x1F, 2);
    }

    #[test]
    fn an_absent_address_is_not_acknowledged() {
        let (mut i2c, _) = bus();
        program(
            &mut i2c,
            &[
                cmd(OP_RSTART, 0, false, false),
                cmd(OP_WRITE, 2, true, false),
                cmd(OP_STOP, 0, false, false),
            ],
            &[0x51 << 1, 0x00],
        );
        let raised = transfer(&mut i2c, 0);
        assert_ne!(raised & INT_NACK, 0);
        assert_eq!(raised & INT_TRANS_COMPLETE, 0);
        assert_eq!(i2c.read(SR) & SR_RESP_REC, 0);
        // the TX FIFO's read pointer after the address byte only
        assert_eq!((i2c.read(FIFO_ST) >> 10) & 0x1F, 1);
        // the STOP was not reached
        assert_eq!(i2c.read(COMD0 + 8) & CMD_DONE, 0);
    }

    #[test]
    fn the_interrupt_follows_its_enable_and_clears() {
        let (mut i2c, _) = bus();
        i2c.write(INT_ENA, INT_TRANS_COMPLETE | INT_NACK, 0);
        program(
            &mut i2c,
            &[
                cmd(OP_RSTART, 0, false, false),
                cmd(OP_WRITE, 1, true, false),
                cmd(OP_STOP, 0, false, false),
            ],
            &[0x50 << 1],
        );
        assert!(!i2c.irq());
        transfer(&mut i2c, 0);
        assert!(i2c.irq());
        assert_eq!(i2c.read(INT_STATUS), INT_TRANS_COMPLETE);
        i2c.write(INT_CLR, INT_TRANS_COMPLETE, 0);
        assert!(!i2c.irq());
    }

    #[test]
    fn a_transfer_takes_its_bus_time() {
        let (mut i2c, _) = bus();
        // START, 3 bytes, STOP: 2 + 27 + 2 bits of 10 us at 100 kHz
        program(
            &mut i2c,
            &[
                cmd(OP_RSTART, 0, false, false),
                cmd(OP_WRITE, 3, true, false),
                cmd(OP_STOP, 0, false, false),
            ],
            &[0x50 << 1, 0x00, 0x01],
        );
        i2c.write(CTR, CTR_TRANS_START, 1000);
        assert_eq!(i2c.next_event(), Some(1000 + 31 * 10 * PS_PER_US));
    }

    #[test]
    fn the_bus_clear_and_the_fsm_reset_end_at_once() {
        let (mut i2c, _) = bus();
        i2c.write(SCL_SP_CONF, (9 << 1) | SCL_RST_SLV_EN, 0);
        assert_eq!(i2c.read(SCL_SP_CONF), 9 << 1);
        program(&mut i2c, &[cmd(OP_RSTART, 0, false, false)], &[]);
        i2c.write(CTR, CTR_TRANS_START, 0);
        i2c.write(CTR, CTR_FSM_RST, 0);
        assert_eq!(i2c.next_event(), None);
        assert_eq!(i2c.read(SR) & SR_BUS_BUSY, 0);
    }
}

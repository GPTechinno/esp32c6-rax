//! The peripherals and their place in the memory map: the high-power
//! peripherals from 0x6000_0000, the low-power ones from 0x600B_0000, the
//! CPU's PLIC registers at 0x2000_1000 and the CLINT's MSIP at 0x2000_1800
//! (the machine software interrupt, which the core takes).
//!
//! Modelled: the interrupt matrix and priorities ([`intc`]), SYSTIMER,
//! TIMG0 and TIMG1, the clocks (PCR, the analog I2C master), the USB
//! Serial/JTAG port, UART0 and UART1 (sending), GPIO and IO MUX, SPI2 and
//! the GDMA, the RMT (sending), the I2C controller with the devices on its
//! bus ([`i2c`]). The flash's MMU (SPI0's MMU registers) is
//! the bus's ([`crate::machine`]). The other peripherals are registers that
//! keep what is written, with a few reset values the firmware waits for;
//! the first access to each is reported ([`Peripherals::take_log`]), with
//! the PC that made it.
//!
//! A register is 32 bits; a narrower write changes its bytes, the other
//! bytes keeping their value (a FIFO takes the byte written).

pub mod clocks;
pub mod gdma;
pub mod gpio;
pub mod i2c;
pub mod intc;
pub mod regfile;
pub mod rmt;
pub mod spi;
pub mod systimer;
pub mod timg;
pub mod uart;
pub mod usb_serial_jtag;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use clocks::{Clocks, Freqs};
use gdma::{Gdma, Pulled};
use gpio::Gpio;
use i2c::I2c;
use intc::Intc;
use regfile::{RegFile, sub_read, sub_write};
use rmt::Rmt;
use spi::{Spi, SpiDevice};
use systimer::Systimer;
use timg::Timg;
use uart::Uart;
use usb_serial_jtag::UsbSerialJtag;

/// Picoseconds in a second: the unit of virtual time.
pub const PS_PER_S: u64 = 1_000_000_000_000;

/// The virtual time in picoseconds and the PC of the instruction running,
/// shared by the machine with the peripherals; `kick` asks the machine to
/// service the peripherals after the instruction (a register was written).
#[derive(Default)]
pub struct Clock {
    pub now: AtomicU64,
    pub pc: AtomicU32,
    pub kick: AtomicBool,
}

impl Clock {
    pub fn now(&self) -> u64 {
        self.now.load(Ordering::Relaxed)
    }

    pub fn pc(&self) -> u32 {
        self.pc.load(Ordering::Relaxed)
    }
}

/// Memory as the DMA sees it: the internal SRAM.
pub trait Memory {
    /// Reads `buf.len()` bytes at `address`; `false` if nothing is there.
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool;
    /// Writes `data` at `address`; `false` if nothing writable is there.
    fn write(&mut self, address: u32, data: &[u8]) -> bool;
}

/// Interrupt sources.
pub mod source {
    pub const FROM_CPU_INTR0: u32 = 22;
    pub const GPIO: u32 = 30;
    pub const USB_DEVICE: u32 = 48;
    pub const RMT: u32 = 49;
    pub const I2C_EXT0: u32 = 50;
    pub const TG0_T0: u32 = 51;
    pub const TG0_WDT: u32 = 53;
    pub const TG1_T0: u32 = 54;
    pub const TG1_WDT: u32 = 56;
    pub const SYSTIMER_TARGET0: u32 = 57;
    pub const DMA_IN_CH0: u32 = 66;
    pub const SPI2: u32 = 72;
}

pub const CLINT: u32 = 0x2000_0000;
pub const PLIC_MX: u32 = 0x2000_1000;
/// The CLINT's MSIP: bit 0 raises the core's machine software interrupt.
pub const CLINT_MSIP: u32 = CLINT + 0x1800;
pub const UART0: u32 = 0x6000_0000;
pub const UART1: u32 = 0x6000_1000;
pub const SPI0: u32 = 0x6000_2000;
pub const I2C0: u32 = 0x6000_4000;
pub const RMT: u32 = 0x6000_6000;
pub const TIMG0: u32 = 0x6000_8000;
pub const TIMG1: u32 = 0x6000_9000;
pub const SYSTIMER: u32 = 0x6000_A000;
pub const USB_DEVICE: u32 = 0x6000_F000;
pub const INTERRUPT_CORE0: u32 = 0x6001_0000;
pub const GDMA: u32 = 0x6008_0000;
pub const SPI2: u32 = 0x6008_1000;
pub const IO_MUX: u32 = 0x6009_0000;
pub const GPIO: u32 = 0x6009_1000;
pub const PCR: u32 = 0x6009_6000;
pub const I2C_ANA_MST: u32 = 0x600A_F800;
pub const LP_CLKRST: u32 = 0x600B_0400;
pub const LP_TIMER: u32 = 0x600B_0C00;
pub const INTPRI: u32 = 0x600C_5000;

/// The I2C controller's DATA register, its FIFO.
const I2C_DATA: u32 = 0x1C;

/// The RC slow clock that the LP timer counts, Hz.
const LP_TIMER_HZ: u64 = 136_000;

/// The reset values of registers outside the models that a firmware waits
/// for: (address, value).
const RESETS: &[(u32, u32)] = &[
    // LP_CLKRST RESET_CAUSE: power-on
    (LP_CLKRST + 0x10, 1),
];

/// A first access to a register outside the models.
#[derive(Debug, Clone, Copy)]
pub struct Access {
    pub address: u32,
    pub pc: u32,
    pub write: Option<u32>,
}

/// A SPI2 transfer in progress.
struct SpiTransfer {
    pulled: Option<Pulled>,
    /// The bytes read in the data phase, when it reads.
    miso: Option<Vec<u8>>,
    to_dma: bool,
}

pub struct Peripherals {
    clock: Arc<Clock>,
    pub clocks: Clocks,
    pub intc: Intc,
    pub systimer: Systimer,
    pub timg: [Timg; 2],
    pub usb_serial_jtag: UsbSerialJtag,
    pub uart: [Uart; 2],
    pub gpio: Gpio,
    pub spi2: Spi,
    pub gdma: Gdma,
    pub rmt: Rmt,
    pub i2c0: I2c,
    /// The CLINT's MSIP.
    pub msip: bool,
    spi2_device: Option<Box<dyn SpiDevice>>,
    spi2_transfer: Option<SpiTransfer>,
    lp_timer_latch: u64,
    others: RegFile,
    log: Vec<Access>,
    /// Report every access (address, value, PC) on stderr.
    pub trace: bool,
}

impl Peripherals {
    pub fn new(clock: Arc<Clock>) -> Self {
        Self {
            clock,
            clocks: Clocks::new(),
            intc: Intc::new(),
            systimer: Systimer::new(),
            timg: [Timg::new(), Timg::new()],
            usb_serial_jtag: UsbSerialJtag::new(),
            uart: [Uart::new(), Uart::new()],
            gpio: Gpio::new(),
            spi2: Spi::new(),
            gdma: Gdma::new(),
            rmt: Rmt::new(),
            i2c0: I2c::new(),
            msip: false,
            spi2_device: None,
            spi2_transfer: None,
            lp_timer_latch: 0,
            others: RegFile::with(RESETS),
            log: Vec::new(),
            trace: false,
        }
    }

    /// A chip reset at `now`: the peripherals' registers back to their reset
    /// values; the board's side (its pins, its devices) stays.
    pub fn reset(&mut self, now: u64) {
        self.clocks.reset();
        self.intc.reset();
        self.systimer.reset(now);
        for t in &mut self.timg {
            t.reset(now);
        }
        self.usb_serial_jtag.reset();
        for u in &mut self.uart {
            u.reset();
        }
        self.gpio.reset();
        self.spi2.reset();
        self.gdma.reset();
        self.rmt.reset();
        self.i2c0.reset();
        self.i2c0.set_clock(self.clocks.freqs().i2c0);
        self.spi2_transfer = None;
        self.others = RegFile::with(RESETS);
    }

    /// Puts `device` on SPI2's bus.
    pub fn attach_spi2(&mut self, device: Box<dyn SpiDevice>) {
        self.spi2_device = Some(device);
    }

    pub fn freqs(&self) -> Freqs {
        self.clocks.freqs()
    }

    /// The first accesses to registers outside the models since the last
    /// call.
    pub fn take_log(&mut self) -> Vec<Access> {
        std::mem::take(&mut self.log)
    }

    /// The interrupt sources' levels.
    pub fn sources(&self) -> u128 {
        let mut s = self.intc.software_sources();
        let mut set = |n: u32, on: bool| {
            if on {
                s |= 1 << n;
            }
        };
        set(source::GPIO, self.gpio.irq());
        set(source::USB_DEVICE, self.usb_serial_jtag.irq());
        set(source::RMT, self.rmt.irq());
        set(source::I2C_EXT0, self.i2c0.irq());
        let [t0, w0] = self.timg[0].irqs();
        let [t1, w1] = self.timg[1].irqs();
        set(source::TG0_T0, t0);
        set(source::TG0_WDT, w0);
        set(source::TG1_T0, t1);
        set(source::TG1_WDT, w1);
        for (i, on) in self.systimer.irqs().into_iter().enumerate() {
            set(source::SYSTIMER_TARGET0 + i as u32, on);
        }
        for (i, on) in self.gdma.irqs().into_iter().enumerate() {
            set(source::DMA_IN_CH0 + i as u32, on);
        }
        set(source::SPI2, self.spi2.irq());
        s
    }

    /// The CPU line pending, if any.
    pub fn pending_line(&self) -> Option<u32> {
        self.intc.pending()
    }

    fn read_word(&mut self, a: u32, now: u64) -> Option<u32> {
        Some(match a {
            a if (PLIC_MX..PLIC_MX + 0x400).contains(&a) => self.intc.plic_read(a - PLIC_MX),
            CLINT_MSIP => u32::from(self.msip),
            a if (UART0..UART0 + 0x1000).contains(&a) => self.uart[0].read(a - UART0),
            a if (UART1..UART1 + 0x1000).contains(&a) => self.uart[1].read(a - UART1),
            a if (RMT..RMT + 0x1000).contains(&a) => self.rmt.read(a - RMT),
            a if (I2C0..I2C0 + 0x1000).contains(&a) => self.i2c0.read(a - I2C0),
            a if (TIMG0..TIMG0 + 0x1000).contains(&a) => self.timg[0].read(a - TIMG0),
            a if (TIMG1..TIMG1 + 0x1000).contains(&a) => self.timg[1].read(a - TIMG1),
            a if (SYSTIMER..SYSTIMER + 0x1000).contains(&a) => self.systimer.read(a - SYSTIMER),
            a if (USB_DEVICE..USB_DEVICE + 0x1000).contains(&a) => {
                self.usb_serial_jtag.read(a - USB_DEVICE, now)
            }
            a if (INTERRUPT_CORE0..INTERRUPT_CORE0 + 0x1000).contains(&a) => {
                let sources = self.sources();
                self.intc.matrix_read(a - INTERRUPT_CORE0, sources)
            }
            a if (GDMA..GDMA + 0x1000).contains(&a) => self.gdma.read(a - GDMA),
            a if (SPI2..SPI2 + 0x1000).contains(&a) => self.spi2.read(a - SPI2),
            a if (IO_MUX..IO_MUX + 0x1000).contains(&a) => self.gpio.iomux_read(a - IO_MUX),
            a if (GPIO..GPIO + 0x800).contains(&a) => self.gpio.read(a - GPIO),
            a if (PCR..PCR + 0x1000).contains(&a) => self.clocks.pcr_read(a - PCR),
            a if (I2C_ANA_MST..I2C_ANA_MST + 0x800).contains(&a) => {
                self.clocks.ana_read(a - I2C_ANA_MST)
            }
            a if (LP_TIMER..LP_TIMER + 0x400).contains(&a) => match a - LP_TIMER {
                0x14 => self.lp_timer_latch as u32,
                0x18 => (self.lp_timer_latch >> 32) as u32 & 0xFFFF,
                _ => self.other_read(a),
            },
            a if (INTPRI..INTPRI + 0x1000).contains(&a) => self.intc.intpri_read(a - INTPRI),
            a if (CLINT..CLINT + 0x10_0000).contains(&a)
                || (0x6000_0000..0x6010_0000).contains(&a) =>
            {
                self.other_read(a)
            }
            _ => return None,
        })
    }

    fn other_read(&mut self, a: u32) -> u32 {
        if self.others.first(a) {
            self.log.push(Access {
                address: a,
                pc: self.clock.pc(),
                write: None,
            });
        }
        self.others.get(a)
    }

    fn write_word(&mut self, a: u32, value: u32, now: u64) -> bool {
        let clock = self.freqs();
        match a {
            a if (PLIC_MX..PLIC_MX + 0x400).contains(&a) => {
                self.intc.plic_write(a - PLIC_MX, value)
            }
            CLINT_MSIP => self.msip = value & 1 != 0,
            a if (UART0..UART0 + 0x1000).contains(&a) => self.uart[0].write(a - UART0, value),
            a if (UART1..UART1 + 0x1000).contains(&a) => self.uart[1].write(a - UART1, value),
            a if (RMT..RMT + 0x1000).contains(&a) => self.rmt.write(a - RMT, value, now, clock.rmt),
            a if (I2C0..I2C0 + 0x1000).contains(&a) => self.i2c0.write(a - I2C0, value, now),
            a if (TIMG0..TIMG0 + 0x1000).contains(&a) => self.timg[0].write(a - TIMG0, value, now),
            a if (TIMG1..TIMG1 + 0x1000).contains(&a) => self.timg[1].write(a - TIMG1, value, now),
            a if (SYSTIMER..SYSTIMER + 0x1000).contains(&a) => {
                self.systimer.write(a - SYSTIMER, value, now);
            }
            a if (USB_DEVICE..USB_DEVICE + 0x1000).contains(&a) => {
                self.usb_serial_jtag.write(a - USB_DEVICE, value)
            }
            a if (INTERRUPT_CORE0..INTERRUPT_CORE0 + 0x1000).contains(&a) => {
                self.intc.matrix_write(a - INTERRUPT_CORE0, value)
            }
            a if (GDMA..GDMA + 0x1000).contains(&a) => self.gdma.write(a - GDMA, value),
            a if (SPI2..SPI2 + 0x1000).contains(&a) => self.spi2.write(a - SPI2, value),
            a if (IO_MUX..IO_MUX + 0x1000).contains(&a) => self.gpio.iomux_write(a - IO_MUX, value),
            a if (GPIO..GPIO + 0x800).contains(&a) => self.gpio.write(a - GPIO, value),
            a if (PCR..PCR + 0x1000).contains(&a) => {
                self.clocks.pcr_write(a - PCR, value);
                let freqs = self.freqs();
                for (t, hz) in self.timg.iter_mut().zip(freqs.timg) {
                    t.set_source(hz, now);
                }
                self.i2c0.set_clock(freqs.i2c0);
                // a controller held in reset stays at its reset state
                if self.clocks.i2c0_in_reset() {
                    self.i2c0.reset();
                }
            }
            a if (I2C_ANA_MST..I2C_ANA_MST + 0x800).contains(&a) => {
                self.clocks.ana_write(a - I2C_ANA_MST, value)
            }
            a if (LP_TIMER..LP_TIMER + 0x400).contains(&a) => {
                // UPDATE: MAIN_TIMER_UPDATE (28) latches the counter
                if a - LP_TIMER == 0x10 && value & (1 << 28) != 0 {
                    self.lp_timer_latch =
                        (u128::from(now) * u128::from(LP_TIMER_HZ) / u128::from(PS_PER_S)) as u64;
                }
                self.other_write(a, value);
            }
            a if (INTPRI..INTPRI + 0x1000).contains(&a) => {
                self.intc.intpri_write(a - INTPRI, value)
            }
            a if (CLINT..CLINT + 0x10_0000).contains(&a)
                || (0x6000_0000..0x6010_0000).contains(&a) =>
            {
                self.other_write(a, value)
            }
            _ => return false,
        }
        true
    }

    fn other_write(&mut self, a: u32, value: u32) {
        if self.others.first(a) {
            self.log.push(Access {
                address: a,
                pc: self.clock.pc(),
                write: Some(value),
            });
        }
        self.others.set(a, value);
    }

    /// A FIFO register, which a narrow write fills with the byte written.
    fn is_fifo(a: u32) -> bool {
        a == USB_DEVICE || a == UART0 || a == UART1 || a == I2C0 + I2C_DATA
    }

    /// A read of `size` bytes at `address`; `None` if nothing is there.
    pub fn read(&mut self, address: u32, size: u32, now: u64) -> Option<u32> {
        let word = self.read_word(address & !3, now)?;
        let value = sub_read(word, address, size);
        if self.trace {
            eprintln!(
                "[mmio] {:#010x} rd {address:#010x} = {value:#010x}",
                self.clock.pc()
            );
        }
        Some(value)
    }

    /// A write of `size` bytes at `address`; `false` if nothing is there.
    pub fn write(&mut self, address: u32, size: u32, value: u32, now: u64) -> bool {
        let a = address & !3;
        let word = if size == 4 || Self::is_fifo(a) {
            value
        } else {
            match self.read_word(a, now) {
                Some(old) => sub_write(old, address, size, value),
                None => return false,
            }
        };
        if self.trace {
            eprintln!(
                "[mmio] {:#010x} wr {address:#010x} = {value:#010x}",
                self.clock.pc()
            );
        }
        let ok = self.write_word(a, word, now);
        if ok {
            self.clock.kick.store(true, Ordering::Relaxed);
        }
        ok
    }

    /// Starts the SPI2 transfer the firmware asked for.
    fn start_spi2(&mut self, now: u64, mem: &mut dyn Memory) {
        let plan = self.spi2.plan();
        let (mut bytes, pre_bits) = self.spi2.preamble();
        let preamble = bytes.len();
        let data_phase = plan.mosi || plan.miso;
        let data_len = if data_phase {
            (plan.data_bits as usize + 1).div_ceil(8)
        } else {
            0
        };
        let mut pulled = None;
        if plan.mosi {
            if plan.from_dma {
                let p = self.gdma.out_pull(gdma::peripheral::SPI2, data_len, mem);
                let mut data = p.as_ref().map(|p| p.data.clone()).unwrap_or_default();
                data.resize(data_len, 0);
                bytes.extend(data);
                pulled = p;
            } else {
                bytes.extend(self.spi2.buffer(data_len));
            }
        }
        let mut pins = self.gpio.levels();
        for sig in [gpio::signal::FSPICS0, 101, 102, 103, 104, 105] {
            pins &= !self.gpio.pins_of(sig);
        }
        let answer = match &mut self.spi2_device {
            Some(device) => device.transaction(now, &bytes, pins),
            None => Vec::new(),
        };
        let miso = plan.miso.then(|| {
            let mut data: Vec<u8> = answer.get(preamble..).unwrap_or_default().to_vec();
            data.resize(data_len, 0xFF);
            data
        });
        let bits = pre_bits
            + if data_phase {
                u64::from(plan.data_bits) + 1
            } else {
                0
            };
        let rate = self.spi2.bit_rate(self.freqs().spi2);
        let end = now + bits.max(1) * Freqs::period(rate);
        self.spi2.started(end);
        self.spi2_transfer = Some(SpiTransfer {
            pulled,
            miso,
            to_dma: plan.to_dma,
        });
    }

    /// Ends the SPI2 transfer in progress.
    fn finish_spi2(&mut self, mem: &mut dyn Memory) {
        self.spi2.finish();
        let Some(t) = self.spi2_transfer.take() else {
            return;
        };
        if let Some(p) = &t.pulled {
            self.gdma.out_done(p, mem);
        }
        if let Some(data) = t.miso
            && !(t.to_dma && self.gdma.in_push(gdma::peripheral::SPI2, &data, mem))
        {
            self.spi2.fill_buffer(&data);
        }
    }

    /// Advances the peripherals to `now` (the DMA reaching the memory
    /// through `mem`); the time of their next event.
    pub fn update(&mut self, now: u64, mem: &mut dyn Memory) -> Option<u64> {
        self.systimer.update(now);
        for t in &mut self.timg {
            t.update(now);
        }
        self.rmt.update(now);
        self.i2c0.update(now);
        if self.spi2.busy_until.is_some_and(|end| end <= now) {
            self.finish_spi2(mem);
        }
        if self.spi2.start_requested && self.spi2.busy_until.is_none() {
            self.start_spi2(now, mem);
        }
        let sources = self.sources();
        self.intc.update(sources);
        [
            self.systimer.next_event(),
            self.timg[0].next_event(now),
            self.timg[1].next_event(now),
            self.rmt.next_event(),
            self.i2c0.next_event(),
            self.spi2.busy_until,
        ]
        .into_iter()
        .flatten()
        .min()
    }
}

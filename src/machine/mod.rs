//! The chip: the high-power core, an RV32IMAC, on the bus, running a
//! firmware in virtual time.
//!
//! [`Esp32c6::new`] loads the firmware's ELF as the second-stage boot loader
//! leaves an application: its segments for the SRAM copied there, its
//! segments for the cache's window (0x4200_0000) written to the flash from
//! [`APP_OFFSET`] and the whole window mapped onto the flash from there,
//! the core at the ELF's entry in machine mode with MSTATUS.MIE set (the
//! ROM enables the interrupts before it runs the boot loader). The ROM image (the C6's
//! boot ROM, as Espressif's QEMU ships it) serves the ROM functions the
//! firmware calls; its data in the SRAM is set as its boot code would
//! (`g_ticks_per_us`, the crystal's 40).
//!
//! Time advances by one cycle of the CPU clock per instruction (40 MHz from
//! the crystal at reset, 160 MHz from the PLL once the firmware sets it).
//! While the core waits for an interrupt (WFI), time jumps to the next
//! peripheral event or the end of the run. The peripherals are serviced
//! between slices of instructions and after any instruction that wrote one
//! of their registers.
//!
//! The core's interrupts are the C6's: its 31 lines from the interrupt
//! matrix, taken when MSTATUS.MIE is set (MIE's bits are not looked at),
//! with mcause = 0x8000_0000 | line, MPIE, MIE and MPP as for any trap, the
//! PC at MTVEC's base plus 4 × line in vectored mode; and the machine
//! software interrupt (the CLINT's MSIP), taken as interrupt 3 when
//! MSTATUS.MIE and MIE.MSIE are set, below any line the matrix has pending
//! (PLIC_MX's threshold does not mask it). The custom CSRs (the
//! performance counters 0x7E0-0x7E2 and their user views 0x800-0x802) keep
//! what is written, the cycle counters (0x7E2, 0x802) counting the core's
//! cycles.
//!
//! The core runs each instruction decoded once: the decoded instructions of
//! the ROM, the flash and the RAM holding code (the ELF's executable RAM
//! segments) are kept, and forgotten when that RAM is written or the MMU
//! changes. The cycle and instret CSRs do not count.

mod bus;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use goblin::elf::{
    Elf,
    program_header::{PF_X, PT_LOAD},
};
use rax::isa::riscv::cpu::cause;
use rax::isa::riscv::{Insn, Isa, RiscVConfig, RiscVCpu, RiscVExit, Trap, decode_at};

use bus::Bus;
pub use bus::{
    FLASH_WINDOW, FLASH_WINDOW_SIZE, LP_SRAM_BASE, MMU_VALID, PAGE, ROM_BASE, ROM_SIZE, SRAM_BASE,
    SRAM_SIZE,
};

use crate::devices::clocks::Freqs;
use crate::devices::{Clock, Memory, Peripherals};

/// Instructions between two looks at the peripherals.
const SLICE: u32 = 256;

/// Where the application sits in the flash.
pub const APP_OFFSET: u32 = 0x1_0000;

/// The ROM's `g_ticks_per_us` (CPU cycles a microsecond), in the SRAM.
const ROM_TICKS_PER_US: u32 = 0x4087_FAA0;

const MSTATUS: u16 = 0x300;
const MTVEC: u16 = 0x305;
const MEPC: u16 = 0x341;
const MCAUSE: u16 = 0x342;
const MTVAL: u16 = 0x343;
const MIE: u16 = 0x304;
/// MIE.MSIE, the machine software interrupt's enable.
const MIE_MSIE: u64 = 1 << 3;
/// The machine software interrupt's cause.
const MSI_CAUSE: u64 = 3;
const MSTATUS_MIE: u64 = 1 << 3;
const MSTATUS_MPIE: u64 = 1 << 7;
const MSTATUS_MPP: u64 = 3 << 11;
/// The cycle counters (machine and user views).
const PCCR: [u16; 2] = [0x7E2, 0x802];

pub struct Config {
    /// The ROM image (`esp32c6-rom.bin`, 320 KB); without it the ROM reads
    /// zero.
    pub rom: Vec<u8>,
    /// The flash's size, bytes.
    pub flash_size: usize,
}

impl Config {
    pub fn new(rom: Vec<u8>) -> Self {
        Self {
            rom,
            flash_size: 4 << 20,
        }
    }
}

/// Why a run stopped early.
#[derive(Debug, Clone)]
pub enum Event {
    /// An EBREAK.
    Breakpoint { pc: u32 },
}

/// An exception the core took (not an interrupt): its PC, mcause, mtval.
#[derive(Debug, Clone, Copy)]
pub struct Exception {
    pub pc: u32,
    pub cause: u32,
    pub tval: u32,
}

pub struct Esp32c6 {
    cpu: RiscVCpu,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    /// Picoseconds.
    now: u64,
    next_event: Option<u64>,
    /// The CPU line pending, if any.
    pending: Option<u32>,
    /// The CLINT's machine software interrupt is pending.
    msip: bool,
    /// One cycle of the CPU clock, picoseconds.
    cycle: u64,
    entry: u32,
    pub instructions: u64,
    /// The core's cycles (one an instruction).
    pub cycles: u64,
    /// Time spent waiting for an interrupt, picoseconds.
    pub asleep: u64,
    /// The interrupts taken.
    pub interrupts: u64,
    /// The exceptions the core took, the last 16.
    pub exceptions: Vec<Exception>,
    /// The images loaded at power-on: (address, bytes).
    images: Vec<(u32, Vec<u8>)>,
    config: RiscVConfig,
    decoded: Decoded,
    code_written: Arc<AtomicBool>,
}

/// Decoded instructions, by their address (direct-mapped).
struct Decoded {
    tags: Vec<u32>,
    insns: Vec<Option<Insn>>,
}

const DECODED: usize = 1 << 18;
/// No instruction is at an odd address.
const EMPTY: u32 = 1;

impl Decoded {
    fn new() -> Self {
        Self {
            tags: vec![EMPTY; DECODED],
            insns: vec![None; DECODED],
        }
    }

    fn slot(pc: u32) -> usize {
        (pc as usize >> 1) & (DECODED - 1)
    }

    fn get(&self, pc: u32) -> Option<Insn> {
        let s = Self::slot(pc);
        if self.tags[s] == pc {
            self.insns[s]
        } else {
            None
        }
    }

    fn put(&mut self, pc: u32, insn: Insn) {
        let s = Self::slot(pc);
        self.tags[s] = pc;
        self.insns[s] = Some(insn);
    }

    fn clear(&mut self) {
        self.tags.fill(EMPTY);
    }
}

/// The SRAM as the DMA sees it, through the core's memory.
struct DmaMemory<'a> {
    memory: &'a mut dyn rax::isa::riscv::Memory,
}

fn in_sram(address: u32, len: usize) -> bool {
    address >= SRAM_BASE
        && u64::from(address) + len as u64 <= u64::from(SRAM_BASE) + SRAM_SIZE as u64
}

impl Memory for DmaMemory<'_> {
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool {
        in_sram(address, buf.len()) && self.memory.read(u64::from(address), buf).is_ok()
    }

    fn write(&mut self, address: u32, data: &[u8]) -> bool {
        in_sram(address, data.len()) && self.memory.write(u64::from(address), data).is_ok()
    }
}

impl Esp32c6 {
    /// The chip with `elf` loaded as the boot loader would, about to run its
    /// entry.
    pub fn new(cfg: Config, elf: &[u8]) -> Result<Self, String> {
        if cfg.rom.len() > ROM_SIZE {
            return Err(format!("a ROM of {} bytes: 320 KB at most", cfg.rom.len()));
        }
        if cfg.flash_size < (APP_OFFSET + PAGE) as usize || cfg.flash_size > 16 << 20 {
            return Err("the flash: from 128 KB to 16 MB".into());
        }
        let clock = Arc::new(Clock::default());
        let periph = Arc::new(Mutex::new(Peripherals::new(clock.clone())));
        let mut bus = Bus::new(periph.clone(), clock.clone(), cfg.rom, cfg.flash_size);
        // the cache's window onto the flash from the application on
        let pages = (cfg.flash_size as u32 - APP_OFFSET) / PAGE;
        for (i, entry) in bus.mmu.iter_mut().enumerate().take(pages as usize) {
            *entry = (APP_OFFSET / PAGE + i as u32) | MMU_VALID;
        }
        let image = Elf::parse(elf).map_err(|e| format!("ELF: {e}"))?;
        let mut images = Vec::new();
        for ph in image
            .program_headers
            .iter()
            .filter(|ph| ph.p_type == PT_LOAD && ph.p_filesz > 0)
        {
            let start = ph.p_offset as usize;
            let bytes = elf
                .get(start..start + ph.p_filesz as usize)
                .ok_or("ELF: segment beyond the file")?;
            let address = ph.p_vaddr as u32;
            if !bus.load(address, bytes) {
                return Err(format!(
                    "ELF: segment of {} bytes at {address:#010x} outside the memories",
                    bytes.len()
                ));
            }
            if bus.is_ram(address, bytes.len()) {
                images.push((address, bytes.to_vec()));
                if ph.p_flags & PF_X != 0 {
                    bus.code.push((address, address + bytes.len() as u32));
                }
            }
        }
        bus.load(ROM_TICKS_PER_US, &40u32.to_le_bytes());
        let isa = Isa {
            // the vendor CSRs as plain registers
            xsoteria: true,
            ..Isa::imac()
        };
        let config = RiscVConfig::rv32(isa);
        let code_written = bus.code_written.clone();
        let mut cpu = RiscVCpu::new(config, Box::new(bus));
        let entry = image.entry as u32;
        cpu.set_pc(u64::from(entry));
        // interrupts on, as the ROM leaves them
        let _ = cpu.csr_write(MSTATUS, MSTATUS_MIE);
        let mut machine = Self {
            cpu,
            periph,
            clock,
            now: 0,
            next_event: None,
            pending: None,
            msip: false,
            cycle: Freqs::period(crate::devices::clocks::XTAL_HZ),
            entry,
            instructions: 0,
            cycles: 0,
            asleep: 0,
            interrupts: 0,
            exceptions: Vec::new(),
            images,
            config,
            decoded: Decoded::new(),
            code_written,
        };
        machine.service();
        Ok(machine)
    }

    /// A chip reset (the RESET button): the peripherals back to their reset
    /// values, the application's RAM segments loaded again, the core at the
    /// entry. The flash and the board's side stay.
    pub fn reset(&mut self) {
        self.periph().reset(self.now);
        for (address, bytes) in &self.images {
            let _ = self.cpu.memory_mut().write(u64::from(*address), bytes);
        }
        let _ = self
            .cpu
            .memory_mut()
            .write(u64::from(ROM_TICKS_PER_US), &40u32.to_le_bytes());
        let _ = self.cpu.csr_write(MSTATUS, MSTATUS_MIE);
        let _ = self.cpu.csr_write(MIE, 0);
        self.cpu.set_pc(u64::from(self.entry));
        self.pending = None;
        self.msip = false;
        self.service();
    }

    pub fn periph(&self) -> MutexGuard<'_, Peripherals> {
        self.periph.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn cpu(&self) -> &RiscVCpu {
        &self.cpu
    }

    /// Virtual time, picoseconds.
    pub fn now(&self) -> u64 {
        self.now
    }

    pub fn pc(&self) -> u32 {
        self.cpu.pc() as u32
    }

    /// x0-x31.
    pub fn registers(&self) -> [u32; 32] {
        std::array::from_fn(|i| self.cpu.x(i as u8) as u32)
    }

    /// `len` bytes at `address` (memory or peripherals).
    pub fn read_bytes(&self, address: u32, len: usize) -> Option<Vec<u8>> {
        let mut buf = vec![0; len];
        self.cpu
            .memory()
            .read(u64::from(address), &mut buf)
            .ok()
            .map(|_| buf)
    }

    pub fn read_u32(&self, address: u32) -> Option<u32> {
        let bytes = self.read_bytes(address, 4)?;
        Some(u32::from_le_bytes(bytes.try_into().ok()?))
    }

    /// Runs for `duration` picoseconds of virtual time, or until an event.
    pub fn run_for(&mut self, duration: u64) -> Option<Event> {
        let end = self.now.saturating_add(duration);
        while self.now < end {
            let target = self.next_event.map_or(end, |t| t.clamp(self.now + 1, end));
            let mut slice = 0;
            while self.now < target && slice < SLICE {
                if self.pending.is_some() || self.msip {
                    self.take_interrupt();
                }
                let pc = self.pc();
                self.clock.pc.store(pc, Ordering::Relaxed);
                match self.step(pc) {
                    RiscVExit::Continue => {}
                    RiscVExit::Wfi => {
                        if self.pending.is_none() && !self.msi_enabled() {
                            self.tick();
                            self.sleep(target);
                            break;
                        }
                    }
                    RiscVExit::Ecall => self.cpu.deliver_ecall_trap(),
                    RiscVExit::Ebreak => return Some(Event::Breakpoint { pc }),
                    RiscVExit::Trap(trap) => {
                        if self.exceptions.len() == 16 {
                            self.exceptions.remove(0);
                        }
                        self.exceptions.push(Exception {
                            pc,
                            cause: trap.cause as u32,
                            tval: trap.tval as u32,
                        });
                    }
                }
                self.tick();
                slice += 1;
                if self.clock.kick.load(Ordering::Relaxed) {
                    break;
                }
            }
            self.clock.kick.store(false, Ordering::Relaxed);
            self.service();
        }
        None
    }

    /// One instruction's cycle.
    fn tick(&mut self) {
        self.now += self.cycle;
        self.instructions += 1;
        self.cycles += 1;
        self.clock.now.store(self.now, Ordering::Relaxed);
    }

    /// Runs the instruction at `pc`, decoded once; an exception it raises
    /// is taken.
    fn step(&mut self, pc: u32) -> RiscVExit {
        if self.code_written.swap(false, Ordering::Relaxed) {
            self.decoded.clear();
        }
        let insn = match self.decoded.get(pc) {
            Some(insn) => insn,
            None => {
                let decoded = decode_at(
                    self.cpu.memory(),
                    u64::from(pc),
                    self.config.xlen,
                    &self.config.isa,
                );
                match decoded {
                    Ok(insn) => {
                        self.decoded.put(pc, insn);
                        insn
                    }
                    Err(_) => {
                        let trap = Trap {
                            cause: cause::INSTR_ACCESS_FAULT,
                            tval: u64::from(pc),
                        };
                        self.enter_trap(trap.cause, trap.tval, u64::from(pc), false);
                        return RiscVExit::Trap(trap);
                    }
                }
            }
        };
        match self.cpu.execute_insn(&insn, u64::from(pc)) {
            Ok(exit) => exit,
            Err(trap) => {
                self.enter_trap(trap.cause, trap.tval, u64::from(pc), false);
                RiscVExit::Trap(trap)
            }
        }
    }

    /// Enters the machine-mode trap handler: MEPC = `epc`, MCAUSE, MTVAL,
    /// MPIE = MIE, MIE clear, MPP machine; the PC at MTVEC's base, plus 4 ×
    /// the cause for an interrupt in vectored mode.
    fn enter_trap(&mut self, cause: u64, tval: u64, epc: u64, interrupt: bool) {
        let mstatus = self.cpu.csr_read(MSTATUS).unwrap_or(0);
        let mpie = if mstatus & MSTATUS_MIE != 0 {
            MSTATUS_MPIE
        } else {
            0
        };
        let status = (mstatus & !(MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_MPP)) | mpie | MSTATUS_MPP;
        let _ = self.cpu.csr_write(MEPC, epc);
        let _ = self.cpu.csr_write(
            MCAUSE,
            if interrupt {
                0x8000_0000 | cause
            } else {
                cause
            },
        );
        let _ = self.cpu.csr_write(MTVAL, tval);
        let _ = self.cpu.csr_write(MSTATUS, status);
        let mtvec = self.cpu.csr_read(MTVEC).unwrap_or(0);
        let base = mtvec & !3;
        let vector = if interrupt && mtvec & 3 == 1 {
            base + 4 * cause
        } else {
            base
        };
        self.cpu.set_pc(vector);
    }

    /// The machine software interrupt is pending and MIE.MSIE lets it in.
    fn msi_enabled(&self) -> bool {
        self.msip && self.cpu.csr_read(MIE).unwrap_or(0) & MIE_MSIE != 0
    }

    /// Takes the pending line, else the machine software interrupt, if
    /// MSTATUS.MIE allows.
    fn take_interrupt(&mut self) {
        if self.cpu.csr_read(MSTATUS).unwrap_or(0) & MSTATUS_MIE == 0 {
            return;
        }
        let cause = match self.pending {
            Some(line) => u64::from(line),
            None if self.msi_enabled() => MSI_CAUSE,
            None => return,
        };
        let pc = self.cpu.pc();
        self.enter_trap(cause, 0, pc, true);
        self.interrupts += 1;
    }

    /// Waits for an interrupt until `target`.
    fn sleep(&mut self, target: u64) {
        let wake = target.max(self.now);
        self.asleep += wake - self.now;
        self.cycles += (wake - self.now) / self.cycle;
        self.now = wake;
        self.clock.now.store(self.now, Ordering::Relaxed);
    }

    /// Advances the peripherals, runs the DMA, updates the cycle counters
    /// and the pending line.
    fn service(&mut self) {
        let periph = self.periph.clone();
        let mut p = periph.lock().unwrap_or_else(|e| e.into_inner());
        let mut dma = DmaMemory {
            memory: self.cpu.memory_mut(),
        };
        self.next_event = p.update(self.now, &mut dma);
        self.pending = p.pending_line();
        self.msip = p.msip;
        self.cycle = Freqs::period(p.freqs().cpu);
        drop(p);
        for csr in PCCR {
            let _ = self.cpu.csr_write(csr, self.cycles & 0xFFFF_FFFF);
        }
    }
}

//! The memory map: the ROM at 0x4000_0000, the high-power SRAM at
//! 0x4080_0000, the low-power SRAM at 0x5000_0000, the flash through the
//! cache at 0x4200_0000, and the peripherals ([`Peripherals`]).
//!
//! The cache's window is 256 pages of 64 KB; each page reaches the flash
//! page its MMU entry names when the entry's VALID bit (9) is set. The MMU
//! entries are written and read through SPI0's MMU_ITEM_INDEX (0x380) and
//! MMU_ITEM_CONTENT (0x37C). A page without a valid entry, or a store to the
//! window, is an access fault.

use std::fmt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use rax::isa::riscv::{MemError, MemResult, Memory};

use crate::devices::{Clock, Peripherals, SPI0};

pub const ROM_BASE: u32 = 0x4000_0000;
pub const ROM_SIZE: usize = 0x5_0000;
pub const SRAM_BASE: u32 = 0x4080_0000;
pub const SRAM_SIZE: usize = 0x8_0000;
pub const LP_SRAM_BASE: u32 = 0x5000_0000;
pub const LP_SRAM_SIZE: usize = 0x4000;
pub const FLASH_WINDOW: u32 = 0x4200_0000;
pub const FLASH_WINDOW_SIZE: u32 = 0x100_0000;
pub const PAGE: u32 = 0x1_0000;
pub const MMU_ENTRIES: usize = (FLASH_WINDOW_SIZE / PAGE) as usize;
pub const MMU_VALID: u32 = 1 << 9;

const MMU_ITEM_CONTENT: u32 = SPI0 + 0x37C;
const MMU_ITEM_INDEX: u32 = SPI0 + 0x380;

pub struct Bus {
    pub rom: Vec<u8>,
    pub sram: Vec<u8>,
    pub lp_sram: Vec<u8>,
    pub flash: Vec<u8>,
    pub mmu: [u32; MMU_ENTRIES],
    mmu_index: u32,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    /// The RAM holding code (start, end), whose writes invalidate the
    /// core's decoded instructions, as do the MMU's.
    pub code: Vec<(u32, u32)>,
    pub code_written: Arc<AtomicBool>,
}

impl fmt::Debug for Bus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Bus")
            .field("flash", &self.flash.len())
            .finish_non_exhaustive()
    }
}

/// Where an access lands among the memories.
#[derive(Debug, Clone, Copy)]
enum Area {
    Rom(usize),
    Sram(usize),
    LpSram(usize),
    Flash(usize),
}

fn fault(addr: u64, size: usize) -> MemError {
    MemError::OutOfBounds { addr, size }
}

impl Bus {
    pub fn new(
        periph: Arc<Mutex<Peripherals>>,
        clock: Arc<Clock>,
        rom: Vec<u8>,
        flash_size: usize,
    ) -> Self {
        let mut rom = rom;
        rom.resize(ROM_SIZE, 0);
        Self {
            rom,
            sram: vec![0; SRAM_SIZE],
            lp_sram: vec![0; LP_SRAM_SIZE],
            flash: vec![0xFF; flash_size],
            mmu: [0; MMU_ENTRIES],
            mmu_index: 0,
            periph,
            clock,
            code: Vec::new(),
            code_written: Arc::default(),
        }
    }

    /// The memory `address..address + len` falls in, if all of it does.
    fn area(&self, address: u64, len: usize) -> Option<Area> {
        let a = u32::try_from(address).ok()?;
        let end = u64::from(a) + len as u64;
        let within = |base: u32, size: usize| -> Option<usize> {
            (a >= base && end <= u64::from(base) + size as u64).then(|| (a - base) as usize)
        };
        if let Some(o) = within(SRAM_BASE, SRAM_SIZE) {
            return Some(Area::Sram(o));
        }
        if (FLASH_WINDOW..FLASH_WINDOW + FLASH_WINDOW_SIZE).contains(&a) {
            let o = a - FLASH_WINDOW;
            let entry = self.mmu[(o / PAGE) as usize];
            if entry & MMU_VALID == 0 || (o % PAGE) as usize + len > PAGE as usize {
                return None;
            }
            let f = ((entry & 0x1FF) * PAGE + o % PAGE) as usize;
            return (f + len <= self.flash.len()).then_some(Area::Flash(f));
        }
        if let Some(o) = within(ROM_BASE, ROM_SIZE) {
            return Some(Area::Rom(o));
        }
        if let Some(o) = within(LP_SRAM_BASE, LP_SRAM_SIZE) {
            return Some(Area::LpSram(o));
        }
        None
    }

    fn bytes(&self, area: Area, len: usize) -> &[u8] {
        match area {
            Area::Rom(o) => &self.rom[o..o + len],
            Area::Sram(o) => &self.sram[o..o + len],
            Area::LpSram(o) => &self.lp_sram[o..o + len],
            Area::Flash(o) => &self.flash[o..o + len],
        }
    }

    /// Writes `bytes` at `address` in the SRAM, the LP SRAM or the ROM
    /// (loading an image).
    pub fn load(&mut self, address: u32, bytes: &[u8]) -> bool {
        if (FLASH_WINDOW..FLASH_WINDOW + FLASH_WINDOW_SIZE).contains(&address)
            && (address % PAGE) as usize + bytes.len() > PAGE as usize
        {
            // page by page through the MMU
            let first = (PAGE - address % PAGE) as usize;
            let (head, tail) = bytes.split_at(first);
            return self.load(address, head) && self.load(address + first as u32, tail);
        }
        let target = match self.area(u64::from(address), bytes.len()) {
            Some(Area::Rom(o)) => &mut self.rom[o..],
            Some(Area::Sram(o)) => &mut self.sram[o..],
            Some(Area::LpSram(o)) => &mut self.lp_sram[o..],
            Some(Area::Flash(o)) => &mut self.flash[o..],
            None => return false,
        };
        target[..bytes.len()].copy_from_slice(bytes);
        true
    }

    /// Whether `address..address + len` is all in the SRAM or the LP SRAM.
    pub fn is_ram(&self, address: u32, len: usize) -> bool {
        matches!(
            self.area(u64::from(address), len),
            Some(Area::Sram(_) | Area::LpSram(_))
        )
    }

    fn mmio_read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        let len = buf.len();
        let a = u32::try_from(address).map_err(|_| fault(address, len))?;
        if a & !3 == MMU_ITEM_CONTENT || a & !3 == MMU_ITEM_INDEX {
            let word = if a & !3 == MMU_ITEM_CONTENT {
                self.mmu.get(self.mmu_index as usize).copied().unwrap_or(0)
            } else {
                self.mmu_index
            };
            let bytes = word.to_le_bytes();
            let o = (a & 3) as usize;
            if o + len > 4 {
                return Err(fault(address, len));
            }
            buf.copy_from_slice(&bytes[o..o + len]);
            return Ok(());
        }
        let mut p = self.periph.lock().unwrap_or_else(|e| e.into_inner());
        let now = self.clock.now();
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let value = p.read(at, size, now).ok_or_else(|| fault(address, len))?;
            buf[done..done + size as usize].copy_from_slice(&value.to_le_bytes()[..size as usize]);
            done += size as usize;
        }
        Ok(())
    }

    fn mmio_write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        let len = data.len();
        let a = u32::try_from(address).map_err(|_| fault(address, len))?;
        if a & !3 == MMU_ITEM_CONTENT || a & !3 == MMU_ITEM_INDEX {
            if len != 4 || a & 3 != 0 {
                return Err(fault(address, len));
            }
            let value = u32::from_le_bytes(data.try_into().unwrap_or([0; 4]));
            if a == MMU_ITEM_INDEX {
                self.mmu_index = value;
            } else if let Some(entry) = self.mmu.get_mut(self.mmu_index as usize) {
                *entry = value & 0x3FF;
                self.code_written.store(true, Ordering::Relaxed);
            }
            return Ok(());
        }
        let mut p = self.periph.lock().unwrap_or_else(|e| e.into_inner());
        let now = self.clock.now();
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let mut word = [0u8; 4];
            word[..size as usize].copy_from_slice(&data[done..done + size as usize]);
            if !p.write(at, size, u32::from_le_bytes(word), now) {
                return Err(fault(address, len));
            }
            done += size as usize;
        }
        Ok(())
    }
}

/// The widest aligned access at `address` for `remaining` bytes.
fn access_size(address: u32, remaining: usize) -> u32 {
    match remaining {
        n if n >= 4 && address.is_multiple_of(4) => 4,
        n if n >= 2 && address.is_multiple_of(2) => 2,
        _ => 1,
    }
}

impl Memory for Bus {
    fn read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        match self.area(address, buf.len()) {
            Some(area) => {
                buf.copy_from_slice(self.bytes(area, buf.len()));
                Ok(())
            }
            None => self.mmio_read(address, buf),
        }
    }

    fn write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        match self.area(address, data.len()) {
            Some(Area::Sram(o)) => {
                self.sram[o..o + data.len()].copy_from_slice(data);
                let (a, end) = (address as u32, address as u32 + data.len() as u32);
                if self.code.iter().any(|&(s, e)| a < e && end > s) {
                    self.code_written.store(true, Ordering::Relaxed);
                }
                Ok(())
            }
            Some(Area::LpSram(o)) => {
                self.lp_sram[o..o + data.len()].copy_from_slice(data);
                Ok(())
            }
            Some(Area::Rom(_) | Area::Flash(_)) => Err(fault(address, data.len())),
            None => self.mmio_write(address, data),
        }
    }

    fn probe(&self, address: u64, size: usize, write: bool) -> MemResult<()> {
        match self.area(address, size) {
            Some(Area::Sram(_) | Area::LpSram(_)) => Ok(()),
            Some(Area::Rom(_) | Area::Flash(_)) if !write => Ok(()),
            Some(_) => Err(fault(address, size)),
            // the peripherals answer what they map
            None => Ok(()),
        }
    }
}

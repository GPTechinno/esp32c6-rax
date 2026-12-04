//! GDMA (0x6008_0000): three channels, each with an IN side (peripheral to
//! memory) and an OUT side (memory to peripheral), serving the peripheral
//! their PERI_SEL selects (0: SPI2).
//!
//! A descriptor is three words: DW0 holds the buffer's size (11:0), the
//! number of bytes in it (23:12), SUC_EOF (30) and the owner (31, 1: the
//! DMA); DW1 the buffer's address; DW2 the next descriptor, 0 after the
//! last. OUTLINK_ADDR (INLINK_ADDR) holds the low 20 bits of the first
//! descriptor's address, the high bits are those of the internal SRAM;
//! descriptors and buffers are in the internal SRAM.
//!
//! OUTLINK_START arms the OUT side, whose FIFO then reads full; the
//! peripheral takes the chain's data
//! when it starts a transfer ([`Gdma::out_pull`]) and reports when it has
//! sent it ([`Gdma::out_done`]): the channel then raises OUT_DONE, and
//! OUT_EOF and OUT_TOTAL_EOF when it reached a descriptor with SUC_EOF set,
//! and gives the descriptors back to the CPU when OUT_AUTO_WRBACK is set.
//! INLINK_START arms the IN side, which takes the peripheral's data
//! ([`Gdma::in_push`]) into its descriptors, setting their lengths, the
//! last one's SUC_EOF, and raising IN_DONE and IN_SUC_EOF. A chain that
//! leaves the SRAM, or a descriptor the CPU owns while CHECK_OWNER is set,
//! raises DSCR_ERR.

use super::Memory;
use super::regfile::RegFile;

pub const CHANNELS: usize = 3;

/// PERI_SEL values.
pub mod peripheral {
    pub const SPI2: u32 = 0;
}

const SRAM_BASE: u32 = 0x4080_0000;
const SRAM_END: u32 = 0x4088_0000;
const LINK_HIGH: u32 = SRAM_BASE;

const CHANNEL_BASE: u32 = 0x70;
const CHANNEL_STRIDE: u32 = 0xC0;

// IN_INT_CHn at 0x00 + 0x10 n, OUT_INT_CHn at 0x30 + 0x10 n: RAW, ST, ENA, CLR

// Per-channel registers.
const IN_CONF1: u32 = 0x04;
const INFIFO_STATUS: u32 = 0x08;
const IN_LINK: u32 = 0x10;
const IN_SUC_EOF_DES_ADDR: u32 = 0x18;
const IN_DSCR: u32 = 0x20;
const IN_PERI_SEL: u32 = 0x30;
const OUT_CONF0: u32 = 0x60;
const OUT_CONF1: u32 = 0x64;
const OUTFIFO_STATUS: u32 = 0x68;
const OUT_LINK: u32 = 0x70;
const OUT_EOF_DES_ADDR: u32 = 0x78;
const OUT_EOF_BFR_DES_ADDR: u32 = 0x7C;
const OUT_DSCR: u32 = 0x80;
const OUT_PERI_SEL: u32 = 0x90;

// OUT interrupts.
const OUT_DONE: u32 = 1 << 0;
const OUT_EOF: u32 = 1 << 1;
const OUT_DSCR_ERR: u32 = 1 << 2;
const OUT_TOTAL_EOF: u32 = 1 << 3;
// IN interrupts.
const IN_DONE: u32 = 1 << 0;
const IN_SUC_EOF: u32 = 1 << 1;
const IN_DSCR_ERR: u32 = 1 << 3;
const IN_DSCR_EMPTY: u32 = 1 << 4;

const OWNER: u32 = 1 << 31;
const SUC_EOF: u32 = 1 << 30;
const CHECK_OWNER: u32 = 1 << 12;
const AUTO_WRBACK: u32 = 1 << 2;

#[derive(Default, Clone)]
struct Side {
    int_raw: u32,
    int_ena: u32,
    link: u32,
    /// The descriptor the side works on, while armed.
    armed: Option<u32>,
    peri_sel: u32,
    conf0: u32,
    conf1: u32,
    eof_des: u32,
    eof_bfr_des: u32,
    dscr: u32,
}

/// What a peripheral took from an OUT side, to report when sent.
#[derive(Debug, Clone)]
pub struct Pulled {
    pub channel: usize,
    pub data: Vec<u8>,
    /// The descriptors it went through, with whether the last had SUC_EOF.
    descriptors: Vec<u32>,
    eof: bool,
    error: bool,
}

pub struct Gdma {
    ins: [Side; CHANNELS],
    outs: [Side; CHANNELS],
    regs: RegFile,
}

impl Default for Gdma {
    fn default() -> Self {
        Self::new()
    }
}

fn address(low: u32) -> u32 {
    LINK_HIGH | (low & 0x000F_FFFF)
}

fn in_sram(a: u32, len: u32) -> bool {
    a >= SRAM_BASE && u64::from(a) + u64::from(len) <= u64::from(SRAM_END)
}

fn read_word(mem: &mut dyn Memory, a: u32) -> Option<u32> {
    let mut b = [0; 4];
    (in_sram(a, 4) && mem.read(a, &mut b)).then(|| u32::from_le_bytes(b))
}

impl Gdma {
    pub fn new() -> Self {
        let mut g = Self {
            ins: Default::default(),
            outs: Default::default(),
            regs: RegFile::default(),
        };
        g.reset();
        g
    }

    pub fn reset(&mut self) {
        for s in self.ins.iter_mut().chain(self.outs.iter_mut()) {
            *s = Side {
                peri_sel: 0x3F,
                ..Side::default()
            };
        }
        self.regs = RegFile::with(&[(0x68, 0x0220_1170)]);
    }

    /// Interrupt source levels: IN channels 0-2, then OUT channels 0-2.
    pub fn irqs(&self) -> [bool; 2 * CHANNELS] {
        let mut lines = [false; 2 * CHANNELS];
        for c in 0..CHANNELS {
            lines[c] = self.ins[c].int_raw & self.ins[c].int_ena != 0;
            lines[CHANNELS + c] = self.outs[c].int_raw & self.outs[c].int_ena != 0;
        }
        lines
    }

    fn armed_out(&self, peri: u32) -> Option<usize> {
        (0..CHANNELS).find(|&c| self.outs[c].peri_sel == peri && self.outs[c].armed.is_some())
    }

    /// Whether an OUT side serving `peri` is armed.
    pub fn out_ready(&self, peri: u32) -> bool {
        self.armed_out(peri).is_some()
    }

    /// Up to `len` bytes of the chain of the armed OUT side serving `peri`,
    /// read at once (the peripheral's transfer then sends them).
    pub fn out_pull(&mut self, peri: u32, len: usize, mem: &mut dyn Memory) -> Option<Pulled> {
        let channel = self.armed_out(peri)?;
        let side = &mut self.outs[channel];
        let mut at = side.armed?;
        let mut data = Vec::with_capacity(len);
        let mut descriptors = Vec::new();
        let mut eof = false;
        let mut error = false;
        while data.len() < len {
            let (Some(dw0), Some(buf), Some(next)) = (
                read_word(mem, at),
                read_word(mem, at + 4),
                read_word(mem, at + 8),
            ) else {
                error = true;
                break;
            };
            if side.conf1 & CHECK_OWNER != 0 && dw0 & OWNER == 0 {
                error = true;
                break;
            }
            let length = (dw0 >> 12) & 0xFFF;
            let mut chunk = vec![0; length as usize];
            if !in_sram(buf, length) || !mem.read(buf, &mut chunk) {
                error = true;
                break;
            }
            let want = (len - data.len()).min(chunk.len());
            data.extend_from_slice(&chunk[..want]);
            descriptors.push(at);
            side.dscr = next;
            if dw0 & SUC_EOF != 0 {
                eof = true;
                break;
            }
            if next == 0 {
                break;
            }
            at = next;
        }
        side.armed = None;
        Some(Pulled {
            channel,
            data,
            descriptors,
            eof,
            error,
        })
    }

    /// The peripheral sent what it pulled.
    pub fn out_done(&mut self, pulled: &Pulled, mem: &mut dyn Memory) {
        let side = &mut self.outs[pulled.channel];
        if pulled.error {
            side.int_raw |= OUT_DSCR_ERR;
        }
        if let Some(&last) = pulled.descriptors.last() {
            side.int_raw |= OUT_DONE;
            if pulled.eof {
                side.int_raw |= OUT_EOF | OUT_TOTAL_EOF;
                side.eof_des = last;
            }
            side.eof_bfr_des = last;
        }
        if side.conf0 & AUTO_WRBACK != 0 {
            for &d in &pulled.descriptors {
                if let Some(dw0) = read_word(mem, d) {
                    mem.write(d, &(dw0 & !OWNER).to_le_bytes());
                }
            }
        }
    }

    /// Writes a peripheral's received `data` through the armed IN side
    /// serving `peri`; `false` if none is armed.
    pub fn in_push(&mut self, peri: u32, data: &[u8], mem: &mut dyn Memory) -> bool {
        let Some(channel) =
            (0..CHANNELS).find(|&c| self.ins[c].peri_sel == peri && self.ins[c].armed.is_some())
        else {
            return false;
        };
        let side = &mut self.ins[channel];
        let mut at = side.armed.take().unwrap_or(0);
        let mut done = 0;
        loop {
            let (Some(dw0), Some(buf), Some(next)) = (
                read_word(mem, at),
                read_word(mem, at + 4),
                read_word(mem, at + 8),
            ) else {
                side.int_raw |= IN_DSCR_ERR;
                return true;
            };
            if side.conf1 & CHECK_OWNER != 0 && dw0 & OWNER == 0 {
                side.int_raw |= IN_DSCR_ERR;
                return true;
            }
            let size = dw0 & 0xFFF;
            let n = (data.len() - done).min(size as usize);
            if n > 0 && (!in_sram(buf, n as u32) || !mem.write(buf, &data[done..done + n])) {
                side.int_raw |= IN_DSCR_ERR;
                return true;
            }
            done += n;
            let last = done == data.len();
            let dw0 = (dw0 & !(OWNER | SUC_EOF | 0x00FF_F000))
                | ((n as u32) << 12)
                | if last { SUC_EOF } else { 0 };
            mem.write(at, &dw0.to_le_bytes());
            side.dscr = next;
            if last {
                side.int_raw |= IN_DONE | IN_SUC_EOF;
                side.eof_des = at;
                return true;
            }
            side.int_raw |= IN_DONE;
            if next == 0 {
                side.int_raw |= IN_DSCR_EMPTY;
                return true;
            }
            at = next;
        }
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            0x00..0x30 => {
                let s = &self.ins[(offset / 0x10) as usize];
                int_read(s, offset % 0x10)
            }
            0x30..0x60 => {
                let s = &self.outs[((offset - 0x30) / 0x10) as usize];
                int_read(s, offset % 0x10)
            }
            o if (CHANNEL_BASE..CHANNEL_BASE + CHANNEL_STRIDE * CHANNELS as u32).contains(&o) => {
                let c = ((o - CHANNEL_BASE) / CHANNEL_STRIDE) as usize;
                let r = (o - CHANNEL_BASE) % CHANNEL_STRIDE;
                let (i, out) = (&self.ins[c], &self.outs[c]);
                match r {
                    0x00 => i.conf0,
                    IN_CONF1 => i.conf1,
                    // the FIFOs are empty
                    INFIFO_STATUS => 1 << 1,
                    IN_LINK => (i.link & 0xF_FFFF) | if i.armed.is_none() { 1 << 24 } else { 0 },
                    IN_SUC_EOF_DES_ADDR => i.eof_des,
                    IN_DSCR => i.dscr,
                    IN_PERI_SEL => i.peri_sel,
                    OUT_CONF0 => out.conf0,
                    OUT_CONF1 => out.conf1,
                    // an armed chain has filled the FIFO (OUTFIFO_CNT 8:2), which
                    // is empty (bit 1) otherwise
                    OUTFIFO_STATUS => {
                        if out.armed.is_some() {
                            (64 << 2) | 1
                        } else {
                            1 << 1
                        }
                    }
                    OUT_LINK => {
                        (out.link & 0xF_FFFF) | if out.armed.is_none() { 1 << 23 } else { 0 }
                    }
                    OUT_EOF_DES_ADDR => out.eof_des,
                    OUT_EOF_BFR_DES_ADDR => out.eof_bfr_des,
                    OUT_DSCR => out.dscr,
                    OUT_PERI_SEL => out.peri_sel,
                    _ => self.regs.get(o),
                }
            }
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            0x00..0x30 => int_write(
                &mut self.ins[(offset / 0x10) as usize],
                offset % 0x10,
                value,
            ),
            0x30..0x60 => int_write(
                &mut self.outs[((offset - 0x30) / 0x10) as usize],
                offset % 0x10,
                value,
            ),
            o if (CHANNEL_BASE..CHANNEL_BASE + CHANNEL_STRIDE * CHANNELS as u32).contains(&o) => {
                let c = ((o - CHANNEL_BASE) / CHANNEL_STRIDE) as usize;
                let r = (o - CHANNEL_BASE) % CHANNEL_STRIDE;
                match r {
                    0x00 => {
                        // IN_RST
                        if value & 1 != 0 {
                            self.ins[c].armed = None;
                        }
                        self.ins[c].conf0 = value;
                    }
                    IN_CONF1 => self.ins[c].conf1 = value,
                    IN_LINK => {
                        let s = &mut self.ins[c];
                        s.link = value & 0xF_FFFF;
                        // STOP (21), START (22), RESTART (23)
                        if value & (1 << 21) != 0 {
                            s.armed = None;
                        }
                        if value & (1 << 22) != 0 {
                            s.armed = Some(address(s.link));
                        }
                        if value & (1 << 23) != 0 && s.dscr != 0 {
                            s.armed = Some(s.dscr);
                        }
                    }
                    IN_PERI_SEL => self.ins[c].peri_sel = value & 0x3F,
                    OUT_CONF0 => {
                        if value & 1 != 0 {
                            self.outs[c].armed = None;
                        }
                        self.outs[c].conf0 = value;
                    }
                    OUT_CONF1 => self.outs[c].conf1 = value,
                    OUT_LINK => {
                        let s = &mut self.outs[c];
                        s.link = value & 0xF_FFFF;
                        // STOP (20), START (21), RESTART (22)
                        if value & (1 << 20) != 0 {
                            s.armed = None;
                        }
                        if value & (1 << 21) != 0 {
                            s.armed = Some(address(s.link));
                        }
                        if value & (1 << 22) != 0 && s.dscr != 0 {
                            s.armed = Some(s.dscr);
                        }
                    }
                    OUT_PERI_SEL => self.outs[c].peri_sel = value & 0x3F,
                    INFIFO_STATUS | OUTFIFO_STATUS | IN_SUC_EOF_DES_ADDR | IN_DSCR
                    | OUT_EOF_DES_ADDR | OUT_EOF_BFR_DES_ADDR | OUT_DSCR => {}
                    _ => self.regs.set(o, value),
                }
            }
            0x68 => {}
            o => self.regs.set(o, value),
        }
    }
}

fn int_read(s: &Side, r: u32) -> u32 {
    match r {
        0x0 => s.int_raw,
        0x4 => s.int_raw & s.int_ena,
        0x8 => s.int_ena,
        _ => 0,
    }
}

fn int_write(s: &mut Side, r: u32, value: u32) {
    match r {
        0x8 => s.int_ena = value,
        0xC => s.int_raw &= !value,
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Ram(Vec<u8>);

    impl Memory for Ram {
        fn read(&mut self, a: u32, buf: &mut [u8]) -> bool {
            let o = (a - SRAM_BASE) as usize;
            buf.copy_from_slice(&self.0[o..o + buf.len()]);
            true
        }
        fn write(&mut self, a: u32, data: &[u8]) -> bool {
            let o = (a - SRAM_BASE) as usize;
            self.0[o..o + data.len()].copy_from_slice(data);
            true
        }
    }

    fn put(ram: &mut Ram, a: u32, words: &[u32]) {
        for (i, w) in words.iter().enumerate() {
            ram.write(a + 4 * i as u32, &w.to_le_bytes());
        }
    }

    #[test]
    fn an_out_chain_is_pulled_and_given_back() {
        let mut ram = Ram(vec![0; 0x1000]);
        // two descriptors of 3 and 2 bytes, the second with SUC_EOF
        put(
            &mut ram,
            SRAM_BASE,
            &[OWNER | (3 << 12) | 4, SRAM_BASE + 0x100, SRAM_BASE + 0x10],
        );
        put(
            &mut ram,
            SRAM_BASE + 0x10,
            &[OWNER | SUC_EOF | (2 << 12) | 4, SRAM_BASE + 0x200, 0],
        );
        ram.write(SRAM_BASE + 0x100, &[1, 2, 3]);
        ram.write(SRAM_BASE + 0x200, &[4, 5]);
        let mut g = Gdma::new();
        let ch = CHANNEL_BASE;
        g.write(ch + OUT_PERI_SEL, peripheral::SPI2);
        g.write(ch + OUT_CONF0, AUTO_WRBACK);
        g.write(0x30 + 0x8, OUT_TOTAL_EOF);
        g.write(ch + OUT_LINK, (1 << 21) | (SRAM_BASE & 0xF_FFFF));
        let pulled = g.out_pull(peripheral::SPI2, 5, &mut ram).unwrap();
        assert_eq!(pulled.data, [1, 2, 3, 4, 5]);
        g.out_done(&pulled, &mut ram);
        assert!(g.irqs()[CHANNELS]);
        let mut w = [0; 4];
        ram.read(SRAM_BASE + 0x10, &mut w);
        assert_eq!(u32::from_le_bytes(w) & OWNER, 0);
    }
}

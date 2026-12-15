//! The clocks: PCR (0x6009_6000), whose SYSCLK, CPU, AHB and APB dividers
//! give the core's clock, and whose clock selections and dividers give the
//! timer groups', the SPI controller's, the RMT's and the I2C controller's
//! (whose reset PCR also holds); and the analog I2C
//! master (I2C_ANA_MST, 0x600A_F800), through which the firmware sets up
//! the PLL: its transfers end at once, the registers of the analog blocks
//! behind it keep what is written, and the PLL's calibration is done.
//!
//! The PLL runs at 480 MHz, the crystal at 40 MHz, RC_FAST at 17.5 MHz.
//! Only the frequencies are modelled; the clock gates and resets of PCR
//! keep what is written.

use std::collections::HashMap;

use super::regfile::RegFile;

pub const XTAL_HZ: u64 = 40_000_000;
pub const PLL_HZ: u64 = 480_000_000;
pub const RC_FAST_HZ: u64 = 17_500_000;
pub const PLL_F80M_HZ: u64 = 80_000_000;

const SPI2_CLKM_CONF: u32 = 0xC4;
const I2C0_CONF: u32 = 0x20;
const I2C_SCLK_CONF: u32 = 0x24;
/// I2C0_CONF's I2C0_RST_EN.
const I2C0_RST_EN: u32 = 1 << 1;
const RMT_SCLK_CONF: u32 = 0x30;
const TIMG0_TIMER_CLK_CONF: u32 = 0x40;
const TIMG1_TIMER_CLK_CONF: u32 = 0x4C;
const SYSCLK_CONF: u32 = 0x110;
const CPU_FREQ_CONF: u32 = 0x118;
const AHB_FREQ_CONF: u32 = 0x11C;
const APB_FREQ_CONF: u32 = 0x120;

/// ANA_CONF0: the PLL calibration is done.
const ANA_CONF0: u32 = 0x18;
const CAL_DONE: u32 = 1 << 24;

/// The frequencies the clock tree gives, Hz.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Freqs {
    pub cpu: u64,
    pub ahb: u64,
    pub apb: u64,
    /// The source of the timer group's timer, before its prescaler.
    pub timg: [u64; 2],
    /// SPI2's source, before its dividers.
    pub spi2: u64,
    /// The RMT's clock after its fractional divider.
    pub rmt: u64,
    /// The I2C controller's clock after its fractional divider.
    pub i2c0: u64,
}

impl Freqs {
    /// One period of `hz`, picoseconds.
    pub fn period(hz: u64) -> u64 {
        super::PS_PER_S / hz.max(1)
    }
}

pub struct Clocks {
    pcr: RegFile,
    ana: RegFile,
    /// The analog blocks' registers: (block, register) to value.
    regi2c: HashMap<(u8, u8), u8>,
}

impl Default for Clocks {
    fn default() -> Self {
        Self::new()
    }
}

fn pcr_resets() -> RegFile {
    RegFile::with(&[
        (RMT_SCLK_CONF, 0x0050_1000),
        (TIMG0_TIMER_CLK_CONF, 0x0040_0000),
        (TIMG1_TIMER_CLK_CONF, 0x0040_0000),
        (SPI2_CLKM_CONF, 0x0040_0000),
        (I2C0_CONF, 0x01),
        (I2C_SCLK_CONF, 0x0040_0000),
        (SYSCLK_CONF, 0x2800_0200),
        (AHB_FREQ_CONF, 0x0300),
        // SYSCLK_FREQ_QUERY_0
        (0x124, 0x0001_E014),
        (0xFFC, 0x0220_0617),
    ])
}

impl Clocks {
    pub fn new() -> Self {
        Self {
            pcr: pcr_resets(),
            ana: RegFile::with(&[(ANA_CONF0, CAL_DONE)]),
            regi2c: HashMap::new(),
        }
    }

    pub fn reset(&mut self) {
        self.pcr = pcr_resets();
        self.ana = RegFile::with(&[(ANA_CONF0, CAL_DONE)]);
    }

    /// The root of the high-power clocks: the PLL divided by HS_DIV_NUM + 1,
    /// or the crystal or RC_FAST divided by LS_DIV_NUM + 1; and whether it
    /// is the PLL.
    fn hp_root(&self) -> (u64, bool) {
        let conf = self.pcr.get(SYSCLK_CONF);
        let ls = u64::from(conf & 0xFF) + 1;
        let hs = u64::from((conf >> 8) & 0xFF) + 1;
        match (conf >> 16) & 3 {
            1 => (PLL_HZ / hs, true),
            2 => (RC_FAST_HZ / ls, false),
            _ => (XTAL_HZ / ls, false),
        }
    }

    pub fn freqs(&self) -> Freqs {
        let (root, pll) = self.hp_root();
        let div = |reg: u32| {
            let v = self.pcr.get(reg);
            u64::from(if pll { (v >> 8) & 0xFF } else { v & 0xFF }) + 1
        };
        let cpu = root / div(CPU_FREQ_CONF);
        let ahb = root / div(AHB_FREQ_CONF);
        let apb = ahb / (u64::from(self.pcr.get(APB_FREQ_CONF) & 0xFF) + 1);
        // CLK_SEL (bits 21:20): 0 the crystal, 1 PLL_F80M, 2 RC_FAST
        let timg_source = |reg: u32| match (self.pcr.get(reg) >> 20) & 3 {
            1 => PLL_F80M_HZ,
            2 => RC_FAST_HZ,
            _ => XTAL_HZ,
        };
        let spi2 = timg_source(SPI2_CLKM_CONF);
        // RMT: SCLK_SEL 1 PLL_F80M, 2 RC_FAST, 3 the crystal, divided by
        // DIV_NUM + 1 + DIV_A / DIV_B (DIV_B bits 5:0, DIV_A bits 11:6)
        let rmt_conf = self.pcr.get(RMT_SCLK_CONF);
        let rmt_source = match (rmt_conf >> 20) & 3 {
            2 => RC_FAST_HZ,
            3 => XTAL_HZ,
            _ => PLL_F80M_HZ,
        };
        let num = u64::from((rmt_conf >> 12) & 0xFF) + 1;
        let (a, b) = (
            u64::from((rmt_conf >> 6) & 0x3F),
            u64::from(rmt_conf & 0x3F),
        );
        let rmt = if a != 0 && b != 0 {
            rmt_source * b / (num * b + a)
        } else {
            rmt_source / num
        };
        // I2C: SCLK_SEL (bit 20) 0 the crystal, 1 RC_FAST, divided by
        // DIV_NUM + 1 + DIV_A / DIV_B (DIV_NUM bits 19:12, DIV_B bits 11:6,
        // DIV_A bits 5:0)
        let i2c_conf = self.pcr.get(I2C_SCLK_CONF);
        let i2c_source = if i2c_conf & (1 << 20) != 0 {
            RC_FAST_HZ
        } else {
            XTAL_HZ
        };
        let num = u64::from((i2c_conf >> 12) & 0xFF) + 1;
        let (a, b) = (
            u64::from(i2c_conf & 0x3F),
            u64::from((i2c_conf >> 6) & 0x3F),
        );
        let i2c0 = if a != 0 && b != 0 {
            i2c_source * b / (num * b + a)
        } else {
            i2c_source / num
        };
        Freqs {
            cpu,
            ahb,
            apb,
            timg: [
                timg_source(TIMG0_TIMER_CLK_CONF),
                timg_source(TIMG1_TIMER_CLK_CONF),
            ],
            spi2,
            rmt,
            i2c0,
        }
    }

    /// Whether PCR holds the I2C controller in reset.
    pub fn i2c0_in_reset(&self) -> bool {
        self.pcr.get(I2C0_CONF) & I2C0_RST_EN != 0
    }

    pub fn pcr_read(&self, offset: u32) -> u32 {
        self.pcr.get(offset)
    }

    pub fn pcr_write(&mut self, offset: u32, value: u32) {
        match offset {
            // SYSCLK_CONF's crystal frequency is read-only
            SYSCLK_CONF => self.pcr.set(offset, (value & 0x00FF_FFFF) | (40 << 24)),
            0x124 | 0xFFC => {}
            o => self.pcr.set(o, value),
        }
    }

    /// I2C_ANA_MST.
    pub fn ana_read(&self, offset: u32) -> u32 {
        match offset {
            // I2C0_CTRL, I2C1_CTRL: never busy
            0x00 | 0x04 => self.ana.get(offset) & !(1 << 25),
            ANA_CONF0 => self.ana.get(offset) | CAL_DONE,
            0x34 => 0x0220_0611,
            o => self.ana.get(o),
        }
    }

    pub fn ana_write(&mut self, offset: u32, value: u32) {
        match offset {
            0x00 | 0x04 => {
                // SLAVE_ADDR (7:0), SLAVE_REG_ADDR (15:8), READ_WRITE (24:
                // 1 writes DATA (23:16)); a read leaves the register in DATA
                let block = (value & 0xFF) as u8;
                let reg = ((value >> 8) & 0xFF) as u8;
                let mut word = value & !(1 << 25);
                if value & (1 << 24) != 0 {
                    self.regi2c
                        .insert((block, reg), ((value >> 16) & 0xFF) as u8);
                } else {
                    let data = self.regi2c.get(&(block, reg)).copied().unwrap_or(0);
                    word = (word & !0x00FF_0000) | (u32::from(data) << 16);
                }
                self.ana.set(offset, word);
            }
            o => self.ana.set(o, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_core_runs_on_the_crystal_at_reset_then_on_the_pll() {
        let mut clocks = Clocks::new();
        assert_eq!(clocks.freqs().cpu, 40_000_000);
        // SOC_CLK_SEL = PLL, HS_DIV_NUM = 2: 160 MHz; CPU HS_DIV_NUM = 0
        clocks.pcr_write(SYSCLK_CONF, (1 << 16) | (2 << 8));
        clocks.pcr_write(CPU_FREQ_CONF, 0);
        clocks.pcr_write(AHB_FREQ_CONF, 3 << 8);
        let f = clocks.freqs();
        assert_eq!((f.cpu, f.ahb, f.apb), (160_000_000, 40_000_000, 40_000_000));
    }

    #[test]
    fn the_i2c_clock_follows_its_selection_and_divider() {
        let mut clocks = Clocks::new();
        assert_eq!(clocks.freqs().i2c0, XTAL_HZ);
        assert!(!clocks.i2c0_in_reset());
        // SCLK_EN, RC_FAST, DIV_NUM = 1
        clocks.pcr_write(I2C_SCLK_CONF, (1 << 22) | (1 << 20) | (1 << 12));
        assert_eq!(clocks.freqs().i2c0, RC_FAST_HZ / 2);
        // the crystal, DIV_NUM = 1, DIV_A / DIV_B = 1 / 2: 40 MHz / 2.5
        clocks.pcr_write(I2C_SCLK_CONF, (1 << 22) | (1 << 12) | (2 << 6) | 1);
        assert_eq!(clocks.freqs().i2c0, 16_000_000);
        clocks.pcr_write(I2C0_CONF, 0x01 | I2C0_RST_EN);
        assert!(clocks.i2c0_in_reset());
    }

    #[test]
    fn analog_registers_read_back_what_was_written() {
        let mut clocks = Clocks::new();
        clocks.ana_write(0, 0x66 | (5 << 8) | (1 << 24) | (0xAB << 16));
        clocks.ana_write(0, 0x66 | (5 << 8));
        assert_eq!((clocks.ana_read(0) >> 16) & 0xFF, 0xAB);
    }
}

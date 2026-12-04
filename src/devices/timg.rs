//! Timer groups (TIMG0 0x6000_8000, TIMG1 0x6000_9000): a 54-bit timer with
//! its alarm, the main watchdog (interrupt stages only) and the RTC slow
//! clock calibration.
//!
//! The timer counts its source (PCR's clock selection,
//! [`Freqs::timg`](super::clocks::Freqs::timg)) divided by its prescaler. A stage of the
//! watchdog that would reset the chip moves it to the next stage instead.

use super::PS_PER_S;

const WDTCONFIG0: u32 = 0x48;
const WDTFEED: u32 = 0x60;
const WDTWPROTECT: u32 = 0x64;
const RTCCALICFG: u32 = 0x68;
const RTCCALICFG1: u32 = 0x6C;
const INT_ENA: u32 = 0x70;
const INT_RAW: u32 = 0x74;
const INT_ST: u32 = 0x78;
const INT_CLR: u32 = 0x7C;
const RTCCALICFG2: u32 = 0x80;
const DATE: u32 = 0xF8;
const REGCLK: u32 = 0xFC;

const WDT_KEY: u32 = 0x50D8_3AA1;
const MASK54: u64 = (1 << 54) - 1;

/// The RC slow clock's frequency, which the calibration measures.
const RC_SLOW_HZ: u64 = 136_000;

#[derive(Default)]
struct Timer {
    config: u32,
    /// Count at `base_time`.
    base_value: u64,
    base_time: u64,
    latched: u64,
    alarm: u64,
    load: u64,
    load_lo: u32,
    load_hi: u32,
    alarm_lo: u32,
    alarm_hi: u32,
}

impl Timer {
    fn enabled(&self) -> bool {
        self.config & (1 << 31) != 0
    }

    fn increase(&self) -> bool {
        self.config & (1 << 30) != 0
    }

    fn alarm_en(&self) -> bool {
        self.config & (1 << 10) != 0
    }

    fn rate(&self, source: u64) -> u64 {
        let div = match (self.config >> 13) & 0xFFFF {
            0 => 65536,
            1 => 2,
            d => u64::from(d),
        };
        (source / div).max(1)
    }

    fn value(&self, now: u64, source: u64) -> u64 {
        if !self.enabled() {
            return self.base_value;
        }
        let ticks = (u128::from(now - self.base_time) * u128::from(self.rate(source))
            / u128::from(PS_PER_S)) as u64;
        if self.increase() {
            (self.base_value + ticks) & MASK54
        } else {
            self.base_value.wrapping_sub(ticks) & MASK54
        }
    }

    fn rebase(&mut self, now: u64, source: u64) {
        self.base_value = self.value(now, source);
        self.base_time = now;
    }

    /// Time the alarm fires, if armed.
    fn alarm_time(&self, now: u64, source: u64) -> Option<u64> {
        if !self.enabled() || !self.alarm_en() {
            return None;
        }
        let rate = self.rate(source);
        let value = self.value(now, source);
        let ticks = if self.increase() {
            self.alarm.wrapping_sub(value) & MASK54
        } else {
            value.wrapping_sub(self.alarm) & MASK54
        };
        if ticks == 0 || ticks > (1 << 53) {
            return Some(now);
        }
        // the first time the count reaches the alarm
        let elapsed =
            (u128::from(now - self.base_time) * u128::from(rate) / u128::from(PS_PER_S)) as u64;
        let target = elapsed + ticks;
        Some(
            self.base_time
                + (u128::from(target) * u128::from(PS_PER_S)).div_ceil(u128::from(rate)) as u64,
        )
    }
}

pub struct Timg {
    timer: Timer,
    /// The timer's source clock, Hz.
    source: u64,
    int_ena: u32,
    int_raw: u32,
    wdt_config: [u32; 6],
    wdt_protect: u32,
    wdt_stage: usize,
    wdt_stage_start: u64,
    rtccali: u32,
    rtccali1: u32,
    rtccali2: u32,
    regclk: u32,
}

impl Default for Timg {
    fn default() -> Self {
        Self::new()
    }
}

impl Timg {
    pub fn new() -> Self {
        let mut t = Timg {
            timer: Timer::default(),
            source: super::clocks::XTAL_HZ,
            int_ena: 0,
            int_raw: 0,
            wdt_config: [0; 6],
            wdt_protect: WDT_KEY,
            wdt_stage: 0,
            wdt_stage_start: 0,
            rtccali: 0x0001_1000,
            rtccali1: 0,
            rtccali2: 0,
            regclk: 0,
        };
        t.reset(0);
        t
    }

    pub fn reset(&mut self, now: u64) {
        self.timer = Timer {
            config: 0x6000_2000,
            base_time: now,
            ..Timer::default()
        };
        self.int_ena = 0;
        self.int_raw = 0;
        self.wdt_config = [
            0x0004_C000,
            0,
            26_000_000,
            0x07FF_FFFF,
            0x000F_FFFF,
            0x000F_FFFF,
        ];
        self.wdt_protect = WDT_KEY;
        self.wdt_stage = 0;
        self.wdt_stage_start = now;
        self.regclk = 0;
    }

    /// A new source clock for the timer from `now` on.
    pub fn set_source(&mut self, source: u64, now: u64) {
        if source != self.source {
            self.timer.rebase(now, self.source);
            self.source = source;
        }
    }

    /// Interrupt source levels: the timer, the watchdog.
    pub fn irqs(&self) -> [bool; 2] {
        let st = self.int_raw & self.int_ena;
        [st & 1 != 0, st & 2 != 0]
    }

    fn wdt_enabled(&self) -> bool {
        self.wdt_config[0] & (1 << 31) != 0
    }

    fn wdt_rate(&self) -> u64 {
        // the watchdog's clock (PCR's WDT clock selection, the crystal by
        // default) divided by its prescaler
        let prescale = u64::from(self.wdt_config[1] >> 16).max(1);
        (super::clocks::XTAL_HZ / prescale).max(1)
    }

    fn wdt_deadline(&self) -> Option<u64> {
        if !self.wdt_enabled() {
            return None;
        }
        let action = (self.wdt_config[0] >> (29 - 2 * self.wdt_stage as u32)) & 3;
        if action == 0 {
            return None;
        }
        let hold = u64::from(self.wdt_config[2 + self.wdt_stage]).max(1);
        Some(self.wdt_stage_start + hold * (PS_PER_S / self.wdt_rate()))
    }

    pub fn next_event(&self, now: u64) -> Option<u64> {
        let alarm = self.timer.alarm_time(now, self.source);
        alarm.into_iter().chain(self.wdt_deadline()).min()
    }

    /// Advances to `now`.
    pub fn update(&mut self, now: u64) {
        let source = self.source;
        if let Some(t) = self.timer.alarm_time(now, source)
            && t <= now
        {
            self.timer.config &= !(1 << 10);
            if self.timer.config & (1 << 29) != 0 {
                self.timer.base_value = self.timer.load;
                self.timer.base_time = now;
            }
            self.int_raw |= 1;
        }
        if let Some(t) = self.wdt_deadline()
            && t <= now
        {
            let action = (self.wdt_config[0] >> (29 - 2 * self.wdt_stage as u32)) & 3;
            if action == 1 {
                self.int_raw |= 2;
            }
            self.wdt_stage = (self.wdt_stage + 1) % 4;
            self.wdt_stage_start = now;
        }
    }

    pub fn read(&self, off: u32) -> u32 {
        let timer = &self.timer;
        match off {
            0x00 => timer.config,
            0x04 => timer.latched as u32,
            0x08 => (timer.latched >> 32) as u32,
            0x10 => timer.alarm_lo,
            0x14 => timer.alarm_hi,
            0x18 => timer.load_lo,
            0x1C => timer.load_hi,
            WDTCONFIG0..=0x5C => self.wdt_config[((off - WDTCONFIG0) / 4) as usize],
            WDTWPROTECT => self.wdt_protect,
            RTCCALICFG => self.rtccali,
            RTCCALICFG1 => self.rtccali1,
            RTCCALICFG2 => self.rtccali2,
            INT_ENA => self.int_ena,
            INT_RAW => self.int_raw,
            INT_ST => self.int_raw & self.int_ena,
            DATE => 0x0220_3071,
            REGCLK => self.regclk,
            _ => 0,
        }
    }

    pub fn write(&mut self, off: u32, v: u32, now: u64) {
        let source = self.source;
        let timer = &mut self.timer;
        match off {
            0x00 => {
                timer.rebase(now, source);
                timer.config = v & !(1 << 12);
            }
            0x0C => timer.latched = timer.value(now, source),
            0x10 => {
                timer.alarm_lo = v;
                timer.alarm = (timer.alarm & !0xFFFF_FFFF) | u64::from(v);
            }
            0x14 => {
                timer.alarm_hi = v & 0x3F_FFFF;
                timer.alarm = (timer.alarm & 0xFFFF_FFFF) | (u64::from(v & 0x3F_FFFF) << 32);
            }
            0x18 => {
                timer.load_lo = v;
                timer.load = (timer.load & !0xFFFF_FFFF) | u64::from(v);
            }
            0x1C => {
                timer.load_hi = v & 0x3F_FFFF;
                timer.load = (timer.load & 0xFFFF_FFFF) | (u64::from(v & 0x3F_FFFF) << 32);
            }
            0x20 => {
                timer.base_value = timer.load;
                timer.base_time = now;
            }
            WDTCONFIG0 => {
                if self.wdt_protect == WDT_KEY {
                    let was = self.wdt_enabled();
                    self.wdt_config[0] = v & !(1 << 22);
                    if !was && self.wdt_enabled() {
                        self.wdt_stage = 0;
                        self.wdt_stage_start = now;
                    }
                }
            }
            0x4C..=0x5C => {
                if self.wdt_protect == WDT_KEY {
                    self.wdt_config[((off - WDTCONFIG0) / 4) as usize] = v;
                }
            }
            WDTFEED => {
                self.wdt_stage = 0;
                self.wdt_stage_start = now;
            }
            WDTWPROTECT => self.wdt_protect = v,
            RTCCALICFG => {
                let mut v = v & !(1 << 15);
                if v & ((1 << 31) | (1 << 12)) != 0 {
                    // CLK_SEL (14:13): 0 the RC slow clock, 1 RC_FAST / 256,
                    // 2 the 32 kHz crystal; MAX (30:16) slow cycles counted
                    // in crystal cycles, the result in RTCCALICFG1 (31:7)
                    let freq: u64 = match (v >> 13) & 3 {
                        0 => RC_SLOW_HZ,
                        1 => super::clocks::RC_FAST_HZ / 256,
                        _ => 32_768,
                    };
                    let max = u64::from((v >> 16) & 0x7FFF);
                    self.rtccali1 = ((super::clocks::XTAL_HZ * max / freq) << 7) as u32;
                    v |= 1 << 15;
                    self.rtccali2 &= !1;
                }
                self.rtccali = v;
            }
            RTCCALICFG2 => {
                // TIMEOUT when the threshold (crystal cycles) is below what
                // counting MAX slow cycles takes
                let thres = u64::from(v >> 7);
                let max = u64::from((self.rtccali >> 16) & 0x7FFF);
                let timeout = thres < max * super::clocks::XTAL_HZ / RC_SLOW_HZ;
                self.rtccali2 = (v & !1) | u32::from(timeout);
            }
            INT_ENA => self.int_ena = v & 3,
            INT_CLR => self.int_raw &= !(v & 3),
            REGCLK => self.regclk = v,
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const US: u64 = 1_000_000;

    #[test]
    fn the_alarm_fires_when_the_count_reaches_it() {
        let mut t = Timg::new();
        // enabled, counting up, prescaler 40 (1 MHz from the crystal), alarm
        t.write(0x00, (1 << 31) | (1 << 30) | (40 << 13), 0);
        t.write(0x10, 100, 0);
        t.write(0x14, 0, 0);
        t.write(0x00, (1 << 31) | (1 << 30) | (40 << 13) | (1 << 10), 0);
        t.write(INT_ENA, 1, 0);
        assert_eq!(t.next_event(0), Some(100 * US));
        t.update(100 * US);
        assert_eq!(t.irqs(), [true, false]);
        t.write(0x0C, 0, 150 * US);
        assert_eq!(t.read(0x04), 150);
    }

    #[test]
    fn the_watchdog_needs_its_key() {
        let mut t = Timg::new();
        t.write(WDTWPROTECT, 0, 0);
        t.write(WDTCONFIG0, 0, 0);
        assert_ne!(t.read(WDTCONFIG0), 0);
        t.write(WDTWPROTECT, WDT_KEY, 0);
        t.write(WDTCONFIG0, 0, 0);
        assert_eq!(t.read(WDTCONFIG0), 0);
    }
}

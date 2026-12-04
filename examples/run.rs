//! Runs an ESP32-C6 firmware (its ELF) for a while, printing what it says on
//! the USB Serial/JTAG port and UART0 (its defmt frames decoded with the
//! ELF's table), then a summary: the time, the instructions, the interrupts,
//! what SPI2 and the RMT sent, the pins.
//!
//! cargo run --release --example run -- [--rom FILE] [--ms N] [--flash MB]
//!     [--press PIN:MS] [--unmodelled] [--trace-mmio] ELF

use std::sync::{Arc, Mutex};
use std::time::Instant;

use defmt_decoder::{DecodeError, Table};
use esp32c6_rax::devices::spi::SpiDevice;
use esp32c6_rax::devices::usb_serial_jtag::{Chunk, Frames};
use esp32c6_rax::{Config, Esp32c6, Event};

const PS_PER_MS: u64 = 1_000_000_000;

/// Counts what SPI2 sends.
#[derive(Default)]
struct Probe {
    transfers: u64,
    bytes: u64,
    first: Vec<String>,
}

struct Shared(Arc<Mutex<Probe>>);

impl SpiDevice for Shared {
    fn transaction(&mut self, at: u64, mosi: &[u8], pins: u32) -> Vec<u8> {
        let mut p = self.0.lock().unwrap();
        p.transfers += 1;
        p.bytes += mosi.len() as u64;
        if p.first.len() < 12 {
            let head: Vec<String> = mosi.iter().take(8).map(|b| format!("{b:02X}")).collect();
            p.first.push(format!(
                "{:>9.3} ms  {} bytes, pins {pins:#010x}: {}",
                at as f64 / PS_PER_MS as f64,
                mosi.len(),
                head.join(" ")
            ));
        }
        Vec::new()
    }
}

struct Options {
    rom: String,
    elf: String,
    ms: u64,
    flash_mb: usize,
    presses: Vec<(usize, u64)>,
    unmodelled: bool,
    trace: bool,
}

fn usage() -> String {
    "usage: run [--rom FILE] [--ms N] [--flash MB] [--press PIN:MS] [--unmodelled] [--trace-mmio] ELF"
        .into()
}

fn options() -> Result<Options, String> {
    let mut o = Options {
        rom: concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../upstream/qemu-espressif/pc-bios/esp32c6-rom.bin"
        )
        .into(),
        elf: String::new(),
        ms: 1000,
        flash_mb: 4,
        presses: Vec::new(),
        unmodelled: false,
        trace: false,
    };
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or_else(usage);
        match a.as_str() {
            "--rom" => o.rom = value()?,
            "--ms" => o.ms = value()?.parse().map_err(|_| usage())?,
            "--flash" => o.flash_mb = value()?.parse().map_err(|_| usage())?,
            "--press" => {
                let v = value()?;
                let (pin, ms) = v.split_once(':').ok_or_else(usage)?;
                o.presses.push((
                    pin.parse().map_err(|_| usage())?,
                    ms.parse().map_err(|_| usage())?,
                ));
            }
            "--unmodelled" => o.unmodelled = true,
            "--trace-mmio" => o.trace = true,
            "-h" | "--help" => return Err(usage()),
            path => o.elf = path.into(),
        }
    }
    if o.elf.is_empty() {
        return Err(usage());
    }
    Ok(o)
}

fn main() -> Result<(), String> {
    let o = options()?;
    let elf = std::fs::read(&o.elf).map_err(|e| format!("{}: {e}", o.elf))?;
    let rom = std::fs::read(&o.rom).map_err(|e| format!("{}: {e}", o.rom))?;
    let mut cfg = Config::new(rom);
    cfg.flash_size = o.flash_mb << 20;
    let mut chip = Esp32c6::new(cfg, &elf)?;
    let probe = Arc::new(Mutex::new(Probe::default()));
    chip.periph().attach_spi2(Box::new(Shared(probe.clone())));
    chip.periph().trace = o.trace;

    let table = Table::parse(&elf).ok().flatten();
    let mut decoder = table.as_ref().map(|t| t.new_stream_decoder());
    let mut frames = Frames::default();
    let mut leds = 0;
    let started = Instant::now();
    for ms in 0..o.ms {
        for &(pin, at) in &o.presses {
            if ms == at {
                chip.periph().gpio.set_input(pin, Some(false));
            }
            if ms == at + 100 {
                chip.periph().gpio.set_input(pin, None);
            }
        }
        let event = chip.run_for(PS_PER_MS);
        let now_ms = chip.now() as f64 / PS_PER_MS as f64;
        let (usb, uart, log, sent) = {
            let mut p = chip.periph();
            (
                p.usb_serial_jtag.take_output(),
                p.uart[0].take_output(),
                p.take_log(),
                p.rmt.take_transmissions(),
            )
        };
        for chunk in frames.feed(&usb) {
            match (chunk, decoder.as_mut()) {
                (Chunk::Text(t), _) => print!("{}", String::from_utf8_lossy(&t)),
                (Chunk::Defmt(f), Some(decoder)) => {
                    decoder.received(&f);
                    loop {
                        match decoder.decode() {
                            Ok(frame) => {
                                let level = frame
                                    .level()
                                    .map(|l| l.as_str().to_uppercase())
                                    .unwrap_or_default();
                                println!(
                                    "{now_ms:>10.3} ms  {level:<5} {}",
                                    frame.display_message()
                                );
                            }
                            Err(DecodeError::UnexpectedEof) => break,
                            Err(DecodeError::Malformed) => {
                                println!("(malformed defmt frame)");
                                break;
                            }
                        }
                    }
                }
                (Chunk::Defmt(_), None) => println!("(a defmt frame, no table in the ELF)"),
            }
        }
        if !uart.is_empty() {
            print!("{}", String::from_utf8_lossy(&uart));
        }
        if o.unmodelled {
            for a in log {
                match a.write {
                    Some(v) => println!(
                        "[unmodelled] pc {:#010x} wr {:#010x} = {v:#010x}",
                        a.pc, a.address
                    ),
                    None => println!("[unmodelled] pc {:#010x} rd {:#010x}", a.pc, a.address),
                }
            }
        }
        for t in sent {
            // WS2812: a long high is a 1; 24 bits, green, red, blue
            let bits: Vec<bool> = t
                .pulses
                .chunks(2)
                .filter(|c| c.len() == 2 && c[0].0)
                .map(|c| c[0].1 > c[1].1)
                .collect();
            if bits.len() >= 24 && leds < 20 {
                let byte = |i: usize| bits[i..i + 8].iter().fold(0u8, |a, &b| a << 1 | b as u8);
                println!(
                    "{now_ms:>10.3} ms  [rmt] channel {}: {} pulses, GRB {:02X}{:02X}{:02X}",
                    t.channel,
                    t.pulses.len(),
                    byte(0),
                    byte(8),
                    byte(16)
                );
                leds += 1;
            }
        }
        if let Some(Event::Breakpoint { pc }) = event {
            println!("EBREAK at {pc:#010x}");
            break;
        }
    }
    let wall = started.elapsed().as_secs_f64();
    let virt = chip.now() as f64 / 1e12;
    println!("--");
    println!(
        "{virt:.3} s virtual in {wall:.2} s ({:.2}x real time), {} instructions ({:.1} MIPS), {:.0} % asleep, {} interrupts",
        virt / wall,
        chip.instructions,
        chip.instructions as f64 / wall / 1e6,
        100.0 * chip.asleep as f64 / chip.now().max(1) as f64,
        chip.interrupts
    );
    let (mhz, line) = {
        let p = chip.periph();
        (p.freqs().cpu / 1_000_000, p.pending_line())
    };
    println!(
        "CPU at {mhz} MHz, PC {:#010x}, mstatus {:#x}, line pending {line:?}",
        chip.pc(),
        chip.cpu().csr_read(0x300).unwrap_or(0),
    );
    for e in &chip.exceptions {
        println!(
            "exception: pc {:#010x} mcause {} mtval {:#010x}",
            e.pc, e.cause, e.tval
        );
    }
    let p = probe.lock().unwrap();
    println!("SPI2: {} transfers, {} bytes", p.transfers, p.bytes);
    for line in &p.first {
        println!("  {line}");
    }
    let periph = chip.periph();
    println!(
        "pins driven {:#010x} (enabled {:#010x})",
        periph.gpio.levels(),
        periph.gpio.output_enabled()
    );
    Ok(())
}

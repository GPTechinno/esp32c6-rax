# esp32c6-rax

An emulator of the Espressif ESP32-C6 on [rax](https://github.com/HexRaysSA/rax)'s RISC-V core, as
a library: the high-power core, an RV32IMAC, with the chip's memory map, the flash behind its MMU,
the boot ROM, and models of its peripherals, in virtual time (picoseconds). A board around it drives
its pins, takes what its SPI controller and RMT send, puts its devices on the I2C bus, and reads
what the firmware prints on the USB Serial/JTAG port.

It was made to run the [blit-demo](https://github.com/Georges760/blit-demo) firmware of Waveshare's
ESP32-C6-LCD-1.47 and ESP32-C6-LCD-1.3 boards (esp-hal 1.2, esp-rtos, embassy) unmodified: their
ST7789 over SPI2 and the GDMA, their WS2812 through the RMT, their BOOT button, their defmt log.
Its test firmware (`test-firmware/`, esp-hal 1.3) checks the I2C controller.

## Embedding

A board puts its I2C devices on the bus with `periph().i2c0.attach(address, Box::new(device))`.
A device implements `devices::i2c::I2cDevice`, the trait of the
[`i2c-target`](https://crates.io/crates/i2c-target) crate, re-exported: the device models of driver
crates (a `model` feature, as [`emc2103`](https://crates.io/crates/emc2103)'s) attach as they are.
`devices::i2c::Registers` is a device of 256 byte registers.

## Booting

`Esp32c6::new` loads the firmware's ELF as the second-stage boot loader leaves an application: its
segments for the SRAM copied there, its segments for the cache's window (0x4200_0000) written to
the flash from 0x1_0000, the whole window mapped onto the flash from there, the core at the ELF's
entry in machine mode with the interrupts enabled, as the ROM leaves them. The boot ROM and the
boot loader do not run.

The ROM still serves the functions a firmware calls in it (esp-hal links memcpy, the soft-float
and 64-bit division routines, `ets_delay_us` from the ROM). It is not part of this crate: it is
`esp32c6-rom.bin` of [Espressif's QEMU](https://github.com/espressif/qemu) (`pc-bios/`), 320 KB.
Its data in the SRAM is set as its boot code would (`g_ticks_per_us`).

## Running a firmware

```sh
cargo run --release --example run -- --ms 3000 --press 9:1500 FIRMWARE.elf
```

prints the firmware's defmt log (esp-println's frames on the USB Serial/JTAG port, decoded with
the ELF's table) and what UART0 sends, the RMT's transmissions (as WS2812 colours), then a summary:
the speed, the interrupts, the exceptions taken, what SPI2 sent. `--press PIN:MS` holds a pin low
for 100 ms from that time (a button), `--i2c-regs ADDR` (repeatable, `0x50` or `80`) puts a device
of 256 byte registers at that 7-bit address on I2C0, `--emc2103` the `emc2103` crate's model of an
EMC2103-2 at 0x2E (its diodes at 35, 52.25 and 48.5 °C), either of them printing each transfer on
the bus, `--unmodelled` reports the first access to each register not modelled, `--trace-mmio`
every access, `--rom FILE` another ROM image (by default
`../../upstream/qemu-espressif/pc-bios/esp32c6-rom.bin`).

blit-demo on the ESP32-C6-LCD-1.47: esp-hal brings the CPU to 160 MHz from the PLL, esp-rtos
starts on TIMG0 and the software interrupt, the ST7789 gets its set-up and the frames through SPI2
and the GDMA, the RMT sends the LED's colour, BOOT changes the page; three seconds of virtual time
in 6.8 s (58 MIPS, 0.44 of real time).

The test firmware (esp-hal 1.3, esp-rtos 0.5, embassy; its own workspace, built with the devenv's
`riscv32imac-unknown-none-elf` target):

```sh
devenv shell -- bash -c 'cd test-firmware && cargo build --release'
cargo run --release --example run -- --ms 3500 --i2c-regs 0x50 --emc2103 \
    test-firmware/target/riscv32imac-unknown-none-elf/release/esp32c6-rax-test
```

writes two registers at 0x50 and reads them back, reads at 0x51 where no device answers (a NACK
of the address), then hands the bus to the `emc2103` driver, which identifies the EMC2103 at 0x2E
and reads its three temperatures every second, all on I2C0's interrupts at 100 kHz; esp-rtos
switches its tasks through the machine software interrupt, so the core sleeps between them: 3.5 s
of virtual time in 0.02 s, 100 % asleep.

## What is modelled

- **Core**: rax's RISC-V interpreter as an RV32IMAC (Zicsr, Zifencei) in machine mode, one cycle of
  the CPU clock per instruction, WFI sleeping to the next event. Each instruction is decoded once:
  the decoded instructions of the ROM, the flash and the RAM holding code are kept, and forgotten
  when that RAM is written or the MMU changes. The C6's interrupts: its 31 lines, taken when
  MSTATUS.MIE is set, mcause = 0x8000_0000 | line, vectored through MTVEC; and the machine software
  interrupt (the CLINT's MSIP, at 0x2000_1800), taken as interrupt 3 when MSTATUS.MIE and MIE.MSIE
  are set, below any pending line, PLIC_MX's threshold not masking it (esp-hal 1.3 switches
  esp-rtos's tasks through it). The custom CSRs (the
  performance counters) keep what is written, the cycle counters counting the core's cycles. MIE's
  bits are not looked at; the cycle and instret CSRs do not count.
- **Memory**: the ROM at 0x4000_0000, the 512 KB of high-power SRAM at 0x4080_0000, the 16 KB of
  low-power SRAM at 0x5000_0000, the flash through the cache's window at 0x4200_0000: 256 pages of
  64 KB, each mapped by its MMU entry (SPI0's MMU_ITEM_INDEX and MMU_ITEM_CONTENT).
- **Interrupts**: the interrupt matrix (77 sources to the 31 lines), the PLIC_MX registers (enable,
  level or edge type, priority, threshold), INTPRI's software interrupts.
- **Clocks**: PCR's SYSCLK, CPU, AHB and APB dividers (the crystal at 40 MHz, the PLL at 480 MHz,
  RC_FAST), the timer groups', SPI2's, the RMT's and I2C0's clock selections, I2C0's reset; the analog I2C master, through
  which the firmware sets the PLL up (its registers kept, the calibration done).
- **SYSTIMER**: two 52-bit units at 16 MHz, three comparators (target and period), interrupts.
- **TIMG0/1**: the 54-bit timer and its alarm, auto-reload, the main watchdog (interrupt stages;
  a reset stage moves to the next stage), the RTC slow clock calibration.
- **GPIO and IO MUX**: the 31 pads, GPIO output and output enable, the output matrix (a pad given to
  a peripheral idles: its chip selects high), inputs from the board, pull-ups and pull-downs, edge
  and level interrupts.
- **SPI2** (master): command, address, dummy and data phases, from and to W0-W15 or the GDMA, sent
  at once to the board's device (`devices::spi::SpiDevice`) with the pads' levels (its chip select
  low), ending after its bits at the SPI clock with TRANS_DONE.
- **GDMA**: three channels; OUT chains read when the peripheral starts (their FIFO full while
  armed), IN chains written with the received data; OUT_DONE, OUT_EOF, OUT_TOTAL_EOF, IN_DONE,
  IN_SUC_EOF, descriptor errors, write-back of the owner bit; the internal SRAM only.
- **RMT**: transmit channels 0 and 1, the pulse codes of their memory up to the end marker, at the
  channel's tick, TX_END; the pulses to the board (`Rmt::take_transmissions`). Not the receive
  channels, nor refills of a transmission longer than its memory.
- **USB Serial/JTAG**: the CDC-ACM port with a host attached (SOF frames), what the firmware writes
  out at once, what the host sends to read; `devices::usb_serial_jtag::Frames` separates
  esp-println's text from its defmt frames.
- **I2C0** (master): the command list (RSTART, WRITE, READ, STOP, END) run against the devices on
  the bus at their 7-bit addresses, an absent address not acknowledged, the master's NACK of the
  last byte it reads, the TX and RX FIFOs (DATA and their windows) and FIFO_ST's pointers, the
  interrupts (TRANS_COMPLETE, END_DETECT, NACK, ...) after the transfer's bus time at SCL's periods,
  SR.BUS_BUSY meanwhile, the bus clear (SCL_RST_SLV_EN) and FSM_RST at once. Not the slave mode,
  the timeouts, arbitration, 10-bit addresses, nor the low-power LP_I2C0.
- **UART0/1**: sending, at once.
- Registers that keep what is written, the first access to each reported: the other peripherals
  (PMU, LP_CLKRST, LP_AON, LP_WDT, EFUSE, MODEM, the radio's...). The LP timer's counter latches
  the RC slow clock's count.

## Building

rax comes by git from a commit of the fork's `feat/cortex-m-blocks` branch (its RISC-V core is
upstream's), named by its `rev` in `Cargo.toml`, so that a crate taking this one builds the rax it
was tested with. A devenv (stable Rust), kept out of git.

## License

MIT (`LICENSE`), as rax.

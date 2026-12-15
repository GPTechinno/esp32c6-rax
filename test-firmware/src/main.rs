//! A test firmware for the ESP32-C6: esp-hal brings the clocks up, esp-rtos runs embassy on
//! SYSTIMER's first alarm, and the main task logs a counter every second, through defmt on the
//! USB Serial/JTAG port.
//!
//! At start it tests I2C0 (SDA on GPIO6, SCL on GPIO7, 100 kHz) on interrupts: two registers
//! written at 0x50 and read back, then a read at 0x51, where no device should answer. Then the
//! bus goes to the `emc2103` driver, which identifies an EMC2103 at 0x2E and reads its
//! temperatures, once a second after that.

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use emc2103::{AsyncEMC2103, Channel};
use esp_backtrace as _;
use esp_hal::Async;
use esp_hal::clock::CpuClock;
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::time::Rate;
use esp_hal::timer::systimer::SystemTimer;
use esp_println as _;

esp_bootloader_esp_idf::esp_app_desc!();

/// The I2C device the test expects, and an address with none.
const I2C_DEVICE: u8 = 0x50;
const I2C_ABSENT: u8 = 0x51;

/// Writes two registers of the device at [`I2C_DEVICE`], reads them back, then reads at
/// [`I2C_ABSENT`].
async fn i2c_test(i2c: &mut I2c<'_, Async>) {
    match i2c.write_async(I2C_DEVICE, &[0x10, 0xAB, 0xCD]).await {
        Ok(()) => info!("I2C: wrote ab cd at {=u8:#04x} register 0x10", I2C_DEVICE),
        Err(e) => warn!("I2C: write at {=u8:#04x}: {}", I2C_DEVICE, e),
    }
    let mut back = [0; 2];
    match i2c.write_read_async(I2C_DEVICE, &[0x10], &mut back).await {
        Ok(()) if back == [0xAB, 0xCD] => info!("I2C: read back {=[u8]:02x}: ok", back),
        Ok(()) => warn!("I2C: read back {=[u8]:02x}, not ab cd", back),
        Err(e) => warn!("I2C: read at {=u8:#04x}: {}", I2C_DEVICE, e),
    }
    let mut byte = [0; 1];
    match i2c.read_async(I2C_ABSENT, &mut byte).await {
        Ok(()) => warn!("I2C: a device answered at {=u8:#04x}", I2C_ABSENT),
        Err(e) => info!(
            "I2C: read at {=u8:#04x}: {} (no device there)",
            I2C_ABSENT, e
        ),
    }
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    info!("esp-hal initialised, CPU at {} MHz", CpuClock::max() as u32);

    let systimer = SystemTimer::new(peripherals.SYSTIMER);
    esp_rtos::start(systimer.alarm0);
    info!("esp-rtos started on SYSTIMER alarm 0");

    let mut emc = None;
    match I2c::new(
        peripherals.I2C0,
        I2cConfig::default().with_frequency(Rate::from_khz(100)),
    ) {
        Ok(i2c) => {
            let mut i2c = i2c
                .with_sda(peripherals.GPIO6)
                .with_scl(peripherals.GPIO7)
                .into_async();
            i2c_test(&mut i2c).await;
            match AsyncEMC2103::new(i2c).await {
                Ok(e) => {
                    info!("EMC2103: {}", e.product());
                    emc = Some(e);
                }
                Err(e) => warn!("EMC2103: {}", e),
            }
        }
        Err(e) => warn!("I2C: {}", e),
    }

    let mut counter = 0u32;
    loop {
        info!("counter {} at {} ms", counter, Instant::now().as_millis());
        if let Some(emc) = emc.as_mut() {
            let mut t = [0.0f32; 3];
            for (t, channel) in
                t.iter_mut()
                    .zip([Channel::Internal, Channel::External1, Channel::External2])
            {
                match emc.temperature(channel).await {
                    Ok(c) => *t = c,
                    Err(e) => warn!("EMC2103: {}: {}", channel, e),
                }
            }
            info!(
                "EMC2103: internal {} C, external 1 {} C, external 2 {} C",
                t[0], t[1], t[2]
            );
        }
        counter += 1;
        Timer::after(Duration::from_secs(1)).await;
    }
}

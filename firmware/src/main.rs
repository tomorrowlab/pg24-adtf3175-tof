//! Motion MCU firmware for the PG24 ToF car (Pico 2 / RP2350A).
//!
//! The Pi talks to it over I2C (see `regs` for the register map). It drives
//! two A4988 stepper drivers (`stepper`) and two Actuonix LAC boards (`lac`).
//!
//! Pin assignments are in README.md.

#![no_std]
#![no_main]

mod lac;
mod regs;
mod stepper;

use defmt::{debug, info, warn};
use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::i2c_slave::{self, Command, I2cSlave};
use embassy_rp::peripherals::{I2C0, PIO0};
use embassy_rp::pio::{self, Pio, StateMachine};
use embassy_rp::pwm::Pwm;
use embassy_rp::{bind_interrupts, i2c};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

/// 7-bit address; matches `MotorBus.addr` on the Pi.
const ADDR: u16 = 0x42;

bind_interrupts!(struct Irqs {
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
});

#[embassy_executor::task]
async fn stepper_a(sm: StateMachine<'static, PIO0, 0>) {
    stepper::drive(0, sm).await
}

#[embassy_executor::task]
async fn stepper_b(sm: StateMachine<'static, PIO0, 1>) {
    stepper::drive(1, sm).await
}

/// Apply a controller write, returning the register pointer it leaves. A
/// following read starts where the write's register began.
fn bus_write(ptr: u8, data: &[u8]) -> u8 {
    let Some((&reg, payload)) = data.split_first() else {
        return ptr;
    };
    regs::with(|r| r.write_from_bus(reg, payload));
    reg
}

/// A snapshot of the register file from `ptr` on, so a read is consistent.
fn bus_read(ptr: u8, out: &mut [u8; 256]) -> &[u8] {
    regs::with(|r| out.copy_from_slice(r.bytes()));
    &out[ptr as usize..]
}

#[embassy_executor::task]
async fn heartbeat(mut led: Output<'static>) {
    loop {
        led.toggle();
        Timer::after_millis(500).await;
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    info!("pg24-motion up; I2C0 target at {=u16:#x}", ADDR);

    spawner.spawn(heartbeat(Output::new(p.PIN_25, Level::Low)).unwrap());

    // Drivers come up disabled and asleep; the host turns them on (STEP_CTRL).
    spawner.spawn(
        stepper::control(stepper::ControlPins {
            en: [Output::new(p.PIN_4, Level::High), Output::new(p.PIN_8, Level::High)],
            ms: [
                Output::new(p.PIN_10, Level::Low),
                Output::new(p.PIN_11, Level::Low),
                Output::new(p.PIN_12, Level::Low),
            ],
            reset: Output::new(p.PIN_13, Level::Low),
            sleep: Output::new(p.PIN_14, Level::Low),
        })
        .unwrap(),
    );
    let Pio { mut common, mut sm0, mut sm1, .. } = Pio::new(p.PIO0, Irqs);
    let prg = stepper::load_program(&mut common);
    stepper::setup_sm(&mut common, &mut sm0, &prg, p.PIN_2, p.PIN_3);
    stepper::setup_sm(&mut common, &mut sm1, &prg, p.PIN_6, p.PIN_7);
    spawner.spawn(stepper_a(sm0).unwrap());
    spawner.spawn(stepper_b(sm1).unwrap());

    let lac = lac::Lac {
        pwm: Pwm::new_output_ab(p.PWM_SLICE2, p.PIN_20, p.PIN_21, lac::pwm_config([0, 0])),
        power: Output::new(p.PIN_22, Level::Low),
    };
    spawner.spawn(lac::run(lac).unwrap());

    let mut config = i2c_slave::Config::default();
    config.addr = ADDR;
    config.general_call = false;
    let mut dev = I2cSlave::new(p.I2C0, p.PIN_17, p.PIN_16, Irqs, config);

    let mut ptr = 0u8;
    let mut buf = [0u8; 64];
    let mut snapshot = [0u8; 256];

    loop {
        match dev.listen(&mut buf).await {
            Ok(Command::Write(n)) => {
                debug!("write {=[u8]:02x}", buf[..n]);
                ptr = bus_write(ptr, &buf[..n]);
            }
            Ok(Command::WriteRead(n)) => {
                debug!("write-read {=[u8]:02x}", buf[..n]);
                ptr = bus_write(ptr, &buf[..n]);
                if let Err(e) = dev.respond_and_fill(bus_read(ptr, &mut snapshot), 0xff).await {
                    warn!("respond: {}", e);
                }
            }
            Ok(Command::Read) => {
                debug!("read @ {=u8:#04x}", ptr);
                if let Err(e) = dev.respond_and_fill(bus_read(ptr, &mut snapshot), 0xff).await {
                    warn!("respond: {}", e);
                }
            }
            Ok(Command::GeneralCall(_)) => {}
            Err(e) => warn!("listen: {}", e),
        }
    }
}

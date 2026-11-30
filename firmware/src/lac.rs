//! Actuonix LAC boards: position command out as 1 kHz PWM.
//!
//! The LAC is a closed-loop controller: it reads the actuator's own
//! potentiometer and servos to the commanded position, reading duty cycle as
//! percent of full stroke. It reports nothing back.
//!
//! It picks its input mode from the first valid signal it sees after power-up,
//! so PWM runs from boot and the boards' supply (GP22) stays off until the host
//! sets LAC_CTRL.power.

use defmt::info;
use embassy_rp::gpio::Output;
use embassy_rp::pwm::{self, Pwm};
use embassy_time::{Duration, Ticker};

use crate::regs::{self, LAC_CTRL_POWER, STROKE_FULL};

/// 150 MHz / 3 / 50000 = 1 kHz.
const PWM_DIVIDER: u8 = 3;
const PWM_TOP: u16 = 49_999;

/// Keep the command a real square wave at the ends of travel: a flat 0 V or
/// 3.3 V line is not a valid PWM signal, and might read as the LAC's 0-3.3 V
/// analog mode. Costs 0.5% of stroke at each end. Unverified on hardware.
const DUTY_MIN: u16 = 50;
const DUTY_MAX: u16 = STROKE_FULL - 50;

const POLL: Duration = Duration::from_millis(1);

pub struct Lac {
    pub pwm: Pwm<'static>,
    pub power: Output<'static>,
}

pub fn pwm_config(targets: [u16; 2]) -> pwm::Config {
    let mut c = pwm::Config::default();
    c.divider = PWM_DIVIDER.into();
    c.top = PWM_TOP;
    let compare = |t: u16| {
        let t = t.clamp(DUTY_MIN, DUTY_MAX) as u32;
        (t * (PWM_TOP as u32 + 1) / STROKE_FULL as u32) as u16
    };
    c.compare_a = compare(targets[0]);
    c.compare_b = compare(targets[1]);
    c
}

#[embassy_executor::task]
pub async fn run(mut lac: Lac) {
    let mut ticker = Ticker::every(POLL);
    let mut targets = [u16::MAX; 2];
    let mut powered = false;

    loop {
        let (new_targets, ctrl) = regs::with(|r| {
            ([r.word(regs::LAC_TARGET), r.word(regs::LAC_TARGET + 2)], r.word(regs::LAC_CTRL))
        });

        if new_targets != targets {
            targets = new_targets;
            lac.pwm.set_config(&pwm_config(targets));
        }
        let want_power = ctrl & LAC_CTRL_POWER != 0;
        if want_power != powered {
            powered = want_power;
            lac.power.set_level(powered.into());
            info!("LAC power {}", if powered { "on" } else { "off" });
            regs::with(|r| {
                let status = r.word(regs::STATUS) & !regs::STATUS_LAC_POWER;
                r.set_word(regs::STATUS, status | if powered { regs::STATUS_LAC_POWER } else { 0 });
            });
        }

        ticker.next().await;
    }
}

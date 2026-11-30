//! Two A4988 stepper drivers driving the wheels: STEP/DIR from PIO0, the rest
//! from plain GPIO.
//!
//! Each motor has a PIO state machine running a five-instruction program that
//! takes one word per step from its TX FIFO: bit 0 is DIR, bits 1..31 the time
//! until the next step. The CPU ramps each wheel toward its target speed in the
//! register file and keeps the FIFO fed; when it runs dry STEP stays low, so a
//! stalled or halted CPU stops the motor rather than running it away.
//!
//! The odometer counts steps queued, which run at most LOOKAHEAD (plus one
//! step) ahead of the wheel. A wheel stepper is open loop: steps lost to a
//! stall or a slipping wheel are not seen.

use core::sync::atomic::{AtomicBool, Ordering};

use defmt::{info, warn};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::pio::{
    Common, Config, Direction, FifoJoin, Instance, LoadedProgram, PioPin, ShiftConfig, ShiftDirection, StateMachine,
};
use embassy_rp::pio_programs::clock_divider::calculate_pio_clock_divider;
use embassy_rp::Peri;
use embassy_time::{Duration, Instant, Ticker, Timer};
use libm::sqrtf;

use crate::regs;

/// PIO clock: one instruction per microsecond.
const PIO_HZ: u32 = 1_000_000;
/// Cycles per step the program spends outside the delay loop.
const STEP_OVERHEAD_US: u32 = 7;
/// A4988: wait 1 ms after leaving sleep before the first step.
const WAKE_DELAY: Duration = Duration::from_millis(1);
const IDLE_POLL: Duration = Duration::from_millis(1);
/// How far ahead of the wheel steps are planned. Bounds the lag between a new
/// speed command and the wheel acting on it (plus whatever step is underway).
const LOOKAHEAD: Duration = Duration::from_millis(2);

pub const MOTORS: usize = 2;

/// Drivers enabled, awake and past the wake delay. Set by `control`.
static READY: [AtomicBool; MOTORS] = [AtomicBool::new(false), AtomicBool::new(false)];

pub fn load_program<'d, PIO: Instance>(common: &mut Common<'d, PIO>) -> LoadedProgram<'d, PIO> {
    // Timing at 1 MHz: DIR set 3 us before STEP rises (A4988 needs 200 ns),
    // STEP high 2 us (needs 1 us), then low for x + 1 us plus the 2 us it
    // takes to fetch the next word. Period = x + 7 us.
    let prg = pio::pio_asm!(
        ".side_set 1",
        ".wrap_target",
        "    pull block      side 0",
        "    out pins, 1     side 0",
        "    out x, 31       side 0 [1]",
        "    nop             side 1 [1]",
        "lp:",
        "    jmp x-- lp      side 0",
        ".wrap",
    );
    common.load_program(&prg.program)
}

/// Point a state machine at one driver's STEP and DIR pins and start it.
pub fn setup_sm<'d, PIO: Instance, const SM: usize>(
    common: &mut Common<'d, PIO>,
    sm: &mut StateMachine<'d, PIO, SM>,
    prg: &LoadedProgram<'d, PIO>,
    step: Peri<'d, impl PioPin + 'd>,
    dir: Peri<'d, impl PioPin + 'd>,
) {
    let step = common.make_pio_pin(step);
    let dir = common.make_pio_pin(dir);
    sm.set_pin_dirs(Direction::Out, &[&step, &dir]);
    let mut cfg = Config::default();
    cfg.use_program(prg, &[&step]);
    cfg.set_out_pins(&[&dir]);
    cfg.shift_out = ShiftConfig {
        threshold: 32,
        direction: ShiftDirection::Right,
        auto_fill: false,
    };
    cfg.fifo_join = FifoJoin::TxOnly;
    cfg.clock_divider = calculate_pio_clock_divider(PIO_HZ);
    sm.set_config(&cfg);
    sm.set_enable(true);
}

fn step_word(forward: bool, speed: f32) -> u32 {
    let period_us = (PIO_HZ as f32 / speed) as u32;
    let x = period_us.saturating_sub(STEP_OVERHEAD_US).min(u32::MAX >> 1);
    (x << 1) | forward as u32
}

fn step_period(speed: f32) -> Duration {
    Duration::from_micros(((PIO_HZ as f32 / speed) as u64).max(STEP_OVERHEAD_US as u64))
}

/// The signed speed (steps/s) to take the next step at, ramping from `v`
/// toward `target` by at most `accel` (steps/s^2). `None` means stand still
/// now: either there, or stopped on the way to reversing.
///
/// Ramping is per step: v^2 changes by 2*accel each step. From rest the first
/// step goes at sqrt(2*accel), or the target if that's slower.
fn next_step(v: f32, target: f32, accel: f32) -> Option<f32> {
    if v == 0.0 {
        if target == 0.0 {
            return None;
        }
        let s = sqrtf(2.0 * accel).min(target.abs());
        return Some(if target > 0.0 { s } else { -s });
    }
    let s = v.abs();
    let same_dir = target != 0.0 && (target > 0.0) == (v > 0.0);
    let s_step = if same_dir && target.abs() >= s {
        sqrtf(s * s + 2.0 * accel).min(target.abs())
    } else {
        // Slow down, to the target if it's ahead of us, else to a stop.
        let floor = if same_dir { target.abs() } else { 0.0 };
        let s2 = s * s - 2.0 * accel;
        let s_next = if s2 > 0.0 { sqrtf(s2) } else { 0.0 };
        if s_next.max(floor) <= 0.0 {
            return None;
        }
        s_next.max(floor)
    };
    Some(if v > 0.0 { s_step } else { -s_step })
}

/// Ramp wheel `m` toward its target speed and feed its steps, forever.
pub async fn drive<'d, PIO: Instance, const SM: usize>(m: usize, mut sm: StateMachine<'d, PIO, SM>) {
    let i = 2 * m as u8;
    let mut odo: i32 = 0;
    // Signed speed of the last step queued, steps/s.
    let mut v: f32 = 0.0;
    // When the last queued step finishes, roughly.
    let mut queue_end = Instant::now();

    loop {
        let (target, accel, zero) = regs::with(|r| {
            let zero = r.word(regs::STEP_ZERO) & (1 << m) != 0;
            if zero {
                odo = 0;
                let z = r.word(regs::STEP_ZERO) & !(1 << m);
                r.set_word(regs::STEP_ZERO, z);
            }
            (r.word(regs::STEP_TARGET_SPEED + i) as i16 as f32, r.word(regs::STEP_ACCEL + i) as f32, zero)
        });
        if zero {
            publish(m, odo, v);
        }

        if !READY[m].load(Ordering::Relaxed) || accel <= 0.0 {
            // Disabled or asleep: whatever motion there was has stopped.
            v = 0.0;
            publish(m, odo, v);
            Timer::after(IDLE_POLL).await;
            continue;
        }

        if queue_end > Instant::now() + LOOKAHEAD {
            Timer::at(queue_end - LOOKAHEAD).await;
            continue;
        }

        let Some(sv) = next_step(v, target, accel) else {
            let was_moving = v != 0.0;
            v = 0.0;
            if was_moving {
                publish(m, odo, v);
            }
            if target == 0.0 {
                Timer::after(IDLE_POLL).await;
            }
            continue;
        };

        sm.tx().wait_push(step_word(sv > 0.0, sv.abs())).await;
        queue_end = queue_end.max(Instant::now()) + step_period(sv.abs());
        odo = odo.wrapping_add(if sv > 0.0 { 1 } else { -1 });
        v = sv;
        publish(m, odo, v);
    }
}

fn publish(m: usize, odo: i32, v: f32) {
    let i = m as u8;
    regs::with(|r| {
        r.set_long(regs::STEP_ODO + 4 * i, odo);
        r.set_word(regs::STEP_SPEED + 2 * i, (v as i16) as u16);
    });
}

pub struct ControlPins {
    /// ENABLE per driver, active low.
    pub en: [Output<'static>; MOTORS],
    pub ms: [Output<'static>; 3],
    /// RESET and SLEEP, shared, active low.
    pub reset: Output<'static>,
    pub sleep: Output<'static>,
}

/// MS1..MS3 levels for each microstep code (A4988 datasheet table 1):
/// full, 1/2, 1/4, 1/8, 1/16.
const MS_TABLE: [[bool; 3]; 5] = [
    [false, false, false],
    [true, false, false],
    [false, true, false],
    [true, true, false],
    [true, true, true],
];

/// Apply STEP_CTRL to the driver control pins, run the drive watchdog, and
/// keep READY and STEP_STATUS current.
#[embassy_executor::task]
pub async fn control(mut pins: ControlPins) {
    pins.reset.set_high();
    let mut ticker = Ticker::every(IDLE_POLL);
    let mut last_ctrl = None;
    let mut awake_since: Option<Instant> = None;

    loop {
        let (ctrl, tripped) = regs::with(|r| {
            // Watchdog: stop the wheels if the host stops sending speeds.
            let timeout = r.word(regs::STEP_TIMEOUT_MS) as u64;
            let moving = r.word(regs::STEP_TARGET_SPEED) != 0 || r.word(regs::STEP_TARGET_SPEED + 2) != 0;
            let tripped = timeout != 0 && moving && r.drive_cmd_at().elapsed().as_millis() > timeout;
            if tripped {
                r.set_word(regs::STEP_TARGET_SPEED, 0);
                r.set_word(regs::STEP_TARGET_SPEED + 2, 0);
                r.set_drive_timed_out(true);
            }
            (r.word(regs::STEP_CTRL), tripped)
        });
        if tripped {
            warn!("drive watchdog: no speed command in time, stopping");
        }

        if last_ctrl != Some(ctrl) {
            last_ctrl = Some(ctrl);
            for (m, en) in pins.en.iter_mut().enumerate() {
                en.set_level(Level::from(ctrl & (1 << m) == 0));
            }
            let code = ((ctrl >> 8) & 0x7) as usize;
            let ms = MS_TABLE[code.min(MS_TABLE.len() - 1)];
            for (pin, &level) in pins.ms.iter_mut().zip(ms.iter()) {
                pin.set_level(level.into());
            }
            let awake = ctrl & regs::STEP_CTRL_AWAKE != 0;
            pins.sleep.set_level(awake.into());
            match (awake, awake_since) {
                (true, None) => awake_since = Some(Instant::now()),
                (false, _) => awake_since = None,
                _ => {}
            }
            info!("steppers: ctrl {=u16:#06x}", ctrl);
        }

        let woken = awake_since.is_some_and(|t| t.elapsed() >= WAKE_DELAY);
        let mut status = 0;
        for m in 0..MOTORS {
            let ready = woken && ctrl & (1 << m) != 0;
            READY[m].store(ready, Ordering::Relaxed);
            status |= (ready as u16) << m;
        }
        regs::with(|r| {
            for m in 0..MOTORS {
                if r.word(regs::STEP_SPEED + 2 * m as u8) != 0 {
                    status |= 1 << (m + 2);
                }
            }
            if r.drive_timed_out() {
                status |= regs::STEP_STATUS_TIMED_OUT;
            }
            r.set_word(regs::STEP_STATUS, status);
        });

        ticker.next().await;
    }
}

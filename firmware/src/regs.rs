//! The I2C register file: one 256-byte map shared between the I2C target and
//! the tasks that act on it.
//!
//! Multi-byte values are little-endian 16-bit words, as in
//! `tof_utils/hardware.py`. The controller writes `[reg, data...]`; a read
//! returns bytes from the last `reg` written. Writes to read-only bytes are
//! dropped, so a block write may span read-only gaps safely.
//!
//! | reg  | access | contents |
//! |------|--------|----------|
//! | 0x00 | r  | STATUS: bit0 = LAC power on |
//! | 0x02 | r  | ID: bytes `'P' 'G'` |
//! | 0x30 | rw | LAC_TARGET[2]: commanded position, 0..=10000 = 0..100% stroke |
//! | 0x3e | rw | LAC_CTRL: bit0 = power on (GP22) |
//! | 0x50 | rw | STEP_TARGET_SPEED[2]: i16 steps/s, wheels A, B |
//! | 0x54 | rw | STEP_ACCEL[2]: u16 steps/s^2 (0 = don't move) |
//! | 0x58 | r  | STEP_SPEED[2]: i16 steps/s, current |
//! | 0x60 | r  | STEP_ODO[2]: i32 steps, wrapping |
//! | 0x70 | rw | STEP_CTRL: bit0/1 = enable A/B, bit2 = awake, bits 8..10 = microstep (0 full .. 4 1/16) |
//! | 0x72 | r  | STEP_STATUS: bit0/1 = A/B ready, bit2/3 = A/B moving, bit4 = watchdog stopped the wheels |
//! | 0x74 | rw | STEP_ZERO: write bit0/1 to zero A/B's odometer; clears when done |
//! | 0x76 | rw | STEP_TIMEOUT_MS: stop the wheels if STEP_TARGET_SPEED isn't written for this long (0 = never) |
//! | 0x80 | rw | scratch, 128 bytes: link testing (`scripts/i2c_echo.py`) |

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Instant;

pub const STATUS: u8 = 0x00;
pub const ID: u8 = 0x02;
pub const LAC_TARGET: u8 = 0x30;
pub const LAC_CTRL: u8 = 0x3e;
pub const STEP_TARGET_SPEED: u8 = 0x50;
pub const STEP_ACCEL: u8 = 0x54;
pub const STEP_SPEED: u8 = 0x58;
pub const STEP_ODO: u8 = 0x60;
pub const STEP_CTRL: u8 = 0x70;
pub const STEP_STATUS: u8 = 0x72;
pub const STEP_ZERO: u8 = 0x74;
pub const STEP_TIMEOUT_MS: u8 = 0x76;
pub const SCRATCH: u8 = 0x80;

pub const STATUS_LAC_POWER: u16 = 1 << 0;
pub const LAC_CTRL_POWER: u16 = 1 << 0;
pub const STEP_CTRL_AWAKE: u16 = 1 << 2;
pub const STEP_STATUS_TIMED_OUT: u16 = 1 << 4;

/// Power-on acceleration limit, so a target speed alone is enough to move.
const STEP_DEFAULT_ACCEL: u16 = 800;
const STEP_DEFAULT_TIMEOUT_MS: u16 = 500;

/// Full stroke in LAC_TARGET units.
pub const STROKE_FULL: u16 = 10000;

fn writable(addr: u8) -> bool {
    matches!(
        addr,
        LAC_TARGET..=0x33
            | LAC_CTRL..=0x3f
            | STEP_TARGET_SPEED..=0x57          // target speeds, accels
            | STEP_CTRL..=0x71
            | STEP_ZERO..=0x77                  // zero, timeout
            | SCRATCH..=0xff
    )
}

pub struct Registers {
    mem: [u8; 256],
    /// When the host last wrote a target speed (the drive watchdog's feed).
    drive_cmd_at: Instant,
    drive_timed_out: bool,
}

impl Registers {
    const fn new() -> Self {
        let mut mem = [0; 256];
        mem[ID as usize] = b'P';
        mem[ID as usize + 1] = b'G';
        let accel = STEP_DEFAULT_ACCEL.to_le_bytes();
        let mut i = 0;
        while i < 4 {
            mem[STEP_ACCEL as usize + i] = accel[i % 2];
            i += 1;
        }
        let timeout = STEP_DEFAULT_TIMEOUT_MS.to_le_bytes();
        mem[STEP_TIMEOUT_MS as usize] = timeout[0];
        mem[STEP_TIMEOUT_MS as usize + 1] = timeout[1];
        Self { mem, drive_cmd_at: Instant::from_ticks(0), drive_timed_out: false }
    }

    pub fn drive_cmd_at(&self) -> Instant {
        self.drive_cmd_at
    }

    pub fn drive_timed_out(&self) -> bool {
        self.drive_timed_out
    }

    pub fn set_drive_timed_out(&mut self, v: bool) {
        self.drive_timed_out = v;
    }

    pub fn word(&self, reg: u8) -> u16 {
        let i = reg as usize;
        u16::from_le_bytes([self.mem[i], self.mem[i + 1]])
    }

    pub fn set_word(&mut self, reg: u8, v: u16) {
        let i = reg as usize;
        self.mem[i..i + 2].copy_from_slice(&v.to_le_bytes());
    }

    pub fn set_long(&mut self, reg: u8, v: i32) {
        self.set_word(reg, v as u16);
        self.set_word(reg + 2, (v as u32 >> 16) as u16);
    }

    /// Apply the data bytes of a controller write starting at `reg`.
    pub fn write_from_bus(&mut self, reg: u8, data: &[u8]) {
        let mut addr = reg;
        for &b in data {
            if writable(addr) {
                self.mem[addr as usize] = b;
            }
            if (STEP_TARGET_SPEED..STEP_TARGET_SPEED + 4).contains(&addr) {
                self.drive_cmd_at = Instant::now();
                self.drive_timed_out = false;
            }
            addr = addr.wrapping_add(1);
        }
    }

    pub fn bytes(&self) -> &[u8; 256] {
        &self.mem
    }
}

pub static REGS: Mutex<CriticalSectionRawMutex, RefCell<Registers>> =
    Mutex::new(RefCell::new(Registers::new()));

/// Run `f` with the register file locked. Keep `f` short: it holds a critical
/// section.
pub fn with<R>(f: impl FnOnce(&mut Registers) -> R) -> R {
    REGS.lock(|r| f(&mut r.borrow_mut()))
}

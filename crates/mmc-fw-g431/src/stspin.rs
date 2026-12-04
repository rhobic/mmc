//! The STSPIN32G4's gate driver, set up over its internal I2C (DS13630
//! rev 3, §5.5). The MCU reaches it on I2C3 (PC8 SCL, PC9 SDA, internal to
//! the package), with WAKE on PE7, READY on PE14 and nFAULT on PE15.
//!
//! What the driver needs before it switches anything:
//!
//! - **Awake.** WAKE high brings it out of standby. It is not in standby
//!   after power-up, so the pulse here is belt and braces.
//! - **Faults cleared.** Power-up counts as a RESET fault, which is latched
//!   and holds nFAULT low until cleared: write all ones to `CLEAR`.
//! - **VCC set.** The gate supply buck defaults to 8 V. The power board's
//!   STL160N10F8s are specified at V_GS = 10 V, so [`configure`] selects
//!   10 V. The buck runs from VM and simply drops out below its target
//!   (VM 7.8 V gave a working driver on the bench), and the VCC UVLO is a
//!   fixed 5.5 V turn-on with 70 mV of hysteresis (DS13630 Table 5), so the
//!   driver runs from VM ≈ 6 V up; the gates only get their full 10 V with
//!   VM above ~11 V. The high sides have their own 5 V bootstrap UVLO.
//! - Latched faults also clear with every gate input held low for
//!   t_FAULT,reset = 160 µs. The VDS trip threshold equals the SCREF pin
//!   voltage: 1.03 V from the board's 22k/10k divider.
//!
//! Protected registers (POWMNG, LOGIC, NFAULT, …) are writable only while
//! `LOCK` holds the bitwise NOT of `NLOCK` in its other nibble, and while
//! unlocked the driver forces every gate low. `0xF0` unlocks whichever
//! nibble is which; `0x00` locks.
//!
//! The datasheet's register tables extract badly, so the code changes as
//! few bits as it can: every write is a read-modify-write of the field
//! it means to set, and everything is read back into [`Report`] for
//! checking against the defaults (LOGIC 0x73, READY 0x09, NFAULT 0x7F).

use embassy_stm32::i2c::{Error, I2c, Master};
use embassy_stm32::mode::Blocking;

/// 7-bit I2C address, fixed (Table 16: 1000111).
pub const ADDR: u8 = 0b100_0111;

pub mod reg {
    pub const POWMNG: u8 = 0x01;
    pub const LOGIC: u8 = 0x02;
    pub const READY: u8 = 0x07;
    pub const NFAULT: u8 = 0x08;
    pub const CLEAR: u8 = 0x09;
    pub const LOCK: u8 = 0x0B;
    pub const STATUS: u8 = 0x80;
}

/// `STATUS` bits (Table 25). Not all are read by the firmware; they name
/// what a debugger sees in `EVL_DIAG`.
#[allow(dead_code)]
pub mod status {
    pub const VCC_UVLO: u8 = 1 << 0;
    pub const THSD: u8 = 1 << 1;
    pub const VDS_P: u8 = 1 << 2;
    pub const RESET: u8 = 1 << 3;
    pub const LOCK: u8 = 1 << 7;
}

/// `POWMNG.VCC_VAL`, bits 1:0: 00 = 8 V, 01 = 10 V, 10 = 12 V, 11 = 15 V.
const VCC_VAL_MASK: u8 = 0b11;
pub const VCC_10V: u8 = 0b01;
/// `READY.THSD_RDY` (bit 1): also report thermal shutdown on READY, which
/// the timer's second break input watches. Off by default.
const READY_THSD: u8 = 1 << 1;

const UNLOCK: u8 = 0xF0;
const LOCKED: u8 = 0x00;
const CLEAR_ALL: u8 = 0xFF;

/// What [`configure`] found and left behind.
#[derive(Copy, Clone, Debug, Default)]
pub struct Report {
    /// `STATUS` before anything was written (expect `RESET` set at power-up).
    pub status_before: u8,
    pub powmng: u8,
    pub logic: u8,
    pub ready: u8,
    pub nfault: u8,
    /// `STATUS` at the end (expect `LOCK` set and no fault bits).
    pub status_after: u8,
}

impl Report {
    /// The registers packed for a debugger read: POWMNG, LOGIC, READY,
    /// NFAULT from the low byte up.
    pub fn packed_config(&self) -> u32 {
        u32::from_le_bytes([self.powmng, self.logic, self.ready, self.nfault])
    }
}

pub fn read(i2c: &mut I2c<'_, Blocking, Master>, reg: u8) -> Result<u8, Error> {
    let mut b = [0u8];
    i2c.blocking_write_read(ADDR, &[reg], &mut b)?;
    Ok(b[0])
}

pub fn write(i2c: &mut I2c<'_, Blocking, Master>, reg: u8, val: u8) -> Result<(), Error> {
    i2c.blocking_write(ADDR, &[reg, val])
}

/// Set the gate supply to `vcc_val` and add thermal shutdown to READY,
/// clear the power-up fault, lock again. Leaves the outputs to the MCU's
/// inputs (low until TIM1 drives them).
pub fn configure(i2c: &mut I2c<'_, Blocking, Master>, vcc_val: u8) -> Result<Report, Error> {
    let status_before = read(i2c, reg::STATUS)?;
    write(i2c, reg::LOCK, UNLOCK)?;
    let p = read(i2c, reg::POWMNG)?;
    write(
        i2c,
        reg::POWMNG,
        (p & !VCC_VAL_MASK) | (vcc_val & VCC_VAL_MASK),
    )?;
    let r = read(i2c, reg::READY)?;
    write(i2c, reg::READY, r | READY_THSD)?;
    // Cleared while unlocked, so it lands whether or not CLEAR is protected.
    write(i2c, reg::CLEAR, CLEAR_ALL)?;
    write(i2c, reg::LOCK, LOCKED)?;
    Ok(Report {
        status_before,
        powmng: read(i2c, reg::POWMNG)?,
        logic: read(i2c, reg::LOGIC)?,
        ready: read(i2c, reg::READY)?,
        nfault: read(i2c, reg::NFAULT)?,
        status_after: read(i2c, reg::STATUS)?,
    })
}

/// Clear the latched faults (a VDS trip, the power-up RESET) and return
/// `STATUS` afterwards. The tables do not mark `CLEAR` as protected, but if
/// a plain write leaves a fault standing it is retried unlocked — which
/// forces the gates low, so call this only with the stage off.
pub fn clear_faults(i2c: &mut I2c<'_, Blocking, Master>) -> Result<u8, Error> {
    write(i2c, reg::CLEAR, CLEAR_ALL)?;
    let s = read(i2c, reg::STATUS)?;
    if s & (status::VDS_P | status::RESET) == 0 {
        return Ok(s);
    }
    write(i2c, reg::LOCK, UNLOCK)?;
    write(i2c, reg::CLEAR, CLEAR_ALL)?;
    write(i2c, reg::LOCK, LOCKED)?;
    read(i2c, reg::STATUS)
}

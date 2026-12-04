//! Motor firmware for the ST EVLSERVO1: the SERVO_CTRL1 control board
//! (STSPIN32G4 = an STM32G431VB and a three-phase gate driver in one
//! package) on the SERVO_INV1 power board (two STL160N10F8 per switch,
//! 0.5 mΩ low-side shunts). Bench hardware and schematics: hw/README.md.
//!
//! Like the other boards, this crate is only the *board*: clocks, TIM1's
//! complementary PWM, the PWM-synchronized injected-ADC shunt sensing, the
//! gate driver's I2C setup, the serial link and the parameter flash page,
//! wired up as an [`mmc_hal::MotorBoard`]. Everything the drive *does* is
//! `mmc-drive`, run from the ADC interrupt.
//!
//! Two things differ from the shield boards:
//!
//! - **Six gate inputs, not three PWMs and three enables.** Each half-bridge
//!   takes INH (TIM1 CHx) and INL (CHxN) with dead time from TIM1, and the
//!   driver adds interlocking and a 150 ns minimum of its own. A phase is
//!   "disabled" (Hi-Z) by switching both its outputs off: the driver's
//!   input pull-downs then hold both gates low.
//! - **The driver must be configured first** (I2C3, see [`stspin`]): it
//!   powers up with a latched RESET fault holding nFAULT low.
//!
//! ## Pin map (SERVO_CTRL1-R1 schematic and DS13630 Table 7)
//!
//! | Function | Pin | Notes |
//! |---|---|---|
//! | VCP UART | PA9 TX / PA10 RX | USART1 → STLINK-V3 on J1, 1 Mbaud |
//! | INH1/INL1, INH2/INL2, INH3/INL3 | PE9/PE8, PE11/PE10, PE13/PE12 | TIM1 CH1/CH1N … CH3/CH3N (internal) |
//! | WAKE | PE7 | push-pull, high = awake (internal) |
//! | READY | PE14 | open drain, low = cannot drive; TIM1_BKIN2 (internal) |
//! | nFAULT | PE15 | open drain, low = fault; TIM1_BKIN (internal) |
//! | Driver I2C | PC8 SCL / PC9 SDA | I2C3, address 0x47 (internal) |
//! | i_U / i_V / i_W | PC1 / PC2 / PC3 | ADC1 IN7 / ADC2 IN8 / ADC1 IN9 |
//! | VBUS | PA1 | ADC1 IN2, 72.3k/3.01k (÷25.0) |
//! | NTC (power board) | PC0 | ADC1 IN6, 4.7k to ground, 100 Ω from VREF+ |
//! | Halls H1/H2/H3 | PB6/PB7/PB8 | via the ST26C32 receiver, 10k pull-ups, read as GPIO |
//! | Encoder A/B (Z) | PB4/PB5 (PB3) | TIM3 encoder mode, via STR485E receivers |
//! | Encoder receiver mode | PD2 | low = receive (10k pull-down on the board) |
//! | Brake chopper force | PB10 | high forces the brake MOSFET on; held low |
//! | HSE | PF0 | 24 MHz oscillator, bypass |
//!
//! ## Current sense
//!
//! 0.5 mΩ shunt → TSV991, gain 20 (51k/2.55k), biased at VREF+/2:
//! **0.01 V/A, ±165 A full scale, ~80 mA per ADC count.** A low-side shunt
//! carries a positive (into-the-motor) phase current from ground up, so it
//! lowers the amplifier output, as on the other boards. The polarity is
//! read off the schematic: the R/L probe on a motor confirms it.
//!
//! ## Sampling
//!
//! TIM1 counts up/down at 40 kHz; the control tick runs every second period
//! (20 kHz). TRGO follows OC4REF, which rises at the CC4 match just past the
//! counter peak: all low sides are on there. Both ADCs take that trigger:
//! ADC1 converts iU, iW, VBUS, NTC and ADC2 converts iV, so iU and iV are
//! simultaneous and iW follows 0.45 µs later.

#![no_std]
#![no_main]

mod stspin;

use core::cell::UnsafeCell;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

use embassy_executor::Spawner;
use embassy_stm32::bind_interrupts;
use embassy_stm32::flash::{Blocking, Flash};
use embassy_stm32::gpio::{Input, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::mode::{self, Async};
use embassy_stm32::pac::{self, ADC1, ADC2, TIM1};
use embassy_stm32::peripherals;
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::complementary_pwm::ComplementaryPwmPin;
use embassy_stm32::timer::qei::{self, Qei};
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::timer::{BkIn1, BkIn2, BreakInputPin, Ch1, Ch2, Ch3};
use embassy_stm32::usart::{self, RingBufferedUartRx, Uart, UartTx};
use embassy_time::{Duration, Instant, Ticker, Timer};

use mmc_drive::{link, nvparam, BurstBuffer, DriveConfig, Engine, ParamStore, Shared};
use mmc_hal::{BoardSpec, MotorBoard, Sample};
use mmc_proto::{param, DeviceKind};

bind_interrupts!(struct Irqs {
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    DMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_CHANNEL2 => embassy_stm32::dma::InterruptHandler<peripherals::DMA1_CH2>;
});

// ---------------------------------------------------------------- the board

const SYSCLK_HZ: u32 = 170_000_000;
const CTRL_FREQ_HZ: u32 = 20_000;
/// PWM periods per control tick, as on the G474 (same core, same clock):
/// the bridge switches at 40 kHz to halve ripple current on low-inductance
/// motors, the loop runs at 20 kHz.
const PWM_DIV: u32 = 2;
/// 170 MHz / (2·2125) = 40 kHz center-aligned.
const PWM_ARR: u16 = (SYSCLK_HZ / (2 * CTRL_FREQ_HZ * PWM_DIV)) as u16;

/// Dead time between one switch of a leg turning off and the other turning
/// on, from TIM1 (the driver enforces 150 ns on top as a floor, not added).
/// 800 ns is conservative for two paralleled STL160N10F8 per switch behind
/// 15 Ω + 4.7 Ω turn-on: unmeasured, and costs 3.2 % of a 40 kHz period of
/// voltage error that `V_DEAD` can compensate. DTG = 0b10_000100:
/// (64 + 4) · 2 · t_DTS, t_DTS = 1/170 MHz → 800 ns.
const DTG: u8 = 0b1000_0100;

const ADC_VOLTS_PER_LSB: f32 = 3.3 / 4096.0;
/// VBUS divider 72.3k / 3.01k.
const VBUS_GAIN: f32 = (72.3 + 3.01) / 3.01;
/// Keeps the low-side window around the counter peak open: at 0.85 the low
/// sides conduct 1.875 µs either side of it, minus the dead time on the
/// rising side, and the three current conversions end 0.9 µs after it.
const MAX_DUTY: f32 = 0.85;

const SPEC: BoardSpec = BoardSpec {
    ctrl_hz: CTRL_FREQ_HZ,
    // 0.5 mΩ × gain 20.
    cur_volts_per_amp: 0.01,
    // The stage is good for far more; this protects the bench motor
    // (100 ADC counts). Raise it with the motor, not with the board: 8 A
    // for the generic250 hub, which needs 3 A of i_q to break away and
    // swings ±3 A on d on top of that while running sensorless.
    i_trip: 8.0,
    // Below the power board's hardware brake comparator (on at 65 V).
    vbus_max: 60.0,
    // The driver's VCC UVLO releases at 5.5 V and its buck drops out below
    // the 10 V target, so it drives from VM ≈ 6 V; 7 V keeps the gates at
    // ~6.5 V or more (full 10 V gate drive needs VM above ~11 V). Bench
    // supply at bring-up: 7.8 V.
    vbus_min_run: 7.0,
    max_duty: MAX_DUTY,
    // Two STL160N10F8 in parallel per switch (~1 mΩ) and the 0.5 mΩ shunt:
    // milliohms, below anything the R/L probe resolves. Datasheet-level.
    r_path: 0.002,
    // No back-EMF dividers: the sample point is not movable.
    terminal_offset_max: 0.0,
    has_halls: true,
    // Same ISR as the G474 (same core and clock): its duty writes land
    // after the next update point, half a tick late.
    pwm_latency: 0.5,
    // Nothing to clip: the board reads no terminal voltages.
    terminal_full_scale: f32::INFINITY,
};

/// Parameter defaults: gentle placeholders for an unknown motor (the
/// H743's), until one is characterised on this board.
const DEFAULTS: [f32; param::COUNT] = {
    let mut d = [0.0f32; param::COUNT];
    d[param::R as usize] = 1.0;
    d[param::L as usize] = 0.5e-3;
    d[param::FLUX as usize] = 5.0e-3;
    d[param::CUR_BW as usize] = 1000.0;
    d[param::SPEED_KP as usize] = 1.0e-4;
    d[param::SPEED_KI as usize] = 1.0e-3;
    d[param::POLE_PAIRS as usize] = 7.0;
    d[param::SL_HANDOFF as usize] = 150.0;
    d[param::OMEGA_ACCEL as usize] = 300.0;
    d[param::IQ_LIMIT as usize] = 0.8;
    // Ripple threshold: a few counts of this coarse current sense.
    d[param::I_THRESH as usize] = 0.2;
    d[param::HALL_DIR as usize] = 1.0;
    d[param::HALL_HYST as usize] = 0.06;
    d[param::SS_CONDUCTION as usize] = 120.0;
    d[param::ID_DITHER_PERIOD as usize] = 0.5;
    d[param::COG_SHIFT as usize] = -1.0;
    d[param::HFI_BW as usize] = 300.0;
    d[param::HFI_XI as usize] = 0.05;
    d[param::HFI_POL_S as usize] = 0.006;
    d[param::HFI_POL_N as usize] = 8.0;
    d[param::HFI_ID as usize] = 0.5;
    let mut k = 0;
    while k < 6 {
        d[(param::HALL_W0 + k) as usize] = core::f32::consts::FRAC_PI_3;
        k += 1;
    }
    d
};

/// f32 capacity of the probe burst buffer: 16 KB of the 32 KB SRAM (the
/// G474's full saliency schedule, 32 KB, does not fit; the F302 runs 8 KB).
const BURST: usize = if cfg!(feature = "burst") { 4096 } else { 0 };

static BURST_BUF: BurstBuffer<BURST> = BurstBuffer::new();
static SHARED: Shared<BURST> = Shared::new(
    DriveConfig {
        spec: SPEC,
        kind: DeviceKind::BoardG431,
        fw_version: 10,
        name: "mmc-g431",
        defaults: DEFAULTS,
    },
    &BURST_BUF,
);

/// Board state the drive does not carry, for a debugger (`probe-rs read`
/// at the `EVL_DIAG` symbol) until the link grows a board-status message.
/// Words, in order:
///
/// 0. driver `STATUS` from the last poll (`0xFFFF_FFFF` = I2C error)
/// 1. driver config after init: POWMNG, LOGIC, READY, NFAULT (low byte first)
/// 2. driver `STATUS` before init touched it
/// 3. I2C errors
/// 4. NTC ADC count (power board heatsink)
/// 5. encoder count (TIM3, 16-bit)
/// 6. driver fault clears done by the status task
/// 7. init result: 0 not run, 1 ok, 2 I2C failed, 3 READY/nFAULT still low
/// 8. driver `STATUS` read by the break interrupt, bit 31 set when the read
///    succeeded: the cause of the last break, caught before the driver's own
///    latch clears (inputs low for 160 µs clears it)
/// 9. breaks taken
/// 10. driver `POWMNG` from the last poll (reverts to 0x00 if the driver
///     itself reset)
/// 11. TIM1 `SR` at the last break (BIF bit 7 = nFAULT, B2IF bit 8 = READY)
#[no_mangle]
static EVL_DIAG: [AtomicU32; 12] = [const { AtomicU32::new(0) }; 12];

mod diag {
    pub const DRV_STATUS: usize = 0;
    pub const DRV_CONFIG: usize = 1;
    pub const DRV_STATUS_BOOT: usize = 2;
    pub const I2C_ERRORS: usize = 3;
    pub const NTC_RAW: usize = 4;
    pub const ENCODER: usize = 5;
    pub const CLEARS: usize = 6;
    pub const INIT: usize = 7;
    pub const BREAK_STATUS: usize = 8;
    pub const BREAKS: usize = 9;
    pub const POWMNG: usize = 10;
    pub const BREAK_SR: usize = 11;
}

struct G431Board {
    ready: Input<'static>,
    nfault: Input<'static>,
    halls: [Input<'static>; 3],
    // Held so their alternate-function setup outlives `init` (embassy pins
    // return to analog when dropped, which would float the driver inputs).
    _pwm_pins: (
        PwmPin<'static, peripherals::TIM1, Ch1>,
        PwmPin<'static, peripherals::TIM1, Ch2>,
        PwmPin<'static, peripherals::TIM1, Ch3>,
    ),
    _pwmn_pins: (
        ComplementaryPwmPin<'static, peripherals::TIM1, Ch1>,
        ComplementaryPwmPin<'static, peripherals::TIM1, Ch2>,
        ComplementaryPwmPin<'static, peripherals::TIM1, Ch3>,
    ),
}

impl MotorBoard for G431Board {
    fn sample(&mut self) -> Sample {
        let v = |adc: pac::adc::Adc, i| adc.jdr(i).read().jdata() as f32 * ADC_VOLTS_PER_LSB;
        EVL_DIAG[diag::NTC_RAW].store(ADC1.jdr(3).read().jdata() as u32, Relaxed);
        Sample {
            phase_volts: [v(ADC1, 0), v(ADC2, 0), v(ADC1, 1)],
            vbus: v(ADC1, 2) * VBUS_GAIN,
        }
    }

    /// No back-EMF dividers on this board.
    fn terminal_volts(&mut self) -> [f32; 3] {
        [0.0; 3]
    }

    fn set_duties(&mut self, d: [f32; 3]) {
        for (ch, duty) in d.iter().enumerate() {
            let duty = duty.clamp(0.0, MAX_DUTY);
            TIM1.ccr(ch)
                .write(|w| w.set_ccr((duty * PWM_ARR as f32) as u16));
        }
    }

    /// Both outputs of a disabled phase off: the timer stops driving the
    /// pins and the driver's pull-downs hold INH and INL low, so both gates
    /// are off and the leg floats.
    fn set_phase_enables(&mut self, mask: u8) {
        TIM1.ccer().modify(|w| {
            for ch in 0..3 {
                let on = mask & (1 << ch) != 0;
                w.set_cce(ch, on);
                w.set_ccne(ch, on);
            }
        });
    }

    /// Latched by TIM1's break inputs (BIF: nFAULT, B2IF: READY), plus the
    /// lines' present level.
    fn driver_fault(&mut self) -> bool {
        let sr = TIM1.sr().read();
        sr.bif(0) || sr.bif(1) || self.nfault.is_low() || self.ready.is_low()
    }

    /// The driver's own latch (a VDS trip) clears with every input held low
    /// for t_FAULT,reset, which the stage being Off has done; the status task
    /// also clears it over I2C while the stage is off.
    fn clear_driver_fault(&mut self) {
        clear_break_flags();
        // Re-arm the break-cause capture, which turns itself off.
        TIM1.dier().modify(|w| w.set_bie(true));
        // Hardware holds MOE clear while a break input is still low, and
        // sets the flag again: the drive then trips on its next check.
        TIM1.bdtr().modify(|w| w.set_moe(true));
    }

    fn hall_state(&mut self) -> Option<u8> {
        let mut s = 0;
        for (bit, pin) in self.halls.iter().enumerate() {
            s |= (pin.is_high() as u8) << bit;
        }
        Some(s)
    }

    fn cycles(&self) -> u32 {
        cortex_m::peripheral::DWT::cycle_count()
    }
}

/// Clear TIM1's break flags (BIF, B2IF). SR flags clear on a written 0;
/// the 1s leave the others alone.
fn clear_break_flags() {
    let mut sr = pac::timer::regs::SrAdv(!0);
    sr.set_bif(0, false);
    sr.set_bif(1, false);
    TIM1.sr().write_value(sr);
}

/// The bridge is off: no output of the three phases enabled, or MOE clear.
fn stage_is_off() -> bool {
    let ccer = TIM1.ccer().read();
    !TIM1.bdtr().read().moe() || (0..3).all(|ch| !ccer.cce(ch) && !ccer.ccne(ch))
}

/// Parameter blob in the last 2 KB flash page (0x0801_F800), which memory.x
/// keeps out of the image. One flash bank, so an erase stalls the CPU (and
/// the control ISR) for tens of ms — the drive only persists with the stage
/// off, so that stall drives nothing.
struct FlashStore(Flash<'static, Blocking>);

const NV_OFFSET: u32 = 0x1_F800; // from FLASH_BASE
const NV_ADDR: usize = 0x0801_F800;

impl ParamStore for FlashStore {
    fn read(&mut self) -> &[u8] {
        // Safety: flash is memory-mapped and this page is only written here.
        unsafe { core::slice::from_raw_parts(NV_ADDR as *const u8, nvparam::BYTES) }
    }
    fn write(&mut self, blob: &[u8; nvparam::BYTES]) -> bool {
        self.erase() && self.0.blocking_write(NV_OFFSET, blob).is_ok()
    }
    fn erase(&mut self) -> bool {
        self.0.blocking_erase(NV_OFFSET, NV_OFFSET + 2048).is_ok()
    }
}

/// Everything the control interrupt owns: the drive engine, the board, and
/// the PWM-period phase counter (see [`PWM_DIV`]). Written once by `init`
/// before the interrupt is unmasked.
struct IsrCell(UnsafeCell<MaybeUninit<(Engine, G431Board, u32)>>);
// Safety: initialised before ADC1_2 is unmasked; only the ISR touches it after.
unsafe impl Sync for IsrCell {}
static ISR: IsrCell = IsrCell(UnsafeCell::new(MaybeUninit::uninit()));

static REPLIES: link::Replies = link::Replies::new();

// ------------------------------------------------------------------- tasks

/// The executor's own loop, with the sleep booked as idle so the CPU can be
/// accounted (`Shared::meter_idle`, `tools/cpu_profile.sh`).
#[cortex_m_rt::entry]
fn main() -> ! {
    // The thread executor's context marker: its pender answers with SEV.
    let exec = cortex_m::singleton!(: embassy_executor::raw::Executor =
        embassy_executor::raw::Executor::new(usize::MAX as *mut ()))
    .unwrap();
    let spawner = exec.spawner();
    spawner.spawn(init(spawner).unwrap());
    loop {
        // Safety: polled from this one thread only, as embassy's own loop.
        unsafe { exec.poll() };
        SHARED.meter_idle(cortex_m::peripheral::DWT::cycle_count, cortex_m::asm::wfe);
    }
}

#[embassy_executor::task]
async fn init(spawner: Spawner) {
    let mut config = embassy_stm32::Config::default();
    {
        use embassy_stm32::rcc::*;
        // 24 MHz oscillator (HSE bypass) / 6 × 85 / 2 = 170 MHz.
        config.rcc.hse = Some(Hse {
            freq: Hertz(24_000_000),
            mode: HseMode::Bypass,
        });
        config.rcc.pll = Some(Pll {
            source: PllSource::HSE,
            prediv: PllPreDiv::DIV6,
            mul: PllMul::MUL85,
            divp: None,
            divq: None,
            divr: Some(PllRDiv::DIV2),
        });
        config.rcc.sys = Sysclk::PLL1_R;
        config.rcc.boost = true;
    }
    let p = embassy_stm32::init(config);

    // Restore persisted parameters before the control loop reads them.
    let mut store = FlashStore(Flash::new_blocking(p.FLASH));
    SHARED.restore(&mut store);

    // Cycle counter feeds the isr_max_cycles diagnostic.
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();
    }

    let mut cfg = usart::Config::default();
    cfg.baudrate = 1_000_000;
    let uart = Uart::new(p.USART1, p.PA10, p.PA9, p.DMA1_CH1, p.DMA1_CH2, Irqs, cfg)
        .expect("USART1 config");
    let (tx, rx) = uart.split();
    let rx_ring = cortex_m::singleton!(: [u8; 256] = [0; 256]).unwrap();
    let rx = rx.into_ring_buffered(rx_ring);

    // --- side pins first: brake chopper not forced, encoder receivers in
    // receive mode.
    let brake = Output::new(p.PB10, Level::Low, Speed::Low);
    let enc_sel = Output::new(p.PD2, Level::Low, Speed::Low);
    core::mem::forget((brake, enc_sel));
    let halls = [
        Input::new(p.PB6, Pull::None),
        Input::new(p.PB7, Pull::None),
        Input::new(p.PB8, Pull::None),
    ];

    // --- gate driver: awake, configured, faults cleared. The gate inputs
    // are not driven yet (TIM1 off), so its pull-downs hold them low.
    let wake = Output::new(p.PE7, Level::High, Speed::Low);
    core::mem::forget(wake);
    Timer::after_millis(2).await;
    let mut i2c_cfg = i2c::Config::default();
    i2c_cfg.frequency = Hertz::khz(400);
    i2c_cfg.scl_pullup = true;
    i2c_cfg.sda_pullup = true;
    let mut i2c = I2c::new_blocking(p.I2C3, p.PC8, p.PC9, i2c_cfg);
    let mut init_result = 2;
    for _ in 0..3 {
        match stspin::configure(&mut i2c, stspin::VCC_10V) {
            Ok(r) => {
                EVL_DIAG[diag::DRV_STATUS_BOOT].store(r.status_before as u32, Relaxed);
                EVL_DIAG[diag::DRV_CONFIG].store(r.packed_config(), Relaxed);
                EVL_DIAG[diag::DRV_STATUS].store(r.status_after as u32, Relaxed);
                init_result = 1;
                break;
            }
            Err(_) => {
                EVL_DIAG[diag::I2C_ERRORS].fetch_add(1, Relaxed);
                Timer::after_millis(5).await;
            }
        }
    }

    // Break inputs (set up in `init_tim1`): the alternate-function numbers come from embassy's pin
    // tables, so a pin that is not TIM1_BKIN/BKIN2 fails to build.
    let af_bk = BreakInputPin::<peripherals::TIM1, BkIn1>::af_num(&*p.PE15);
    let af_bk2 = BreakInputPin::<peripherals::TIM1, BkIn2>::af_num(&*p.PE14);

    // READY and nFAULT: open drain with the MCU's pull-ups (DS13630 Table 7).
    // Wait for the gate supply to leave UVLO; a supply that never gets there
    // leaves READY low, which the break latches and the drive reports.
    let ready = Input::new(p.PE14, Pull::Up);
    let nfault = Input::new(p.PE15, Pull::Up);
    let t0 = Instant::now();
    while (ready.is_low() || nfault.is_low()) && t0.elapsed() < Duration::from_millis(100) {
        Timer::after_millis(1).await;
    }
    if init_result == 1 && (ready.is_low() || nfault.is_low()) {
        init_result = 3;
    }
    EVL_DIAG[diag::INIT].store(init_result, Relaxed);

    // --- TIM1: 40 kHz center-aligned complementary PWM, CH4 places the
    // current sample.
    let pwm_pins = (
        PwmPin::<peripherals::TIM1, Ch1>::new(p.PE9, OutputType::PushPull),
        PwmPin::<peripherals::TIM1, Ch2>::new(p.PE11, OutputType::PushPull),
        PwmPin::<peripherals::TIM1, Ch3>::new(p.PE13, OutputType::PushPull),
    );
    let pwmn_pins = (
        ComplementaryPwmPin::<peripherals::TIM1, Ch1>::new(p.PE8, OutputType::PushPull),
        ComplementaryPwmPin::<peripherals::TIM1, Ch2>::new(p.PE10, OutputType::PushPull),
        ComplementaryPwmPin::<peripherals::TIM1, Ch3>::new(p.PE12, OutputType::PushPull),
    );
    init_tim1(af_bk, af_bk2);

    init_adc();

    // Encoder: counted in hardware, polled by the status task (the drive
    // has no encoder mode yet: MS7).
    let qei_cfg = qei::Config {
        mode: qei::QeiMode::Mode3,
        ..Default::default()
    };
    let encoder = Qei::new(p.TIM3, p.PB4, p.PB5, qei_cfg);

    unsafe {
        (*ISR.0.get()).write((
            Engine::new(),
            G431Board {
                ready,
                nfault,
                halls,
                _pwm_pins: pwm_pins,
                _pwmn_pins: pwmn_pins,
            },
            0,
        ));
        // The watchdog starts with the tick that feeds it; it keeps
        // counting under a debugger halt unless frozen there.
        pac::DBGMCU.apb1lfzr().modify(|w| w.set_iwdg(true));
        embassy_stm32::wdg::IndependentWatchdog::new(p.IWDG, WATCHDOG_US).unleash();
        cortex_m::peripheral::NVIC::unmask(pac::Interrupt::ADC1_2);
        cortex_m::peripheral::NVIC::unmask(pac::Interrupt::TIM1_BRK_TIM15);
    }

    spawner.spawn(rx_task(rx, store).unwrap());
    spawner.spawn(tx_task(tx).unwrap());
    spawner.spawn(status_task(i2c, encoder).unwrap());
}

/// TIM1 register-level, as on the G474: PWM mode 1 on CH1–3 with their
/// complementary outputs and dead time, CH4 as the sampling instant, TRGO =
/// OC4REF, and the two break inputs on the driver's nFAULT and READY.
/// Outputs start disabled (all CCxE/CCxNE clear): the drive enables phases.
fn init_tim1(af_bk: u8, af_bk2: u8) {
    use pac::gpio::vals::{Moder, Pupdr};
    use pac::timer::vals;

    pac::RCC.apb2enr().modify(|w| w.set_tim1en(true));

    // PE15 = TIM1_BKIN (nFAULT), PE14 = TIM1_BKIN2 (READY), pull-ups kept.
    let gpioe = pac::GPIOE;
    gpioe.pupdr().modify(|w| {
        w.set_pupdr(14, Pupdr::PULL_UP);
        w.set_pupdr(15, Pupdr::PULL_UP);
    });
    gpioe.afr(1).modify(|w| {
        w.set_afr(14 - 8, af_bk2);
        w.set_afr(15 - 8, af_bk);
    });
    gpioe.moder().modify(|w| {
        w.set_moder(14, Moder::ALTERNATE);
        w.set_moder(15, Moder::ALTERNATE);
    });

    TIM1.arr().write(|w| w.set_arr(PWM_ARR));
    TIM1.psc().write_value(0);
    TIM1.rcr().write(|w| w.set_rep(0));
    TIM1.ccmr_output(0).modify(|w| {
        w.set_ocm(0, vals::Ocm::PWM_MODE1);
        w.set_ocpe(0, true);
        w.set_ocm(1, vals::Ocm::PWM_MODE1);
        w.set_ocpe(1, true);
    });
    TIM1.ccmr_output(1).modify(|w| {
        w.set_ocm(0, vals::Ocm::PWM_MODE1);
        w.set_ocpe(0, true);
        w.set_ocm(1, vals::Ocm::PWM_MODE1);
        w.set_ocpe(1, true);
    });
    for ch in 0..3 {
        TIM1.ccr(ch).write(|w| w.set_ccr(0));
    }
    // CC4 matches on the down-count just past the peak: mid low-side
    // conduction. CH4 has no pin here; only OC4REF matters.
    TIM1.ccr(3).write(|w| w.set_ccr(PWM_ARR - 20));
    TIM1.ccer().write(|w| {
        // Active-high outputs, CH1–3 and their complements off until the
        // drive enables a phase.
        w.set_cce(3, true);
    });
    // TRGO follows OC4REF, whose rising edge is the CC4 match on the down-
    // count: the ADCs trigger from it rather than from the CC4 event, which
    // the advanced timer gates with MOE — a break would otherwise stop the
    // control interrupt itself (found on the F302 bench).
    TIM1.cr2().modify(|w| {
        w.set_mms(vals::Mms::COMPARE_OC4);
        for ch in 0..3 {
            w.set_ois(ch, false);
            w.set_oisn(ch, false);
        }
    });
    TIM1.cr1().modify(|w| {
        w.set_cms(vals::Cms::CENTER_ALIGNED1);
        w.set_arpe(true);
        w.set_ckd(vals::Ckd::DIV1);
    });
    // Break on nFAULT (BKIN) and READY (BKIN2), both active low: MOE clears
    // at once and, with OSSI, the enabled outputs go to their idle level
    // (low, both sides), the disabled ones stay undriven and the driver
    // pulls them low. Filters: 8 samples at 170 MHz (47 ns). The pin inputs
    // are enabled at reset (AF1.BKINE, AF2.BK2INE).
    TIM1.bdtr().modify(|w| {
        w.set_dtg(DTG);
        w.set_ossi(vals::Ossi::IDLE_LEVEL);
        w.set_ossr(vals::Ossr::IDLE_LEVEL);
        w.set_aoe(false);
        for n in 0..2 {
            w.set_bkf(n, vals::FilterValue::FCK_INT_N8);
            w.set_bkp(n, vals::Bkp::ACTIVE_LOW);
            w.set_bke(n, true);
        }
    });
    clear_break_flags();
    TIM1.dier().modify(|w| w.set_bie(true));
    TIM1.bdtr().modify(|w| w.set_moe(true));
    TIM1.egr().write(|w| w.set_ug(true));
    TIM1.cr1().modify(|w| w.set_cen(true));
}

/// ADC1 and ADC2, register-level: both injected sequences on TIM1_TRGO,
/// ADC1's end-of-sequence interrupt clocks the control loop.
fn init_adc() {
    use pac::adc::vals::{Exten, SampleTime};
    use pac::adccommon::vals::Ckmode;

    pac::RCC.ahb2enr().modify(|w| w.set_adc12en(true));
    pac::ADC12_COMMON
        .ccr()
        .modify(|w| w.set_ckmode(Ckmode::SYNC_DIV4)); // 42.5 MHz

    for adc in [ADC1, ADC2] {
        adc.cr().modify(|w| w.set_deeppwd(false));
        adc.cr().modify(|w| w.set_advregen(true));
        cortex_m::asm::delay(170 * 25); // t_ADCVREG_STUP ≥ 20 µs

        adc.cr().modify(|w| w.set_adcal(true));
        while adc.cr().read().adcal() {}
        cortex_m::asm::delay(170);

        adc.isr().write(|w| w.set_adrdy(true));
        adc.cr().modify(|w| w.set_aden(true));
        while !adc.isr().read().adrdy() {}
        // With the injected queue on (the G4 default), JSQR is consumed per
        // sequence and triggering silently stops.
        adc.cfgr().modify(|w| w.set_jqdis(true));
    }

    // The current amps drive the pins directly (6.5 cycles: (6.5 + 12.5) /
    // 42.5 MHz = 0.45 µs a conversion). VBUS and the NTC sit behind 33 nF.
    ADC1.smpr().modify(|w| {
        w.set_smp(7, SampleTime::CYCLES6_5); // IN7 iU   PC1
        w.set_smp(9, SampleTime::CYCLES6_5); // IN9 iW   PC3
        w.set_smp(2, SampleTime::CYCLES47_5); // IN2 VBUS PA1
        w.set_smp(6, SampleTime::CYCLES47_5); // IN6 NTC  PC0
    });
    ADC2.smpr().modify(|w| w.set_smp(8, SampleTime::CYCLES6_5)); // IN8 iV PC2

    ADC1.jsqr().write(|w| {
        w.set_jl(3); // 4 conversions
        w.set_jextsel(0); // tim1_trgo = OC4REF: the CC4 instant, not gated by MOE
        w.set_jexten(Exten::RISING_EDGE);
        w.set_jsq(0, 7); // iU
        w.set_jsq(1, 9); // iW
        w.set_jsq(2, 2); // VBUS
        w.set_jsq(3, 6); // NTC
    });
    ADC2.jsqr().write(|w| {
        w.set_jl(0); // 1 conversion, alongside ADC1's first
        w.set_jextsel(0);
        w.set_jexten(Exten::RISING_EDGE);
        w.set_jsq(0, 8); // iV
    });

    ADC1.ier().modify(|w| w.set_jeosie(true));
    ADC2.cr().modify(|w| w.set_jadstart(true));
    ADC1.cr().modify(|w| w.set_jadstart(true)); // arm the hardware triggers
}

/// The host link: `mmc_drive::link`'s loops on this board's USART halves.
#[embassy_executor::task]
async fn rx_task(rx: RingBufferedUartRx<'static>, mut store: FlashStore) {
    let link = link::rx_loop(&SHARED, &REPLIES, rx, &mut store);
    link::Metered::new(&SHARED, cortex_m::peripheral::DWT::cycle_count, link).await
}

#[embassy_executor::task]
async fn tx_task(tx: UartTx<'static, Async>) {
    let link = link::tx_loop(
        &SHARED,
        &REPLIES,
        tx,
        cortex_m::peripheral::DWT::cycle_count,
    );
    link::Metered::new(&SHARED, cortex_m::peripheral::DWT::cycle_count, link).await
}

/// Every 100 ms: the driver's `STATUS` and the encoder count into
/// [`EVL_DIAG`]; a latched driver fault (VDS trip, RESET) is cleared over
/// I2C, but only while the stage is off — the drive then re-arms the break
/// latch itself when next started from Off.
#[embassy_executor::task]
async fn status_task(
    mut i2c: I2c<'static, mode::Blocking, i2c::Master>,
    encoder: Qei<'static, peripherals::TIM3>,
) {
    let mut ticker = Ticker::every(Duration::from_millis(100));
    loop {
        ticker.next().await;
        EVL_DIAG[diag::ENCODER].store(encoder.count() as u32, Relaxed);
        // The break interrupt borrows I2C3 for its own read: keep it out
        // while this task holds the bus (a break meanwhile pends and is
        // read just after).
        cortex_m::peripheral::NVIC::mask(pac::Interrupt::TIM1_BRK_TIM15);
        poll_driver(&mut i2c);
        unsafe { cortex_m::peripheral::NVIC::unmask(pac::Interrupt::TIM1_BRK_TIM15) };
    }
}

fn poll_driver(i2c: &mut I2c<'static, mode::Blocking, i2c::Master>) {
    let status = match stspin::read(i2c, stspin::reg::STATUS) {
        Ok(s) => s,
        Err(_) => {
            EVL_DIAG[diag::I2C_ERRORS].fetch_add(1, Relaxed);
            EVL_DIAG[diag::DRV_STATUS].store(u32::MAX, Relaxed);
            return;
        }
    };
    EVL_DIAG[diag::DRV_STATUS].store(status as u32, Relaxed);
    if let Ok(p) = stspin::read(i2c, stspin::reg::POWMNG) {
        EVL_DIAG[diag::POWMNG].store(p as u32, Relaxed);
    }
    let latched = status & (stspin::status::VDS_P | stspin::status::RESET) != 0;
    if latched && stage_is_off() {
        match stspin::clear_faults(i2c) {
            Ok(s) => {
                EVL_DIAG[diag::DRV_STATUS].store(s as u32, Relaxed);
                EVL_DIAG[diag::CLEARS].fetch_add(1, Relaxed);
            }
            Err(_) => {
                EVL_DIAG[diag::I2C_ERRORS].fetch_add(1, Relaxed);
            }
        }
    }
}

/// The driver's `STATUS` over I2C3 by register, for the break interrupt:
/// its latch clears 160 µs after the break takes every input low, and this
/// read takes ~90 µs at 400 kHz. `None` on a NACK, a busy bus or a timeout.
fn status_now() -> Option<u8> {
    use pac::i2c::vals::{Autoend, Dir};
    let i2c = pac::I2C3;
    let wait = |done: fn(pac::i2c::regs::Isr) -> bool| {
        for _ in 0..50_000 {
            let isr = i2c.isr().read();
            if isr.nackf() {
                return false;
            }
            if done(isr) {
                return true;
            }
        }
        false
    };
    let finish = |v: Option<u8>| {
        i2c.icr().write(|w| {
            w.set_nackcf(true);
            w.set_stopcf(true);
        });
        v
    };
    if i2c.isr().read().busy() {
        return None;
    }
    i2c.cr2().write(|w| {
        w.set_sadd((stspin::ADDR as u16) << 1);
        w.set_nbytes(1);
        w.set_dir(Dir::WRITE);
        w.set_autoend(Autoend::SOFTWARE);
        w.set_start(true);
    });
    if !wait(|s| s.txis()) {
        return finish(None);
    }
    i2c.txdr().write(|w| w.set_txdata(stspin::reg::STATUS));
    if !wait(|s| s.tc()) {
        return finish(None);
    }
    i2c.cr2().write(|w| {
        w.set_sadd((stspin::ADDR as u16) << 1);
        w.set_nbytes(1);
        w.set_dir(Dir::READ);
        w.set_autoend(Autoend::AUTOMATIC);
        w.set_start(true);
    });
    if !wait(|s| s.rxne()) {
        return finish(None);
    }
    let v = i2c.rxdr().read().rxdata();
    wait(|s| s.stopf());
    finish(Some(v))
}

/// TIM1 break: record which line fired and what the driver latched. The
/// flags stay set for `driver_fault`, so the interrupt disables itself
/// until the drive re-arms (`clear_driver_fault`).
#[no_mangle]
unsafe extern "C" fn TIM1_BRK_TIM15() {
    let sr = TIM1.sr().read().0;
    TIM1.dier().modify(|w| w.set_bie(false));
    EVL_DIAG[diag::BREAKS].fetch_add(1, Relaxed);
    EVL_DIAG[diag::BREAK_SR].store(sr & 0x3FF, Relaxed);
    let st = status_now().map_or(0, |s| (1 << 31) | s as u32);
    EVL_DIAG[diag::BREAK_STATUS].store(st, Relaxed);
}

// ------------------------------------------------------------ safe state

/// Watchdog timeout [µs]. The control tick feeds it, so a tick that stops
/// (a panic, a fault, the ADC trigger lost) resets the MCU, and a reset
/// leaves the bridge off. Above the one wait that legitimately stops the
/// tick: a flash page erase while persisting (single bank, ≤ 40 ms).
const WATCHDOG_US: u32 = 250_000;

/// The bridge off from any context, with nothing else assumed working: MOE
/// clear drives every enabled output to its idle level, low, so both gates
/// of every leg are off (the driver's interlocking and pull-downs do the
/// rest).
fn stage_safe() {
    TIM1.bdtr().modify(|w| w.set_moe(false));
}

/// A panic halts with the bridge off; the watchdog then resets the MCU.
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    stage_safe();
    loop {
        cortex_m::asm::nop();
    }
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_: &cortex_m_rt::ExceptionFrame) -> ! {
    stage_safe();
    loop {
        cortex_m::asm::nop();
    }
}

// ------------------------------------------------------------- control ISR

/// The control loop, clocked by ADC1's injected end-of-sequence interrupt
/// (TIM1_TRGO = OC4REF, just past the counter peak). It arrives at the PWM
/// rate; every [`PWM_DIV`]-th one runs a tick.
#[no_mangle]
unsafe extern "C" fn ADC1_2() {
    if !ADC1.isr().read().jeos() {
        return;
    }
    ADC1.isr().write(|w| w.set_jeos(true));

    let (engine, board, pwm_phase) = (*ISR.0.get()).assume_init_mut();
    *pwm_phase += 1;
    if *pwm_phase < PWM_DIV {
        return;
    }
    *pwm_phase = 0;
    engine.tick(&SHARED, board);
    // Fed only by a completed tick.
    pac::IWDG
        .kr()
        .write(|w| w.set_key(pac::iwdg::vals::Key::RESET));
}

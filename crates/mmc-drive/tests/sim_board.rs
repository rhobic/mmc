//! The firmware's drive application, run against a simulated board.
//!
//! This is the same `Engine::tick` and `Shared::handle` the MCUs execute —
//! only the `MotorBoard` underneath is the virtual motor instead of timer and
//! ADC registers. Each scenario runs at two control rates, because the rate is
//! a board choice now and nothing in the drive may assume one.

use mmc_core::math::sin_cos;
use mmc_core::transforms::{clarke, inverse_clarke, inverse_park, Abc, Dq};
use mmc_core::tuning::speed_pi_gains;
use mmc_drive::{nvparam, BurstBuffer, DriveConfig, Engine, ParamStore, Shared, ST_OFF, ST_RUN};
use mmc_hal::{BoardSpec, MotorBoard, Sample};
use mmc_proto::{channel, param, test, DeviceKind, DriveMode, Message};
use mmc_sim::motor::{PmsmModel, PmsmParams};

const VBUS: f32 = 24.0;
const AMP_ZERO: f32 = 1.65;
const VOLTS_PER_AMP: f32 = 0.5;
/// Plant sub-steps per control tick.
const SUBSTEPS: usize = 10;

struct SimBoard {
    motor: PmsmModel,
    duties: [f32; 3],
    enables: u8,
    dt_plant: f32,
    /// Hall sensors unplugged: every read is the invalid all-high state.
    halls_dead: bool,
    /// The board's latch on `drv_fault`, as a timer break input keeps it.
    driver_fault_latch: bool,
    /// Times the drive re-armed the latch.
    rearms: u32,
    /// Mechanical angle [rad], unwrapped (the plant's own wraps at ±π).
    theta_m_total: f32,
    /// What the bus sense reads [V]; the stage still drives from `VBUS`.
    vbus_sensed: f32,
    /// The gate driver's fault line.
    drv_fault: bool,
    /// Added to phase A's sensed current on every other sample [A]: an
    /// overcurrent the debounce must not miss for alternating.
    glitch_a: f32,
    samples: u32,
    /// External load on the shaft [N·m], against positive rotation (a
    /// rope pulled out of a winch that winds in positive).
    load: f32,
}

impl SimBoard {
    fn new(params: PmsmParams, ctrl_hz: u32) -> Self {
        Self {
            motor: PmsmModel::new(params),
            duties: [0.0; 3],
            enables: 0,
            dt_plant: 1.0 / (ctrl_hz as f32 * SUBSTEPS as f32),
            halls_dead: false,
            driver_fault_latch: false,
            rearms: 0,
            theta_m_total: 0.0,
            vbus_sensed: VBUS,
            drv_fault: false,
            glitch_a: 0.0,
            samples: 0,
            load: 0.0,
        }
    }

    /// Advance the plant one control period under the latched duties. A
    /// stage that is off is open: no phase current, the rotor coasts (on
    /// hardware the body diodes only conduct once the back-EMF tops the bus,
    /// which none of these tests reach). With
    /// one phase floating (six-step) the dq plant has no open terminal, so
    /// the floating phase is held at the driven pair's midpoint — close to
    /// the zero-current voltage it would float to.
    fn advance(&mut self) {
        let mut d = self.duties;
        let v_ab = match self.enables {
            0b111 => clarke(Abc {
                a: d[0] * VBUS,
                b: d[1] * VBUS,
                c: d[2] * VBUS,
            }),
            0b110 | 0b101 | 0b011 => {
                let fl = (!self.enables & 0b111).trailing_zeros() as usize;
                let (x, y) = ((fl + 1) % 3, (fl + 2) % 3);
                d[fl] = 0.5 * (d[x] + d[y]);
                clarke(Abc {
                    a: d[0] * VBUS,
                    b: d[1] * VBUS,
                    c: d[2] * VBUS,
                })
            }
            0 => {
                // Open circuit: drive the winding with its own back-EMF so
                // no current builds, and clear what the explicit step leaves.
                for _ in 0..SUBSTEPS {
                    let flux = self.motor.params.flux;
                    let e = inverse_park(
                        Dq {
                            d: 0.0,
                            q: self.motor.omega_e() * flux,
                        },
                        sin_cos(self.motor.theta_e()),
                    );
                    self.motor.i_dq = Dq::default();
                    self.motor.step(e, 0.0, self.dt_plant);
                    self.motor.i_dq = Dq::default();
                    self.theta_m_total += self.motor.omega_m * self.dt_plant;
                }
                return;
            }
            _ => Default::default(),
        };
        for _ in 0..SUBSTEPS {
            self.motor.step(v_ab, self.load, self.dt_plant);
            self.theta_m_total += self.motor.omega_m * self.dt_plant;
        }
    }
}

impl MotorBoard for SimBoard {
    fn sample(&mut self) -> Sample {
        let mut i = self.motor.phase_currents();
        self.samples = self.samples.wrapping_add(1);
        if self.samples.is_multiple_of(2) {
            i.a += self.glitch_a;
        }
        Sample {
            phase_volts: [i.a, i.b, i.c].map(|i| AMP_ZERO - VOLTS_PER_AMP * i),
            vbus: self.vbus_sensed,
        }
    }
    fn terminal_volts(&mut self) -> [f32; 3] {
        [0.0; 3]
    }
    fn set_duties(&mut self, duties: [f32; 3]) {
        self.duties = duties.map(|d| d.clamp(0.0, 0.95));
    }
    fn set_phase_enables(&mut self, mask: u8) {
        self.enables = mask;
    }
    fn driver_fault(&mut self) -> bool {
        self.driver_fault_latch |= self.drv_fault;
        self.driver_fault_latch
    }
    fn clear_driver_fault(&mut self) {
        self.driver_fault_latch = self.drv_fault;
        self.rearms += 1;
    }
    fn hall_state(&mut self) -> Option<u8> {
        if self.halls_dead {
            return Some(0b111);
        }
        // Ideal 120° halls: state 0b001 is centered on θ = 0 and the
        // sequence runs forward, i.e. HallMap { offset: 0, dir: +1 }.
        let sc = sin_cos(self.motor.theta_e());
        let i = inverse_clarke(inverse_park(
            mmc_core::transforms::Dq { d: 1.0, q: 0.0 },
            sc,
        ));
        Some((i.a > 0.0) as u8 | ((i.b > 0.0) as u8) << 1 | ((i.c > 0.0) as u8) << 2)
    }
}

struct RamStore([u8; nvparam::BYTES]);
impl ParamStore for RamStore {
    fn read(&mut self) -> &[u8] {
        &self.0
    }
    fn write(&mut self, blob: &[u8; nvparam::BYTES]) -> bool {
        self.0 = *blob;
        true
    }
    fn erase(&mut self) -> bool {
        self.0 = [0xFF; nvparam::BYTES];
        true
    }
}

fn config(ctrl_hz: u32, motor: &PmsmParams) -> DriveConfig {
    let speed = speed_pi_gains(
        motor.inertia,
        motor.torque_constant(),
        motor.pole_pairs,
        40.0,
    );
    let mut defaults = [0.0f32; param::COUNT];
    defaults[param::R as usize] = motor.rs;
    defaults[param::L as usize] = motor.ld;
    defaults[param::FLUX as usize] = motor.flux;
    defaults[param::CUR_BW as usize] = 2000.0;
    defaults[param::SPEED_KP as usize] = speed.kp;
    defaults[param::SPEED_KI as usize] = speed.ki;
    defaults[param::POLE_PAIRS as usize] = motor.pole_pairs as f32;
    defaults[param::SL_HANDOFF as usize] = 150.0;
    defaults[param::OMEGA_ACCEL as usize] = 400.0;
    defaults[param::IQ_LIMIT as usize] = 1.5;
    defaults[param::ONTIME_CCR5 as usize] = 0.0;
    defaults[param::SS_KP as usize] = 2e-4;
    defaults[param::SS_KI as usize] = 5e-4;
    defaults[param::I_THRESH as usize] = 0.5;
    defaults[param::HALL_OFFSET as usize] = 0.0;
    defaults[param::HALL_DIR as usize] = 1.0;
    // small_bldc: p·kt/J = 7·0.084/1e-5 ≈ 5.9e4 rad/s² per A → ~35 rad/s.
    defaults[param::POS_KP as usize] = 0.02;
    defaults[param::POS_KI as usize] = 0.1;
    defaults[param::POS_KD as usize] = 6e-4;
    defaults[param::POS_VMAX as usize] = 200.0;
    defaults[param::INERTIA as usize] = motor.inertia;
    defaults[param::SS_CONDUCTION as usize] = 120.0;
    // The firmware's HFI start pulses (6 ms × 8 pairs).
    defaults[param::HFI_POL_S as usize] = 0.006;
    defaults[param::HFI_POL_N as usize] = 8.0;
    for k in 0..6 {
        defaults[(param::HALL_W0 + k) as usize] = std::f32::consts::FRAC_PI_3;
    }
    DriveConfig {
        spec: BoardSpec {
            ctrl_hz,
            cur_volts_per_amp: VOLTS_PER_AMP,
            i_trip: 2.5,
            vbus_max: 30.0,
            vbus_min_run: 5.0,
            max_duty: 0.95,
            r_path: 0.0,
            terminal_offset_max: 0.0,
            has_halls: true,
            // The sim board applies a duty for the whole next period.
            pwm_latency: 0.0,
            terminal_full_scale: f32::INFINITY,
        },
        kind: DeviceKind::Sim,
        fw_version: 1,
        name: "drive-test",
        defaults,
    }
}

/// A firmware image: the shared state, the ISR's engine, the board, and a
/// clock. Shared state is boxed rather than static so tests run in parallel.
struct Rig {
    sh: Box<Shared<8200>>,
    eng: Engine,
    board: SimBoard,
    store: RamStore,
    hz: u32,
}

impl Rig {
    fn new(hz: u32) -> Self {
        Self::with_motor(hz, PmsmParams::small_bldc())
    }

    fn with_motor(hz: u32, motor: PmsmParams) -> Self {
        Self::build(hz, motor, true)
    }

    /// A board that does not report halls (the drive never reads them).
    fn without_halls(hz: u32) -> Self {
        Self::build(hz, PmsmParams::small_bldc(), false)
    }

    fn build(hz: u32, motor: PmsmParams, halls: bool) -> Self {
        let mut cfg = config(hz, &motor);
        cfg.spec.has_halls = halls;
        let mut rig = Self {
            sh: Box::new(Shared::new(cfg, Box::leak(Box::default()))),
            eng: Engine::new(),
            board: SimBoard::new(motor, hz),
            store: RamStore([0xFF; nvparam::BYTES]),
            hz,
        };
        rig.send(&Message::Stream { enable: true });
        rig.run(1.0); // boot calibration
        assert_eq!(rig.sh.state(), ST_OFF, "calibrated");
        rig
    }

    fn send(&mut self, msg: &Message) -> Message {
        self.sh.host_activity();
        self.sh.handle(msg, &mut self.store)
    }

    /// Run `secs` of control ticks, with the host pinging (deadman) unless
    /// `silent`.
    fn run_with(&mut self, secs: f32, silent: bool) {
        let n = (secs * self.hz as f32) as u32;
        for k in 0..n {
            if !silent && k % (self.hz / 10) == 0 {
                self.sh.host_activity();
            }
            self.eng.tick(&self.sh, &mut self.board);
            self.board.advance();
        }
    }

    fn run(&mut self, secs: f32) {
        self.run_with(secs, false);
    }

    /// Run `secs` and return the slowest and fastest true rotor speed
    /// [rad/s el] seen, signed.
    fn run_speed_range(&mut self, secs: f32) -> (f32, f32) {
        let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
        let n = (secs * self.hz as f32) as u32;
        for k in 0..n {
            if k % (self.hz / 10) == 0 {
                self.sh.host_activity();
            }
            self.eng.tick(&self.sh, &mut self.board);
            self.board.advance();
            let w = self.board.motor.omega_e();
            lo = lo.min(w);
            hi = hi.max(w);
        }
        (lo, hi)
    }

    fn telem(&self, ch: u8) -> f32 {
        match self.sh.telemetry() {
            Some(Message::Telemetry(f)) => f.values()[ch as usize],
            other => panic!("no telemetry: {other:?}"),
        }
    }
}

const RATES: [u32; 2] = [10_000, 20_000];

#[test]
fn reports_its_board_traits() {
    for hz in RATES {
        let mut rig = Rig::new(hz);
        let Message::Info(info) = rig.send(&Message::GetInfo) else {
            panic!()
        };
        let b = info.board.expect("board traits");
        assert_eq!(b.ctrl_hz, hz);
        assert_eq!(b.burst_cap, 8200);
        // telemetry time base follows the rate
        rig.send(&Message::SetTelemetry {
            divider: 20,
            mask: channel::ALL,
        });
        assert_eq!(rig.sh.telemetry_period_us(), 20 * 1_000_000 / hz as u64);
    }
}

#[test]
fn if_drive_tracks_current_and_spins() {
    for hz in RATES {
        let mut rig = Rig::new(hz);
        let ack = rig.send(&Message::SetDrive(DriveMode::IfCurrent {
            amps: 0.5,
            omega_e: 100.0,
        }));
        assert!(matches!(ack, Message::Ack { .. }), "{hz}: {ack:?}");
        rig.run(1.5);
        assert_eq!(rig.sh.state(), ST_RUN);
        let i = rig.telem(channel::I_D).hypot(rig.telem(channel::I_Q));
        assert!((i - 0.5).abs() < 0.05, "{hz} Hz: |i| = {i}");
        let w = rig.board.motor.omega_e();
        assert!((w - 100.0).abs() < 10.0, "{hz} Hz: rotor at {w} rad/s el");
        // The sim's ideal halls run in SEQUENCE order for positive rotation.
        let wh = rig.telem(channel::OMEGA_HALL);
        assert!((wh - w).abs() < 10.0, "{hz} Hz: halls say {wh}, rotor {w}");
    }
}

#[test]
fn sensorless_closes_the_loop_on_the_observer() {
    for hz in RATES {
        let mut rig = Rig::new(hz);
        rig.send(&Message::SetDrive(DriveMode::Sensorless {
            amps: 0.5,
            omega_e: 400.0,
        }));
        rig.run(3.0);
        assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz: no stall/fault");
        let w = rig.board.motor.omega_e();
        assert!((w - 400.0).abs() < 20.0, "{hz} Hz: rotor at {w} rad/s el");
        let err = rig.telem(channel::THETA_ERR).abs();
        assert!(err < 0.1, "{hz} Hz: observer innovation {err} rad");
    }
}

#[test]
fn deadman_stops_a_silent_host() {
    for hz in RATES {
        let mut rig = Rig::new(hz);
        rig.send(&Message::SetDrive(DriveMode::IfCurrent {
            amps: 0.3,
            omega_e: 50.0,
        }));
        rig.run_with(1.5, true);
        assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz: still inside 2 s");
        rig.run_with(1.0, true);
        assert_eq!(rig.sh.state(), ST_OFF, "{hz} Hz: deadman fired");
        assert_eq!(rig.board.enables, 0, "{hz} Hz: stage off");
    }
}

#[test]
fn rl_probe_records_a_settled_resistance() {
    // The probe's plateau half-period is a fixed 32 ticks, so it assumes
    // τ = L/R well under that: a short-τ motor (0.2 ms) here.
    let motor = PmsmParams {
        ld: 0.1e-3,
        lq: 0.1e-3,
        ..PmsmParams::small_bldc()
    };
    for hz in RATES {
        let mut rig = Rig::with_motor(hz, motor);
        rig.board.motor.locked = true;
        let ack = rig.send(&Message::RunTest {
            kind: test::RL_STEP,
            a: 0.25,
            b: 0.5,
        });
        assert!(matches!(ack, Message::Ack { .. }));
        rig.run(1.5);
        let mut data = Vec::new();
        loop {
            match rig.send(&Message::ReadBurst {
                offset: data.len() as u16,
            }) {
                Message::BurstData(c) => {
                    data.extend_from_slice(c.values());
                    if data.len() >= c.total as usize {
                        break;
                    }
                }
                other => panic!("{hz} Hz: {other:?}"),
            }
        }
        assert!(
            data.len() >= 8000,
            "{hz} Hz: full recording, got {}",
            data.len()
        );
        // Settled plateaus: the last tick before each level change (the
        // recording itself ends mid-half-period, wherever the buffer filled).
        let pairs: Vec<(f32, f32)> = data.chunks(2).map(|c| (c[0], c[1])).collect();
        let settled = |level: f32| {
            pairs
                .windows(2)
                .rev()
                .find(|w| w[0].1 == level && w[1].1 != level)
                .unwrap()[0]
                .0
        };
        let (hi, lo) = (settled(0.5), settled(0.25));
        let r = (0.5 - 0.25) / (hi - lo);
        assert!((r - 0.5).abs() < 0.05, "{hz} Hz: R = {r}");
    }
}

#[test]
fn params_persist_and_restore() {
    let mut rig = Rig::new(10_000);
    rig.send(&Message::SetParam {
        id: param::FLUX,
        value: 0.0123,
    });
    assert!(matches!(
        rig.send(&Message::SaveParams),
        Message::Ack { .. }
    ));
    let mut fresh = Rig::new(10_000);
    fresh.store = RamStore(rig.store.0);
    fresh.sh.restore(&mut fresh.store);
    assert_eq!(fresh.sh.param(param::FLUX), 0.0123);
}

/// The 32-bit period arithmetic equals the 64-bit definition across the
/// whole divider range, including rates that do not divide a second.
#[test]
fn telemetry_period_is_exact() {
    let motor = PmsmParams::small_bldc();
    for hz in [10_000, 20_000, 16_000, 7_000, 23_456, 65_536] {
        let burst: &'static BurstBuffer<2048> = Box::leak(Box::default());
        let sh = Box::new(Shared::new(config(hz, &motor), burst));
        let mut store = RamStore([0xFF; nvparam::BYTES]);
        for divider in [0, 1, 2, 3, 7, 20, 999, 4_295, 65_534, 65_535] {
            sh.handle(
                &Message::SetTelemetry {
                    divider,
                    mask: channel::ALL,
                },
                &mut store,
            );
            let d = divider.max(1) as u64;
            assert_eq!(
                sh.telemetry_period_us(),
                d * 1_000_000 / hz as u64,
                "hz {hz} divider {divider}"
            );
        }
    }
}

#[test]
fn a_small_burst_buffer_refuses_the_saliency_sweep() {
    let motor = PmsmParams::small_bldc();
    let burst: &'static BurstBuffer<2048> = Box::leak(Box::default());
    let sh = Box::new(Shared::new(config(10_000, &motor), burst));
    let mut store = RamStore([0xFF; nvparam::BYTES]);
    let reply = sh.handle(
        &Message::RunTest {
            kind: test::L_THETA,
            a: 0.3,
            b: 0.9,
        },
        &mut store,
    );
    assert!(matches!(reply, Message::Nak { err: 1, .. }), "{reply:?}");
}

#[test]
fn hall_foc_closes_the_speed_loop_from_rest_both_ways() {
    for hz in RATES {
        for target in [300.0f32, -300.0] {
            let mut rig = Rig::new(hz);
            let ack = rig.send(&Message::SetDrive(DriveMode::HallFoc {
                amps: 1.0,
                omega_e: target,
            }));
            assert!(matches!(ack, Message::Ack { .. }), "{ack:?}");
            rig.run(2.0);
            assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz {target}: running");
            let w = rig.board.motor.omega_e();
            assert!(
                (w - target).abs() < 15.0,
                "{hz} Hz: rotor at {w}, target {target}"
            );
            // The shadow observer agrees with the halls once spinning.
            let err = rig.telem(channel::THETA_ERR).abs();
            assert!(err < 0.35, "{hz} Hz {target}: observer vs halls {err} rad");
        }
    }
}

#[test]
#[cfg_attr(not(feature = "sixstep"), ignore = "needs feature sixstep")]
fn hall_six_step_spins_both_ways() {
    for hz in RATES {
        for target in [250.0f32, -250.0] {
            let mut rig = Rig::new(hz);
            rig.send(&Message::SetDrive(DriveMode::SixStepHall {
                duty: 0.6,
                omega_e: target,
            }));
            // The duty loop runs on the conservative default ss gains.
            rig.run(4.0);
            assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz {target}: running");
            let w = rig.board.motor.omega_e();
            assert!(
                (w - target).abs() < 0.15 * target.abs(),
                "{hz} Hz: rotor at {w}, target {target}"
            );
        }
    }
}

#[test]
#[cfg_attr(not(feature = "sixstep"), ignore = "needs feature sixstep")]
fn hall_six_step_at_180_degrees_spins_both_ways() {
    for hz in RATES {
        for target in [250.0f32, -250.0] {
            let mut rig = Rig::new(hz);
            rig.send(&Message::SetParam {
                id: param::SS_CONDUCTION,
                value: 180.0,
            });
            rig.send(&Message::SetDrive(DriveMode::SixStepHall {
                duty: 0.6,
                omega_e: target,
            }));
            rig.run(4.0);
            assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz {target}: running");
            assert_eq!(rig.board.enables, 0b111, "no phase floats at 180°");
            let w = rig.board.motor.omega_e();
            assert!(
                (w - target).abs() < 0.15 * target.abs(),
                "{hz} Hz: rotor at {w}, target {target}"
            );
        }
    }
}

#[test]
fn a_dead_hall_sensor_trips_the_hall_drive() {
    let mut rig = Rig::new(10_000);
    rig.send(&Message::SetDrive(DriveMode::HallFoc {
        amps: 1.0,
        omega_e: 200.0,
    }));
    rig.run(0.5);
    rig.board.halls_dead = true;
    rig.run(0.05);
    assert_eq!(rig.sh.state(), mmc_drive::ST_FAULT_HALL);
    assert_eq!(rig.board.enables, 0, "stage off");
}

/// A driver fault that came and went between two ticks still trips the
/// drive (the board latched it); Off then a start re-arms the latch, and
/// only a start from Off does.
#[test]
fn a_latched_driver_fault_trips_and_rearms_only_from_off() {
    let mut rig = Rig::new(10_000);
    let foc = Message::SetDrive(DriveMode::HallFoc {
        amps: 1.0,
        omega_e: 200.0,
    });
    rig.send(&foc);
    rig.run(0.2);
    assert_eq!(rig.board.rearms, 1, "the start from Off re-armed");
    // A switch between running modes leaves the latch alone.
    rig.send(&Message::SetDrive(DriveMode::HallFoc {
        amps: 1.0,
        omega_e: 300.0,
    }));
    rig.run(0.05);
    assert_eq!(rig.board.rearms, 1);
    // A pulse shorter than a tick, seen only by the latch.
    rig.board.driver_fault_latch = true;
    rig.run(0.01);
    assert_eq!(rig.sh.state(), mmc_drive::ST_FAULT_DRV);
    assert_eq!(rig.board.enables, 0, "stage off");
    // Faulted: a start without Off is refused and does not re-arm.
    rig.send(&foc);
    rig.run(0.01);
    assert_eq!(rig.sh.state(), mmc_drive::ST_FAULT_DRV);
    assert_eq!(rig.board.rearms, 1);
    // Off, then a start: re-armed, running again.
    rig.send(&Message::SetDrive(DriveMode::Off));
    rig.run(0.01);
    rig.send(&foc);
    rig.run(0.05);
    assert_eq!(rig.board.rearms, 2);
    assert_eq!(rig.sh.state(), mmc_drive::ST_RUN);
    // A fault line still held low trips again right after the re-arm.
    rig.board.drv_fault = true;
    rig.send(&Message::SetDrive(DriveMode::Off));
    rig.run(0.01);
    rig.send(&foc);
    rig.run(0.01);
    assert_eq!(rig.sh.state(), mmc_drive::ST_FAULT_DRV);
}

#[test]
fn a_board_without_halls_refuses_the_hall_modes() {
    let motor = PmsmParams::small_bldc();
    let mut cfg = config(10_000, &motor);
    cfg.spec.has_halls = false;
    let burst: &'static BurstBuffer<2048> = Box::leak(Box::default());
    let sh = Box::new(Shared::new(cfg, burst));
    let mut store = RamStore([0xFF; nvparam::BYTES]);
    let reply = sh.handle(
        &Message::SetDrive(DriveMode::HallFoc {
            amps: 1.0,
            omega_e: 100.0,
        }),
        &mut store,
    );
    assert!(matches!(reply, Message::Nak { err: 1, .. }), "{reply:?}");
}

#[test]
#[cfg_attr(not(feature = "sixstep"), ignore = "needs feature sixstep")]
fn switching_modes_while_running_rebuilds_the_drive() {
    // Straight from one running mode to another, no Off in between: each
    // mode's control blocks must be built for it (a stale set panicked the
    // ISR before origin 40d502c / session 30b).
    let mut rig = Rig::new(10_000);
    let modes = [
        DriveMode::OpenLoopVoltage {
            volts: 1.0,
            omega_e: 50.0,
        },
        DriveMode::Sensorless {
            amps: 0.5,
            omega_e: 300.0,
        },
        DriveMode::HallFoc {
            amps: 1.0,
            omega_e: 200.0,
        },
        DriveMode::SixStepHall {
            duty: 0.5,
            omega_e: 150.0,
        },
        DriveMode::IfCurrent {
            amps: 0.5,
            omega_e: 100.0,
        },
    ];
    for m in modes {
        assert!(matches!(
            rig.send(&Message::SetDrive(m)),
            Message::Ack { .. }
        ));
        rig.run(0.5);
        assert_eq!(rig.sh.state(), ST_RUN, "after switching to {m:?}");
    }
}

#[test]
#[cfg_attr(not(feature = "hall-pos"), ignore = "needs feature hall-pos")]
fn hall_position_moves_and_holds_both_ways() {
    for hz in RATES {
        for target_deg in [90.0f32, -360.0] {
            let mut rig = Rig::new(hz);
            let start = rig.board.theta_m_total;
            let ack = rig.send(&Message::SetDrive(DriveMode::HallPosition {
                amps: 1.0,
                theta_m: target_deg.to_radians(),
            }));
            assert!(matches!(ack, Message::Ack { .. }), "{ack:?}");
            rig.run(3.0);
            assert_eq!(rig.sh.state(), ST_RUN);
            let moved = (rig.board.theta_m_total - start).to_degrees();
            // Hall resolution on 7 pole pairs is 360/42 = 8.6° mechanical.
            assert!(
                (moved - target_deg).abs() < 8.6,
                "{hz} Hz: moved {moved}° for {target_deg}°"
            );
            let reported = rig.telem(channel::POS_M).to_degrees();
            assert!(
                (reported - moved).abs() < 8.6,
                "reported {reported}° vs {moved}°"
            );
            // Holding: nothing inside a hall sector is measurable, and the
            // commutation angle at rest is the sector centre (≤30° el off),
            // so this frictionless rotor dithers about one sector (8.6°
            // mechanical on 7 pole pairs). The real motor's friction holds it
            // tighter (session 30c: holds within ±4.3°).
            let mut worst = 0.0f32;
            for _ in 0..20 {
                rig.run(0.05);
                worst =
                    worst.max(((rig.board.theta_m_total - start).to_degrees() - target_deg).abs());
            }
            assert!(
                worst < 12.0,
                "{hz} Hz {target_deg}°: hold wandered {worst}°"
            );
        }
    }
}

#[test]
#[cfg_attr(not(feature = "hall-pos"), ignore = "needs feature hall-pos")]
fn hall_position_tracks_a_slow_move() {
    // A far target at a slow cruise speed is the low-speed mode: here 5 rad/s
    // el, which the hall speed loop cannot hold.
    let mut rig = Rig::new(10_000);
    rig.send(&Message::SetParam {
        id: param::POS_VMAX,
        value: 5.0,
    });
    rig.send(&Message::SetDrive(DriveMode::HallPosition {
        amps: 1.0,
        theta_m: 100.0,
    }));
    rig.run(2.0);
    let a = rig.board.theta_m_total * 7.0;
    rig.run(4.0);
    let b = rig.board.theta_m_total * 7.0;
    let speed = (b - a) / 4.0;
    assert!((speed - 5.0).abs() < 0.5, "average {speed} rad/s el for 5");
}

/// `f32::clamp` passes NaN through, so a non-finite command must be refused
/// at the door rather than reach a control loop (review follow-up, origin
/// `5bc16cd`).
#[test]
fn non_finite_commands_are_refused() {
    let mut rig = Rig::new(RATES[0]);
    rig.run(0.5); // past the zero-current calibration
    for msg in [
        Message::SetDrive(DriveMode::IfCurrent {
            amps: f32::NAN,
            omega_e: 100.0,
        }),
        Message::SetDrive(DriveMode::Sensorless {
            amps: 0.5,
            omega_e: f32::INFINITY,
        }),
        Message::SetIqRef { iq: f32::NAN },
        Message::RunTest {
            kind: test::RL_STEP,
            a: f32::NAN,
            b: 1.0,
        },
    ] {
        let reply = rig.send(&msg);
        assert!(
            matches!(reply, Message::Nak { err: 1, .. }),
            "{msg:?}: {reply:?}"
        );
    }
    assert_eq!(rig.telem(channel::STATE) as u8, ST_OFF, "nothing started");
}

/// Flying start: switching modes on a turning rotor starts the new mode at
/// the rotor's angle and speed (from the halls, or from the locked flux
/// observer of the outgoing mode) instead of from rest. Before, I-f →
/// sensorless restarted the I-f ramp from 0 rad/s under a rotor at speed.
#[test]
fn a_live_switch_catches_the_turning_rotor() {
    let cases: [(&str, DriveMode, DriveMode); 3] = [
        (
            "I-f -> sensorless",
            DriveMode::IfCurrent {
                amps: 0.5,
                omega_e: 400.0,
            },
            DriveMode::Sensorless {
                amps: 0.5,
                omega_e: 400.0,
            },
        ),
        (
            "open loop -> I-f",
            // Open loop pulls out on this motor much above 1 V / 50 rad/s el.
            DriveMode::OpenLoopVoltage {
                volts: 1.0,
                omega_e: 50.0,
            },
            DriveMode::IfCurrent {
                amps: 0.5,
                omega_e: 50.0,
            },
        ),
        (
            "sensorless -> I-f",
            DriveMode::Sensorless {
                amps: 0.5,
                omega_e: 400.0,
            },
            DriveMode::IfCurrent {
                amps: 0.5,
                omega_e: 400.0,
            },
        ),
    ];
    for halls in [false, true] {
        for (name, from, to) in cases {
            // Without halls the catch comes from the flux observer, which is
            // not trusted below half the handoff speed; open loop only holds
            // this motor at 50 rad/s el.
            if !halls && name.starts_with("open loop") {
                continue;
            }
            let mut rig = if halls {
                Rig::new(10_000)
            } else {
                Rig::without_halls(10_000)
            };
            assert!(matches!(
                rig.send(&Message::SetDrive(from)),
                Message::Ack { .. }
            ));
            rig.run(2.0);
            let w0 = rig.board.motor.omega_e();
            assert!(
                w0 > 40.0,
                "{name} (halls {halls}): only {w0} rad/s before the switch"
            );
            assert!(matches!(
                rig.send(&Message::SetDrive(to)),
                Message::Ack { .. }
            ));
            let (lo, hi) = rig.run_speed_range(0.5);
            println!("{name} (halls {halls}): {w0:.0} rad/s el, then {lo:.0}..{hi:.0}");
            assert_eq!(rig.sh.state(), ST_RUN, "{name} (halls {halls}): faulted");
            assert!(
                lo > 0.6 * w0 && hi < 1.6 * w0,
                "{name} (halls {halls}): speed {lo:.0}..{hi:.0} after the switch from {w0:.0}"
            );
        }
    }
}

/// A flying start into I-f lands on the stable hang (current along the
/// rotor's +d) in both directions of travel: reversed, the same switch
/// mirrors the forward one. Before the fix, −400 rad/s el put the full
/// current on −d and the rotor reversed.
#[test]
fn flying_if_entry_mirrors_in_reverse() {
    let mut ranges = [(0.0f32, 0.0f32); 2];
    for (k, dir) in [1.0f32, -1.0].into_iter().enumerate() {
        let mut rig = Rig::new(10_000);
        rig.send(&Message::SetDrive(DriveMode::Sensorless {
            amps: 0.5,
            omega_e: 400.0 * dir,
        }));
        rig.run(2.0);
        let w0 = rig.board.motor.omega_e();
        assert!(w0 * dir > 300.0, "{dir}: only {w0:.0} before the switch");
        rig.send(&Message::SetDrive(DriveMode::IfCurrent {
            amps: 0.5,
            omega_e: 400.0 * dir,
        }));
        let (lo, hi) = rig.run_speed_range(0.5);
        println!("sensorless -> I-f at {w0:.0}: {lo:.0}..{hi:.0}");
        assert_eq!(rig.sh.state(), ST_RUN, "{dir}: faulted");
        ranges[k] = if dir > 0.0 { (lo, hi) } else { (-hi, -lo) };
        assert!(
            ranges[k].0 > 0.6 * 400.0,
            "{dir}: speed {lo:.0}..{hi:.0} after the switch from {w0:.0}"
        );
    }
    let (fwd, rev) = (ranges[0], ranges[1]);
    assert!(
        (fwd.0 - rev.0).abs() < 20.0 && (fwd.1 - rev.1).abs() < 20.0,
        "forward {fwd:?} vs reverse (mirrored) {rev:?}"
    );
}

/// The first drive after boot catches a rotor that is already turning (a
/// reset while it coasts): the halls are tracked from calibration on, not
/// from the first drive build.
#[test]
fn first_start_after_boot_catches_a_turning_rotor() {
    let mut rig = Rig::new(10_000);
    let pp = rig.board.motor.params.pole_pairs as f32;
    // An external load keeps the rotor at 400 rad/s el for 50 ms with the
    // stage off: hall edges accumulate, nothing has been built yet. (This
    // sim board's stage-off shorts the windings, so a free coast would
    // brake; holding the speed stands in for the coast.)
    for _ in 0..500 {
        rig.board.motor.omega_m = 400.0 / pp;
        rig.run(1e-4);
    }
    let w0 = rig.board.motor.omega_e();
    rig.send(&Message::SetDrive(DriveMode::HallFoc {
        amps: 1.0,
        omega_e: 400.0,
    }));
    let (lo, _) = rig.run_speed_range(0.5);
    println!("first start at {w0:.0} rad/s el: slowest {lo:.0}");
    assert_eq!(rig.sh.state(), ST_RUN);
    assert!(lo > 0.7 * w0, "dipped to {lo:.0} from {w0:.0}");
}

/// Hall FOC re-entered on a turning rotor ramps from the rotor's speed
/// instead of braking it to rest first.
#[test]
fn hall_foc_resumes_at_speed() {
    let mut rig = Rig::new(10_000);
    let hall = DriveMode::HallFoc {
        amps: 1.0,
        omega_e: 400.0,
    };
    rig.send(&Message::SetDrive(hall));
    rig.run(2.0);
    rig.send(&Message::SetDrive(DriveMode::IfCurrent {
        amps: 0.5,
        omega_e: 400.0,
    }));
    rig.run(0.5);
    let w0 = rig.board.motor.omega_e();
    rig.send(&Message::SetDrive(hall));
    let (lo, _) = rig.run_speed_range(0.5);
    println!("hall FOC re-entry at {w0:.0} rad/s el: slowest {lo:.0}");
    assert_eq!(rig.sh.state(), ST_RUN);
    assert!(lo > 0.7 * w0, "dipped to {lo:.0} from {w0:.0}");
}

/// Sensorless from standstill on high-frequency injection (`hfi_v` > 0) on
/// a salient, saturating motor: lock, polarity test, run on the tracker,
/// ending at the commanded speed and direction without a fault.
/// `hfi-shadow` builds: sensorless runs on the flux observer and the HFI
/// tracker shadows it, its axis less the observer's (mod π) on `theta_err`.
/// On a salient motor with no cross-saturation the two agree.
#[test]
#[cfg(feature = "hfi-shadow")]
fn hfi_shadows_the_flux_observer() {
    let mut motor = PmsmParams::small_bldc();
    motor.lq = 1.25 * motor.ld;
    let mut rig = Rig::build(10_000, motor, false);
    for (id, v) in [
        (param::HFI_V, 1.0),
        (param::HFI_XI, 0.11),
        (param::HFI_BW, 150.0),
    ] {
        assert!(matches!(
            rig.send(&Message::SetParam { id, value: v }),
            Message::Ack { .. }
        ));
    }
    rig.send(&Message::SetDrive(DriveMode::Sensorless {
        amps: 0.5,
        omega_e: 400.0,
    }));
    rig.run(3.0);
    let mut worst = 0.0f32;
    for _ in 0..200 {
        rig.run_with(0.001, true);
        worst = worst.max(rig.telem(channel::THETA_ERR).abs());
    }
    let w = rig.board.motor.omega_e();
    println!("HFI shadow: {w:.0} rad/s el, worst tracker - observer {worst:.3} rad");
    assert_eq!(
        rig.telem(channel::STATE) as u8,
        mmc_drive::ST_RUN,
        "on the observer"
    );
    assert!((w - 400.0).abs() < 40.0, "ended at {w:.0} rad/s el");
    assert!(worst < 0.25, "tracker off the observer by {worst:.3} rad");
}

#[test]
#[cfg_attr(
    feature = "hfi-shadow",
    ignore = "a hfi-shadow build starts sensorless on I-f, HFI only shadowing"
)]
fn hfi_starts_a_salient_motor_from_standstill() {
    let mut motor = PmsmParams::small_bldc();
    motor.lq = 1.25 * motor.ld;
    let mut rig = Rig::build(10_000, motor, false);
    rig.board.motor.ld_sat = 0.15;
    for (id, v) in [
        (param::HFI_V, 1.0),
        (param::HFI_XI, 0.11),
        (param::HFI_BW, 150.0),
        (param::HFI_ID, 0.3),
        (param::SL_HANDOFF, 1000.0), // stay on HFI throughout
    ] {
        assert!(matches!(
            rig.send(&Message::SetParam { id, value: v }),
            Message::Ack { .. }
        ));
    }
    rig.send(&Message::SetDrive(DriveMode::Sensorless {
        amps: 0.5,
        omega_e: 200.0,
    }));
    rig.run(3.0);
    let w = rig.board.motor.omega_e();
    println!("HFI start: {w:.0} rad/s el after 3 s");
    assert!(rig.sh.state() != mmc_drive::ST_FAULT_OC, "tripped");
    assert!((w - 200.0).abs() < 40.0, "ended at {w:.0} rad/s el");
}

/// Full-range reversal on a salient motor: HFI start, handover to the flux
/// observer at `sl_handoff`, then a live retarget to the opposite speed.
/// Slowing through 0.6·`sl_handoff` hands back to HFI, which carries the
/// rotor through zero; past `sl_handoff` the other way the observer takes
/// over again. Without the hand-back the observer stall-tripped at zero.
#[test]
#[cfg_attr(
    feature = "fixq",
    ignore = "the integer HFI path has no observer handover"
)]
#[cfg_attr(
    feature = "hfi-shadow",
    ignore = "a hfi-shadow build starts sensorless on I-f, HFI only shadowing"
)]
fn hfi_hands_back_and_reverses_through_zero() {
    let mut motor = PmsmParams::small_bldc();
    motor.lq = 1.25 * motor.ld;
    let mut rig = Rig::build(10_000, motor, false);
    rig.board.motor.ld_sat = 0.15;
    for (id, v) in [
        (param::HFI_V, 1.0),
        (param::HFI_XI, 0.11),
        (param::HFI_BW, 150.0),
        (param::HFI_ID, 0.3),
        (param::SL_HANDOFF, 350.0),
        (param::OMEGA_ACCEL, 600.0),
    ] {
        assert!(matches!(
            rig.send(&Message::SetParam { id, value: v }),
            Message::Ack { .. }
        ));
    }
    rig.send(&Message::SetDrive(DriveMode::Sensorless {
        amps: 0.5,
        omega_e: 600.0,
    }));
    rig.run(2.5);
    let w_fwd = rig.board.motor.omega_e();
    rig.send(&Message::SetDrive(DriveMode::Sensorless {
        amps: 0.5,
        omega_e: -600.0,
    }));
    assert_eq!(
        rig.telem(channel::STATE) as u8,
        mmc_drive::ST_RUN,
        "not on the observer at +600"
    );
    let mut slowest = f32::MAX;
    let mut on_hfi = false;
    for _ in 0..40 {
        rig.run(0.1);
        slowest = slowest.min(rig.board.motor.omega_e());
        on_hfi |= rig.telem(channel::STATE) as u8 == mmc_drive::ST_SL_RAMP;
        assert!(rig.sh.state() != mmc_drive::ST_STALL, "stall-tripped");
        assert!(rig.sh.state() != mmc_drive::ST_FAULT_OC, "tripped");
    }
    let w = rig.board.motor.omega_e();
    println!(
        "reversal: +{w_fwd:.0} -> {w:.0} rad/s el (min {slowest:.0}), handed back to HFI: {on_hfi}"
    );
    assert!(on_hfi, "never handed back to HFI");
    assert_eq!(
        rig.telem(channel::STATE) as u8,
        mmc_drive::ST_RUN,
        "not on the observer at -600"
    );
    assert!((w_fwd - 600.0).abs() < 60.0, "forward ended at {w_fwd:.0}");
    assert!((w + 600.0).abs() < 60.0, "reverse ended at {w:.0}");
}

/// `hfi_pol_n` 0 on a motor whose polarity the pulses cannot read
/// (`ld_sat` 0): the start is I-f and the observer, and HFI takes the low
/// speeds only through the hand-back, the polarity the observer's. It holds
/// a slow speed and carries the rotor through zero the other way.
#[test]
#[cfg_attr(
    feature = "fixq",
    ignore = "the integer HFI path has no observer handover"
)]
#[cfg_attr(
    feature = "hfi-shadow",
    ignore = "a hfi-shadow build never hands back to HFI"
)]
fn hfi_low_speed_by_hand_back_without_a_polarity_read() {
    let mut motor = PmsmParams::small_bldc();
    motor.lq = 1.25 * motor.ld;
    let mut rig = Rig::build(10_000, motor, false);
    rig.board.motor.ld_sat = 0.0;
    for (id, v) in [
        (param::HFI_V, 1.0),
        (param::HFI_XI, 0.11),
        (param::HFI_BW, 150.0),
        (param::HFI_ID, 0.3),
        (param::HFI_POL_N, 0.0),
        (param::SL_HANDOFF, 350.0),
        (param::OMEGA_ACCEL, 600.0),
    ] {
        assert!(matches!(
            rig.send(&Message::SetParam { id, value: v }),
            Message::Ack { .. }
        ));
    }
    let mut seen_hfi_start = false;
    rig.send(&Message::SetDrive(DriveMode::Sensorless {
        amps: 0.5,
        omega_e: 600.0,
    }));
    for _ in 0..25 {
        rig.run(0.1);
        // An HFI start would hold the speed loop off for the lock and pulses
        // at rest; I-f has the rotor turning within a few tenths.
        seen_hfi_start |= rig.board.motor.omega_e().abs() < 1.0 && rig.telem(channel::I_D) > 0.2;
    }
    assert_eq!(
        rig.telem(channel::STATE) as u8,
        mmc_drive::ST_RUN,
        "not on the observer"
    );
    let mut speeds = Vec::new();
    for target in [30.0f32, -30.0] {
        rig.send(&Message::SetDrive(DriveMode::Sensorless {
            amps: 0.5,
            omega_e: target,
        }));
        for _ in 0..30 {
            rig.run(0.1);
            assert!(rig.sh.state() != mmc_drive::ST_STALL, "stall-tripped");
            assert!(rig.sh.state() != mmc_drive::ST_FAULT_OC, "tripped");
        }
        let w = rig.board.motor.omega_e();
        speeds.push(w);
        assert_eq!(
            rig.telem(channel::STATE) as u8,
            mmc_drive::ST_SL_RAMP,
            "not on HFI at {target}"
        );
        assert!((w - target).abs() < 10.0, "at {target}: {w:.1} rad/s el");
    }
    println!("hand-back low speed: {speeds:?}");
    assert!(!seen_hfi_start, "started on HFI, not I-f");
}

/// A frame turned past 90° (forced here by an absurd `hfi_xsat`, as a
/// tracker slip does on the bench) turns q current into torque the other way,
/// and the rotor runs off backwards at whatever speed that torque meets
/// friction, under the q limit. The runaway trip stops it as a stall.
#[test]
#[cfg_attr(
    feature = "hfi-shadow",
    ignore = "a hfi-shadow build starts sensorless on I-f, HFI only shadowing"
)]
#[cfg_attr(feature = "fixq", ignore = "the integer HFI path has no runaway trip")]
fn hfi_runaway_trips() {
    let mut motor = PmsmParams::small_bldc();
    motor.lq = 1.25 * motor.ld;
    // Heavy and with friction, like the hub: a light frictionless rotor
    // whips round and the tracker falls back onto it by itself.
    motor.inertia = 1.0e-3;
    motor.coulomb = 0.02;
    motor.viscous = 2.0e-5;
    let mut rig = Rig::build(10_000, motor, false);
    rig.board.motor.ld_sat = 0.15;
    for (id, v) in [
        (param::HFI_V, 1.0),
        (param::HFI_XI, 0.11),
        (param::HFI_BW, 150.0),
        (param::HFI_ID, 0.3),
        (param::HFI_XSAT, 2.0),
        (param::SL_HANDOFF, 1000.0),
    ] {
        assert!(matches!(
            rig.send(&Message::SetParam { id, value: v }),
            Message::Ack { .. }
        ));
    }
    rig.send(&Message::SetDrive(DriveMode::Sensorless {
        amps: 0.5,
        omega_e: 100.0,
    }));
    let mut worst = 0.0f32;
    for _ in 0..30 {
        rig.run_with(0.05, true);
        worst = worst.max(-rig.board.motor.omega_e());
    }
    println!(
        "frame past 90 deg: ran backwards to {worst:.0} rad/s el, state {}",
        rig.sh.state()
    );
    assert_eq!(rig.sh.state(), mmc_drive::ST_STALL, "did not trip");
    assert!(
        worst > 20.0,
        "never ran backwards: the test did not provoke a runaway"
    );
}

/// The spread carrier (`hfi_spread` 2: random frame polarity and length)
/// tracks as the fixed one does: the same start reaches its speed.
#[test]
#[cfg_attr(
    feature = "hfi-shadow",
    ignore = "a hfi-shadow build starts sensorless on I-f, HFI only shadowing"
)]
fn hfi_starts_with_a_spread_carrier() {
    let mut motor = PmsmParams::small_bldc();
    motor.lq = 1.25 * motor.ld;
    let mut rig = Rig::build(10_000, motor, false);
    rig.board.motor.ld_sat = 0.15;
    for (id, v) in [
        (param::HFI_V, 1.0),
        (param::HFI_XI, 0.11),
        (param::HFI_BW, 150.0),
        (param::HFI_ID, 0.3),
        (param::HFI_SPREAD, 2.0),
        (param::SL_HANDOFF, 1000.0),
    ] {
        assert!(matches!(
            rig.send(&Message::SetParam { id, value: v }),
            Message::Ack { .. }
        ));
    }
    rig.send(&Message::SetDrive(DriveMode::Sensorless {
        amps: 0.5,
        omega_e: -200.0,
    }));
    rig.run(3.0);
    let w = rig.board.motor.omega_e();
    println!("spread HFI start: {w:.0} rad/s el after 3 s");
    assert!(rig.sh.state() != mmc_drive::ST_FAULT_OC, "tripped");
    assert!((w + 200.0).abs() < 40.0, "ended at {w:.0} rad/s el");
}

/// The polarity test reads the d-axis saturation: from eight rotor angles,
/// both directions, with the spread carrier, every start breaks away the
/// commanded way. Without saturation (`ld_sat` 0) the test has nothing to
/// read and about half go backwards first (session 41 found the old sim
/// passing on a one-sample "polarity test" that happened to land right).
#[test]
#[cfg_attr(
    feature = "hfi-shadow",
    ignore = "a hfi-shadow build starts sensorless on I-f, HFI only shadowing"
)]
fn hfi_polarity_reads_saturation_from_any_angle() {
    let mut wrong = Vec::new();
    for k in 0..8 {
        for dir in [1.0f32, -1.0] {
            let mut motor = PmsmParams::small_bldc();
            motor.lq = 1.25 * motor.ld;
            let mut rig = Rig::build(10_000, motor, false);
            rig.board.motor.ld_sat = 0.15;
            rig.board.motor.theta_m =
                k as f32 * std::f32::consts::TAU / 8.0 / motor.pole_pairs as f32;
            for (id, v) in [
                (param::HFI_V, 1.0),
                (param::HFI_XI, 0.11),
                (param::HFI_BW, 150.0),
                (param::HFI_ID, 0.3),
                (param::HFI_SPREAD, 2.0),
                (param::SL_HANDOFF, 1000.0),
            ] {
                assert!(matches!(
                    rig.send(&Message::SetParam { id, value: v }),
                    Message::Ack { .. }
                ));
            }
            rig.send(&Message::SetDrive(DriveMode::Sensorless {
                amps: 0.5,
                omega_e: 150.0 * dir,
            }));
            // Through the lock and pulses (0.4 s), then the breakaway.
            rig.run(0.4);
            let mut backwards = 0.0f32;
            for _ in 0..20 {
                rig.run(0.02);
                backwards = backwards.max(-dir * rig.board.motor.omega_e());
            }
            rig.run(1.0);
            let w = rig.board.motor.omega_e();
            if backwards > 20.0
                || (w - 150.0 * dir).abs() > 30.0
                || rig.sh.state() == mmc_drive::ST_FAULT_OC
            {
                wrong.push((k, dir, backwards, w));
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "wrong-way or failed starts (angle, dir, backwards, end): {wrong:?}"
    );
}

/// A drive mode left out of the build is refused, not run half-built.
#[test]
#[cfg(not(feature = "sixstep"))]
fn a_mode_not_built_in_is_refused() {
    let mut rig = Rig::build(10_000, PmsmParams::small_bldc(), true);
    for drive in [
        DriveMode::SixStepForced {
            duty: 0.2,
            omega_e: 100.0,
        },
        DriveMode::SixStepHall {
            duty: 0.2,
            omega_e: 100.0,
        },
        DriveMode::SixStepSensorless {
            duty: 0.2,
            omega_handoff: 300.0,
        },
    ] {
        assert!(
            matches!(rig.send(&Message::SetDrive(drive)), Message::Nak { .. }),
            "{drive:?} accepted"
        );
    }
    assert_eq!(rig.sh.state(), ST_OFF);
}

/// Without the `telemetry` and `burst` build options the link refuses their
/// messages instead of half-running them.
#[test]
#[cfg(not(any(feature = "telemetry", feature = "burst")))]
fn link_options_not_built_in_are_refused() {
    let mut rig = Rig::build(10_000, PmsmParams::small_bldc(), false);
    for msg in [
        Message::Stream { enable: true },
        Message::SetTelemetry {
            divider: 10,
            mask: 0xF,
        },
        Message::RunTest {
            kind: mmc_proto::test::RL_STEP,
            a: 0.5,
            b: 1.0,
        },
        Message::ReadBurst { offset: 0 },
    ] {
        assert!(
            matches!(rig.send(&msg), Message::Nak { .. }),
            "{msg:?} accepted"
        );
    }
}

/// Run `secs`, returning the slowest and fastest rotor speed [rad/s el] and
/// the largest phase current [A].
fn run_watch(rig: &mut Rig, secs: f32) -> (f32, f32, f32) {
    let (mut lo, mut hi, mut peak) = (f32::INFINITY, f32::NEG_INFINITY, 0.0f32);
    let n = (secs * rig.hz as f32) as u32;
    for k in 0..n {
        if k % (rig.hz / 10) == 0 {
            rig.sh.host_activity();
        }
        rig.eng.tick(&rig.sh, &mut rig.board);
        rig.board.advance();
        let w = rig.board.motor.omega_e();
        lo = lo.min(w);
        hi = hi.max(w);
        let i = rig.board.motor.phase_currents();
        peak = peak.max(i.a.abs()).max(i.b.abs()).max(i.c.abs());
    }
    (lo, hi, peak)
}

/// The boards' software trip [A]; this rig trips at 2.5 A, so the tests
/// below check the margin to the boards' level themselves.
const BOARD_TRIP: f32 = 1.5;

/// `iq_limit` may be set below the 0.1 A floor of the sensorless start
/// current: the start must not panic (`clamp(0.1, 0.05)` did, in the ISR).
#[test]
fn a_tiny_iq_limit_does_not_panic_the_sensorless_start() {
    let mut rig = Rig::new(10_000);
    assert!(matches!(
        rig.send(&Message::SetParam {
            id: param::IQ_LIMIT,
            value: 0.08,
        }),
        Message::Ack { .. }
    ));
    assert!(matches!(
        rig.send(&Message::SetDrive(DriveMode::Sensorless {
            amps: 0.5,
            omega_e: 300.0,
        })),
        Message::Ack { .. }
    ));
    rig.run(0.2);
}

/// A flying start into I-f with a negative amplitude puts the current on
/// the forced frame's −q: the seeded frame must account for it, or the
/// current lands against the magnet and the rotor pole-slips.
#[test]
fn flying_if_entry_with_negative_amps_holds_the_rotor() {
    for dir in [1.0f32, -1.0] {
        let mut peaks = [0.0f32; 2];
        for (k, amps) in [0.5f32, -0.5].into_iter().enumerate() {
            let mut rig = Rig::new(10_000);
            rig.send(&Message::SetDrive(DriveMode::HallFoc {
                amps: 1.0,
                omega_e: 200.0 * dir,
            }));
            rig.run(2.0);
            let w0 = rig.board.motor.omega_e();
            rig.send(&Message::SetDrive(DriveMode::IfCurrent {
                amps,
                omega_e: 200.0 * dir,
            }));
            let (lo, hi, peak) = run_watch(&mut rig, 0.5);
            println!("I-f {amps} A at {w0:.0}: {lo:.0}..{hi:.0}, peak {peak:.2} A");
            assert_eq!(rig.sh.state(), ST_RUN);
            let (slow, fast) = if dir > 0.0 { (lo, hi) } else { (-hi, -lo) };
            assert!(
                slow > 0.6 * 200.0 && fast < 1.4 * 200.0,
                "I-f {amps} A at {w0:.0}: {lo:.0}..{hi:.0}"
            );
            peaks[k] = peak;
        }
        assert!(
            peaks[1] < 1.2 * peaks[0],
            "{dir}: −0.5 A peaked {:.2} A against {:.2} A for +0.5 A",
            peaks[1],
            peaks[0]
        );
    }
}

/// Hall six-step started on a rotor already turning the commanded way
/// runs on from its speed instead of braking it: at a zero reference the
/// loop sat at zero duty, which shorts the driven pair across the
/// back-EMF.
#[test]
#[cfg_attr(not(feature = "sixstep"), ignore = "needs feature sixstep")]
fn hall_six_step_catches_a_turning_rotor() {
    let mut rig = Rig::new(10_000);
    rig.send(&Message::SetParam {
        id: param::IQ_LIMIT,
        value: 0.8,
    });
    rig.send(&Message::SetDrive(DriveMode::HallFoc {
        amps: 0.8,
        omega_e: 300.0,
    }));
    rig.run(2.0);
    let w0 = rig.board.motor.omega_e();
    rig.send(&Message::SetDrive(DriveMode::SixStepHall {
        duty: 0.6,
        omega_e: 300.0,
    }));
    let (lo, _, peak) = run_watch(&mut rig, 0.5);
    println!("hall six-step entry at {w0:.0}: slowest {lo:.0}, peak {peak:.2} A");
    assert_eq!(rig.sh.state(), ST_RUN);
    // On main: reversed to −54 rad/s at 2.24 A.
    assert!(lo > 0.6 * w0, "dipped to {lo:.0} from {w0:.0}");
    assert!(peak < BOARD_TRIP, "peak {peak:.2} A");
}

/// Reversing hall six-step live: the reference slews through zero and the
/// current stays bounded by `iq_limit` while the rotor still turns the old
/// way, instead of the loop saturating at full duty with the back-EMF
/// adding to it (plugging).
#[test]
#[cfg_attr(not(feature = "sixstep"), ignore = "needs feature sixstep")]
fn hall_six_step_reverses_with_bounded_current() {
    for conduction in [120.0f32, 180.0] {
        let mut rig = Rig::new(10_000);
        rig.send(&Message::SetParam {
            id: param::IQ_LIMIT,
            value: 0.8,
        });
        rig.send(&Message::SetParam {
            id: param::SS_CONDUCTION,
            value: conduction,
        });
        let drive = |w| {
            Message::SetDrive(DriveMode::SixStepHall {
                duty: 0.6,
                omega_e: w,
            })
        };
        rig.send(&drive(250.0));
        rig.run(4.0);
        let w0 = rig.board.motor.omega_e();
        assert!(
            w0 > 200.0,
            "{conduction}°: only {w0:.0} before the reversal"
        );
        rig.send(&drive(-250.0));
        let (_, _, peak) = run_watch(&mut rig, 6.0);
        let w = rig.board.motor.omega_e();
        println!("{conduction}° reversal from {w0:.0}: now {w:.0}, peak {peak:.2} A");
        assert_eq!(rig.sh.state(), ST_RUN, "{conduction}°: faulted");
        assert!(peak < BOARD_TRIP, "{conduction}°: peak {peak:.2} A");
        assert!(
            (w + 250.0).abs() < 0.15 * 250.0,
            "{conduction}°: rotor at {w:.0} after the reversal"
        );
    }
}

/// A bus pumped over `vbus_max` with the stage already off — by a rotor
/// regenerating through the body diodes after a trip — is reported as a bus
/// fault, outranking the trip, and Off re-arms only once the bus is back.
#[test]
fn an_over_voltage_after_a_trip_is_reported() {
    let st = mmc_drive::ST_FAULT_VBUS;
    for hz in RATES {
        let mut rig = Rig::new(hz);
        rig.board.vbus_sensed = 40.0;
        rig.run(0.05);
        assert_eq!(rig.sh.state(), st, "{hz} Hz: idle over-voltage");
        rig.send(&Message::SetDrive(DriveMode::Off));
        rig.run(0.01);
        assert_eq!(rig.sh.state(), st, "{hz} Hz: still over after Off");

        rig.board.vbus_sensed = VBUS;
        rig.run(0.05);
        rig.send(&Message::SetDrive(DriveMode::Off));
        rig.run(0.01);
        assert_eq!(
            rig.sh.state(),
            ST_OFF,
            "{hz} Hz: re-armed once the bus is back"
        );

        // A trip turns the stage off, then the bus rises behind it.
        rig.send(&Message::SetDrive(DriveMode::IfCurrent {
            amps: 0.3,
            omega_e: 50.0,
        }));
        rig.run(0.1);
        rig.board.drv_fault = true;
        rig.run(0.01);
        rig.board.drv_fault = false;
        assert_eq!(rig.sh.state(), mmc_drive::ST_FAULT_DRV, "{hz} Hz: tripped");
        assert_eq!(rig.board.enables, 0, "{hz} Hz: stage off");
        rig.board.vbus_sensed = 40.0;
        rig.run(0.05);
        assert_eq!(
            rig.sh.state(),
            st,
            "{hz} Hz: over-voltage outranks the trip"
        );
    }
}

/// An overcurrent on every other sample trips: the debounce used to reset
/// on each clean sample in between, and +3 A on alternate samples (over
/// this board's 2.5 A trip) ran on indefinitely. A single glitch still does
/// not trip. Open-loop voltage, so no current loop answers the glitch.
#[test]
fn an_alternating_overcurrent_trips() {
    for hz in RATES {
        let mut rig = Rig::new(hz);
        rig.send(&Message::SetDrive(DriveMode::OpenLoopVoltage {
            volts: 0.5,
            omega_e: 50.0,
        }));
        rig.run(0.2);
        assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz: running");
        rig.board.glitch_a = 3.0;
        rig.run(0.01);
        assert_eq!(rig.sh.state(), mmc_drive::ST_FAULT_OC, "{hz} Hz: tripped");
        assert_eq!(rig.board.enables, 0, "{hz} Hz: stage off");
    }
    // One over sample alone is a glitch, not a fault.
    let mut rig = Rig::new(10_000);
    rig.send(&Message::SetDrive(DriveMode::OpenLoopVoltage {
        volts: 0.5,
        omega_e: 50.0,
    }));
    rig.run(0.2);
    rig.board.glitch_a = 3.0;
    rig.run(1.0 / 10_000.0);
    rig.board.glitch_a = 0.0;
    rig.run(0.1);
    assert_eq!(rig.sh.state(), ST_RUN, "a single glitch does not trip");
}

/// A bus that sags under the run threshold while running trips, instead of
/// running on with duties scaled for a bus that is not there (which reached
/// 0.95 with the sense reading 0.5 V). A bus at the threshold does not.
#[test]
fn a_bus_sag_while_running_trips() {
    let st = mmc_drive::ST_FAULT_VBUS;
    for hz in RATES {
        let mut rig = Rig::new(hz);
        rig.send(&Message::SetDrive(DriveMode::IfCurrent {
            amps: 0.3,
            omega_e: 50.0,
        }));
        rig.run(0.2);
        assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz: running");
        // At the start threshold (sim board: 5 V) it runs on.
        rig.board.vbus_sensed = 5.0;
        rig.run(0.05);
        assert_eq!(rig.sh.state(), ST_RUN, "{hz} Hz: at the threshold");
        rig.board.vbus_sensed = 0.5;
        rig.run(0.01);
        assert_eq!(rig.sh.state(), st, "{hz} Hz: tripped on the sag");
        assert_eq!(rig.board.enables, 0, "{hz} Hz: stage off");
    }
}

/// Tension mode (cable machine): `HallTension` on a small motor with
/// friction. The user is a stiff hand: the rope moves at the speed the test
/// imposes (or, released, not at all).
#[cfg(feature = "tension")]
mod tension {
    use super::*;

    const I_FRIC: f32 = 0.05;

    fn rig() -> Rig {
        let mut m = PmsmParams::small_bldc();
        m.coulomb = I_FRIC * 1.5 * 7.0 * 0.008;
        // A drum's worth of inertia: the bare rotor (1e-5) crosses the
        // cap's taper in under a millisecond, before a hall edge can tell.
        m.inertia = 1e-3;
        let mut rig = Rig::with_motor(10_000, m);
        rig.send(&Message::SetParam {
            id: param::I_FRIC,
            value: I_FRIC,
        });
        rig
    }

    /// Run with the rotor held at `w_e` [rad/s el] by the user; mean
    /// measured q and lowest q reference over the last half.
    fn user_at(rig: &mut Rig, w_e: f32, secs: f32) -> (f32, f32) {
        let pp = rig.board.motor.params.pole_pairs as f32;
        let n = (secs * rig.hz as f32) as u32;
        let (mut iq, mut k, mut lo) = (0.0, 0, f32::INFINITY);
        for i in 0..n {
            rig.board.motor.omega_m = w_e / pp;
            rig.run(1.0 / rig.hz as f32);
            if i >= n / 2 {
                iq += rig.telem(channel::I_Q);
                k += 1;
                lo = lo.min(rig.telem(channel::IQ_REF));
            }
        }
        (iq / k as f32, lo)
    }

    fn start(rig: &mut Rig, amps: f32, omega_max: f32) {
        let ack = rig.send(&Message::SetDrive(DriveMode::HallTension {
            amps,
            omega_max,
        }));
        assert!(matches!(ack, Message::Ack { .. }), "{ack:?}");
    }

    /// Held still, paying out, winding in: q is the tension, less the
    /// drive's friction paying out (the user overcomes it anyway), plus it
    /// winding in.
    #[test]
    fn tension_with_friction_compensated_both_ways() {
        let mut rig = rig();
        start(&mut rig, 0.5, 400.0);
        for (w, want) in [(0.0, 0.5), (-150.0, 0.5 - I_FRIC), (150.0, 0.5 + I_FRIC)] {
            let (iq, lo) = user_at(&mut rig, w, 0.2);
            println!("user at {w}: iq {iq:.3} (want {want}) min ref {lo:.3}");
            assert_eq!(rig.sh.state(), ST_RUN);
            assert!((iq - want).abs() < 0.03, "at {w}: iq {iq}, want {want}");
        }
    }

    /// Below friction paying out, q goes to zero, never negative: a
    /// freewheel hub cannot push rope out, and a slack rope must not be.
    #[test]
    fn never_pushes() {
        let mut rig = rig();
        start(&mut rig, 0.02, 400.0);
        let (_, lo) = user_at(&mut rig, -150.0, 0.2);
        assert!(lo >= 0.0, "q reversed: {lo}");
    }

    /// Released (the user lets go): the rope retracts at the cap, not at
    /// what the full tension would accelerate it to.
    #[test]
    fn a_released_rope_retracts_at_the_cap() {
        let mut rig = rig();
        start(&mut rig, 1.0, 200.0);
        user_at(&mut rig, 0.0, 0.2);
        let (_, hi) = rig.run_speed_range(0.5);
        let w = rig.board.motor.omega_e();
        println!("released: peak {hi:.0} settled {w:.0} rad/s el (cap 200)");
        assert_eq!(rig.sh.state(), ST_RUN);
        assert!(hi < 230.0, "overshot to {hi}");
        assert!((w - 200.0).abs() < 25.0, "settled at {w}");
    }

    /// The sign of the command is the wind-in direction.
    #[test]
    fn negative_command_winds_in_negative() {
        let mut rig = rig();
        start(&mut rig, -0.5, 150.0);
        rig.run(0.5);
        let w = rig.board.motor.omega_e();
        let q = rig.telem(channel::IQ_REF);
        assert!(w < -100.0 && w > -180.0, "{w}");
        assert!(q <= 0.0, "{q}");
    }

    /// The rope's position counts from where tension first started (home),
    /// survives an Off, and a release with an end-stop winds it back to
    /// home and stops there. A negative cap re-homes.
    #[test]
    fn tracks_the_rope_and_stops_at_home() {
        let mut rig = rig();
        let pp = rig.board.motor.params.pole_pairs as f32;
        let step = core::f32::consts::FRAC_PI_3 / pp; // one hall step [rad mech]
        rig.send(&Message::SetParam {
            id: param::TENSION_HOME,
            value: 2.0,
        });
        start(&mut rig, 0.5, 200.0);
        // Pull out at 100 rad/s el for 0.5 s: 50 rad el of rope.
        user_at(&mut rig, -100.0, 0.5);
        user_at(&mut rig, 0.0, 0.05); // and holds it there
        let out = rig.telem(channel::POS_M);
        let want = 50.0 / pp;
        println!("paid out {out:.2} rad (want {want:.2})");
        assert!((out - want).abs() < 2.0 * step, "{out} vs {want}");
        // Off and back on: home is kept.
        rig.send(&Message::SetDrive(DriveMode::Off));
        user_at(&mut rig, 0.0, 0.05);
        start(&mut rig, 0.5, 200.0);
        user_at(&mut rig, 0.0, 0.01);
        let again = rig.telem(channel::POS_M);
        assert!(
            (again - out).abs() < 2.0 * step,
            "lost home: {again} vs {out}"
        );
        // Released: winds back to home, creeping in, and stops.
        rig.run(3.0);
        let end = rig.telem(channel::POS_M);
        let w = rig.board.motor.omega_e();
        println!("released: ends {end:.2} rad from home at {w:.1} rad/s el");
        // Creep speed and the hall speed's lag: a few steps (7 mm of rope
        // per 3 on the generic250 winch).
        assert!(end.abs() < 4.0 * step, "stopped {end} from home");
        assert!(w.abs() < 20.0, "still moving at {w}");
        // Pull out a little, re-home there with a negative cap.
        user_at(&mut rig, -100.0, 0.2);
        start(&mut rig, 0.5, -200.0);
        rig.run(0.01);
        let rehomed = rig.telem(channel::POS_M);
        assert!(rehomed.abs() < 2.0 * step, "re-home left {rehomed}");
    }

    /// With `tension_jff` 1 the drive supplies the rotor's J·α: a user
    /// accelerating the rope out feels the tension, not the inertia too.
    #[test]
    fn inertia_compensation() {
        let a = 400.0; // user's acceleration paying out [rad/s² el]
        let mut q = [0.0f32; 2];
        for (i, jff) in [0.0f32, 1.0].into_iter().enumerate() {
            let mut rig = rig();
            rig.send(&Message::SetParam {
                id: param::TENSION_JFF,
                value: jff,
            });
            start(&mut rig, 1.0, 400.0);
            user_at(&mut rig, 0.0, 0.1);
            let pp = rig.board.motor.params.pole_pairs as f32;
            let n = (0.6 * rig.hz as f32) as u32;
            let (mut sum, mut k) = (0.0, 0);
            for t in 0..n {
                let w = -a * t as f32 / rig.hz as f32;
                rig.board.motor.omega_m = w / pp;
                rig.run(1.0 / rig.hz as f32);
                if t > n / 2 {
                    sum += rig.telem(channel::IQ_REF);
                    k += 1;
                }
            }
            q[i] = sum / k as f32;
        }
        // J·α/kt = 1e-3 · (400/7) / 0.084 = 0.68 A less with compensation.
        let want = 1e-3 * (a / 7.0) / (1.5 * 7.0 * 0.008);
        println!(
            "q without {:.3}, with {:.3}: less by {:.3} (want {want:.3})",
            q[0],
            q[1],
            q[0] - q[1]
        );
        assert!((q[0] - q[1] - want).abs() < 0.12, "{q:?}");
    }

    /// Tension builds at `tension_slew`, not in a step.
    #[test]
    fn tension_slews() {
        let mut rig = rig();
        rig.send(&Message::SetParam {
            id: param::TENSION_SLEW,
            value: 2.0,
        });
        start(&mut rig, 1.0, 300.0);
        user_at(&mut rig, 0.0, 0.25);
        let q = rig.telem(channel::IQ_REF);
        assert!((q - 0.5).abs() < 0.03, "{q} after 0.25 s at 2 A/s");
    }
}

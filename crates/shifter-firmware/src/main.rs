//! `shifter-firmware` — STM32F103C8T6 TR3160 shifter sensing node (RTIC v2).
//!
//! | Priority | Task | Trigger | Work |
//! |---|---|---|---|
//! | 4 | `rtm_supervisor` | `TIM4` 10 Hz | RTM rate supervision, IWDG feed, `RTM_LIVE_RAM`, stack watermark |
//! | 3 | `can_rx` | `USB_LP_CAN_RX0` | XCP-on-CAN CRO `0x702` -> DTO `0x703` |
//! | 2 | `sense_100hz` | SysTick `Mono`, 10 ms | MLX90393 pipelined RM+SM, cal updates, classify, TX `0x620`/`0x621` |
//! | 1 | `cal_commit` | spawned | Standstill Page 63 (`0x0800_FC00`) calibration commit |
//! | 0 | `idle` | — | `PRIMASK + WFI` CPU headroom measurement |

#![no_std]
#![no_main]

mod board;
mod ram_symbols;

use defmt_rtt as _;

use bxcan::{Frame, Id, StandardId};
use rtic_monotonics::systick::prelude::*;
use shifter_core::shifter_node::{
    ID_SHIFTER_GEAR_STATUS, ID_SHIFTER_RAW_FIELD, ID_SHIFTER_XCP_CRO, ID_SHIFTER_XCP_DTO,
};

systick_monotonic!(Mono, 1_000);

defmt::timestamp!("{=u32:us}", ecu_bsp_f103::now_us());

/// Builds a compile-time-checked 11-bit identifier from a shared `shifter_node` constant.
const fn std_id(raw: u32) -> StandardId {
    match StandardId::new(raw as u16) {
        Some(id) if raw <= 0x7FF => id,
        _ => StandardId::MAX,
    }
}
const _: () = assert!(ID_SHIFTER_GEAR_STATUS <= 0x7FF && ID_SHIFTER_RAW_FIELD <= 0x7FF);
const _: () = assert!(ID_SHIFTER_XCP_CRO <= 0x7FF && ID_SHIFTER_XCP_DTO <= 0x7FF);

const GEAR_STATUS_ID: StandardId = std_id(ID_SHIFTER_GEAR_STATUS);
const RAW_FIELD_ID: StandardId = std_id(ID_SHIFTER_RAW_FIELD);
const XCP_CRO_ID: StandardId = std_id(ID_SHIFTER_XCP_CRO);
const XCP_DTO_ID: StandardId = std_id(ID_SHIFTER_XCP_DTO);

/// IWDG timeout; the TIM4 supervisor feeds it every 100 ms while healthy.
const IWDG_TIMEOUT_MS: u32 = 300;

#[rtic::app(device = stm32f1xx_hal::pac, peripherals = true, dispatchers = [EXTI1, EXTI2])]
mod app {
    use super::*;

    use core::sync::atomic::{AtomicBool, Ordering};

    use bxcan::filter::Mask32;
    use bxcan::{Data, Fifo, Interrupt, Rx0, Tx};
    use ecu_bsp_f103::{
        capture_reset_reason, commit_calibration_page63, configure_bxcan, configure_dbgmcu_freeze,
        init_bluepill_clocks, init_chained_micros_timer, now_us, service_bxcan_health,
        F103FlashError, F103RtmSupervisor, BTR_500K_AT_36MHZ, CAL_FLASH_PAGE63_ADDR, SYSCLK_HZ,
    };
    use ecu_core::can::CanChannelHealth;
    use ecu_core::xcp::XcpCalibrationSlave;
    use ecu_rtm_cm::cal_ram::load_calibration_from_flash;
    use ecu_rtm_cm::{idle_wfi_measure_us, DeadlineAction, PeriodicDeadline, RtmRegistry};
    use shifter_core::classifier::SensorReading;
    use shifter_core::node::cal_source;
    use shifter_core::shifter_node::ShifterGear;
    use shifter_core::{
        FramePublisher, GearClassifier, Mlx90393, MlxFault, MlxSample, NodeHealth, ShifterCal,
        ShifterLiveRam, MLX90393_DEFAULT_ADDR, RTM_SPECS, SENSE_PERIOD_MS,
        SENSOR_REINIT_AFTER_FAILURES, SHIFTER_CAL_SIZE, TASK_CAL_COMMIT, TASK_CAN_RX, TASK_SENSE,
    };
    use stm32f1xx_hal::{
        can::Can,
        flash,
        gpio::{Alternate, OpenDrain, Output, PushPull, PB6, PB7, PC13},
        i2c::{BlockingI2c, DutyCycle, Mode},
        pac::{CAN1, I2C1},
        prelude::*,
    };

    use crate::ram_symbols::{self, commit_status, RTM_TASKS};

    type I2cBus = BlockingI2c<I2C1, (PB6<Alternate<OpenDrain>>, PB7<Alternate<OpenDrain>>)>;
    type Sensor = Mlx90393<I2cBus>;
    type Xcp = XcpCalibrationSlave<ShifterCal, SHIFTER_CAL_SIZE>;

    static REGISTRY: RtmRegistry<RTM_TASKS> = RtmRegistry::new(RTM_SPECS);
    static EMERGENCY_SAFE: AtomicBool = AtomicBool::new(false);
    static CAL_COMMIT_ACTIVE: AtomicBool = AtomicBool::new(false);

    /// RTM supervisor emergency hook: forces `Fault` gear on the next published frame.
    fn emergency_safe() {
        EMERGENCY_SAFE.store(true, Ordering::Release);
    }

    /// MLX90393 bring-up / run state (software-timed, no DRDY pin).
    #[derive(Clone, Copy, PartialEq, Eq, defmt::Format)]
    enum SensorPhase {
        /// Send `EX` + `RT`; next tick (>= 2 ms later) configures.
        NeedsReset,
        /// Program CONF1..3 and start the first conversion.
        NeedsConfig,
        /// Pipelined: `RM` (previous conversion) then `SM` (next) every tick.
        Running,
    }

    /// Calibration bookkeeping owned by `sense_100hz`.
    struct CalState {
        active: ShifterCal,
        flash: Option<ShifterCal>,
        source: u8,
        updates: u32,
    }

    #[shared]
    struct Shared {
        can_tx: Tx<Can<CAN1>>,
        xcp: Xcp,
        /// Validated calibration produced by an XCP download, consumed by `sense_100hz`.
        xcp_update: Option<ShifterCal>,
        /// Calibration successfully burned into Page 63, consumed by `sense_100hz`.
        flash_committed: Option<ShifterCal>,
    }

    #[local]
    struct Local {
        can_rx: Rx0<Can<CAN1>>,
        sensor: Sensor,
        led: PC13<Output<PushPull>>,
        cal: CalState,
        supervisor: F103RtmSupervisor<RTM_TASKS>,
        flash_parts: flash::Parts,
    }

    #[init]
    fn init(mut cx: init::Context) -> (Shared, Local) {
        let mut dp = cx.device;

        // `stm32f1xx_hal::i2c::BlockingI2c` measures its microsecond timeouts via `DWT::cycle_count()`;
        // enable `DCB` trace + `DWT` cycle counter so an unpulled/shorted I²C bus times out cleanly
        // instead of stalling `sense_100hz` into an IWDG reset.
        cx.core.DCB.enable_trace();
        cx.core.DWT.enable_cycle_counter();

        // Boot diagnostics before clocks are touched.
        let (reset_reason, rsr_raw) = capture_reset_reason(&mut dp.RCC);
        configure_dbgmcu_freeze(&mut dp.DBGMCU);
        // Keep FCLK/HCLK clocked during `idle` WFI so non-intrusive SWD AHB-AP reads
        // (`probe-rs` / `RustTooner` live RAM & RTT) never drop with `SwdDpWait`.
        dp.DBGMCU
            .cr
            .modify(|_, w| w.dbg_sleep().set_bit().dbg_stop().set_bit().dbg_standby().set_bit());
        REGISTRY.paint_stack_at_init();
        REGISTRY.record_boot_reset(reset_reason, rsr_raw);

        let mut flash_parts = dp.FLASH.constrain();
        let clocks = init_bluepill_clocks(dp.RCC, &mut flash_parts.acr);
        init_chained_micros_timer(dp.TIM2, dp.TIM3, &clocks);
        Mono::start(cx.core.SYST, SYSCLK_HZ);

        let mut afio = dp.AFIO.constrain();
        let mut gpioa = dp.GPIOA.split();
        let mut gpiob = dp.GPIOB.split();
        let mut gpioc = dp.GPIOC.split();

        let mut led = gpioc.pc13.into_push_pull_output(&mut gpioc.crh);
        led.set_high(); // Blue Pill LED is active-low: off.

        // --- bxCAN1 @ 500 kbps on PA11 (RX, pull-up for bare-bench recessive) / PA12 (TX) ---
        let can_periph = Can::new(dp.CAN1, dp.USB);
        let can_rx_pin = gpioa.pa11.into_pull_up_input(&mut gpioa.crh);
        let can_tx_pin = gpioa.pa12.into_alternate_push_pull(&mut gpioa.crh);
        can_periph.assign_pins((can_tx_pin, can_rx_pin), &mut afio.mapr);
        let mut can = configure_bxcan(
            bxcan::Can::builder(can_periph).leave_disabled(),
            BTR_500K_AT_36MHZ,
            false,
        );
        // Only XCP CRO frames are of interest to this node.
        can.modify_filters()
            .clear()
            .enable_bank(0, Fifo::Fifo0, Mask32::frames_with_std_id(XCP_CRO_ID, StandardId::MAX));
        for _ in 0..2_000 {
            if can.enable_non_blocking().is_ok() {
                break;
            }
        }
        can.enable_interrupt(Interrupt::Fifo0MessagePending);
        let (can_tx, can_rx, _rx1) = can.split();

        // --- I2C1 @ 400 kHz on PB6 (SCL) / PB7 (SDA); external pull-ups required ---
        let scl = gpiob.pb6.into_alternate_open_drain(&mut gpiob.crl);
        let sda = gpiob.pb7.into_alternate_open_drain(&mut gpiob.crl);
        let i2c = BlockingI2c::i2c1(
            dp.I2C1,
            (scl, sda),
            &mut afio.mapr,
            Mode::Fast { frequency: 400.kHz(), duty_cycle: DutyCycle::Ratio2to1 },
            clocks,
            1_000, // start timeout (µs)
            3,     // start retries
            1_000, // address timeout (µs)
            1_000, // data timeout (µs)
        );
        let sensor = Mlx90393::new(i2c, MLX90393_DEFAULT_ADDR);

        // --- Calibration: Page 63 reference -> Working RAM ---
        let (loaded, from_flash) = load_calibration_from_flash::<ShifterCal, SHIFTER_CAL_SIZE>(
            CAL_FLASH_PAGE63_ADDR,
            ShifterCal::default_with_crc(),
        );
        ram_symbols::store_working_cal(&loaded);
        let xcp = XcpCalibrationSlave::new(loaded, CAL_FLASH_PAGE63_ADDR);
        let cal = CalState {
            active: loaded,
            flash: from_flash.then_some(loaded),
            source: if from_flash { cal_source::FLASH } else { cal_source::DEFAULT },
            updates: 0,
        };

        // --- RTM supervisor (TIM4 10 Hz) + IWDG ---
        let supervisor = F103RtmSupervisor::init(
            dp.TIM4,
            &clocks,
            dp.IWDG,
            IWDG_TIMEOUT_MS,
            &REGISTRY,
            RTM_SPECS,
            emergency_safe,
        );

        defmt::info!(
            "shifter node up: reset={=str} cal_from_flash={=bool} t_conv={=u32}us",
            reset_reason.label(),
            from_flash,
            loaded.sensor_config().conversion_time_us()
        );

        if sense_100hz::spawn().is_err() {
            defmt::error!("sense_100hz spawn failed");
        }

        (
            Shared { can_tx, xcp, xcp_update: None, flash_committed: None },
            Local { can_rx, sensor, led, cal, supervisor, flash_parts },
        )
    }

    #[idle]
    fn idle(_cx: idle::Context) -> ! {
        // STM32F103C8T6 Blue Pill has no low-power sleep modes that preserve the SysTick timer,
        // so the idle task is effectively a busy loop. when we switch to the GB01, we can re-enable the WFI-based idle loop to measure CPU headroom. 
        // loop {
        //     // SAFETY:
        //     // 1. Soundness: called from `#[idle]` holding no RTIC locks / critical sections.
        //     // 2. Necessity: PRIMASK + WFI isolates pure sleep time for CPU-load measurement.
        //     // 3. Concurrency: idle owns no shared resources; pending IRQs run right after WFI.
        //     // 4. Fail-safe: interrupts are unconditionally re-enabled after wake-up.
        //     let slept_us = unsafe { idle_wfi_measure_us(now_us) };
        //     REGISTRY.record_idle_us(slept_us);
        // }
        loop {
            cortex_m::asm::nop();
        }
    }

    /// 10 Hz RTM supervision + IWDG gate + live RAM publication.
    #[task(binds = TIM4, priority = 4, local = [supervisor])]
    fn rtm_supervisor(cx: rtm_supervisor::Context) {
        let decision = cx.local.supervisor.on_100ms_tick();
        if decision.timing_fault_active {
            EMERGENCY_SAFE.store(true, Ordering::Release);
        }
        REGISTRY.scan_stack_used_bytes();
        ram_symbols::store_rtm_live(&REGISTRY.read_live_snapshot());
    }

    /// XCP-on-CAN slave: CRO `0x702` -> DTO `0x703`.
    #[task(binds = USB_LP_CAN_RX0, priority = 3, local = [can_rx], shared = [can_tx, xcp, xcp_update])]
    fn can_rx(mut cx: can_rx::Context) {
        let _guard = REGISTRY.enter_task(TASK_CAN_RX, now_us);
        // FIFO depth is 3; bound the drain loop so a babbling bus cannot starve lower tiers.
        for _ in 0..6 {
            let frame = match cx.local.can_rx.receive() {
                Ok(f) => f,
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(_overrun)) => continue,
            };
            if frame.id() != Id::Standard(XCP_CRO_ID) {
                continue;
            }
            let cro: &[u8] = frame.data().map_or(&[], |d| d.as_ref());
            let (resp, updated) = cx.shared.xcp.lock(|x| {
                let (r, u) = x.handle_cro(cro);
                (r, u.then(|| *x.active_calibration()))
            });
            if let Some(cal) = updated {
                cx.shared.xcp_update.lock(|u| *u = Some(cal));
            }
            if let Some(r) = resp {
                let len = (r.len as usize).min(r.data.len());
                if let Some(data) = r.data.get(..len).and_then(Data::new) {
                    let dto = Frame::new_data(XCP_DTO_ID, data);
                    cx.shared.can_tx.lock(|tx| {
                        let _ = tx.transmit(&dto);
                    });
                }
            }
        }
    }

    /// 100 Hz sensing, classification, and CAN publication.
    #[task(priority = 2, local = [sensor, led, cal], shared = [can_tx, xcp_update, flash_committed])]
    async fn sense_100hz(mut cx: sense_100hz::Context) {
        let mut deadline = PeriodicDeadline::new(SENSE_PERIOD_MS, Mono::now().ticks());
        let mut phase = SensorPhase::NeedsReset;
        let mut classifier = GearClassifier::new();
        let mut publisher = FramePublisher::new();
        let mut live = ShifterLiveRam::ZEROED;
        let mut last_sample = MlxSample::default();
        let mut consecutive_failures: u8 = 0;
        let mut can_health = CanChannelHealth::default();
        let mut tick: u32 = 0;

        loop {
            match deadline.advance(Mono::now().ticks()) {
                DeadlineAction::SleepUntil(t) => {
                    Mono::delay_until(<Mono as Monotonic>::Instant::from_ticks(t)).await
                }
                DeadlineAction::Overrun { missed } => REGISTRY.record_missed_ticks(TASK_SENSE, missed),
            }
            let _guard = REGISTRY.enter_task(TASK_SENSE, now_us);
            tick = tick.wrapping_add(1);
            let cal = &mut *cx.local.cal;

            // --- 1. Calibration updates: Flash commit > XCP > SWD Working RAM poke ---
            let committed = cx.shared.flash_committed.lock(|c| c.take());
            if let Some(c) = committed {
                cal.flash = Some(c);
            }
            let xcp_cal = cx.shared.xcp_update.lock(|u| u.take());
            let new_cal = match xcp_cal {
                Some(c) => {
                    ram_symbols::store_working_cal(&c);
                    Some((c, cal_source::XCP))
                }
                None => ram_symbols::poll_working_cal(&cal.active).map(|c| {
                    ram_symbols::store_working_cal(&c);
                    (c, cal_source::SWD_WORKING_RAM)
                }),
            };
            if let Some((c, src)) = new_cal {
                if c.sensor_config() != cal.active.sensor_config() {
                    phase = SensorPhase::NeedsReset;
                }
                classifier.reset();
                cal.active = c;
                cal.source = src;
                cal.updates = cal.updates.wrapping_add(1);
                defmt::info!("calibration updated (source={=u8})", src);
            }

            // --- 2. MLX90393 software-timed pipeline ---
            let sensor = &mut *cx.local.sensor;
            let reading = match phase {
                SensorPhase::NeedsReset => {
                    let _ = sensor.exit_mode();
                    match sensor.reset() {
                        Ok(_) => {
                            defmt::info!("MLX90393 ACK at addr={=u8:#04x}", sensor.address());
                            phase = SensorPhase::NeedsConfig;
                        }
                        Err(_) => {
                            live.i2c_errors = live.i2c_errors.saturating_add(1);
                            sensor.set_address(shifter_core::mlx90393::next_mlx90393_addr(
                                sensor.address(),
                            ));
                        }
                    }
                    live.sensor_reinits = live.sensor_reinits.wrapping_add(1);
                    SensorReading::Resetting
                }
                SensorPhase::NeedsConfig => {
                    let res = sensor.configure(&cal.active.sensor_config()).and_then(|()| sensor.start_single());
                    match res {
                        Ok(_) => {
                            phase = SensorPhase::Running;
                            live.last_conversion_time_us = cal.active.sensor_config().conversion_time_us();
                        }
                        Err(e) => {
                            defmt::warn!("MLX90393 configure failed: {}", fault_code(e.fault()));
                            live.i2c_errors = live.i2c_errors.saturating_add(1);
                            sensor.set_address(shifter_core::mlx90393::next_mlx90393_addr(
                                sensor.address(),
                            ));
                            phase = SensorPhase::NeedsReset;
                        }
                    }
                    SensorReading::Resetting
                }
                SensorPhase::Running => {
                    let r = match sensor.read_measurement() {
                        Ok(s) => {
                            consecutive_failures = 0;
                            last_sample = s;
                            live.samples_ok = live.samples_ok.wrapping_add(1);
                            SensorReading::Sample(s)
                        }
                        Err(e) => {
                            live.i2c_errors = live.i2c_errors.saturating_add(1);
                            consecutive_failures = consecutive_failures.saturating_add(1);
                            if e.fault() == MlxFault::UnexpectedReset {
                                phase = SensorPhase::NeedsReset;
                                SensorReading::Resetting
                            } else {
                                SensorReading::CommError
                            }
                        }
                    };
                    if phase == SensorPhase::Running {
                        if sensor.start_single().is_err() {
                            live.i2c_errors = live.i2c_errors.saturating_add(1);
                            consecutive_failures = consecutive_failures.saturating_add(1);
                        }
                        if consecutive_failures >= SENSOR_REINIT_AFTER_FAILURES {
                            consecutive_failures = 0;
                            phase = SensorPhase::NeedsReset;
                        }
                    }
                    r
                }
            };

            // --- 3. Classify ---
            let decision = classifier.step(&cal.active, &reading);

            // --- 4. Health + frames ---
            service_bxcan_health(&mut can_health);
            let health = NodeHealth {
                i2c_errors: live.i2c_errors,
                can_tec: can_health.tx_err_cnt,
                can_error_passive: can_health.error_passive,
                rtm_timing_fault: EMERGENCY_SAFE.load(Ordering::Acquire) || REGISTRY.is_timing_fault_active(),
                cal_from_flash: cal.flash.is_some() && cal.source == cal_source::FLASH,
                cal_working_ram: cal.flash != Some(cal.active),
                cal_commit_active: CAL_COMMIT_ACTIVE.load(Ordering::Acquire),
            };
            let status = publisher.gear_status(&decision, &health);
            let raw = FramePublisher::raw_field(&last_sample);
            let frames = [
                Frame::new_data(GEAR_STATUS_ID, status.encode()),
                Frame::new_data(RAW_FIELD_ID, raw.encode()),
            ];
            let (sent, dropped) = cx.shared.can_tx.lock(|tx| {
                let mut sent = 0u32;
                let mut dropped = 0u32;
                for f in &frames {
                    match tx.transmit(f) {
                        Ok(st) => {
                            sent += 1;
                            // A lower-priority pending frame was displaced from its mailbox.
                            if st.dequeued_frame().is_some() {
                                dropped += 1;
                            }
                        }
                        Err(_) => dropped += 1,
                    }
                }
                (sent, dropped)
            });
            live.can_tx_frames = live.can_tx_frames.wrapping_add(sent);
            live.can_tx_drops = live.can_tx_drops.wrapping_add(dropped);

            // --- 5. Standstill Page 63 commit request (SWD `CAL_COMMIT_REQUEST`) ---
            if ram_symbols::take_commit_request() {
                let gear_service_active = cal.flash.is_some();
                let in_neutral = decision.gate_locked && decision.gear == ShifterGear::Neutral;
                if gear_service_active && !in_neutral {
                    ram_symbols::set_commit_status(commit_status::REJECTED_NOT_NEUTRAL);
                } else if cal_commit::spawn(cal.active).is_err() {
                    ram_symbols::set_commit_status(commit_status::BUSY);
                }
            }

            // --- 6. Diagnostics: live RAM + LED (1 Hz healthy, 5 Hz fault) ---
            live.cal_source = cal.source;
            live.cal_updates = cal.updates;
            live.update(&last_sample, &status, classifier.bad_samples());
            ram_symbols::store_shifter_live(&live);
            let blink_period = if status.gear == ShifterGear::Fault { 10 } else { 50 };
            if tick % blink_period == 0 {
                cx.local.led.toggle();
            }
        }
    }

    /// Burns the active calibration into Page 63 (CPU stalls on Flash during erase/program).
    #[task(priority = 1, local = [flash_parts], shared = [xcp, flash_committed])]
    async fn cal_commit(mut cx: cal_commit::Context, cal: ShifterCal) {
        let _guard = REGISTRY.enter_task(TASK_CAL_COMMIT, now_us);
        CAL_COMMIT_ACTIVE.store(true, Ordering::Release);
        ram_symbols::set_commit_status(commit_status::IN_PROGRESS);
        let result = {
            let _stall = REGISTRY.enter_flash_stall();
            commit_calibration_page63(cx.local.flash_parts, &cal)
        };
        let status = match result {
            Ok(()) => {
                let mut stamped = cal;
                stamped.refresh_crc_public();
                cx.shared.xcp.lock(|x| *x = XcpCalibrationSlave::new(stamped, CAL_FLASH_PAGE63_ADDR));
                cx.shared.flash_committed.lock(|c| *c = Some(stamped));
                defmt::info!("Page 63 calibration commit OK");
                commit_status::OK
            }
            Err(F103FlashError::OutOfBounds) => commit_status::OUT_OF_BOUNDS,
            Err(F103FlashError::FlashError) => commit_status::FLASH_ERROR,
            Err(F103FlashError::VerifyFailed) => commit_status::VERIFY_FAILED,
        };
        if status != commit_status::OK {
            defmt::error!("Page 63 calibration commit failed: status={=u32}", status);
        }
        ram_symbols::set_commit_status(status);
        CAL_COMMIT_ACTIVE.store(false, Ordering::Release);
    }

    fn fault_code(f: MlxFault) -> u8 {
        match f {
            MlxFault::Bus => 1,
            MlxFault::StatusError => 2,
            MlxFault::UnexpectedReset => 3,
            MlxFault::LengthMismatch => 4,
            MlxFault::VerifyMismatch => 5,
            MlxFault::InvalidConfig => 6,
        }
    }

    /// Local extension so the commit path can stamp the CRC without importing the trait
    /// into every scope.
    trait RefreshCrc {
        fn refresh_crc_public(&mut self);
    }
    impl RefreshCrc for ShifterCal {
        fn refresh_crc_public(&mut self) {
            ecu_core::cal::CalibrationImage::refresh_crc(self);
        }
    }
}

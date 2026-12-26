//! `shifter-core` — pure `#![no_std]`, zero-HAL logic for the TR3160 shifter sensing node.
//!
//! Host-testable on `x86_64` and identical on the STM32F103 (`thumbv7m-none-eabi`):
//! - [`mlx90393`]: MLX90393 protocol + blocking driver over `embedded-hal 0.2` I²C traits
//! - [`cal`]: [`ShifterCal`] Page 63 calibration image (`ecu_core::CalibrationImage<92>`)
//! - [`classifier`]: integer 3D nearest-centroid gate classifier (N, 1..6, R)
//! - [`node`]: `0x620` / `0x621` frame assembly (shared `can-defs` codecs) + live RAM snapshot

#![no_std]

pub mod cal;
pub mod classifier;
pub mod mlx90393;
pub mod node;
pub mod tooner;
pub use can_defs::shifter_node;

pub use cal::{GateCal, ShifterCal, SHIFTER_CAL_SIZE};
pub use classifier::{GearClassifier, GearDecision, SensorReading};
pub use mlx90393::{Mlx90393, Mlx90393Config, MlxError, MlxFault, MlxSample, MLX90393_DEFAULT_ADDR};
pub use node::{FramePublisher, NodeHealth, ShifterLiveRam};
pub use tooner::{RTM_SPECS, RTM_TASKS, TASK_CAL_COMMIT, TASK_CAN_RX, TASK_SENSE, TOONER_ECU_SPEC};

/// Classifier / publish cadence.
pub const SENSE_PERIOD_MS: u32 = crate::shifter_node::SHIFTER_TX_PERIOD_MS;
/// Consecutive sensor failures before the firmware attempts a full MLX90393 re-init.
pub const SENSOR_REINIT_AFTER_FAILURES: u8 = 3;

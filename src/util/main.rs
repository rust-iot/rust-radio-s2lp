//! S2-LP command line utility
//!
//! Copyright 2018-2026 Ryan Kurte

use clap::Parser;
use tracing::{debug, error, info, trace};

use tracing_subscriber::FmtSubscriber;
use tracing_subscriber::filter::{EnvFilter, LevelFilter};

use driver_pal::hal::{DeviceConfig, HalDelay, HalInst};
use strum::VariantArray;

use radio::State as _;
use radio_s2lp::prelude::*;

#[derive(Parser)]
#[clap(name = "s2lp-util")]
/// A Command Line Interface (CLI) for interacting with a local S2-LP radio device
pub struct Options {
    #[clap(subcommand)]
    pub command: Command,

    #[clap(flatten)]
    pub spi_config: DeviceConfig,

    #[clap(long, default_value = "info")]
    /// Configure radio log level
    pub log_level: LevelFilter,
}

#[derive(Parser, PartialEq, Debug)]
pub enum Command {
    /// Fetch the device part number and version
    Info,

    /// Fetch (or set) the device state
    State {
        /// State to enter before reading back
        #[clap(long, value_enum)]
        set: Option<State>,
    },

    /// Dump device registers (note that reading IRQ_STATUS clears pending interrupts)
    Dump,
}

/// Build the log filter: `--log-level` sets the default level and `driver_pal` is silenced,
/// then any `RUST_LOG` directives are applied on top so they take precedence
fn log_filter(level: LevelFilter) -> EnvFilter {
    EnvFilter::from_default_env()
        .add_directive(level.into())
        .add_directive("driver_pal=off".parse().unwrap())
        .add_directive("driver_cp2130=info".parse().unwrap())
}

fn main() -> std::process::ExitCode {
    // Load options
    let opts = Options::parse();

    // Initialise logging
    let _ = FmtSubscriber::builder()
        .with_env_filter(log_filter(opts.log_level))
        .without_time()
        .try_init();

    debug!("Connecting to platform SPI");
    trace!("with config: {:?}", opts.spi_config);

    let HalInst { base: _, spi, pins } = match HalInst::load(&opts.spi_config) {
        Ok(v) => v,
        Err(e) => {
            error!("Error connecting to platform HAL: {:?}", e);
            return std::process::ExitCode::FAILURE;
        }
    };

    debug!("Setting up radio device");

    let mut radio = match S2lp::spi(spi, pins.reset, HalDelay {}, Config::default()) {
        Ok(r) => r,
        Err(e) => {
            error!("Failed to initialise radio: {:?}", e);
            return std::process::ExitCode::FAILURE;
        }
    };

    debug!("Executing command");

    let r = match &opts.command {
        Command::Info => radio.info().map(|i| {
            info!(
                "Part number: 0x{:02x} version: 0x{:02x}",
                i.part_no, i.version
            )
        }),
        Command::State { set } => set
            .map_or(Ok(()), |s| radio.set_state(s))
            .and_then(|_| radio.get_state())
            .map(|s| info!("State: {:?}", s)),
        Command::Dump => Registers::VARIANTS
            .iter()
            // Reading the FIFO consumes data, skip this
            .filter(|r| **r != Registers::FIFO)
            .try_for_each(|r| {
                radio
                    .read_raw(*r)
                    .map(|v| info!("0x{:02x} {:<16} 0x{:02x}", *r as u8, r.name(), v))
            }),
    };

    if let Err(e) = r {
        error!("Command failed: {:?}", e);
        return std::process::ExitCode::FAILURE;
    }

    std::process::ExitCode::SUCCESS
}

//! S2-LP Radio Driver
//!
//! This driver currently supports device initialisation, register access,
//! command strobes and low-power state control. RF configuration, transmit
//! and receive are not yet implemented and return [`Error::Unsupported`].
//!
//! Copyright 2018-2026 Ryan Kurte

#![no_std]

#[cfg(any(test, feature = "std"))]
extern crate std;

use core::fmt::Debug;

use embedded_hal::{
    delay::DelayNs,
    digital::OutputPin,
    spi::{ErrorType, Mode, Phase, Polarity, SpiDevice},
};

mod log;
use crate::log::{debug, warn};

pub mod base;
pub use base::{Base, Hal};

pub mod config;
pub use config::{ClockFreq, Config};

pub mod device;
use device::*;
pub use device::{Command, Registers, State};

pub mod prelude;

pub use radio::{Registers as _, State as _};

#[cfg(test)]
mod tests;

/// S2lp SPI operating mode
pub const SPI_MODE: Mode = Mode {
    polarity: Polarity::IdleLow,
    phase: Phase::CaptureOnFirstTransition,
};

/// SMPS switching frequency setting (PM_CONF3) applied before entering RX, 3.12MHz
pub const PM_CONF3_RX: u8 = 0x90;

/// SMPS switching frequency setting (PM_CONF3) applied before entering TX, 5.46MHz for ETSI compliance
pub const PM_CONF3_TX: u8 = 0x9c;

/// Timeout for state transitions
pub const STATE_TIMEOUT_MS: u32 = 20;

/// Interval for polling state transitions
const STATE_POLL_US: u32 = 100;

/// S2lp device instance
pub struct S2lp<Hal> {
    hal: Hal,
    config: Config,
}

/// S2lp device over SPI
pub type S2lpSpi<Spi, Sdn, Delay> = S2lp<Base<Spi, Sdn, Delay>>;

/// S2lp device errors
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "thiserror", derive(thiserror::Error))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<CommsError: Debug + 'static, PinError: Debug + 'static> {
    #[cfg_attr(feature = "thiserror", error("communication error: {0:?}"))]
    /// Communications (SPI) error
    Comms(CommsError),

    #[cfg_attr(feature = "thiserror", error("pin error: {0:?}"))]
    /// Pin control error
    Pin(PinError),

    #[cfg_attr(
        feature = "thiserror",
        error("unexpected register value (reg: 0x{0:02x} val: 0x{1:02x})")
    )]
    /// Unexpected response from device
    UnexpectedValue(u8, u8),

    #[cfg_attr(
        feature = "thiserror",
        error("state change timeout (expected: {0:?} actual: {1:?})")
    )]
    /// Timeout waiting for a state change
    StateTimeout(State, State),

    #[cfg_attr(feature = "thiserror", error("invalid configuration"))]
    /// Invalid configuration
    InvalidConfiguration,

    #[cfg_attr(feature = "thiserror", error("unsupported operation"))]
    /// Unsupported operation
    Unsupported,

    #[cfg_attr(feature = "thiserror", error("device communication failed"))]
    /// Device communication failed
    NoCommunication,
}

/// Device information
#[derive(Copy, Clone, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Info {
    pub part_no: u8,
    pub version: u8,
}

impl<Spi, Sdn, Delay> S2lp<Base<Spi, Sdn, Delay>>
where
    Spi: SpiDevice<u8>,
    <Spi as ErrorType>::Error: Debug + 'static,
    Sdn: OutputPin,
    <Sdn as embedded_hal::digital::ErrorType>::Error: Debug + 'static,
    Delay: DelayNs,
{
    /// Create a new device over SPI
    ///
    /// `sdn` is the active-high shutdown pin, chip select is managed by the [`SpiDevice`].
    #[allow(clippy::type_complexity)]
    pub fn spi(
        spi: Spi,
        sdn: Sdn,
        delay: Delay,
        config: Config,
    ) -> Result<
        Self,
        Error<<Spi as ErrorType>::Error, <Sdn as embedded_hal::digital::ErrorType>::Error>,
    > {
        Self::new(Base { spi, sdn, delay }, config)
    }
}

impl<H> S2lp<H>
where
    H: Hal,
{
    /// Create a new device with the provided HAL and config
    pub fn new(hal: H, config: Config) -> Result<Self, Error<H::CommsError, H::PinError>> {
        // Check configuration before touching the device
        if !config::frequency_valid(config.rf_freq_hz()) {
            return Err(Error::InvalidConfiguration);
        }

        let mut s2lp = S2lp { hal, config };

        debug!("Resetting device");

        // Reset device
        s2lp.hal.reset()?;

        debug!("Fetching device info");

        // Attempt to read part information to check connectivity
        let i = s2lp.info()?;
        if i.part_no == 0x00 || i.part_no == 0xFF {
            warn!("No response from device (part: 0x{:02x})", i.part_no);
            return Err(Error::NoCommunication);
        }
        debug!(
            "Found device part: 0x{:02x} version: 0x{:02x}",
            i.part_no, i.version
        );

        // TODO: apply RF configuration

        Ok(s2lp)
    }

    /// Fetch the device configuration
    pub fn config(&self) -> &Config {
        &self.config
    }

    /// Send a command strobe
    pub fn cmd_strobe(&mut self, cmd: Command) -> Result<(), Error<H::CommsError, H::PinError>> {
        // Override SMPS frequency for RX and TX commands
        match cmd {
            Command::Rx => self.write_register(PmConf3::from(PM_CONF3_RX))?,
            Command::Tx => self.write_register(PmConf3::from(PM_CONF3_TX))?,
            _ => (),
        };

        // Execute command strobe
        self.hal
            .spi_write(&[SpiCommand::Strobe as u8, cmd as u8], &[])
    }

    /// Fetch device information (part number and version)
    pub fn info(&mut self) -> Result<Info, Error<H::CommsError, H::PinError>> {
        Ok(Info {
            part_no: self.read_register::<DeviceInfo1>()?.part_no(),
            version: self.read_register::<DeviceInfo0>()?.version(),
        })
    }

    /// Read a register by address
    pub fn read_raw(&mut self, reg: Registers) -> Result<u8, Error<H::CommsError, H::PinError>> {
        let mut d = [0u8];
        self.hal
            .spi_read(&[SpiCommand::Read as u8, reg as u8], &mut d)?;
        Ok(d[0])
    }

    /// Write a register by address
    pub fn write_raw(
        &mut self,
        reg: Registers,
        value: u8,
    ) -> Result<(), Error<H::CommsError, H::PinError>> {
        self.hal
            .spi_write(&[SpiCommand::Write as u8, reg as u8], &[value])
    }

    /// Set radio operating channel
    pub fn set_channel(&mut self, channel: u8) -> Result<(), Error<H::CommsError, H::PinError>> {
        self.write_register(ChNum::new().with_ch_num(channel))
    }

    /// Fetch radio operating channel
    pub fn get_channel(&mut self) -> Result<u8, Error<H::CommsError, H::PinError>> {
        self.read_register::<ChNum>().map(|r| r.ch_num())
    }

    /// Move to the READY state from the provided current state
    fn enter_ready(&mut self, current: State) -> Result<(), Error<H::CommsError, H::PinError>> {
        match current {
            State::Ready => return Ok(()),
            State::Standby | State::SleepA | State::SleepB | State::WaitSleep | State::Lock => {
                self.cmd_strobe(Command::Ready)?
            }
            State::Rx | State::Tx | State::LockSt | State::SynthSetup => {
                self.cmd_strobe(Command::SAbort)?
            }
        }

        self.wait_state(State::Ready)
    }

    /// Poll until the device reaches the provided state
    fn wait_state(&mut self, state: State) -> Result<(), Error<H::CommsError, H::PinError>> {
        let mut elapsed_us = 0;

        loop {
            let actual = self.get_state()?;
            if actual == state {
                return Ok(());
            }

            if elapsed_us >= STATE_TIMEOUT_MS * 1000 {
                return Err(Error::StateTimeout(state, actual));
            }

            self.hal.delay_us(STATE_POLL_US);
            elapsed_us += STATE_POLL_US;
        }
    }
}

impl<H> radio::Registers<u8> for S2lp<H>
where
    H: Hal,
{
    type Error = Error<H::CommsError, H::PinError>;

    /// Read a register value
    fn read_register<R: radio::Register<Word = u8>>(&mut self) -> Result<R, Self::Error> {
        let mut d = [0u8];
        self.hal
            .spi_read(&[SpiCommand::Read as u8, R::ADDRESS], &mut d)?;

        R::try_from(d[0]).map_err(|_e| Error::UnexpectedValue(R::ADDRESS, d[0]))
    }

    /// Write a register value
    fn write_register<R: radio::Register<Word = u8>>(
        &mut self,
        value: R,
    ) -> Result<(), Self::Error> {
        self.hal
            .spi_write(&[SpiCommand::Write as u8, R::ADDRESS], &[value.into()])
    }
}

impl<H> radio::State for S2lp<H>
where
    H: Hal,
{
    type Error = Error<H::CommsError, H::PinError>;

    type State = State;

    /// Set the radio state
    ///
    /// READY, STANDBY and SLEEP are supported, states that depend on RF
    /// configuration (LOCK, RX, TX) return [`Error::Unsupported`].
    fn set_state(&mut self, state: Self::State) -> Result<(), Self::Error> {
        match state {
            State::Ready | State::Standby | State::SleepA | State::SleepB => (),
            _ => return Err(Error::Unsupported),
        }

        let current = self.get_state()?;
        if current == state {
            return Ok(());
        }

        // STANDBY and SLEEP are only reachable from READY
        self.enter_ready(current)?;

        match state {
            State::Ready => return Ok(()),
            State::Standby => self.cmd_strobe(Command::Standby)?,
            State::SleepA | State::SleepB => {
                // Select sleep mode (with or without FIFO retention)
                self.update_register(|r: PmConf0| r.with_sleep_mode_sel(state == State::SleepB))?;
                self.cmd_strobe(Command::Sleep)?;
            }
            _ => (),
        }

        self.wait_state(state)
    }

    /// Fetch the radio state
    fn get_state(&mut self) -> Result<Self::State, Self::Error> {
        let r = self.read_register::<McState0>()?;

        State::try_from(r.state())
            .map_err(|_e| Error::UnexpectedValue(Registers::MC_STATE0 as u8, r.into()))
    }
}

impl<H> radio::Channel for S2lp<H>
where
    H: Hal,
{
    type Channel = radio::BasicChannel;
    type Error = Error<H::CommsError, H::PinError>;

    fn set_channel(&mut self, _channel: &Self::Channel) -> Result<(), Self::Error> {
        Err(Error::Unsupported)
    }
}

impl<H> radio::Power for S2lp<H>
where
    H: Hal,
{
    type Error = Error<H::CommsError, H::PinError>;

    fn set_power(&mut self, _power: i8) -> Result<(), Self::Error> {
        Err(Error::Unsupported)
    }
}

impl<H> radio::Rssi for S2lp<H>
where
    H: Hal,
{
    type Error = Error<H::CommsError, H::PinError>;

    fn poll_rssi(&mut self) -> Result<i16, Self::Error> {
        Err(Error::Unsupported)
    }
}

impl<H> radio::Transmit for S2lp<H>
where
    H: Hal,
{
    type Error = Error<H::CommsError, H::PinError>;

    fn start_transmit(&mut self, _data: &[u8]) -> Result<(), Self::Error> {
        Err(Error::Unsupported)
    }

    fn check_transmit(&mut self) -> Result<bool, Self::Error> {
        Err(Error::Unsupported)
    }
}

impl<H> radio::Receive for S2lp<H>
where
    H: Hal,
{
    type Error = Error<H::CommsError, H::PinError>;

    type Info = radio::BasicInfo;

    fn start_receive(&mut self) -> Result<(), Self::Error> {
        Err(Error::Unsupported)
    }

    fn check_receive(&mut self, _restart: bool) -> Result<bool, Self::Error> {
        Err(Error::Unsupported)
    }

    fn get_received(&mut self, _buff: &mut [u8]) -> Result<(usize, Self::Info), Self::Error> {
        Err(Error::Unsupported)
    }
}

impl<H> DelayNs for S2lp<H>
where
    H: Hal,
{
    fn delay_ns(&mut self, ns: u32) {
        self.hal.delay_ns(ns);
    }
}

//! Basic HAL functions for communicating with the radio device

use core::fmt::Debug;

use embedded_hal::{
    delay::DelayNs,
    digital::OutputPin,
    spi::{ErrorType, Operation, SpiDevice},
};

use crate::Error;
use crate::log::{Hex, trace};

/// Time to hold the device in shutdown during a reset
pub const SHUTDOWN_HOLD_MS: u32 = 10;

/// Time to wait for the device to start (POR and XO startup) after leaving shutdown
pub const STARTUP_DELAY_MS: u32 = 10;

/// Hal trait abstracts the underlying device interface
pub trait Hal {
    type CommsError: Debug + 'static;
    type PinError: Debug + 'static;

    /// Reset the device by cycling it through shutdown
    fn reset(&mut self) -> Result<(), Error<Self::CommsError, Self::PinError>>;

    /// Delay for the specified time
    fn delay_ms(&mut self, ms: u32);

    /// Delay for the specified time
    fn delay_us(&mut self, us: u32);

    /// Delay for the specified time
    fn delay_ns(&mut self, ns: u32);

    /// Write a header followed by data in a single transaction
    fn spi_write(
        &mut self,
        header: &[u8],
        data: &[u8],
    ) -> Result<(), Error<Self::CommsError, Self::PinError>>;

    /// Write a header then read data in a single transaction
    fn spi_read(
        &mut self,
        header: &[u8],
        data: &mut [u8],
    ) -> Result<(), Error<Self::CommsError, Self::PinError>>;
}

/// Base interface for the radio device over SPI
///
/// Chip select is managed by the [`SpiDevice`], `sdn` is the active-high shutdown pin.
pub struct Base<Spi: SpiDevice<u8>, Sdn: OutputPin, Delay: DelayNs> {
    pub spi: Spi,
    pub sdn: Sdn,
    pub delay: Delay,
}

impl<Spi, Sdn, Delay> Hal for Base<Spi, Sdn, Delay>
where
    Spi: SpiDevice<u8>,
    <Spi as ErrorType>::Error: Debug + 'static,
    Sdn: OutputPin,
    <Sdn as embedded_hal::digital::ErrorType>::Error: Debug + 'static,
    Delay: DelayNs,
{
    type CommsError = <Spi as ErrorType>::Error;
    type PinError = <Sdn as embedded_hal::digital::ErrorType>::Error;

    /// Reset the radio
    ///
    /// The S2-LP has no reset pin, a reset is a pass through the SHUTDOWN state.
    fn reset(&mut self) -> Result<(), Error<Self::CommsError, Self::PinError>> {
        // Assert shutdown (active high)
        self.sdn.set_high().map_err(Error::Pin)?;
        self.delay.delay_ms(SHUTDOWN_HOLD_MS);

        // Release shutdown and wait for the device to start
        self.sdn.set_low().map_err(Error::Pin)?;
        self.delay.delay_ms(STARTUP_DELAY_MS);

        Ok(())
    }

    fn delay_ms(&mut self, ms: u32) {
        self.delay.delay_ms(ms);
    }

    fn delay_us(&mut self, us: u32) {
        self.delay.delay_us(us);
    }

    fn delay_ns(&mut self, ns: u32) {
        self.delay.delay_ns(ns);
    }

    fn spi_write(
        &mut self,
        header: &[u8],
        data: &[u8],
    ) -> Result<(), Error<Self::CommsError, Self::PinError>> {
        trace!("SPI write: {:?} data: {:?}", Hex(header), Hex(data));

        // Command strobes carry no data
        if data.is_empty() {
            return self
                .spi
                .transaction(&mut [Operation::Write(header)])
                .map_err(Error::Comms);
        }

        self.spi
            .transaction(&mut [Operation::Write(header), Operation::Write(data)])
            .map_err(Error::Comms)
    }

    fn spi_read(
        &mut self,
        header: &[u8],
        data: &mut [u8],
    ) -> Result<(), Error<Self::CommsError, Self::PinError>> {
        let r = self
            .spi
            .transaction(&mut [Operation::Write(header), Operation::Read(data)])
            .map_err(Error::Comms);

        trace!("SPI read: {:?} data: {:?}", Hex(header), Hex(data));

        r
    }
}

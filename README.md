# Rust S2-LP Radio Driver

A rust driver (and command line utility) for the [ST Micro S2-LP (SPIRIT2)](http://www.st.com/content/st_com/en/products/wireless-connectivity/sub-1ghz-rf/s2-lp.html) digital radio IC.


## Status

Extremely WIP. Device initialisation, register access, command strobes and low-power state control (READY / STANDBY / SLEEP) are implemented. RF configuration, transmit and receive are not, the corresponding [radio-hal](https://github.com/rust-iot/radio-hal) traits return `Error::Unsupported`.

[![GitHub tag](https://img.shields.io/github/tag/rust-iot/rust-radio-s2lp.svg)](https://github.com/rust-iot/rust-radio-s2lp)
[![Build Status](https://github.com/rust-iot/rust-radio-s2lp/actions/workflows/ci.yaml/badge.svg)](https://github.com/rust-iot/rust-radio-s2lp/actions/workflows/ci.yaml)
[![Crates.io](https://img.shields.io/crates/v/radio-s2lp.svg)](https://crates.io/crates/radio-s2lp)
[![Docs.rs](https://docs.rs/radio-s2lp/badge.svg)](https://docs.rs/radio-s2lp)

[Open Issues](https://github.com/rust-iot/rust-radio-s2lp/issues)


## Usage

Add to your project with `cargo add radio-s2lp`

Install the utility via one of the following methods:

- `cargo install radio-s2lp` to install from source
- `cargo binstall radio-s2lp` to install a pre-compiled binary via [cargo-binstall](https://github.com/ryankurte/cargo-binstall)
- Manually fetch the latest [release](https://github.com/rust-iot/rust-radio-s2lp/releases/)

The driver takes an `embedded-hal` 1.0 `SpiDevice` (which owns chip select), the SDN (shutdown, active high) pin, and a delay:

```rust,ignore
use radio_s2lp::prelude::*;

let mut radio = S2lp::spi(spi, sdn, delay, Config::default())?;
let info = radio.info()?;
```

### Features

- `std` enables `std::error::Error` for the error type
- `util` builds the `s2lp-util` command line utility
- `defmt` or `tracing` select the logging backend (mutually exclusive), `defmt` also derives `defmt::Format`
- `serde` derives `Serialize` / `Deserialize` for the error and state types

For `no_std` use build with `--no-default-features`.

### Utility

```
s2lp-util --spi-dev /dev/spidev0.0 --cs-pin 530 --reset-pin 528 info
s2lp-util --spi-dev /dev/spidev0.0 --cs-pin 530 --reset-pin 528 state --set standby
s2lp-util --spi-dev /dev/spidev0.0 --cs-pin 530 --reset-pin 528 dump
```

`--reset-pin` is the S2-LP SDN pin. Pins are sysfs GPIO numbers, on current Raspberry Pi OS kernels this is the BCM number plus 512.


## Testing

`cargo test` runs the unit tests (register layouts and SPI framing against mocks).

Hardware tests need one or two radios described by a config file such as [configs/pi-s2lp.toml](configs/pi-s2lp.toml):

```
TEST_CONFIG=configs/pi-s2lp.toml cargo test --test integration -- --ignored
```

Radios are reached through a platform SPI device, which requires SPI enabled on the host (`dtparam=spi=on`), and `dtoverlay=spi0-0cs` where the kernel chip select pins would otherwise drive shield pins. Note that ST's S2-LP Arduino shields (STEVAL-FKI868V1, X-NUCLEO-S2915A1) route SCLK to Arduino D3 rather than D13 as shipped, R11 must be moved to R6 to use these with a standard SPI port. See the config file for the pin mapping.

The `pi-s2lp` fixture stacks two shields, so the radios share every signal except chip select: SDN (resetting either radio resets both) and the S2-LP GPIO0-3 pins, which are tied together across the radios. Tests relying on the radio GPIOs (for example as interrupt outputs) must configure these so that the two radios never drive the same line.

GPIOs are exported via sysfs on first use, the first run after boot may fail with `PermissionDenied` while udev applies group permissions to the newly exported pin, re-run to continue.


## Resources

- [datasheet](http://www.st.com/resource/en/datasheet/s2-lp.pdf)
- [X-CUBE-SUBG2](https://github.com/STMicroelectronics/x-cube-subg2) ST's C driver

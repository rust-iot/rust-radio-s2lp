//! S2-LP hardware integration tests
//!
//! These require one or two radios described by a TOML file (see `configs/`),
//! with the path set via the `TEST_CONFIG` environment variable, and are
//! ignored by default. Run with `cargo test -- --ignored`.
//!
//! Copyright 2018-2026 Ryan Kurte

#![cfg(feature = "util")]

use std::sync::Mutex;

use driver_pal::hal::*;
use radio::State as _;
use radio_s2lp::{Base, device::*, prelude::*};

pub type Radio = S2lp<Base<HalSpi, HalOutputPin, HalDelay>>;

/// S2-LP part number
const PART_NO: u8 = 0x03;

/// Known S2-LP silicon versions (cuts 2.0, 2.1 and 3.0)
const VERSIONS: [u8; 3] = [0x81, 0x91, 0xC1];

/// Hardware is shared, run one test at a time
static HARDWARE: Mutex<()> = Mutex::new(());

#[derive(Debug, serde::Deserialize)]
pub struct TestConfig {
    radio1: DeviceConfig,
    radio2: Option<DeviceConfig>,
}

fn load_radio(device_config: &DeviceConfig) -> Radio {
    let HalInst { base: _, spi, pins } =
        HalInst::load(device_config).expect("error connecting to HAL");

    S2lp::spi(spi, pins.reset, HalDelay {}, Config::default()).expect("error creating device")
}

fn load_radios() -> Vec<Radio> {
    let config_file = std::env::var("TEST_CONFIG").unwrap_or("config.toml".to_string());
    let config_data = std::fs::read_to_string(config_file).expect("Error reading test config");
    let hw_config: TestConfig = toml::from_str(&config_data).expect("Error parsing test config");

    std::iter::once(&hw_config.radio1)
        .chain(hw_config.radio2.iter())
        .map(load_radio)
        .collect()
}

#[test]
#[ignore]
fn device_info() {
    let _lock = HARDWARE.lock().unwrap_or_else(|e| e.into_inner());

    for (n, radio) in load_radios().iter_mut().enumerate() {
        let info = radio.info().unwrap();
        println!("Radio {}: {:02x?}", n + 1, info);

        assert_eq!(info.part_no, PART_NO, "radio {} part number", n + 1);
        assert!(
            VERSIONS.contains(&info.version),
            "radio {} unexpected version 0x{:02x}",
            n + 1,
            info.version
        );
    }
}

/// Registers hold their datasheet reset values following initialisation
#[test]
#[ignore]
fn reset_values() {
    let _lock = HARDWARE.lock().unwrap_or_else(|e| e.into_inner());

    let expected = [
        (Registers::GPIO0_CONF, 0x0A),
        (Registers::GPIO1_CONF, 0xA2),
        (Registers::GPIO2_CONF, 0xA2),
        (Registers::GPIO3_CONF, 0xA2),
        (Registers::SYNT3, 0x42),
        (Registers::SYNT2, 0x16),
        (Registers::SYNT1, 0x27),
        (Registers::SYNT0, 0x62),
        (Registers::IF_OFFSET_ANA, 0x2A),
        (Registers::IF_OFFSET_DIG, 0xB8),
        (Registers::CH_SPACE, 0x3F),
        (Registers::CH_NUM, 0x00),
        (Registers::MOD4, 0x83),
        (Registers::MOD3, 0x2B),
        (Registers::MOD2, 0x77),
        (Registers::MOD1, 0x03),
        (Registers::MOD0, 0x93),
        (Registers::CHFLT, 0x23),
        (Registers::XO_RCO_CONF0, 0x30),
        (Registers::PM_CONF3, 0x20),
        (Registers::PM_CONF2, 0x00),
        (Registers::PM_CONF0, 0x42),
    ];

    for (n, radio) in load_radios().iter_mut().enumerate() {
        for (reg, value) in expected {
            let actual = radio.read_raw(reg).unwrap();
            println!("Radio {}: {:<16} 0x{:02x}", n + 1, reg.name(), actual);

            assert_eq!(actual, value, "radio {} register {}", n + 1, reg.name());
        }
    }
}

/// Register writes are applied at the expected address
#[test]
#[ignore]
fn register_write() {
    let _lock = HARDWARE.lock().unwrap_or_else(|e| e.into_inner());

    for (n, radio) in load_radios().iter_mut().enumerate() {
        let channel = 10 + n as u8;

        radio.set_channel(channel).unwrap();
        assert_eq!(radio.get_channel().unwrap(), channel);
        assert_eq!(radio.read_raw(Registers::CH_NUM).unwrap(), channel);

        // Neighbouring registers are untouched
        assert_eq!(radio.read_raw(Registers::CH_SPACE).unwrap(), 0x3F);
        assert_eq!(radio.read_raw(Registers::MOD4).unwrap(), 0x83);
        assert_eq!(radio.read_raw(Registers::GPIO0_CONF).unwrap(), 0x0A);
    }
}

/// Radios sharing a bus are addressed separately
#[test]
#[ignore]
fn radios_are_independent() {
    let _lock = HARDWARE.lock().unwrap_or_else(|e| e.into_inner());

    let mut radios = load_radios();
    if radios.len() < 2 {
        println!("Skipping, test requires two radios");
        return;
    }

    // Registers are written per radio
    for (n, radio) in radios.iter_mut().enumerate() {
        radio.set_channel(0x20 + n as u8).unwrap();
    }
    for (n, radio) in radios.iter_mut().enumerate() {
        assert_eq!(
            radio.get_channel().unwrap(),
            0x20 + n as u8,
            "radio {}",
            n + 1
        );
    }

    // State changes apply to the addressed radio only
    radios[0].set_state(State::Standby).unwrap();
    assert_eq!(radios[0].get_state().unwrap(), State::Standby);
    assert_eq!(radios[1].get_state().unwrap(), State::Ready);

    radios[1].set_state(State::SleepA).unwrap();
    assert_eq!(radios[0].get_state().unwrap(), State::Standby);
    assert_eq!(radios[1].get_state().unwrap(), State::SleepA);

    for radio in radios.iter_mut() {
        radio.set_state(State::Ready).unwrap();
        assert_eq!(radio.get_state().unwrap(), State::Ready);
    }
}

/// Command strobes move the device between low power states
#[test]
#[ignore]
fn state_transitions() {
    let _lock = HARDWARE.lock().unwrap_or_else(|e| e.into_inner());

    for (n, radio) in load_radios().iter_mut().enumerate() {
        assert_eq!(radio.get_state().unwrap(), State::Ready, "radio {}", n + 1);

        for state in [
            State::Standby,
            State::Ready,
            State::SleepA,
            State::Ready,
            State::SleepB,
            State::Standby,
            State::Ready,
        ] {
            radio.set_state(state).unwrap();
            println!("Radio {}: {:?}", n + 1, radio.get_state().unwrap());

            assert_eq!(radio.get_state().unwrap(), state, "radio {}", n + 1);
        }
    }
}

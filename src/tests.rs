//! Unit tests for register layouts and device communication
//!
//! Expected register values are taken from the S2-LP datasheet (DS11896) register table.

use std::vec;
use std::vec::Vec;

use embedded_hal_mock::eh1::{
    delay::NoopDelay,
    digital::{Mock as PinMock, State as PinState, Transaction as PinTransaction},
    spi::{Mock as SpiMock, Transaction as SpiTransaction},
};
use radio::{Power as _, Receive as _, Register, Rssi as _, Transmit as _};
use strum::VariantArray;

use crate::*;

type MockRadio = S2lp<Base<SpiMock<u8>, PinMock, NoopDelay>>;

const READ: u8 = SpiCommand::Read as u8;
const WRITE: u8 = SpiCommand::Write as u8;
const STROBE: u8 = SpiCommand::Strobe as u8;

/// Expectations for a register read
fn read(addr: u8, value: u8) -> Vec<SpiTransaction<u8>> {
    vec![
        SpiTransaction::transaction_start(),
        SpiTransaction::write_vec(vec![READ, addr]),
        SpiTransaction::read_vec(vec![value]),
        SpiTransaction::transaction_end(),
    ]
}

/// Expectations for a register write
fn write(addr: u8, value: u8) -> Vec<SpiTransaction<u8>> {
    vec![
        SpiTransaction::transaction_start(),
        SpiTransaction::write_vec(vec![WRITE, addr]),
        SpiTransaction::write_vec(vec![value]),
        SpiTransaction::transaction_end(),
    ]
}

/// Expectations for a command strobe
fn strobe(cmd: Command) -> Vec<SpiTransaction<u8>> {
    vec![
        SpiTransaction::transaction_start(),
        SpiTransaction::write_vec(vec![STROBE, cmd as u8]),
        SpiTransaction::transaction_end(),
    ]
}

/// MC_STATE0 value for a state (with the XO running)
fn mc_state(state: State) -> u8 {
    (u8::from(state) << 1) | 0x01
}

/// Build a radio over mocks without running initialisation
fn radio(spi: &[Vec<SpiTransaction<u8>>], pins: &[PinTransaction]) -> MockRadio {
    S2lp {
        hal: Base {
            spi: SpiMock::new(&spi.concat()),
            sdn: PinMock::new(pins),
            delay: NoopDelay::new(),
        },
        config: Config::default(),
    }
}

/// Check all mock expectations were consumed
fn done(mut radio: MockRadio) {
    radio.hal.spi.done();
    radio.hal.sdn.done();
}

#[test]
fn gpio_conf_layout() {
    // Reset value, POR on a low power output
    let r = Gpio0Conf::from(0x0A);
    assert_eq!(r.gpio_mode(), GpioMode::DigitalOutputLowPower);
    assert_eq!(
        GpioOutSelect::try_from(r.gpio_select()),
        Ok(GpioOutSelect::Por)
    );

    // Reset value for GPIO1-3, GND on a low power output
    let r = Gpio1Conf::new()
        .with_gpio_mode(GpioMode::DigitalOutputLowPower)
        .with_gpio_select(GpioOutSelect::Gnd.into());
    assert_eq!(u8::from(r), 0xA2);

    let r = Gpio3Conf::new()
        .with_gpio_mode(GpioMode::DigitalInput)
        .with_gpio_select(GpioInSelect::ExternalClock.into());
    assert_eq!(u8::from(r), 0x21);
}

#[test]
fn synt3_layout() {
    let r = Synt3::from(0x42);
    assert_eq!(r.pll_cp_isel(), 0b010);
    assert_eq!(r.band_sel(), 0);
    assert_eq!(r.synt_27_24(), 0x2);

    assert_eq!(u8::from(Synt3::new().with_pll_cp_isel(0b111)), 0xE0);
    assert_eq!(u8::from(Synt3::new().with_band_sel(1)), 0x10);
    assert_eq!(u8::from(Synt3::new().with_synt_27_24(0xF)), 0x0F);
}

#[test]
fn mod_layouts() {
    let r = Mod2::from(0x77);
    assert_eq!(r.mod_type(), ModType::Unmodulated);
    assert_eq!(r.datarate_e(), 7);

    let r = Mod2::new()
        .with_mod_type(ModType::Mod2Gfsk)
        .with_datarate_e(0xA);
    assert_eq!(u8::from(r), 0x2A);
    assert_eq!(
        u8::from(Mod2::new().with_mod_type(ModType::Mod4GfskBt05)),
        0xB0
    );

    assert_eq!(Mod1::from(0x03).fdev_e(), 3);
    assert_eq!(u8::from(Mod1::new().with_pa_interp_en(true)), 0x80);
    assert_eq!(u8::from(Mod1::new().with_mod_interp_en(true)), 0x40);
    assert_eq!(u8::from(Mod1::new().with_const_map(0b11)), 0x30);
    assert_eq!(u8::from(Mod1::new().with_fdev_e(0xF)), 0x0F);
}

#[test]
fn chflt_layout() {
    let r = ChFlt::from(0x23);
    assert_eq!(r.chflt_m(), 2);
    assert_eq!(r.chflt_e(), 3);
}

#[test]
fn xo_rco_conf_layouts() {
    assert_eq!(
        u8::from(XoRcoConf1::new().with_pd_clkdiv(true)),
        XO_RCO_CONF1_PD_CLKDIV_REGMASK
    );

    assert_eq!(XoRcoConf0::from(0x30).gm_conf(), 0b011);
    assert_eq!(
        u8::from(XoRcoConf0::new().with_ext_ref(ExtRefMode::XIN)),
        0x80
    );
    assert_eq!(u8::from(XoRcoConf0::new().with_gm_conf(0b111)), 0x70);
    assert_eq!(
        u8::from(XoRcoConf0::new().with_ref_div(true)),
        XO_RCO_CONF0_REFDIV_REGMASK
    );
    assert_eq!(u8::from(XoRcoConf0::new().with_ext_rco_osc(true)), 0x02);
    assert_eq!(u8::from(XoRcoConf0::new().with_rco_calibration(true)), 0x01);
}

#[test]
fn pm_conf0_layout() {
    let r = PmConf0::from(0x42);
    assert_eq!(r.set_smps_lvl(), SMPSLevel::Smps1v5);
    assert!(!r.sleep_mode_sel());

    assert_eq!(u8::from(r.with_sleep_mode_sel(true)), 0x43);
}

#[test]
fn mc_state_layouts() {
    let r = McState1::from(0x52);
    assert!(r.rco_cal_ok());
    assert!(r.rx_fifo_empty());
    assert!(!r.ant_sel());
    assert!(!r.tx_fifo_full());
    assert!(!r.error_lock());

    let r = McState0::from(0x61);
    assert!(r.xo_on());
    assert_eq!(State::try_from(r.state()), Ok(State::Rx));

    let r = McState0::from(0xB8);
    assert!(!r.xo_on());
    assert_eq!(State::try_from(r.state()), Ok(State::Tx));
}

/// Enumerated fields must decode for any register contents
#[test]
fn enum_fields_decode_all_values() {
    for v in 0..=u8::MAX {
        let _ = Gpio0Conf::from(v).gpio_mode();
        let _ = Mod2::from(v).mod_type();
        let _ = XoRcoConf0::from(v).ext_ref();
        let _ = PmConf0::from(v).set_smps_lvl();
    }
}

#[test]
fn register_addresses() {
    // Addresses must be unique
    for (i, a) in Registers::VARIANTS.iter().enumerate() {
        for b in &Registers::VARIANTS[i + 1..] {
            assert_ne!(*a as u8, *b as u8, "{} and {}", a.name(), b.name());
        }
    }

    assert_eq!(Registers::PM_CONF3.name(), "PM_CONF3");

    // Spot check register types against the datasheet
    assert_eq!(Gpio0Conf::ADDRESS, 0x00);
    assert_eq!(Synt3::ADDRESS, 0x05);
    assert_eq!(ChNum::ADDRESS, 0x0D);
    assert_eq!(Afc2::ADDRESS, 0x14);
    assert_eq!(Pcktctrl2::ADDRESS, 0x2F);
    assert_eq!(Protocol1::ADDRESS, 0x3A);
    assert_eq!(PcktFltOptions::ADDRESS, 0x40);
    assert_eq!(IrqMask0::ADDRESS, 0x53);
    assert_eq!(PaPower0::ADDRESS, 0x62);
    assert_eq!(XoRcoConf0::ADDRESS, 0x6D);
    assert_eq!(PmConf3::ADDRESS, 0x76);
    assert_eq!(PmConf0::ADDRESS, 0x79);
    assert_eq!(McState0::ADDRESS, 0x8E);
    assert_eq!(RssiLevel::ADDRESS, 0xA2);
    assert_eq!(DeviceInfo1::ADDRESS, 0xF0);
    assert_eq!(DeviceInfo0::ADDRESS, 0xF1);
    assert_eq!(IrqStatus0::ADDRESS, 0xFD);
}

#[test]
fn init_resets_and_reads_info() {
    let spi = SpiMock::new(&[read(0xF0, 0x03), read(0xF1, 0xC1)].concat());
    // Shutdown is active high
    let sdn = PinMock::new(&[
        PinTransaction::set(PinState::High),
        PinTransaction::set(PinState::Low),
    ]);

    let mut radio = S2lp::spi(spi, sdn, NoopDelay::new(), Config::default()).unwrap();
    assert_eq!(radio.config(), &Config::default());

    radio
        .hal
        .spi
        .update_expectations(&[read(0xF0, 0x03), read(0xF1, 0xC1)].concat());
    assert_eq!(
        radio.info(),
        Ok(Info {
            part_no: 0x03,
            version: 0xC1
        })
    );

    done(radio);
}

#[test]
fn init_fails_without_device() {
    for v in [0x00, 0xFF] {
        let mut spi = SpiMock::new(&[read(0xF0, v), read(0xF1, v)].concat());
        let mut sdn = PinMock::new(&[
            PinTransaction::set(PinState::High),
            PinTransaction::set(PinState::Low),
        ]);

        let r = S2lp::spi(
            spi.clone(),
            sdn.clone(),
            NoopDelay::new(),
            Config::default(),
        );
        assert_eq!(r.err(), Some(Error::NoCommunication));

        spi.done();
        sdn.done();
    }
}

#[test]
fn init_rejects_invalid_frequency() {
    // No device access is expected
    let mut spi = SpiMock::new(&[]);
    let mut sdn = PinMock::new(&[]);

    let config = Config {
        rf_freq_mhz: 600,
        ..Default::default()
    };

    let r = S2lp::spi(spi.clone(), sdn.clone(), NoopDelay::new(), config);
    assert_eq!(r.err(), Some(Error::InvalidConfiguration));

    spi.done();
    sdn.done();
}

#[test]
fn channel_register_access() {
    let mut radio = radio(&[write(0x0D, 5), read(0x0D, 5)], &[]);

    radio.set_channel(5).unwrap();
    assert_eq!(radio.get_channel(), Ok(5));

    done(radio);
}

#[test]
fn raw_register_access() {
    let mut radio = radio(&[write(0x76, 0x12), read(0x76, 0x12)], &[]);

    radio.write_raw(Registers::PM_CONF3, 0x12).unwrap();
    assert_eq!(radio.read_raw(Registers::PM_CONF3), Ok(0x12));

    done(radio);
}

#[test]
fn strobes_set_smps_frequency_for_rx_and_tx() {
    let mut radio = radio(
        &[
            write(0x76, 0x90),
            strobe(Command::Rx),
            write(0x76, 0x9C),
            strobe(Command::Tx),
            strobe(Command::SAbort),
        ],
        &[],
    );

    radio.cmd_strobe(Command::Rx).unwrap();
    radio.cmd_strobe(Command::Tx).unwrap();
    radio.cmd_strobe(Command::SAbort).unwrap();

    done(radio);
}

#[test]
fn get_state() {
    let mut radio = radio(
        &[
            read(0x8E, mc_state(State::Ready)),
            read(0x8E, mc_state(State::Standby)),
            read(0x8E, 0xFE),
        ],
        &[],
    );

    assert_eq!(radio.get_state(), Ok(State::Ready));
    assert_eq!(radio.get_state(), Ok(State::Standby));
    assert_eq!(radio.get_state(), Err(Error::UnexpectedValue(0x8E, 0xFE)));

    done(radio);
}

#[test]
fn set_state_standby_from_ready() {
    let mut radio = radio(
        &[
            read(0x8E, mc_state(State::Ready)),
            strobe(Command::Standby),
            read(0x8E, mc_state(State::Standby)),
        ],
        &[],
    );

    radio.set_state(State::Standby).unwrap();

    done(radio);
}

#[test]
fn set_state_sleep_from_standby() {
    let mut radio = radio(
        &[
            // Return to ready
            read(0x8E, mc_state(State::Standby)),
            strobe(Command::Ready),
            read(0x8E, mc_state(State::Lock)),
            read(0x8E, mc_state(State::Ready)),
            // Select FIFO retention
            read(0x79, 0x42),
            write(0x79, 0x43),
            // Enter sleep
            strobe(Command::Sleep),
            read(0x8E, mc_state(State::SleepB)),
        ],
        &[],
    );

    radio.set_state(State::SleepB).unwrap();

    done(radio);
}

#[test]
fn set_state_ready_from_rx() {
    let mut radio = radio(
        &[
            read(0x8E, mc_state(State::Rx)),
            strobe(Command::SAbort),
            read(0x8E, mc_state(State::Ready)),
        ],
        &[],
    );

    radio.set_state(State::Ready).unwrap();

    done(radio);
}

#[test]
fn set_state_noop_when_already_in_state() {
    let mut radio = radio(&[read(0x8E, mc_state(State::Standby))], &[]);

    radio.set_state(State::Standby).unwrap();

    done(radio);
}

#[test]
fn set_state_times_out() {
    let polls = (STATE_TIMEOUT_MS * 1000 / STATE_POLL_US) as usize + 1;

    let mut spi = vec![read(0x8E, mc_state(State::Ready)), strobe(Command::Standby)];
    spi.extend((0..polls).map(|_| read(0x8E, mc_state(State::Ready))));

    let mut radio = radio(&spi, &[]);

    assert_eq!(
        radio.set_state(State::Standby),
        Err(Error::StateTimeout(State::Standby, State::Ready))
    );

    done(radio);
}

#[test]
fn unimplemented_operations_are_unsupported() {
    // No device access is expected
    let mut radio = radio(&[], &[]);

    for s in [State::Lock, State::Rx, State::Tx] {
        assert_eq!(radio.set_state(s), Err(Error::Unsupported));
    }

    assert_eq!(
        radio::Channel::set_channel(&mut radio, &radio::BasicChannel(1)),
        Err(Error::Unsupported)
    );
    assert_eq!(radio.set_power(10), Err(Error::Unsupported));
    assert_eq!(radio.poll_rssi(), Err(Error::Unsupported));
    assert_eq!(radio.start_transmit(&[0x00]), Err(Error::Unsupported));
    assert_eq!(radio.check_transmit(), Err(Error::Unsupported));
    assert_eq!(radio.start_receive(), Err(Error::Unsupported));
    assert_eq!(radio.check_receive(true), Err(Error::Unsupported));
    assert_eq!(
        radio.get_received(&mut [0u8; 16]).err(),
        Some(Error::Unsupported)
    );

    done(radio);
}

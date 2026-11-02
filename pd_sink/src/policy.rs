//! What to request from a source's capabilities.

use usbpd::protocol_layer::message::data::request::{FixedVariableSupply, PowerSource, Pps};
use usbpd::protocol_layer::message::data::source_capabilities::{Augmented, PowerDataObject, SourceCapabilities};

/// What the sink asks for. A request the capabilities don't allow falls back to vSafe5V ([`Choice::fallback`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Policy {
    /// The fixed supply PDO with the most power (voltage x maximum current), at its maximum current; of two with the
    /// same power the higher voltage. PPS and other APDOs are not considered.
    HighestPower,
    /// A fixed supply PDO of exactly this voltage, at `current_ma` or, `None`, its maximum current. A current over
    /// the PDO's maximum is asked for with Capability Mismatch set (USB PD 3.2 Table 6.21).
    Fixed {
        /// Voltage in mV.
        voltage_mv: u32,
        /// Operating current in mA, `None` for the PDO's maximum.
        current_ma: Option<u32>,
    },
    /// An SPR PPS APDO whose range holds this voltage, at `current_ma` or its maximum current (USB PD 3.2 Table
    /// 6.25: voltage in 20 mV, current in 50 mA steps, rounded down). usbpd repeats the request every 5 s as the
    /// keep-alive (SinkPPSPeriodicTimer, tPPSRequest at most 10 s, §6.6.4.2).
    Pps {
        /// Output voltage in mV.
        voltage_mv: u32,
        /// Operating current in mA, `None` for the APDO's maximum.
        current_ma: Option<u32>,
    },
}

impl Default for Policy {
    /// vSafe5V at the most current offered.
    fn default() -> Self {
        Policy::Fixed {
            voltage_mv: 5_000,
            current_ma: None,
        }
    }
}

/// A request made from a [`Policy`].
#[derive(Debug, Clone, Copy)]
pub struct Choice {
    /// The request data object to send.
    pub request: PowerSource,
    /// The policy's PDO is not offered: this is vSafe5V instead.
    pub fallback: bool,
}

/// The request `policy` makes of `caps`. Never fails: without a match it is vSafe5V (the first PDO, USB PD 3.2
/// §6.4.1.2.1) at its maximum current, and with a malformed first PDO, object position 1 at 0 mA.
pub fn choose(policy: &Policy, caps: &SourceCapabilities) -> Choice {
    let pdos = caps.pdos();
    let found = match *policy {
        Policy::HighestPower => highest_power(pdos),
        Policy::Fixed { voltage_mv, current_ma } => fixed(pdos, voltage_mv, current_ma),
        Policy::Pps { voltage_mv, current_ma } => pps(pdos, voltage_mv, current_ma),
    };
    match found {
        Some(request) => Choice {
            request,
            fallback: false,
        },
        None => Choice {
            request: fixed(pdos.get(..1).unwrap_or(&[]), 5_000, None).unwrap_or(PowerSource::FixedVariableSupply(
                FixedVariableSupply(0).with_object_position(1).with_no_usb_suspend(true),
            )),
            fallback: true,
        },
    }
}

/// Object position (1-based) of the PDO at `index`, if a request can name it (1..=14, Table 6.21).
fn position(index: usize) -> Option<u8> {
    let p = index + 1;
    (p <= 14).then_some(p as u8)
}

fn highest_power(pdos: &[PowerDataObject]) -> Option<PowerSource> {
    let mut best: Option<(u64, u16, usize)> = None;
    for (i, pdo) in pdos.iter().enumerate() {
        let PowerDataObject::FixedSupply(f) = pdo else { continue };
        let key = (
            u64::from(f.raw_voltage()) * u64::from(f.raw_max_current()),
            f.raw_voltage(),
        );
        if best.is_none_or(|(p, v, _)| key > (p, v)) {
            best = Some((key.0, key.1, i));
        }
    }
    let (_, _, i) = best?;
    let PowerDataObject::FixedSupply(f) = pdos[i] else {
        return None;
    };
    fixed_request(
        i,
        u32::from(f.raw_max_current()) * 10,
        u32::from(f.raw_max_current()) * 10,
    )
}

fn fixed(pdos: &[PowerDataObject], voltage_mv: u32, current_ma: Option<u32>) -> Option<PowerSource> {
    pdos.iter().enumerate().find_map(|(i, pdo)| match pdo {
        PowerDataObject::FixedSupply(f) if u32::from(f.raw_voltage()) * 50 == voltage_mv => {
            let max_ma = u32::from(f.raw_max_current()) * 10;
            fixed_request(i, current_ma.unwrap_or(max_ma), max_ma)
        }
        _ => None,
    })
}

/// A fixed supply RDO (USB PD 3.2 Table 6.21): operating and maximum operating current in 10 mA.
fn fixed_request(index: usize, current_ma: u32, max_ma: u32) -> Option<PowerSource> {
    let raw = (current_ma / 10).min(0x3ff) as u16;
    Some(PowerSource::FixedVariableSupply(
        FixedVariableSupply(0)
            .with_object_position(position(index)?)
            .with_capability_mismatch(current_ma > max_ma)
            .with_no_usb_suspend(true)
            .with_raw_operating_current(raw)
            .with_raw_max_operating_current(raw),
    ))
}

fn pps(pdos: &[PowerDataObject], voltage_mv: u32, current_ma: Option<u32>) -> Option<PowerSource> {
    pdos.iter().enumerate().find_map(|(i, pdo)| match pdo {
        PowerDataObject::Augmented(Augmented::Spr(a))
            if u32::from(a.raw_min_voltage()) * 100 <= voltage_mv
                && voltage_mv <= u32::from(a.raw_max_voltage()) * 100 =>
        {
            let max_ma = u32::from(a.raw_max_current()) * 50;
            let ma = current_ma.unwrap_or(max_ma);
            Some(PowerSource::Pps(
                Pps(0)
                    .with_object_position(position(i)?)
                    .with_capability_mismatch(ma > max_ma)
                    .with_no_usb_suspend(true)
                    .with_raw_output_voltage((voltage_mv / 20).min(0xfff) as u16)
                    .with_raw_operating_current((ma / 50).min(0x7f) as u16),
            ))
        }
        _ => None,
    })
}

#[cfg(test)]
mod tests {
    use usbpd::protocol_layer::message::data::source_capabilities::{
        FixedSupply, SprProgrammablePowerSupply, parse_raw_pdo,
    };

    use super::*;

    fn caps(pdos: &[u32]) -> SourceCapabilities {
        SourceCapabilities::new_with_pdos(pdos.iter().map(|&r| parse_raw_pdo(r)).collect())
    }

    fn fixed_pdo(mv: u32, ma: u32) -> u32 {
        FixedSupply::default()
            .with_raw_voltage((mv / 50) as u16)
            .with_raw_max_current((ma / 10) as u16)
            .0
    }

    fn pps_pdo(min_mv: u32, max_mv: u32, ma: u32) -> u32 {
        SprProgrammablePowerSupply::default()
            .with_raw_min_voltage((min_mv / 100) as u8)
            .with_raw_max_voltage((max_mv / 100) as u8)
            .with_raw_max_current((ma / 50) as u8)
            .0
    }

    fn fixed_rdo(c: &Choice) -> FixedVariableSupply {
        match c.request {
            PowerSource::FixedVariableSupply(r) => r,
            other => panic!("not a fixed request: {other:?}"),
        }
    }

    #[test]
    fn highest_power_takes_the_most_watts_then_the_higher_voltage() {
        // 5 V 3 A (15 W), 9 V 3 A (27 W), 15 V 1.8 A (27 W), 12 V 2 A (24 W).
        let c = caps(&[
            fixed_pdo(5_000, 3_000),
            fixed_pdo(9_000, 3_000),
            fixed_pdo(15_000, 1_800),
            fixed_pdo(12_000, 2_000),
        ]);
        let ch = choose(&Policy::HighestPower, &c);
        let r = fixed_rdo(&ch);
        assert!(!ch.fallback);
        assert_eq!((r.object_position(), r.raw_operating_current()), (3, 180));
    }

    #[test]
    fn fixed_voltage_at_its_maximum_or_a_given_current() {
        let c = caps(&[fixed_pdo(5_000, 3_000), fixed_pdo(9_000, 2_000)]);
        let r = fixed_rdo(&choose(
            &Policy::Fixed {
                voltage_mv: 9_000,
                current_ma: None,
            },
            &c,
        ));
        assert_eq!(
            (r.object_position(), r.raw_operating_current(), r.capability_mismatch()),
            (2, 200, false)
        );
        let r = fixed_rdo(&choose(
            &Policy::Fixed {
                voltage_mv: 9_000,
                current_ma: Some(500),
            },
            &c,
        ));
        assert_eq!((r.raw_operating_current(), r.raw_max_operating_current()), (50, 50));
        let r = fixed_rdo(&choose(
            &Policy::Fixed {
                voltage_mv: 9_000,
                current_ma: Some(2_500),
            },
            &c,
        ));
        assert!(r.capability_mismatch());
    }

    #[test]
    fn a_voltage_not_offered_falls_back_to_5v() {
        let c = caps(&[fixed_pdo(5_000, 1_500), fixed_pdo(9_000, 2_000)]);
        for policy in [
            Policy::Fixed {
                voltage_mv: 20_000,
                current_ma: None,
            },
            Policy::Pps {
                voltage_mv: 9_000,
                current_ma: None,
            },
        ] {
            let ch = choose(&policy, &c);
            let r = fixed_rdo(&ch);
            assert!(ch.fallback);
            assert_eq!((r.object_position(), r.raw_operating_current()), (1, 150));
        }
    }

    #[test]
    fn pps_in_range_in_20mv_and_50ma_steps() {
        let c = caps(&[fixed_pdo(5_000, 3_000), pps_pdo(3_300, 11_000, 3_000)]);
        let ch = choose(
            &Policy::Pps {
                voltage_mv: 9_010,
                current_ma: Some(2_020),
            },
            &c,
        );
        let PowerSource::Pps(r) = ch.request else {
            panic!("not PPS: {:?}", ch.request)
        };
        assert_eq!(
            (r.object_position(), r.raw_output_voltage(), r.raw_operating_current()),
            (2, 450, 40)
        );
        assert!(!r.capability_mismatch());
        let ch = choose(
            &Policy::Pps {
                voltage_mv: 11_100,
                current_ma: None,
            },
            &c,
        );
        assert!(ch.fallback);
    }

    #[test]
    fn caps_without_a_fixed_first_pdo_still_give_a_request() {
        let c = caps(&[pps_pdo(3_300, 11_000, 3_000)]);
        let ch = choose(
            &Policy::Fixed {
                voltage_mv: 9_000,
                current_ma: None,
            },
            &c,
        );
        assert!(ch.fallback);
        assert_eq!(fixed_rdo(&ch).object_position(), 1);
        let ch = choose(&Policy::HighestPower, &caps(&[]));
        assert!(ch.fallback);
    }
}

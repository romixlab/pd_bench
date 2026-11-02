//! The explicit contract in force.

use usbpd::protocol_layer::message::data::request::PowerSource;
use usbpd::protocol_layer::message::data::source_capabilities::{PowerDataObject, SourceCapabilities};

/// USB PD Specification Revision of the link (header bits 7..6, USB PD 3.2 Table 6.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[allow(non_camel_case_types)]
pub enum Revision {
    /// Revision 1.0 (deprecated).
    Rev1_0,
    /// Revision 2.0.
    Rev2_0,
    /// Revision 3.x.
    Rev3_x,
}

impl Revision {
    /// From the two header bits; `None` for the reserved 11b.
    pub fn from_bits(bits: u8) -> Option<Self> {
        match bits & 0b11 {
            0b00 => Some(Revision::Rev1_0),
            0b01 => Some(Revision::Rev2_0),
            0b10 => Some(Revision::Rev3_x),
            _ => None,
        }
    }
}

/// What kind of supply the contract is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContractKind {
    /// A fixed supply PDO.
    Fixed,
    /// A variable supply PDO.
    Variable,
    /// A battery PDO.
    Battery,
    /// An SPR PPS APDO.
    Pps,
    /// Anything else (AVS, an unknown PDO).
    Other,
}

/// An explicit contract: the PDO the source accepted and sent PS_RDY for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Contract {
    /// Object position of the PDO (1-based).
    pub object_position: u8,
    /// The supply's kind.
    pub kind: ContractKind,
    /// Voltage in mV: the fixed PDO's, the PPS request's, the minimum of a variable or battery PDO. 0 if unknown.
    pub voltage_mv: u32,
    /// Operating current in mA as requested (power in mW / voltage for a battery request). 0 if unknown.
    pub current_ma: u32,
    /// The link's revision: the lower of the source's (its last Source_Capabilities) and usbpd's 3.x.
    pub revision: Revision,
    /// The raw request data object.
    pub rdo: u32,
}

impl Contract {
    /// The contract that `accepted` makes with `caps` at `source_revision`.
    pub fn new(accepted: &PowerSource, caps: Option<&SourceCapabilities>, source_revision: Revision) -> Self {
        let position = accepted.object_position();
        let pdo = caps.and_then(|c| c.pdos().get(usize::from(position).checked_sub(1)?));
        let (kind, voltage_mv, current_ma, rdo) = match accepted {
            PowerSource::FixedVariableSupply(r) => {
                let ma = u32::from(r.raw_operating_current()) * 10;
                match pdo {
                    Some(PowerDataObject::FixedSupply(f)) => {
                        (ContractKind::Fixed, u32::from(f.raw_voltage()) * 50, ma, r.0)
                    }
                    Some(PowerDataObject::VariableSupply(v)) => {
                        (ContractKind::Variable, u32::from(v.raw_min_voltage()) * 50, ma, r.0)
                    }
                    _ => (ContractKind::Fixed, 0, ma, r.0),
                }
            }
            PowerSource::Pps(r) => (
                ContractKind::Pps,
                u32::from(r.raw_output_voltage()) * 20,
                u32::from(r.raw_operating_current()) * 50,
                r.0,
            ),
            PowerSource::Battery(r) => {
                let mv = match pdo {
                    Some(PowerDataObject::Battery(b)) => u32::from(b.raw_min_voltage()) * 50,
                    _ => 0,
                };
                let mw = u32::from(r.raw_operating_power()) * 250;
                let ma = (mw * 1000).checked_div(mv).unwrap_or(0);
                (ContractKind::Battery, mv, ma, r.0)
            }
            PowerSource::Avs(r) => (ContractKind::Other, 0, 0, r.0),
            PowerSource::EprRequest(r) => (ContractKind::Other, 0, 0, r.rdo),
            PowerSource::Unknown(r) => (ContractKind::Other, 0, 0, r.0),
        };
        Contract {
            object_position: position,
            kind,
            voltage_mv,
            current_ma,
            revision: source_revision.min(Revision::Rev3_x),
            rdo,
        }
    }
}
